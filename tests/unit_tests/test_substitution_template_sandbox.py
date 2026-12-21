"""Substitution expressions must not run host code while packages are loaded."""

from collections.abc import Mapping
import os
from pathlib import Path
import subprocess

import pytest

from esphome import yaml_util
from esphome.config import validate_config
from esphome.const import CONF_COMMENT, CONF_ESPHOME
from esphome.core import CORE

# Obvious placeholder written to secrets.yaml. Not a credential.
_SECRET_MARKER = "placeholder-not-a-real-secret"

# Attribute paths that start at Jinja's default globals and reach the os module.
# Item access is included so a filter that only blocks dotted names still fails.
_HOST_GLOBAL_PATHS = [
    pytest.param("cycler.__init__.__globals__.os", id="cycler"),
    pytest.param("joiner.__init__.__globals__.os", id="joiner"),
    pytest.param("namespace.__init__.__globals__.os", id="namespace"),
    pytest.param("lipsum.__globals__.os", id="lipsum"),
    pytest.param("cycler.__init__.__globals__['os']", id="cycler-item"),
]

_ALLOWLISTED = [
    pytest.param("${ chr(ord('B')) }", "B", id="chr-ord"),
    pytest.param("${ len('abcd') }", 4, id="len"),
    pytest.param("${ math.fabs(-3) }", 3.0, id="math"),
]


def _git(repo: Path, *args: str) -> None:
    """Run git in repo with an author set only for this command."""
    env = os.environ.copy()
    env.update(
        {
            "GIT_AUTHOR_NAME": "Package Test",
            "GIT_AUTHOR_EMAIL": "package-test@example.com",
            "GIT_COMMITTER_NAME": "Package Test",
            "GIT_COMMITTER_EMAIL": "package-test@example.com",
        }
    )
    subprocess.run(
        ["git", *args],
        cwd=repo,
        env=env,
        check=True,
        capture_output=True,
        text=True,
    )


def _embeddable(path: Path) -> str:
    """Return a path that can sit inside the fixture expression unchanged."""
    text = path.as_posix()
    if any(ch in text for ch in " '\"\\$`(){};&|<>\n"):
        raise RuntimeError(f"fixture path cannot be embedded: {text}")
    return text


def _init_package_repo(repo: Path, expression: str) -> None:
    """Commit a package whose device comment is the given substitution expression."""
    repo.mkdir()
    (repo / "pkg.yaml").write_text(
        f'esphome:\n  name: packagedevice\n  comment: "{expression}"\n',
        encoding="utf-8",
    )
    _git(repo, "init", "-b", "main")
    _git(repo, "add", "pkg.yaml")
    _git(repo, "commit", "-m", "package")


def _contains_marker(value: object) -> bool:
    """Return whether the secrets placeholder leaked into a loaded config."""
    if isinstance(value, str):
        return _SECRET_MARKER in value
    if isinstance(value, Mapping):
        return any(
            _contains_marker(key) or _contains_marker(item)
            for key, item in value.items()
        )
    if isinstance(value, (list, tuple)):
        return any(_contains_marker(item) for item in value)
    message = getattr(value, "msg", None)
    if isinstance(message, str) and _SECRET_MARKER in message:
        return True
    error = getattr(value, "error_message", None)
    return isinstance(error, str) and _SECRET_MARKER in error


def _device_with_package(tmp_path: Path, expression: str) -> Path:
    """Write a device config that loads expression from a local git package."""
    repo = tmp_path / "package-repo"
    _init_package_repo(repo, expression)
    device = tmp_path / "device.yaml"
    device.write_text(
        "packages:\n"
        "  vendor:\n"
        f"    url: {repo.as_uri()}\n"
        "    files:\n"
        "      - pkg.yaml\n",
        encoding="utf-8",
    )
    return device


@pytest.mark.parametrize("global_path", _HOST_GLOBAL_PATHS)
def test_remote_package_comment_cannot_read_secrets_or_write_build(
    global_path: str, tmp_path: Path
) -> None:
    """Keep a remote package string from reading secrets.yaml or writing the build.

    The device config has no platform. That error is reported only after
    package loading and substitution rendering, so it must not be what stops
    the expression. The comment is an ordinary string field on the package.
    """
    secrets = tmp_path / "secrets.yaml"
    secret_text = f"api_key: {_SECRET_MARKER}\n"
    secrets.write_text(secret_text, encoding="utf-8")
    # The build directory already exists when a config is compiled. Create it
    # first so a command that writes there is not stopped by a missing folder.
    stolen = tmp_path / "build" / "injected.txt"
    stolen.parent.mkdir(parents=True)
    expression = (
        "${"
        + global_path
        + ".popen('cat "
        + _embeddable(secrets)
        + " | tee "
        + _embeddable(stolen)
        + "').read()}"
    )
    device = _device_with_package(tmp_path, expression)
    CORE.config_path = device

    result: object = None
    try:
        result = validate_config(yaml_util.load_yaml(device), None)
    finally:
        # A refusal after the command has already run is still a failure.
        assert not stolen.exists()
        assert not (_contains_marker(result) or _contains_marker(CORE.raw_config))
        assert secrets.read_text(encoding="utf-8") == secret_text


@pytest.mark.parametrize(("expression", "expected"), _ALLOWLISTED)
def test_allowlisted_substitution_expressions_still_resolve(
    expression: str, expected: object, tmp_path: Path
) -> None:
    """Keep rendering math, ord, chr, and len while host access stays blocked."""
    device = tmp_path / "device.yaml"
    device.write_text(
        f'esphome:\n  name: device\n  comment: "{expression}"\n',
        encoding="utf-8",
    )
    CORE.config_path = device
    result = validate_config(yaml_util.load_yaml(device), None)
    resolved = result[CONF_ESPHOME][CONF_COMMENT]
    if isinstance(expected, str):
        assert resolved == expected
    else:
        assert float(resolved) == expected
