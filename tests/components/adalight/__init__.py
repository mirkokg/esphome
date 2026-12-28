from tests.testing_helpers import ComponentManifestOverride


def override_manifest(manifest: ComponentManifestOverride) -> None:
    """The effect's headers include the light component, which is not a Python dependency."""
    if "light" not in manifest.dependencies:
        manifest.dependencies = [*manifest.dependencies, "light"]
