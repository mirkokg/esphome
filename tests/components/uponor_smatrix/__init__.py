from tests.testing_helpers import ComponentManifestOverride


def override_manifest(manifest: ComponentManifestOverride) -> None:
    # The hub sources in climate/ and sensor/ are compiled with the component and
    # reference those entity bases.
    manifest.dependencies = manifest.dependencies + ["climate", "sensor"]
