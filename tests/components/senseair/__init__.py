from tests.testing_helpers import ComponentManifestOverride


def override_manifest(manifest: ComponentManifestOverride) -> None:
    # The driver includes the sensor and UART headers, which the component manifest does not name.
    manifest.dependencies = manifest.dependencies + ["uart", "sensor"]
