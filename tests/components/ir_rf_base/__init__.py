import esphome.codegen as cg
from esphome.components.infrared import Infrared
from esphome.core import ID, app_lists
from esphome.types import ConfigType
from tests.testing_helpers import ComponentManifestOverride


def override_manifest(manifest: ComponentManifestOverride) -> None:
    # Only reserves the entity storage; the generated setup() never runs in the test binary.
    async def to_code_testing(config: ConfigType) -> None:
        cg.add_define("USE_INFRARED")
        cg.add_define("USE_IR_RF_TRANSMIT_COMPLETE")
        var = cg.new_Pvariable(ID("test_infrared", True, Infrared))
        app_lists.add_entity("infrared", var)

    manifest.to_code = to_code_testing
    manifest.dependencies = [*manifest.dependencies, "api", "infrared"]
