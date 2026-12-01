import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import text
from esphome.const import ENTITY_CATEGORY_CONFIG

from . import CONF_FLAMEKEEPER_ID, FlamekeeperHub, flamekeeper_ns

DEPENDENCIES = ["flamekeeper"]

# "Heater name": the name the apps show and the board's Bluetooth name (SET_NAME, at most 29 bytes
# of UTF-8). An empty name sets the board's default name.
NameText = flamekeeper_ns.class_("NameText", text.Text, cg.Component)

CONFIG_SCHEMA = (
    text.text_schema(NameText, icon="mdi:rename", entity_category=ENTITY_CATEGORY_CONFIG, mode="TEXT")
    .extend({cv.GenerateID(CONF_FLAMEKEEPER_ID): cv.use_id(FlamekeeperHub)})
    .extend(cv.COMPONENT_SCHEMA)
)


async def to_code(config):
    var = await text.new_text(config, min_length=0, max_length=29)
    await cg.register_component(var, config)
    cg.add(var.set_hub(await cg.get_variable(config[CONF_FLAMEKEEPER_ID])))
