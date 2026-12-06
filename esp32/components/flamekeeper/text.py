import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import text
from esphome.const import ENTITY_CATEGORY_CONFIG

from . import CONF_FLAMEKEEPER_ID, FlamekeeperHub, flamekeeper_ns

DEPENDENCIES = ["flamekeeper"]

# "Heater name" (type name): the name the apps show and the board's Bluetooth name (SET_NAME, at
# most 29 bytes of UTF-8). An empty name sets the board's default name.
# "Room temperature sensor" (type room_sensor): the Home Assistant entity that the room reading
# comes from, such as sensor.bedroom_temperature. Empty: none.
NameText = flamekeeper_ns.class_("NameText", text.Text, cg.Component)
RoomEntityText = flamekeeper_ns.class_("RoomEntityText", text.Text, cg.Component)

CONF_TYPE = "type"
MAX_LENGTH = {"name": 29, "room_sensor": 100}


def _schema(cls, icon):
    return (
        text.text_schema(cls, icon=icon, entity_category=ENTITY_CATEGORY_CONFIG, mode="TEXT")
        .extend({cv.GenerateID(CONF_FLAMEKEEPER_ID): cv.use_id(FlamekeeperHub)})
        .extend(cv.COMPONENT_SCHEMA)
    )


CONFIG_SCHEMA = cv.typed_schema(
    {
        "name": _schema(NameText, "mdi:rename"),
        "room_sensor": _schema(RoomEntityText, "mdi:home-thermometer"),
    },
    key=CONF_TYPE,
    default_type="name",
)


async def to_code(config):
    var = await text.new_text(config, min_length=0, max_length=MAX_LENGTH[config[CONF_TYPE]])
    await cg.register_component(var, config)
    cg.add(var.set_hub(await cg.get_variable(config[CONF_FLAMEKEEPER_ID])))
