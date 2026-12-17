"""The wired room sensor (flamekeeper/wired_sensor.h): one DS18B20 on the harness DATA pin, read
over 1-Wire. Keeps the harness 5 V on, finds the sensor (the first one when more answer), reads it
every 5 s and gives its temperature to room source 3."""

from esphome import pins
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components.flamekeeper import CONF_FLAMEKEEPER_ID, FlamekeeperHub
from esphome.const import CONF_ID

CODEOWNERS = []
DEPENDENCIES = ["flamekeeper"]

CONF_TX_PIN = "tx_pin"
CONF_RX_PIN = "rx_pin"
CONF_POWER_PIN = "power_pin"

flamekeeper_wired_ns = cg.esphome_ns.namespace("flamekeeper_wired")
WiredSensor = flamekeeper_wired_ns.class_("WiredSensor", cg.Component)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(WiredSensor),
        cv.GenerateID(CONF_FLAMEKEEPER_ID): cv.use_id(FlamekeeperHub),
        # The open-drain driver's gate: high pulls the DATA line low.
        cv.Required(CONF_TX_PIN): pins.internal_gpio_output_pin_schema,
        # The DATA line through a divider.
        cv.Required(CONF_RX_PIN): pins.internal_gpio_input_pin_schema,
        # The switch of the harness 5 V.
        cv.Required(CONF_POWER_PIN): pins.gpio_output_pin_schema,
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add(var.set_hub(await cg.get_variable(config[CONF_FLAMEKEEPER_ID])))
    cg.add(var.set_tx_pin(await cg.gpio_pin_expression(config[CONF_TX_PIN])))
    cg.add(var.set_rx_pin(await cg.gpio_pin_expression(config[CONF_RX_PIN])))
    cg.add(var.set_power_pin(await cg.gpio_pin_expression(config[CONF_POWER_PIN])))
