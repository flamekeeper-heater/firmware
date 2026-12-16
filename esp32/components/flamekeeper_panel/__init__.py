"""The panel port (flamekeeper/panel_listen.h, panel_answer.h): switches the port's 5 V, listens
for the control panel the "Panel" setting (0x180) names and logs what the panel asks. A type B panel
gets the heater's answers; to a type A panel the board sends nothing."""

from esphome import pins
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import uart
from esphome.components.flamekeeper import CONF_FLAMEKEEPER_ID, FlamekeeperHub
from esphome.const import CONF_ID

CODEOWNERS = []
DEPENDENCIES = ["uart", "flamekeeper"]

CONF_POWER_PIN = "power_pin"

flamekeeper_panel_ns = cg.esphome_ns.namespace("flamekeeper_panel")
PanelPort = flamekeeper_panel_ns.class_("PanelPort", cg.Component, uart.UARTDevice)

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(PanelPort),
            cv.GenerateID(CONF_FLAMEKEEPER_ID): cv.use_id(FlamekeeperHub),
            # The switch of the port's 5 V (PANEL_PWR_EN).
            cv.Required(CONF_POWER_PIN): pins.gpio_output_pin_schema,
        }
    )
    .extend(uart.UART_DEVICE_SCHEMA)
    .extend(cv.COMPONENT_SCHEMA)
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)
    cg.add(var.set_hub(await cg.get_variable(config[CONF_FLAMEKEEPER_ID])))
    cg.add(var.set_power_pin(await cg.gpio_pin_expression(config[CONF_POWER_PIN])))
