"""Flamekeeper hub: the shared controller in front of a heater backend, and the shared Home Assistant
entities (climate, switch, select, number, button, sensor and text_sensor platforms of this
component). Every board profile configures it the same way. Only `heater_id` names the backend
(safety_link on the Flamekeeper board).

The controller, the BLE codec and the pairing rate limit are plain C++. tests/run.sh tests them on
the host.
"""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import pins
from esphome.components import sensor
from esphome.components import time as time_
from esphome.const import CONF_ID
from esphome.core import CORE

CODEOWNERS = []
AUTO_LOAD = ["sensor", "text_sensor"]
MULTI_CONF = False

CONF_FLAMEKEEPER_ID = "flamekeeper_id"
CONF_HEATER_ID = "heater_id"
CONF_ROOM_PROBE = "room_probe"
CONF_ROOM_ENTITY = "room_temperature_entity"
CONF_ALTITUDE = "altitude"
CONF_PRESSURE = "pressure"
CONF_TIME_ID = "time_id"
CONF_NTP_TIME_ID = "ntp_time_id"
CONF_INTAKE_TEMPERATURE = "intake_temperature"
CONF_FAILSAFE_TIMEOUT = "failsafe_timeout"
CONF_BOARD = "board"
CONF_PIN = "pin"
CONF_PIN_EFUSE_KEY = "pin_efuse_key"
CONF_HOME_ASSISTANT = "home_assistant"
CONF_EXCHANGER_MARKS = "exchanger_marks"
CONF_PRECONFIGURED = "preconfigured"
CONF_GLOW_PLUG_PARAM = "glow_plug_param"
CONF_COOLDOWN_END = "cooldown_end"
CONF_GLOW_OFF = "glow_off"
CONF_DERATE = "derate"
CONF_STOP = "stop"
CONF_HARDWARE_CUTOFF = "hardware_cutoff"
CONF_GAUGE_MARKS = "gauge_marks"
CONF_AUX = "aux"
CONF_OUTPUT_PIN = "output_pin"
CONF_SENSE = "sense"
CONF_CONTACT_PIN = "contact_pin"
GAUGE_KEYS = ("pump_min", "pump_max", "pump_limit", "fan_min", "fan_max", "fan_limit", "fan_only_min",
              "fan_only_max")

# The heater parameters (ids) that hold its heat exchanger thresholds, for the apps' exchanger bar
# (PROTOCOL.md, EXCHANGER_MARKS); an id left out is a threshold this heater does not have.
EXCHANGER_MARKS_SCHEMA = cv.Schema(
    {
        cv.Optional(CONF_COOLDOWN_END, default=0): cv.hex_uint16_t,
        cv.Optional(CONF_GLOW_OFF, default=0): cv.hex_uint16_t,
        cv.Optional(CONF_DERATE, default=0): cv.hex_uint16_t,
        cv.Optional(CONF_STOP, default=0): cv.hex_uint16_t,
        cv.Optional(CONF_HARDWARE_CUTOFF, default=False): cv.boolean,
    }
)

# The heater parameters (ids) that hold the pump and fan ranges, for the apps' gauges (PROTOCOL.md,
# GAUGE_MARKS): the min and max as set, and the limit where the scale ends. A limit left out is the
# top of the range of the max. The fan-only range is only for a heater that has its own.
# An id left out is none.
GAUGE_MARKS_SCHEMA = cv.Schema({cv.Optional(key, default=0): cv.hex_uint16_t for key in GAUGE_KEYS})

# The AUX wires, AUX1 then AUX2 (PROTOCOL.md, AUX wires). Each wire has a switch to ground (on = the
# wire is at ground) and a voltage (a sensor in volts at the wire). It can also have a read-back (an
# input that is low while the wire is at ground). Left out: a board without AUX wires. That board
# still keeps the app's choices.
AUX_WIRE_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_OUTPUT_PIN): pins.gpio_output_pin_schema,
        cv.Required(CONF_SENSE): cv.use_id(sensor.Sensor),
        cv.Optional(CONF_CONTACT_PIN): pins.gpio_input_pin_schema,
    }
)

# Info byte 1 (PROTOCOL.md).
BOARDS = {"flamekeeper_rev_a2": 2}

flamekeeper_ns = cg.esphome_ns.namespace("flamekeeper")
Heater = flamekeeper_ns.class_("Heater")
FlamekeeperHub = flamekeeper_ns.class_("FlamekeeperHub", cg.Component)
HaMode = flamekeeper_ns.enum("HaMode", is_class=True)
HA_MODES = {"always_on": HaMode.HA_ALWAYS_ON, "from_app": HaMode.HA_FROM_APP}


def _pin(value):
    value = cv.string_strict(value)
    if len(value) != 6 or not value.isdigit():
        raise cv.Invalid("the PIN has exactly six digits")
    return int(value)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(FlamekeeperHub),
        # The heater backend: any component that implements flamekeeper::Heater.
        cv.Required(CONF_HEATER_ID): cv.use_id(Heater),
        # Room temperature: the board's probe and a Home Assistant sensor. "Room temperature
        # source" selects one. The other is the fallback. The Home Assistant sensor is set in Home
        # Assistant ("Room temperature sensor"); this entity id applies until then.
        cv.Optional(CONF_ROOM_PROBE): cv.use_id(sensor.Sensor),
        cv.Optional(CONF_ROOM_ENTITY, default=""): cv.Any(cv.one_of(""), cv.entity_id),
        # Board sensors. The board sends them to the heater (altitude fuel trim) and shows them in
        # the status.
        cv.Optional(CONF_ALTITUDE): cv.use_id(sensor.Sensor),
        cv.Optional(CONF_PRESSURE): cv.use_id(sensor.Sensor),  # hPa, shown in the apps
        cv.Optional(CONF_INTAKE_TEMPERATURE): cv.use_id(sensor.Sensor),
        # A time source (Home Assistant's) for the board's clock, next to the apps' (timers, meters).
        cv.Optional(CONF_TIME_ID): cv.use_id(time_.RealTimeClock),  # Home Assistant's time
        cv.Optional(CONF_NTP_TIME_ID): cv.use_id(time_.RealTimeClock),  # an sntp time
        # A run that Home Assistant starts stops when Home Assistant is unreachable for this long.
        # 0s turns the failsafe off.
        cv.Optional(CONF_FAILSAFE_TIMEOUT, default="15min"): cv.positive_time_period_milliseconds,
        cv.Optional(CONF_EXCHANGER_MARKS): EXCHANGER_MARKS_SCHEMA,
        cv.Optional(CONF_GAUGE_MARKS): GAUGE_MARKS_SCHEMA,
        cv.Optional(CONF_AUX): cv.All(cv.ensure_list(AUX_WIRE_SCHEMA), cv.Length(min=1, max=2)),
        # This configuration sets up the heater: it needs no SETUP from an app before it runs
        # (PROTOCOL.md, Setup). Use it for a board that is fitted and set up. A factory reset keeps
        # the setup.
        cv.Optional(CONF_PRECONFIGURED, default=False): cv.boolean,
        # The heater parameter (id) that holds its glow plug type, 12 or 24 V. Glow plug voltage
        # (0x163) then reads and writes it (PROTOCOL.md, Setup). Left out: the board only stores 0x163.
        cv.Optional(CONF_GLOW_PLUG_PARAM, default=0): cv.hex_uint16_t,
        # Info byte 1, the board type that the apps see: a name above, or a code for another board.
        cv.Required(CONF_BOARD): cv.Any(cv.one_of(*BOARDS, lower=True), cv.int_range(min=1, max=255)),
        # The PIN (Bluetooth passkey, PROTOCOL.md): a fixed one (from secrets.yaml), or a PIN that
        # the board derives from the board key in this eFuse key block (the Flamekeeper board; the
        # factory burns the key). With neither, the board keeps a random PIN.
        cv.Exclusive(CONF_PIN, "pin"): _pin,
        cv.Exclusive(CONF_PIN_EFUSE_KEY, "pin"): cv.int_range(min=0, max=5),
        # Home Assistant always on, or off until switched on from the app.
        cv.Optional(CONF_HOME_ASSISTANT, default="always_on"): cv.enum(HA_MODES, lower=True),
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    heater = await cg.get_variable(config[CONF_HEATER_ID])
    cg.add(var.set_heater(heater))
    await cg.register_component(var, config)
    cg.add(var.set_failsafe_timeout(config[CONF_FAILSAFE_TIMEOUT]))
    cg.add(var.set_preconfigured(config[CONF_PRECONFIGURED]))
    cg.add(var.set_glow_param(config[CONF_GLOW_PLUG_PARAM]))
    if CONF_GAUGE_MARKS in config:
        g = config[CONF_GAUGE_MARKS]
        cg.add(var.set_gauge_params(*(g[key] for key in GAUGE_KEYS)))
    if CONF_EXCHANGER_MARKS in config:
        m = config[CONF_EXCHANGER_MARKS]
        cg.add(var.set_exchanger_params(m[CONF_COOLDOWN_END], m[CONF_GLOW_OFF], m[CONF_DERATE], m[CONF_STOP],
                                        m[CONF_HARDWARE_CUTOFF]))
    for wire in config.get(CONF_AUX, []):
        out = await cg.gpio_pin_expression(wire[CONF_OUTPUT_PIN])
        sense = await cg.get_variable(wire[CONF_SENSE])
        contact = await cg.gpio_pin_expression(wire[CONF_CONTACT_PIN]) if CONF_CONTACT_PIN in wire else cg.nullptr
        cg.add(var.add_aux_wire(out, sense, contact))
    board = var.board()
    cg.add(board.set_board(BOARDS.get(config[CONF_BOARD], config[CONF_BOARD])))
    if CONF_PIN in config:
        cg.add(board.set_fixed_pin(config[CONF_PIN]))
    if CONF_PIN_EFUSE_KEY in config:
        cg.add(board.set_pin_efuse_key(config[CONF_PIN_EFUSE_KEY]))
    cg.add(board.set_ha_mode(config[CONF_HOME_ASSISTANT]))
    if CONF_ROOM_PROBE in config:
        cg.add(var.set_room_probe(await cg.get_variable(config[CONF_ROOM_PROBE])))
    if config[CONF_ROOM_ENTITY]:
        cg.add(var.set_room_entity_default(config[CONF_ROOM_ENTITY]))
    if "api" in CORE.config:
        cg.add_define("USE_API_HOMEASSISTANT_STATES")
    if CONF_ALTITUDE in config:
        cg.add(var.set_altitude_sensor(await cg.get_variable(config[CONF_ALTITUDE])))
    if CONF_PRESSURE in config:
        cg.add(var.set_pressure_sensor(await cg.get_variable(config[CONF_PRESSURE])))
    if CONF_TIME_ID in config:
        cg.add(var.set_time(await cg.get_variable(config[CONF_TIME_ID])))
    if CONF_NTP_TIME_ID in config:
        cg.add(var.set_ntp_time(await cg.get_variable(config[CONF_NTP_TIME_ID])))
    if CONF_INTAKE_TEMPERATURE in config:
        cg.add(var.set_intake_sensor(await cg.get_variable(config[CONF_INTAKE_TEMPERATURE])))
