import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor
from esphome.const import (
    DEVICE_CLASS_CARBON_MONOXIDE,
    DEVICE_CLASS_CURRENT,
    DEVICE_CLASS_DURATION,
    DEVICE_CLASS_POWER,
    DEVICE_CLASS_TEMPERATURE,
    DEVICE_CLASS_VOLTAGE,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL_INCREASING,
    DEVICE_CLASS_VOLUME,
    DEVICE_CLASS_VOLUME_FLOW_RATE,
)

from . import CONF_FLAMEKEEPER_ID, FlamekeeperHub, flamekeeper_ns

DEPENDENCIES = ["flamekeeper"]

SensorKey = flamekeeper_ns.enum("SensorKey", is_class=True)
DIAG = ENTITY_CATEGORY_DIAGNOSTIC
MEAS = STATE_CLASS_MEASUREMENT


def _s(unit=None, decimals=0, device_class=None, icon=None, state_class=MEAS, category=None):
    kw = {"accuracy_decimals": decimals}
    if state_class:
        kw["state_class"] = state_class
    if unit:
        kw["unit_of_measurement"] = unit
    if device_class:
        kw["device_class"] = device_class
    if icon:
        kw["icon"] = icon
    if category:
        kw["entity_category"] = category
    return sensor.sensor_schema(**kw)


# key in YAML: (SensorKey, schema). A value the heater does not report stays unknown.
SENSORS = {
    "room_temperature": (SensorKey.ROOM_TEMPERATURE, _s("°C", 1, DEVICE_CLASS_TEMPERATURE)),
    "heat_exchanger_temperature": (SensorKey.HEAT_EXCHANGER_TEMPERATURE, _s("°C", 0, DEVICE_CLASS_TEMPERATURE)),
    "supply_voltage": (SensorKey.SUPPLY_VOLTAGE, _s("V", 1, DEVICE_CLASS_VOLTAGE)),
    "fan_speed": (SensorKey.FAN_SPEED, _s("rpm", 0, icon="mdi:fan")),
    "pump_frequency": (SensorKey.PUMP_FREQUENCY, _s("Hz", 1, icon="mdi:pump")),
    "glow_plug_power": (SensorKey.GLOW_PLUG_POWER, _s("W", 0, DEVICE_CLASS_POWER)),
    "glow_plug_target_power": (SensorKey.GLOW_PLUG_TARGET_POWER, _s("W", 0, DEVICE_CLASS_POWER)),
    "glow_plug_voltage": (SensorKey.GLOW_PLUG_VOLTAGE, _s("V", 1, DEVICE_CLASS_VOLTAGE)),
    "fan_voltage": (SensorKey.FAN_VOLTAGE, _s("V", 1, DEVICE_CLASS_VOLTAGE)),
    "glow_plug_current": (SensorKey.GLOW_PLUG_CURRENT, _s("A", 1, DEVICE_CLASS_CURRENT)),
    "power_demand": (SensorKey.POWER_DEMAND, _s("%", 0, icon="mdi:fire")),
    # The power that the heater heads for, and two of the three parts that it is made of in temperature
    # mode: the third is the "Thermostat min power" setting. Whole %, sent on a change.
    "target_power": (SensorKey.TARGET_POWER, _s("%", 0, icon="mdi:bullseye-arrow")),
    "power_from_thermostat": (SensorKey.POWER_FROM_THERMOSTAT, _s("%", 0, icon="mdi:thermostat")),
    "power_from_boost": (SensorKey.POWER_FROM_BOOST, _s("%", 0, icon="mdi:chevron-double-up")),
    "altitude": (SensorKey.ALTITUDE, _s("m", 0, icon="mdi:image-filter-hdr")),
    "priming_time_left": (SensorKey.PRIMING_TIME_LEFT, _s("s", 0, icon="mdi:timer-sand")),
    "carbon_monoxide": (SensorKey.CO, _s("ppm", 0, DEVICE_CLASS_CARBON_MONOXIDE)),
    "settings_pending": (SensorKey.SETTINGS_PENDING, _s(None, 0, icon="mdi:playlist-edit", category=DIAG)),
    "firmware_update_progress": (
        SensorKey.FIRMWARE_UPDATE_PROGRESS,
        _s("%", 0, icon="mdi:progress-upload", category=DIAG),
    ),
    # The board's fuel and hour meters (an estimate from the pump's strokes).
    "fuel_left": (SensorKey.FUEL_LEFT, _s("%", 0, icon="mdi:gauge")),
    # The carbon buildup: % of its alert level.
    "carbon_buildup": (SensorKey.CARBON_BUILDUP, _s("%", 0, icon="mdi:smoke")),
    "fuel_used": (
        SensorKey.FUEL_USED,
        _s("L", 2, DEVICE_CLASS_VOLUME, state_class=STATE_CLASS_TOTAL_INCREASING),
    ),
    # The fuel of this run. Between runs, the fuel of the last run, until the next run starts (then 0).
    "run_fuel_used": (
        SensorKey.RUN_FUEL_USED,
        _s("L", 3, DEVICE_CLASS_VOLUME, state_class=STATE_CLASS_TOTAL_INCREASING, icon="mdi:fuel"),
    ),
    # The fuel the pump delivers, L/h (its frequency x the set pump size): 0 idle, unknown with no reply.
    "fuel_rate": (SensorKey.FUEL_RATE, _s("L/h", 2, DEVICE_CLASS_VOLUME_FLOW_RATE, icon="mdi:fuel")),
    "burner_hours": (
        SensorKey.BURNER_HOURS,
        _s("h", 1, DEVICE_CLASS_DURATION, state_class=STATE_CLASS_TOTAL_INCREASING, category=DIAG),
    ),
    "glow_plug_hours": (
        SensorKey.GLOW_PLUG_HOURS,
        _s("h", 2, DEVICE_CLASS_DURATION, state_class=STATE_CLASS_TOTAL_INCREASING, category=DIAG),
    ),
    # The heater's fault log (the safety MCU's): entries it holds, at most 32.
    "heater_fault_log_entries": (
        SensorKey.HEATER_FAULT_LOG_ENTRIES,
        _s(None, 0, icon="mdi:format-list-numbered", state_class=None, category=DIAG),
    ),
    # The AUX wires (a board with `aux:`): each one's voltage while it is an input.
    "aux1_voltage": (SensorKey.AUX1_VOLTAGE, _s("V", 1, DEVICE_CLASS_VOLTAGE)),
    "aux2_voltage": (SensorKey.AUX2_VOLTAGE, _s("V", 1, DEVICE_CLASS_VOLTAGE)),
    # The safety MCU's slow readings (a board with one): the board thermistor and the average currents.
    "board_temperature": (SensorKey.BOARD_TEMPERATURE, _s("°C", 1, DEVICE_CLASS_TEMPERATURE, category=DIAG)),
    "fan_current": (SensorKey.FAN_CURRENT, _s("A", 1, DEVICE_CLASS_CURRENT)),
    "pump_current": (SensorKey.PUMP_CURRENT, _s("A", 2, DEVICE_CLASS_CURRENT)),
}

CONFIG_SCHEMA = cv.Schema(
    {cv.GenerateID(CONF_FLAMEKEEPER_ID): cv.use_id(FlamekeeperHub)}
    | {cv.Optional(key): schema for key, (_, schema) in SENSORS.items()}
)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_FLAMEKEEPER_ID])
    for key, (enum, _) in SENSORS.items():
        if key in config:
            s = await sensor.new_sensor(config[key])
            cg.add(hub.add_sensor(enum, s))
