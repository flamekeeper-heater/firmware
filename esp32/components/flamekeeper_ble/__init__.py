"""Flamekeeper BLE service for the phone apps (PROTOCOL.md).

Its own GATT application next to ESPHome's BLE server (which carries the Device Information
service), with the security the protocol asks for: LE Secure Connections with the board's PIN,
bonding, and new pairings only inside the pairing window. The PIN, the Wi-Fi keys and the board
settings are the hub's (flamekeeper: board, pin / pin_efuse_key, home_assistant).
"""

from pathlib import Path

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import esp32_ble
from esphome.components.flamekeeper import CONF_FLAMEKEEPER_ID, FlamekeeperHub
from esphome.const import CONF_ID
from esphome.core import EsphomeError

CODEOWNERS = []
DEPENDENCIES = ["esp32", "flamekeeper"]
AUTO_LOAD = ["esp32_ble", "esp32_ble_server"]

CONF_FLAMEKEEPER_BLE_ID = "flamekeeper_ble_id"
CONF_MAX_BONDS = "max_bonds"
CONF_PAIRING_WINDOW = "pairing_window"
CONF_OPEN_ON_POWER_UP = "open_on_power_up"

flamekeeper_ble_ns = cg.esphome_ns.namespace("flamekeeper_ble")
FlamekeeperBLE = flamekeeper_ble_ns.class_("FlamekeeperBLE", cg.Component)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(FlamekeeperBLE),
        cv.GenerateID(CONF_FLAMEKEEPER_ID): cv.use_id(FlamekeeperHub),
        cv.GenerateID(esp32_ble.CONF_BLE_ID): cv.use_id(esp32_ble.ESP32BLE),
        cv.Optional(CONF_MAX_BONDS, default=8): cv.int_range(min=1, max=15),
        cv.Optional(CONF_PAIRING_WINDOW, default="2min"): cv.All(
            cv.positive_time_period_milliseconds,
            cv.Range(min=cv.TimePeriod(seconds=30), max=cv.TimePeriod(minutes=10)),
        ),
        # Power-up opens the window. Reset reason "power on" only.
        cv.Optional(CONF_OPEN_ON_POWER_UP, default=True): cv.boolean,
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add(var.set_hub(await cg.get_variable(config[CONF_FLAMEKEEPER_ID])))
    cg.add(var.set_max_bonds(config[CONF_MAX_BONDS]))
    cg.add(var.set_window_ms(config[CONF_PAIRING_WINDOW]))
    cg.add(var.set_open_on_power_up(config[CONF_OPEN_ON_POWER_UP]))
    ble = await cg.get_variable(config[esp32_ble.CONF_BLE_ID])
    esp32_ble.register_gap_event_handler(ble, var)
    esp32_ble.register_gatts_event_handler(ble, var)
    # Bonds and their keys live in NVS (they survive OTA updates); room for max_bonds of them.
    from esphome.components.esp32 import add_idf_sdkconfig_option

    add_idf_sdkconfig_option("CONFIG_BT_SMP_ENABLE", True)
    add_idf_sdkconfig_option("CONFIG_BT_SMP_MAX_BONDS", max(config[CONF_MAX_BONDS], 8))

    _patch_idf_smp()


# The Bluedroid of ESP-IDF 5.5.6 (as ESPHome 2026.10 builds it) removes the keys of a bonded phone
# from memory when the phone first connects again. smp_check_auth_req() (stack/smp/smp_act.c) clears
# the LE keys of the device each time an encryption completes. This is for the bond that a new
# pairing replaces. But smp_link_encrypted() also sends a phone there when the phone encrypts with
# its stored key (iPhones, Android). The bond stays in NVS. But the stack then cannot resolve the
# private address of the phone or find its key ("key missing") until the board restarts. The patch
# clears the old keys only after a real pairing (every pairing sets SMP_PAIR_FLAG_ENC_AFTER_PAIR).
# The build applies the patch once to the framework that ESPHome uses. The build stops if the code
# is not as expected.
_SMP_FILE = "components/bt/host/bluedroid/stack/smp/smp_act.c"
_SMP_OLD = """        tBTM_SEC_DEV_REC *p_dev_rec = btm_find_dev(p_cb->pairing_bda);
        if (p_dev_rec) {
            if (p_dev_rec->ble.key_type & (BTM_LE_KEY_PENC | BTM_LE_KEY_LENC)) {"""
_SMP_NEW = """        tBTM_SEC_DEV_REC *p_dev_rec = btm_find_dev(p_cb->pairing_bda);
        if (p_dev_rec && (p_cb->flags & SMP_PAIR_FLAG_ENC_AFTER_PAIR)) {  /* Flamekeeper: only after a pairing */
            if (p_dev_rec->ble.key_type & (BTM_LE_KEY_PENC | BTM_LE_KEY_LENC)) {"""


def _patch_idf_smp():
    from esphome.espidf.toolchain import _get_idf_path

    path = Path(_get_idf_path()) / _SMP_FILE
    text = path.read_text()
    if _SMP_NEW in text:
        return
    if text.count(_SMP_OLD) != 1:
        raise EsphomeError(
            f"flamekeeper_ble: the Bluetooth bond fix no longer applies to {path}; "
            "check whether this ESP-IDF still clears a bonded phone's keys on reconnect"
        )
    path.write_text(text.replace(_SMP_OLD, _SMP_NEW))
