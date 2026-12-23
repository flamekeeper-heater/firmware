"""The ota platform of release builds: it opens no network port.

ESPHome's ota component needs one platform. The board's own update path (from the app or the
HTTP API, PROTOCOL.md) uses the component's update backend and safe_mode, and checks the heater state first.
ESPHome's native OTA (platform: esphome) is only in the development build
(flamekeeper-rev-a2-dev.yaml)."""

import esphome.config_validation as cv

CONFIG_SCHEMA = cv.Schema({})


async def to_code(config):
    pass
