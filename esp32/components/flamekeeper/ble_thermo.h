// Room temperature from Bluetooth LE thermometers: decoders for the advertisements of the
// thermometers that the heater can follow. Plain C++ with no ESPHome or ESP-IDF headers, so the
// unit tests run on the host (tests/).
//
// Adverts are untrusted radio input. The decoders check the bounds of each read and allocate
// nothing. A reading counts only when it is unencrypted and has a temperature within -60..+100 C.
// A decoder that returns false does not change the output.
//
// Supported:
//   BTHome v2           service data 0xFCD2 (any BTHome sensor, also LYWSD03MMC on pvvx firmware)
//   Xiaomi custom fw    service data 0x181A: pvvx "custom" (15 bytes) and ATC1441 (13 bytes)
//   Govee               manufacturer data: H5072/H5075, H5074, H5179, H5101/H5102/H5104/H5174/H5177
//   SwitchBot           service data 0x0D00/0xFD3D: Meter, Meter Plus (6-byte form); with the
//                       manufacturer data (company 0x0969) also the Outdoor Meter and Meter Pro,
//                       through parse_switchbot_meter()
//   RuuviTag            manufacturer data 0x0499: data formats 5 (RAWv2), 3 (RAWv1) and 6; service
//                       data 0xFEAA (Eddystone URL "ruu.vi/#..."): formats 2 and 4, the older tags'
//                       default "weather station" mode
//   Qingping            service data 0xFDCD (CGG1, CGDK2, CGP1W and the other Qingping sensors)
//   Xiaomi stock fw     service data 0xFE95, MiBeacon without encryption (Mi Temperature and
//                       Humidity Monitor LYWSDCGQ, and others that send unencrypted readings);
//                       the decoders refuse encrypted MiBeacons (LYWSD03MMC on stock firmware)
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace esphome {
namespace flamekeeper {

enum class ThermoKind : uint8_t { NONE = 0, BTHOME = 1, XIAOMI_CUSTOM = 2, GOVEE = 3, SWITCHBOT = 4, RUUVI = 5,
                                  QINGPING = 6, XIAOMI = 7 };
static constexpr ThermoKind THERMO_KIND_LAST = ThermoKind::XIAOMI;

struct ThermoReading {
  ThermoKind kind{ThermoKind::NONE};
  float temperature_c{NAN};
  float humidity_pct{NAN};
  int battery_pct{-1};  // -1 = not in this advert
  uint8_t model{0xFF};  // the maker's model code where the advert has one (SwitchBot's); 0xFF none
  uint16_t product{0};  // the Xiaomi MiBeacon product id, or a Govee model that only one advert form has; 0 none
};

// Service UUIDs and company ids the decoders know.
static constexpr uint16_t UUID_BTHOME = 0xFCD2;
static constexpr uint16_t UUID_ENVIRONMENTAL = 0x181A;  // pvvx / ATC1441 custom firmware
static constexpr uint16_t UUID_SWITCHBOT = 0xFD3D;
static constexpr uint16_t UUID_SWITCHBOT_OLD = 0x0D00;
static constexpr uint16_t COMPANY_SWITCHBOT = 0x0969;
static constexpr uint16_t COMPANY_GOVEE = 0xEC88;        // H5072/H5075, H5074
static constexpr uint16_t COMPANY_GOVEE_H5179 = 0x8801;
static constexpr uint16_t COMPANY_GOVEE_H510X = 0x0001;  // shared id; see the note in the .cpp
static constexpr uint16_t COMPANY_RUUVI = 0x0499;
static constexpr uint16_t UUID_QINGPING = 0xFDCD;
static constexpr uint16_t UUID_MIBEACON = 0xFE95;
static constexpr uint16_t UUID_EDDYSTONE = 0xFEAA;

// One service data entry of an advert (16-bit service UUID; data without the UUID). True when it is
// a supported, unencrypted thermometer reading with a temperature.
bool parse_thermo_service_data(uint16_t uuid, const uint8_t *data, size_t len, ThermoReading &out);

// One manufacturer-specific data entry, as on air: the 2-byte company id (little-endian) first.
// This function refuses SwitchBot (0x0969): its manufacturer data does not identify the device.
// Only parse_switchbot_meter() reads it, together with the service data.
bool parse_thermo_manufacturer_data(const uint8_t *data, size_t len, ThermoReading &out);

// A SwitchBot meter from both parts of one advert. The service data of UUID 0xFD3D or 0x0D00 names
// the model and can carry the reading. The manufacturer data is as on air (company 0x0969 first).
// It carries the reading on newer firmware, the Outdoor Meter and the Meter Pro. Either can be
// null. The service data is mandatory, because only it identifies the device as a meter.
bool parse_switchbot_meter(const uint8_t *service, size_t service_len, const uint8_t *manufacturer,
                           size_t manufacturer_len, ThermoReading &out);

// A full advert as received (the advertising data, then any scan response). The function reads its
// AD structures in place. It returns the first supported reading in the service data (16-bit UUIDs),
// then in the manufacturer data, or a SwitchBot meter from both. name gets the local name (the
// complete name before a short name), cut to name_size - 1 characters. It is "" when there is none.
bool parse_thermo_advert(const uint8_t *ad, size_t len, ThermoReading &out, char *name, size_t name_size);

// The model, as its maker names it ("H5074", "Meter Plus", "LYWSDCGQ", "BLU H&T"), from the reading and the
// advertised name. out gets "" when the advert does not tell the model. size is at least 1.
void thermo_model(const ThermoReading &r, const char *name, char *out, size_t size);

// "BTHome", "Xiaomi (custom firmware)", "Govee", "SwitchBot", "RuuviTag", "Qingping", "Xiaomi";
// "none" for NONE.
const char *thermo_kind_name(ThermoKind k);

// The Bluetooth scan settings for a new listening share (Automation::thermo_listen_percent): the
// window, as a share of the interval (0.625 ms units), and the instructions for the ESPHome tracker.
// A new window applies only when the scan restarts, so the caller always stops the scan. With a
// share above 0, the scan is continuous, and the tracker loop restarts it after the stop. That loop
// acts only on a change of its own state. An idle scanner (share 0) gets no such change, so the
// caller starts it at once.
struct ScanPlan {
  uint32_t window;  // 0: no scan
  bool continuous;
  bool start_now;
};
inline ScanPlan scan_plan(uint32_t interval, uint8_t percent, bool scanner_idle) {
  uint32_t window = interval * percent / 100;
  if (percent != 0 && window == 0)
    window = 1;
  return {window, window != 0, window != 0 && scanner_idle};
}

}  // namespace flamekeeper
}  // namespace esphome
