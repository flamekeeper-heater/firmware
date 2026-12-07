// The label PIN and the key check from a master key and a serial, as production computes them
// (tools/provision.py, its selftest has the same values) and as the board computes them from its
// burned key.
#include <cstring>

#include "check.h"
#include "../crypto.h"
#include "../pairing.h"

namespace fk = esphome::flamekeeper;
namespace crypto = esphome::flamekeeper::crypto;

int main() {
  // The public test master key of tools/provision.py: SHA-256("flamekeeper test master key").
  static const char NAME[] = "flamekeeper test master key";
  uint8_t master[32];
  CHECK(crypto::sha256({{reinterpret_cast<const uint8_t *>(NAME), sizeof(NAME) - 1}}, master));
  static const char SERIAL[] = "FKA2-2650-0001";
  uint8_t board_key[32];
  CHECK(crypto::hmac_sha256(master, 32, {{reinterpret_cast<const uint8_t *>(SERIAL), sizeof(SERIAL) - 1}},
                            board_key));
  const fk::PinHmac hmac = [&](const uint8_t *msg, size_t len, uint8_t out[32]) {
    return crypto::hmac_sha256(board_key, 32, {{msg, len}}, out);
  };
  uint32_t pin = 0, check = 0;
  CHECK(fk::label_pin(hmac, &pin) && pin == 743717);
  CHECK(fk::key_check(hmac, &check) && check == 0xe8252f62u);
  return report("provision");
}
