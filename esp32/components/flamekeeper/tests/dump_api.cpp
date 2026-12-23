// Writes the OpenAPI 3.1 description of the HTTP API (esp32/api/openapi.json) from the one
// table (http_api_table.h). It adds the texts that only this build has (FK_API_DOCS). The status
// example is the board's own answer from a stand-in heater. tests/run.sh writes the file again
// and fails when the committed copy is different.
//
//   dump_api OUT.json
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

#include "../http_api.h"
#include "fake_heater.h"

namespace api = esphome::flamekeeper::webapi;

static std::string q(const char *s) {
  std::string out = "\"";
  for (const char *p = s != nullptr ? s : ""; *p != 0; p++) {
    if (*p == '"' || *p == '\\')
      out += '\\';
    if (*p == '\n') {
      out += "\\n";
      continue;
    }
    out += *p;
  }
  return out + "\"";
}

static const char *type_name(api::Type t) {
  switch (t) {
    case api::Type::INTEGER: return "integer";
    case api::Type::NUMBER: return "number";
    case api::Type::STRING: return "string";
    case api::Type::BOOLEAN: return "boolean";
    case api::Type::OBJECT: return "object";
    case api::Type::ARRAY: return "array";
  }
  return "string";
}

static std::string num(float v) {
  char b[32];
  snprintf(b, sizeof(b), "%g", double(v));
  return b;
}

static void silent_rng(uint8_t *out, size_t n) { memset(out, 0x5A, n); }

struct IdleUpdates : fk::UpdateStream {
  fk::Outcome stream_begin(uint32_t) override { return fk::Outcome::ok(); }
  fk::Outcome stream_data(const uint8_t *, size_t) override { return fk::Outcome::ok(); }
  void stream_drop() override {}
  void update_status(fk::UpdateStatus &) const override {}
  bool confirming() const override { return false; }
};

// The board's own status answer from a stand-in heater during a heat run.
static std::string status_example() {
  FakeHeater h;
  fk::Controller c{&h};
  c.set_power(60, fk::Source::HTTP_API);
  c.set_mode(fk::Mode::HEAT, fk::Source::HTTP_API);
  h.st.state = fk::HeaterState::HEATING;
  h.st.control = fk::ControlStatus::RUNNING;
  h.st.power_pct = 60;
  h.st.heat_exchanger_c = 142.5f;
  h.st.supply_v = 12.62f;
  h.st.fan_rpm = 3150;
  h.st.fan_v = 9.8f;
  h.st.pump_hz = 2.5f;
  h.st.glow_w = 0;
  h.st.glow_v = 0;
  h.st.glow_a = 0;
  h.st.altitude_m = 185;
  c.refresh();
  fk::HttpApi a(c, silent_rng, nullptr, nullptr);
  a.set_name("Garage heater");
  static const uint8_t VERSION[3] = {1, 0, 4};
  a.set_firmware(VERSION, 1798000000);
  IdleUpdates updates;
  a.set_updates(&updates);
  return a.status_json();
}

int main(int argc, char **argv) {
  if (argc != 2) {
    std::fprintf(stderr, "usage: dump_api OUT.json\n");
    return 2;
  }
  std::string o;
  o += "{\n  \"openapi\": \"3.1.0\",\n";
  o += "  \"info\": {\n    \"title\": \"Flamekeeper board HTTP API\",\n    \"version\": \"1\",\n";
  o += "    \"description\": " +
       q("Read and control a Flamekeeper heater board over the local network, for curl, Shortcuts, "
         "Node-RED and your own clients. Switched on, with its token, in the Flamekeeper app (Settings, API); "
         "off by default. Plain HTTP on the local network: anyone who sees the traffic can copy "
         "the token, so make a new one in the app if you think it was seen. The app can also set that no token is "
         "required: then everyone on the network can use the API, and each POST with JSON must have "
         "Content-Type: application/json. Every write meets the same checks "
         "as the app (a start only from off, the battery, lockouts). Temperatures are in degrees Celsius.") +
       "\n  },\n";
  o += "  \"servers\": [{\"url\": \"http://{board}" + std::string(api::PREFIX) +
       "\", \"variables\": {\"board\": {\"default\": \"flamekeeper.local\", \"description\": " +
       q("The board's name or address, as the app shows it") + "}}}],\n";
  o += "  \"security\": [{\"token\": []}],\n";

  // paths
  o += "  \"paths\": {\n";
  // group endpoints by path
  bool first_path = true;
  for (size_t i = 0; i < api::ENDPOINT_COUNT; i++) {
    const api::Endpoint &e = api::ENDPOINTS[i];
    bool seen = false;
    for (size_t k = 0; k < i; k++)
      seen = seen || strcmp(api::ENDPOINTS[k].path, e.path) == 0;
    if (seen)
      continue;
    o += first_path ? "" : ",\n";
    first_path = false;
    o += "    " + q(e.path) + ": {";
    bool first_method = true;
    for (size_t k = i; k < api::ENDPOINT_COUNT; k++) {
      const api::Endpoint &m = api::ENDPOINTS[k];
      if (strcmp(m.path, e.path) != 0)
        continue;
      o += first_method ? "\n" : ",\n";
      first_method = false;
      o += "      " + q(m.method == api::Method::GET ? "get" : "post") + ": {\n";
      o += "        \"summary\": " + q(m.summary) + ",\n";
      o += "        \"description\": " + q(m.doc) + ",\n";
      if (!m.needs_token)
        o += "        \"security\": [],\n";
      if (m.param_count > 0) {
        o += "        \"requestBody\": {\"required\": true, \"content\": {\"application/json\": {\"schema\": {"
             "\"type\": \"object\", \"additionalProperties\": false, \"properties\": {";
        std::string required;
        for (uint8_t p = 0; p < m.param_count; p++) {
          const api::Param &d = m.params[p];
          o += p == 0 ? "" : ", ";
          o += q(d.name) + ": {\"type\": " + q(type_name(d.type)) + ", \"description\": " + q(d.doc);
          if (d.unit[0] != 0)
            o += ", \"x-unit\": " + q(d.unit);
          if (!std::isnan(d.min) && d.type != api::Type::STRING)
            o += ", \"minimum\": " + num(d.min);
          if (!std::isnan(d.max) && d.type != api::Type::STRING)
            o += ", \"maximum\": " + num(d.max);
          if (d.type == api::Type::NUMBER)
            o += ", \"multipleOf\": " + num(api::TARGET_STEP_C);
          if (d.values != nullptr) {
            o += ", \"enum\": [";
            for (uint8_t v = 0; v < d.value_count; v++)
              o += (v == 0 ? "" : ", ") + q(d.values[v]);
            o += "]";
          }
          o += "}";
          if (d.required)
            required += (required.empty() ? "" : ", ") + q(d.name);
        }
        o += "}, \"required\": [" + required + "]}, \"example\": " + std::string(m.example_body) + "}}},\n";
      }
      if (m.action == api::Action::UPDATE)
        o += "        \"requestBody\": {\"required\": true, \"content\": {" + q(api::IMAGE_TYPE) +
             ": {\"schema\": {\"type\": \"string\", \"format\": \"binary\"}}}},\n";
      o += "        \"responses\": {\n";
      if (m.action == api::Action::STATUS)
        o += "          \"200\": {\"description\": \"The status\", \"content\": {\"application/json\": {\"schema\": "
             "{\"$ref\": \"#/components/schemas/Status\"}, \"example\": " +
             status_example() + "}}}";
      else
        o += "          \"200\": {\"description\": \"Done\", \"content\": {\"application/json\": {\"schema\": "
             "{\"$ref\": \"#/components/schemas/Ok\"}, \"example\": {\"ok\": true}}}}";
      // The errors this endpoint can answer.
      auto mine = [&m](const api::Error &err) {
        if (strcmp(err.name, "bad_token") == 0)
          return m.needs_token;
        if (strcmp(err.name, "bad_parameter") == 0)
          return m.param_count > 0 || m.action == api::Action::UPDATE;
        if (strcmp(err.name, "upload_stalled") == 0)
          return m.action == api::Action::UPDATE;
        if (strcmp(err.name, "refused") == 0)
          return m.action != api::Action::STATUS;
        return true;
      };
      for (size_t x = 0; x < api::ERROR_COUNT; x++) {
        const api::Error &err = api::ERRORS[x];
        if (!mine(err))
          continue;
        // One entry for each status code. It lists together the names of this endpoint
        // that share the code.
        bool earlier = false;
        for (size_t y = 0; y < x; y++)
          earlier = earlier || (api::ERRORS[y].status == err.status && mine(api::ERRORS[y]));
        if (earlier)
          continue;
        std::string names, docs;
        for (size_t y = x; y < api::ERROR_COUNT; y++)
          if (api::ERRORS[y].status == err.status && mine(api::ERRORS[y])) {
            names += (names.empty() ? "" : ", ") + std::string(api::ERRORS[y].name);
            docs += (docs.empty() ? "" : " ") + std::string(api::ERRORS[y].name) + ": " + api::ERRORS[y].doc + ".";
          }
        o += ",\n          " + q(std::to_string(err.status).c_str()) + ": {\"description\": " + q(docs.c_str()) +
             ", \"content\": {\"application/json\": {\"schema\": {\"$ref\": \"#/components/schemas/Error\"}, "
             "\"example\": {\"error\": " +
             q(err.name) + ", \"text\": " + q(err.doc) + "}}}}";
      }
      o += "\n        }\n      }";
    }
    o += "\n    }";
  }
  o += "\n  },\n";

  // components
  o += "  \"components\": {\n";
  o += "    \"securitySchemes\": {\"token\": {\"type\": \"http\", \"scheme\": \"bearer\", \"description\": " +
       q("The token from the app (Settings, API): Authorization: Bearer <token>. Never in the URL. "
         "Not needed while the app has set that no token is required.") +
       "}},\n";
  o += "    \"schemas\": {\n";
  o += "      \"Ok\": {\"type\": \"object\", \"properties\": {\"ok\": {\"type\": \"boolean\", \"const\": true}}},\n";
  o += "      \"Error\": {\"type\": \"object\", \"required\": [\"error\", \"text\"], \"properties\": {\"error\": "
       "{\"type\": \"string\", \"enum\": [";
  for (size_t x = 0; x < api::ERROR_COUNT; x++) {
    bool dup = false;
    for (size_t y = 0; y < x; y++)
      dup = dup || strcmp(api::ERRORS[y].name, api::ERRORS[x].name) == 0;
    if (!dup)
      o += (x == 0 ? "" : ", ") + q(api::ERRORS[x].name);
  }
  o += "]}, \"text\": {\"type\": \"string\"}, \"result\": {\"type\": \"integer\", \"description\": " +
       q("With refused: the protocol's result code") + "}}},\n";
  o += "      \"Status\": {\"type\": \"object\", \"properties\": {";
  for (size_t f = 0; f < api::STATUS_FIELD_COUNT; f++) {
    const api::Field &d = api::STATUS_FIELDS[f];
    o += f == 0 ? "\n" : ",\n";
    o += "        " + q(d.name) + ": {\"type\": ";
    if (d.nullable)
      o += "[" + q(type_name(d.type)) + ", \"null\"]";
    else
      o += q(type_name(d.type));
    o += ", \"description\": " + q(d.doc);
    if (d.unit[0] != 0)
      o += ", \"x-unit\": " + q(d.unit);
    o += "}";
  }
  o += "\n      }}\n    }\n  }\n}\n";

  FILE *f = std::fopen(argv[1], "w");
  if (f == nullptr) {
    std::perror(argv[1]);
    return 1;
  }
  std::fputs(o.c_str(), f);
  std::fclose(f);
  return report("dump_api");
}
