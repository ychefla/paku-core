/**
 * @file heatpump_control.cpp
 * @brief Mitsubishi CN105 heat pump control — see heatpump_control.h.
 */

#ifdef HEATPUMP_ENABLED

#include "heatpump_control.h"
#include "device_config.h"
#include "pin_config.h"
#include <HeatPump.h>

// SwiCago/HeatPump 1.0.0 calls Serial2.begin(2400, SERIAL_8E1) without pins,
// so the ESP32 core uses UART2's default pins — which match our wiring.
static_assert(PIN_HP_RX == 16 && PIN_HP_TX == 17,
              "HeatPump library uses UART2 default pins (RX 16 / TX 17)");

// The library's connect() blocks for ~6 s when the unit does not answer,
// so reconnects are throttled instead of retried on every loop.
static const unsigned long RECONNECT_INTERVAL_MS = 60000;

static HeatPump hp;
static volatile bool changed = false;
static unsigned long lastConnectAttempt = 0;
static bool everAttempted = false;

static const char* const MODES[]      = {"HEAT", "DRY", "COOL", "FAN", "AUTO"};
static const char* const FANS[]       = {"AUTO", "QUIET", "1", "2", "3", "4"};
static const char* const VANES[]      = {"AUTO", "1", "2", "3", "4", "5", "SWING"};
static const char* const WIDE_VANES[] = {"<<", "<", "|", ">", ">>", "<>", "SWING"};

template <size_t N>
static const char* matchOption(const char* value, const char* const (&options)[N]) {
  if (value == nullptr) return nullptr;
  for (size_t i = 0; i < N; i++) {
    if (strcasecmp(value, options[i]) == 0) return options[i];
  }
  return nullptr;
}

static void onSettingsChanged() { changed = true; }
static void onStatusChanged(heatpumpStatus) { changed = true; }

static void tryConnect() {
  lastConnectAttempt = millis();
  everAttempted = true;
  Serial.println("HeatPump: connecting on CN105 (UART2)...");
  if (hp.connect(&Serial2)) {
    Serial.println("HeatPump: connected");
    changed = true;
  } else {
    Serial.println("HeatPump: no answer, retrying in 60 s");
  }
}

void heatpump_setup() {
  hp.setSettingsChangedCallback(onSettingsChanged);
  hp.setStatusChangedCallback(onStatusChanged);
  // autoUpdate stays off: settings are only sent from heatpump_apply_command(),
  // so changes made with the IR remote are reported, never reverted.
  tryConnect();
}

void heatpump_loop() {
  if (hp.isConnected()) {
    hp.sync();
  } else if (!everAttempted || millis() - lastConnectAttempt >= RECONNECT_INTERVAL_MS) {
    tryConnect();
  }
}

bool heatpump_take_changed() {
  if (!changed) return false;
  changed = false;
  return true;
}

bool heatpump_is_connected() {
  return hp.isConnected();
}

void heatpump_fill_metrics(JsonObject metrics) {
  metrics["connected"] = hp.isConnected() ? 1 : 0;
  if (!hp.isConnected()) return;

  heatpumpSettings s = hp.getSettings();
  heatpumpStatus st = hp.getStatus();
  metrics["power"] = (s.power != nullptr && strcmp(s.power, "ON") == 0) ? 1 : 0;
  if (s.mode)     metrics["mode"] = s.mode;
  metrics["target_temp_c"] = s.temperature;
  if (s.fan)      metrics["fan"] = s.fan;
  if (s.vane)     metrics["vane"] = s.vane;
  if (s.wideVane) metrics["wide_vane"] = s.wideVane;
  metrics["room_temp_c"] = st.roomTemperature;
  metrics["operating"] = st.operating ? 1 : 0;
  metrics["compressor_hz"] = st.compressorFrequency;
}

bool heatpump_apply_command(const char* json, size_t len, String& error) {
  JsonDocument doc;
  if (deserializeJson(doc, json, len)) {
    error = "invalid JSON";
    return false;
  }
  if (!hp.isConnected()) {
    error = "heat pump not connected";
    return false;
  }

  // Validate everything first so a bad field never applies a partial change
  // (the library silently maps unknown values to defaults, e.g. mode → HEAT).
  const char* power = nullptr;
  if (doc["power"].is<bool>()) {
    power = doc["power"].as<bool>() ? "ON" : "OFF";
  } else if (doc["power"].is<const char*>()) {
    const char* p = doc["power"];
    if (strcasecmp(p, "ON") == 0) power = "ON";
    else if (strcasecmp(p, "OFF") == 0) power = "OFF";
    else { error = "power must be ON or OFF"; return false; }
  }

  const char* mode = nullptr;
  if (!doc["mode"].isNull() && !(mode = matchOption(doc["mode"].as<const char*>(), MODES))) {
    error = "unknown mode"; return false;
  }
  const char* fan = nullptr;
  if (!doc["fan"].isNull() && !(fan = matchOption(doc["fan"].as<const char*>(), FANS))) {
    error = "unknown fan"; return false;
  }
  const char* vane = nullptr;
  if (!doc["vane"].isNull() && !(vane = matchOption(doc["vane"].as<const char*>(), VANES))) {
    error = "unknown vane"; return false;
  }
  const char* wideVane = nullptr;
  if (!doc["wide_vane"].isNull() &&
      !(wideVane = matchOption(doc["wide_vane"].as<const char*>(), WIDE_VANES))) {
    error = "unknown wide_vane"; return false;
  }
  bool hasTemp = !doc["temperature"].isNull();
  float temp = doc["temperature"] | 0.0f;
  if (hasTemp && (!doc["temperature"].is<float>() || temp < 16 || temp > 31)) {
    error = "temperature must be 16..31";
    return false;
  }

  if (!power && !mode && !fan && !vane && !wideVane && !hasTemp) {
    error = "no known fields";
    return false;
  }

  // Start from what the unit reports now: the library keeps the last *wanted*
  // settings, which would otherwise undo changes made with the IR remote.
  hp.setSettings(hp.getSettings());

  if (power)    hp.setPowerSetting(power);
  if (mode)     hp.setModeSetting(mode);
  if (hasTemp)  hp.setTemperature(temp);
  if (fan)      hp.setFanSpeed(fan);
  if (vane)     hp.setVaneSetting(vane);
  if (wideVane) hp.setWideVaneSetting(wideVane);

  if (!hp.update()) {
    error = "heat pump rejected update";
    return false;
  }
  changed = true;
  return true;
}

#endif // HEATPUMP_ENABLED
