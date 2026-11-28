#pragma once
/**
 * @file heatpump_control.h
 * @brief Mitsubishi heat pump control over CN105 (SwiCago/HeatPump, UART2).
 *
 * MQTT (built in main.cpp):
 *   {SITE_ID}/climate/heatpump/data     — settings + status, on change and every wake interval
 *   {SITE_ID}/climate/heatpump/control  — JSON command, any subset of:
 *       {"power":"ON"|"OFF", "mode":"HEAT"|"DRY"|"COOL"|"FAN"|"AUTO",
 *        "temperature":16..31, "fan":"AUTO"|"QUIET"|"1".."4",
 *        "vane":"AUTO"|"1".."5"|"SWING", "wide_vane":"<<"|"<"|"|"|">"|">>"|"<>"|"SWING"}
 *   Publish commands WITHOUT the retain flag: a retained command would be
 *   re-applied on every reconnect and override changes made with the remote.
 *
 * See docs/heatpump/ for wiring.
 */

#ifdef HEATPUMP_ENABLED

#include <Arduino.h>
#include <ArduinoJson.h>

void heatpump_setup();
void heatpump_loop();

/// True once after the heat pump reported changed settings or status.
bool heatpump_take_changed();

bool heatpump_is_connected();

/// Fills the "metrics" object of the data payload.
void heatpump_fill_metrics(JsonObject metrics);

/// Validates and applies a JSON command. Returns false with a reason in `error`.
bool heatpump_apply_command(const char* json, size_t len, String& error);

#endif // HEATPUMP_ENABLED
