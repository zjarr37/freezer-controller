// Firmware updates over WiFi: safety net.
//
// After an update, the new firmware is "on probation". It's confirmed good
// once it has run 10 minutes with WiFi up (so you can still reach it to fix
// things). If it crashes or hangs 3 times before that, or hasn't managed it
// within 30 minutes, the board switches back to the previous firmware.
// (If the bootloader's own rollback is enabled, that backs this up too.)
#include "app.h"
#include <Preferences.h>
#include <esp_ota_ops.h>

// Tell the Arduino core not to confirm a new image at boot: we do it ourselves.
extern "C" bool verifyRollbackLater() { return true; }

static bool pending = false;

void otaSetPending() {
  Preferences p;
  p.begin("ota", false);
  p.putBool("pend", true);
  p.putUChar("boots", 0);
  p.end();
}

static void rollBack(const char* why) {
  Preferences p;
  p.begin("ota", false);
  p.putBool("pend", false);
  p.putString("rb", why);  // reported after the old firmware starts
  p.end();
  const esp_partition_t* prev = esp_ota_get_next_update_partition(nullptr);  // the other slot = previous firmware
  hwAllOff();
  if (prev && esp_ota_set_boot_partition(prev) == ESP_OK) esp_restart();
}

void otaBootCheck() {
  Preferences p;
  p.begin("ota", false);
  pending = p.getBool("pend", false);
  String rb = p.getString("rb", "");
  if (rb.length()) { p.remove("rb"); addEvent(EV_ALERT, "Firmware update rolled back: %s", rb.c_str()); }
  if (pending) {
    bool crashed = !strcmp(resetReason, "panic") || !strcmp(resetReason, "watchdog");
    uint8_t boots = p.getUChar("boots", 0) + (crashed ? 1 : 0);
    p.putUChar("boots", boots);
    p.end();
    if (boots >= 3) rollBack("it crashed 3 times");
    addEvent(EV_INFO, "Running new firmware %s (on probation for 10 min)", FW_VERSION);
    return;
  }
  p.end();
}

// Once a second from the control task.
void otaTick() {
  if (!pending) return;
  uint64_t up = uptimeMs();
  bool netOk = wifiUp || STAGE < 2 || safeMode;
  if (up > 10ULL * 60 * 1000 && netOk) {
    pending = false;
    esp_ota_mark_app_valid_cancel_rollback();
    Preferences p;
    p.begin("ota", false);
    p.putBool("pend", false);
    p.end();
    addEvent(EV_INFO, "Firmware %s confirmed good", FW_VERSION);
  } else if (up > 30ULL * 60 * 1000) {
    rollBack("it couldn't get on WiFi within 30 min");
  }
}
