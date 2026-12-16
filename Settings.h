#pragma once
// Existing station-mode WIFI_NAME / WIFI_PASSWORD values are never broadcast.
#if __has_include("Secrets.h")
#include "Secrets.h"
#endif
#ifndef TPMS_SSID
#define TPMS_SSID "UnoR4-TPMS"
#endif
#ifndef TPMS_PASSWORD
#define TPMS_PASSWORD "R4-Tires-4821"
#endif
constexpr bool allowEdit=true;
constexpr bool validSetting(const char *p) {
  for (;*p;p++) if (*p<33 || *p>126 || *p==',') return false;
  return true;
}
static_assert(sizeof(TPMS_SSID)>1 && sizeof(TPMS_SSID)<=33 && validSetting(TPMS_SSID),"Invalid AP name");
static_assert(sizeof(TPMS_PASSWORD)>=9 && sizeof(TPMS_PASSWORD)<=64 && validSetting(TPMS_PASSWORD),"Use 8-63 printable ASCII characters without commas or spaces");
