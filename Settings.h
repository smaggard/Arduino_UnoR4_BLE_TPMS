#pragma once
#if __has_include("Secrets.h")
#include "Secrets.h"
#else
#define WIFI_NAME ""
#define WIFI_PASSWORD ""
#define UPDATE_URL ""
#define UPDATE_CA ""
#endif
constexpr int maintenancePin = 7;