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
#ifndef EDIT_PASSWORD
#define EDIT_PASSWORD ""
#endif
constexpr bool allowEdit=sizeof(EDIT_PASSWORD)-1>=8 && sizeof(EDIT_PASSWORD)-1<=64;