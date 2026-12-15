#include <Arduino_FreeRTOS.h>
#include "src/ArduinoBLE/ArduinoBLE.h"
#include <Arduino_CAN.h>
#include <WiFiS3.h>
#include <OTAUpdate.h>
#include <WiFiFileSystem.h>
#include <WDT.h>
#include "Tires.h"
#include "Settings.h"
#include "Dashboard.h"

struct State {
  Tire tires[4];
  float volts[2];
  uint32_t errors, dropped, restarts;
  volatile uint32_t heartbeat;
  bool canReady, scanning, watchdog;
};
static State state{};
#include "Addresses.h"
#include "Password.h"
static WiFiServer server(80);
static bool online;
static uint32_t nextWifi, nextScan;
static bool due(uint32_t now, uint32_t when) { return int32_t(now-when) >= 0; }

// Only the I/O task writes or resets CAN. Space frames without blocking BLE.
static uint32_t retryAt;
static unsigned failures;
static void transmit(uint32_t id, float value) {
  if (!state.canReady) { ++state.dropped; return; }
  static_assert(sizeof(float)==4, "Expected binary32");
  uint32_t bits;
  memcpy(&bits, &value, 4);
  uint8_t data[] = {uint8_t(bits>>24),uint8_t(bits>>16),uint8_t(bits>>8),uint8_t(bits)};
  CanMsg msg(CanExtendedId(id),4,data);
  for (int attempt=0; attempt<2; ++attempt) {
    if (CAN.write(msg)>0) { failures=0; return; }
    ++state.errors;
    vTaskDelay(pdMS_TO_TICKS(1));
  }
  ++state.dropped;
  if (++failures>=3) {
    CAN.end();
    state.canReady=false;
    retryAt=millis()+1000;
    failures=0;
  }
}

// Spread 14 IDs across one 100 ms cycle using absolute FreeRTOS deadlines.
constexpr int framesPerCycle=14;
constexpr TickType_t cycleTicks=pdMS_TO_TICKS(100);
static_assert(cycleTicks>=framesPerCycle,"CAN scheduling requires a faster tick");
constexpr uint32_t frameOffset(int index) {
  return index*cycleTicks/framesPerCycle;
}

static void ioTask(void *) {
  TickType_t tick=xTaskGetTickCount();
  retryAt=millis();
  int frame=0;
  for (;;) {
    uint32_t now=millis();
    state.heartbeat=now;
    if (!state.canReady && due(now,retryAt)) {
      state.canReady=CAN.begin(CanBitRate::BR_1000k);
      ++state.restarts;
      retryAt=now+2000;
    }
    for (auto &t:state.tires) t.expire(now);
    if (frame>=12) {
      int i=frame-12;
      state.volts[i]=analogRead(i ? A1:A0)*(5.0f/1023);
      transmit(analogIds[i],state.volts[i]);
    } else {
      int i=frame/3;
      const Wheel &w=wheels[i];
      static Tire sample;
      static uint32_t sampledRevision;
      if (sampledRevision!=wheelRevision[i]) sample=Tire{};
      switch (frame%3) {
        case 0:
          sampledRevision=wheelRevision[i];
          sample=state.tires[i];
          transmit(w.pressureId,sample.valid ? sample.psi : 0);
          break;
        case 1:
          sample.expire(millis());
          transmit(w.statusId,sample.healthy() ? 1 : 0);
          break;
        case 2: transmit(w.temperatureId,sample.valid ? sample.fahrenheit : 0); break;
      }
    }
    TickType_t spacing=frameOffset(frame+1)-frameOffset(frame);
    frame=(frame+1)%framesPerCycle;
    // Avoid a burst of catch-up writes after an unusually long stall.
    TickType_t current=xTaskGetTickCount();
    if (TickType_t(current-tick)>=spacing) tick=current;
    vTaskDelayUntil(&tick,spacing);
  }
}

static uint16_t bootFlags;
static uint8_t powerFlags;
static bool bleReady;
static bool updatePause;
static uint32_t uploadDeadline;
static unsigned beginAttempts;
static void receiveAds() {
  if (!state.scanning) {
    if (!due(millis(),nextScan)) return;
    if (!bleReady && beginAttempts>=3) {
      Serial.println("BLE.begin failed 3 times. Power-cycle the entire board.");
      nextScan=millis()+30000;
      return;
    }
    Serial.print("Uptime ms: "); Serial.println(millis());
    Serial.print("ESP32-S3 bridge version: ");
    Serial.println(WiFi.firmwareVersion());
    // Trace controller commands during startup only, never ongoing advertisements.
    if (Serial) BLE.debug(Serial);
    if (!bleReady) {
      ++beginAttempts;
      bleReady=BLE.begin();
      if (!bleReady) {
        BLE.noDebug();
        Serial.println("BLE.begin failed before scanning. Retry in 10 s.");
        nextScan=millis()+10000;
        return;
      }
      Serial.println("BLE.begin OK");
    }
    BLE.noDebug(); // Disable packet logging before advertisements can arrive.
    state.scanning=BLE.scan(true);
    if (!state.scanning) {
      BLE.stopScan();
      Serial.println("BLE.scan failed. Retrying scan in 10 s.");
      nextScan=millis()+10000;
      return;
    }
    Serial.println("BLE.scan OK (20 ms every 80 ms)");
  }
  // Bound each pass so a crowded BLE environment cannot starve HTTP.
  uint32_t passStart=millis();
  for (int k=0;k<8 && millis()-passStart<50;k++) {
    BLEDevice d=BLE.available();
    if (!d) break;
    String address=d.address();
    for (int i=0;i<4;i++) {
      if (!address.equalsIgnoreCase(activeMap.mac[i])) continue;
      uint8_t data[24];
      int n=d.hasManufacturerData() && d.manufacturerDataLength()>=24
          ? d.manufacturerData(data,sizeof data) : 0;
      taskENTER_CRITICAL();
      state.tires[i].ingest(data,n==24 ? 24 : 0,millis(),wheels[i].minimum);
      taskEXIT_CRITICAL();
      break;
    }
  }
}

#include "Web.h"

static void radioTask(void *) {
  nextWifi=millis();
  nextScan=nextWifi+2500; // Let the WiFi bridge finish AP startup first.
  // WiFi.setTimeout controls station association only. The default modem
  // wait is 10 s, longer than the watchdog. Bound individual AT operations.
  modem.begin();
  modem.timeout(800);
  uint32_t reportAt=millis()+1500;
  uint32_t maxBle=0,maxWeb=0;
  for (;;) {
    uint32_t start=millis();
    // Bench test only: send P in Serial Monitor for a 30-second WiFi-only comparison.
    if (Serial.available() && Serial.read()=='P' && state.scanning) {
      BLE.stopScan();
      state.scanning=false;
      nextScan=millis()+30000;
      Serial.println("BLE paused for 30 s; test WiFi now");
    }
    if (updatePause && due(millis(),uploadDeadline)) finishUpdatePause();
    if (!updatePause) receiveAds();
    uint32_t webStart=millis();
    if (webStart-start>maxBle) maxBle=webStart-start;
    serviceWatchdog();
    serve();
    uint32_t now=millis();
    if (now-webStart>maxWeb) maxWeb=now-webStart;
    serviceWatchdog();
    if (due(now,reportAt)) {
      reportAt=now+15000;
      if (Serial) {
        Serial.print("Health uptime_s="); Serial.print(now/1000);
        Serial.print(" reset0=0x"); Serial.print(powerFlags,HEX);
        Serial.print(" reset1=0x"); Serial.print(bootFlags,HEX);
        if (bootFlags & R_SYSTEM_RSTSR1_WDTRF_Msk) Serial.print(" WATCHDOG");
        if (bootFlags & R_SYSTEM_RSTSR1_SWRF_Msk) Serial.print(" SOFTWARE");
        Serial.print(" wdt_ms="); Serial.print(WDT.getTimeout());
        Serial.print(" maxBLE_ms="); Serial.print(maxBle);
        Serial.print(" maxWeb_ms="); Serial.print(maxWeb);
        Serial.print(" apStarts="); Serial.print(apStarts);
        Serial.print(" apQueryFailures="); Serial.print(apQueryFailures);
        Serial.print(" scanning="); Serial.println(state.scanning);
      }
      maxBle=maxWeb=0;
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void setup() {
  powerFlags=R_SYSTEM->RSTSR0;
  bootFlags=R_SYSTEM->RSTSR1;
  R_SYSTEM->RSTSR0=0;
  R_SYSTEM->RSTSR1=0;
  Serial.begin(115200);
  Serial.println("TPMS boot");
  loadAddresses();
  loadPassword();
  analogReadResolution(10);
  state.watchdog=WDT.begin(5000);
  if (xTaskCreate(ioTask,"IO",400,nullptr,2,nullptr)==pdPASS &&
      xTaskCreate(radioTask,"Radio",1100,nullptr,1,nullptr)==pdPASS) {
    vTaskStartScheduler();
  }
  Serial.println("RTOS startup failed");
  for (;;) delay(1000);
}
void loop() {}
