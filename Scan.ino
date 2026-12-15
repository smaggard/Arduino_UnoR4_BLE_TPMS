#include <Arduino_FreeRTOS.h>
#include <ArduinoBLE.h>
#include <Arduino_CAN.h>
#include <WiFiS3.h>
#include <OTAUpdate.h>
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
static WiFiServer server(80);
static bool online;
static uint32_t nextWifi, nextJoin, nextScan;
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

static void ioTask(void *) {
  TickType_t tick=xTaskGetTickCount();
  uint32_t analogAt=millis(), tireAt=analogAt;
  retryAt=analogAt;
  int frame=12;
  for (;;) {
    uint32_t now=millis();
    state.heartbeat=now;
    if (!state.canReady && due(now,retryAt)) {
      state.canReady=CAN.begin(CanBitRate::BR_1000k);
      ++state.restarts;
      retryAt=now+2000;
    }
    for (auto &t:state.tires) t.expire(now);
    if (due(now,analogAt)) {
      analogAt=now+50;
      for (int i=0;i<2;i++) {
        state.volts[i]=analogRead(i ? A1:A0)*(5.0f/1023);
        transmit(analogIds[i],state.volts[i]);
        vTaskDelay(pdMS_TO_TICKS(1));
      }
    }
    if (due(now,tireAt)) { frame=0; tireAt=now+500; }
    if (frame<12) {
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
      ++frame;
    }
    vTaskDelayUntil(&tick,pdMS_TO_TICKS(5));
  }
}

static void receiveAds() {
  if (!state.scanning) {
    if (!due(millis(),nextScan)) return;
    if (BLE.begin() && BLE.scan(true)) state.scanning=true;
    else {
      BLE.end();
      nextScan=millis()+10000;
      Serial.println("BLE unavailable, retrying");
      return;
    }
  }
  // Bound each pass so a crowded BLE environment cannot starve HTTP.
  for (int k=0;k<8;k++) {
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
  nextWifi=nextJoin=nextScan=millis();
  WiFi.setTimeout(100);
  for (;;) {
    receiveAds();
    if (WIFI_NAME[0]) serve();
    uint32_t lastIO=state.heartbeat;
    if (uint32_t(millis()-lastIO)<1000) WDT.refresh();
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// Physical maintenance mode runs before the scheduler, CAN and watchdog.
static void updateFirmware() {
  if (!WIFI_NAME[0] || strncmp(UPDATE_URL,"https://",8) || !UPDATE_CA[0]) {
    Serial.println("Missing HTTPS OTA configuration"); return;
  }
  if (WiFi.begin(WIFI_NAME,WIFI_PASSWORD)!=WL_CONNECTED) {
    Serial.println("OTA WiFi failed"); return;
  }
  OTAUpdate ota;
  const char *path="/update.bin";
  int rc=ota.begin(path);
  if (!rc) rc=ota.setCACert(UPDATE_CA);
  if (!rc) {
    int size=ota.download(UPDATE_URL,path);
    if (size<=0) { Serial.print("Download failed "); Serial.println(size); return; }
    rc=ota.verify();
  }
  if (!rc) rc=ota.update(path);
  Serial.print("OTA result "); Serial.println(rc);
}

void setup() {
  Serial.begin(115200);
  pinMode(maintenancePin,INPUT_PULLUP);
  if (digitalRead(maintenancePin)==LOW) {
    pinMode(LED_BUILTIN,OUTPUT);
    digitalWrite(LED_BUILTIN,HIGH);
    // Require release to prevent an endless reflash after reboot.
    while (digitalRead(maintenancePin)==LOW) delay(20);
    delay(200);
    updateFirmware();
    for (;;) delay(1000);
  }
  loadAddresses();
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