#pragma once
#include "src/ArduinoBLE/utility/GAP.h"

// The radio task runs upload and verification synchronously. This deadline
// only covers the gap between browser preparation and the upload request.
static void finishUpdatePause() {
  if (!updatePause) return;
  updatePause=false;
  Serial.println("Firmware pause ended; restoring normal BLE schedule");
}
static bool pauseForUpload() {
  if (state.scanning) {
    bool stopped=GAP.stopScanChecked();
    state.scanning=false;
    nextScan=millis();
    if (!stopped) {
      Serial.println("BLE scan stop unconfirmed; refusing upload");
      return false;
    }
  }
  updatePause=true;
  uploadDeadline=millis()+15000;
  Serial.println("Firmware update: BLE scanning paused");
  return true;
}
static const char *prepareUpload(char *request) {
  char *end=strstr(request,"\r\n\r\n");
  if (!end) return "400 Incomplete";
  *end=0;
  bool auth=false;
  for (char *h=strtok(request,"\r\n");h;h=strtok(nullptr,"\r\n"))
    if (!strncasecmp(h,"X-TPMS-Key: ",12)) auth=!strcmp(h+12,sharedKey);
  if (!auth) return "403 Forbidden";
  return pauseForUpload() ? "204 No Content" : "503 BLE stop failed";
}
// The Uno R4 bridge programs a decoded RA4M1 binary from SPIFFS.
// Its FS write/append command takes an 8-bit byte count.
static const char imagePath[]="/tpms.bin";
static const char imageTag[]="TPMS-UNOR4WIFI-RA4M1-v1";
static bool stageFirmware=false;
static void serviceWatchdog() {
  if (uint32_t(millis()-state.heartbeat)<1000) WDT.refresh();
}

static bool verifyImage(uint32_t length,uint32_t expected) {
  uint32_t crc=0xffffffffU;
  size_t matched=0;
  bool tagged=false;
  for (uint32_t pos=0;pos<length;) {
    serviceWatchdog();
    std::string block;
    // Same size-aware binary transport as WiFiFileSystem::readfile(), without Serial.
    modem.avoid_trim_results();
    modem.read_using_size();
    if (!modem.write(DO_NOT_CHECK_CMD,block,"%s%d,%d,%s,%d,%d\r\n",
          CMD_WRITE(_FILESYSTEM),0,WIFI_FILE_READ,imagePath,int(pos),512)) return false;
    if (!block.size() || block.size()>length-pos) return false;
    if (!pos) {
      uint32_t sp,reset;
      if (block.size()<8) return false;
      memcpy(&sp,block.data(),4);
      memcpy(&reset,block.data()+4,4);
      if (sp<=0x20000000 || sp>0x20008000 || sp%8 || !(reset&1) ||
          reset<0x100 || reset>=length) return false;
    }
    for (uint8_t b:block) {
      crc^=b;
      for (int k=0;k<8;k++) crc=(crc>>1)^((crc&1)?0xedb88320U:0);
      if (!tagged) {
        matched=b==imageTag[matched] ? matched+1 : (b==imageTag[0]?1:0);
        tagged=matched==sizeof(imageTag)-1;
      }
    }
    pos+=block.size();
  }
  return tagged && ~crc==expected;
}

static const char *uploadImage(WiFiClient &c,char *request,int used) {
  stageFirmware=false;
  char *end=strstr(request,"\r\n\r\n");
  if (!end) return "400 Incomplete";
  *end=0;
  long length=0;
  uint32_t crc=0;
  bool auth=false,gotCRC=false;
  for (char *h=strtok(request,"\r\n");h;h=strtok(nullptr,"\r\n")) {
    char *tail;
    if (!strncasecmp(h,"Content-Length:",15)) {
      if (length) return "400 Invalid length";
      length=strtol(h+15,&tail,10);
      if (*tail || length<16384 || length>262144) return "413 Invalid size";
    }
    if (!strncasecmp(h,"X-TPMS-Key: ",12)) auth=!strcmp(h+12,sharedKey);
    if (!strncasecmp(h,"X-TPMS-CRC: ",12)) {
      crc=strtoul(h+12,&tail,16);
      gotCRC=tail==h+20 && !*tail;
    }
    if (!strncasecmp(h,"Transfer-Encoding:",18)) return "400 Unsupported encoding";
  }
  if (!auth) return "403 Forbidden";
  if (!length || !gotCRC) return "400 Missing metadata";
  // Also protect uploads from an older dashboard without a prepare request.
  if (!updatePause && !pauseForUpload()) return "503 BLE stop failed";
  WiFiFileSystem fs;
  fs.mount(false);
  char *src=end+4;
  int available=used-int(src-request);
  // Reuse the request buffer once the initial body bytes are consumed.
  uint32_t start=millis(),last=start;
  for (long pos=0;pos<length;) {
    serviceWatchdog();
    if (millis()-start>180000 || millis()-last>6000) return "408 Timeout";
    if (!available) {
      int n=c.available();
      if (n<=0) { vTaskDelay(pdMS_TO_TICKS(5)); continue; }
      available=c.read((uint8_t*)request,min(n,960));
      if (available<=0) return "400 Interrupted";
      src=request;
    }
    if (available>length-pos) return "400 Excess data";
    int chunk=min(available,240);
    if (fs.writefile(imagePath,src,chunk,pos?WIFI_FILE_APPEND:WIFI_FILE_WRITE)!=size_t(chunk))
      return "500 Storage error";
    pos+=chunk; src+=chunk; available-=chunk; last=millis();
  }
  if (!verifyImage(length,crc)) return "422 Verification failed";
  stageFirmware=true;
  return "202 Accepted";
}
