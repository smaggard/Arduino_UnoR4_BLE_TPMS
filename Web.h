#pragma once
static char json[1024];
static const char *telemetry() {
  static State s;
  taskENTER_CRITICAL();
  s=state;
  uint32_t now=millis();
  taskEXIT_CRITICAL();
  int used=snprintf(json,sizeof json,
    "{\"editable\":%d,\"addresses\":[\"%s\",\"%s\",\"%s\",\"%s\"],\"ble\":%d,\"stage\":%d,\"can\":%d,\"wdt\":%d,\"errors\":%lu,\"drops\":%lu,\"starts\":%lu,\"mv\":[%d,%d],\"tires\":[",
    allowEdit,activeMap.mac[0],activeMap.mac[1],activeMap.mac[2],activeMap.mac[3],
    s.scanning,bleReady?2:(beginAttempts?1:0),s.canReady,s.watchdog,(unsigned long)s.errors,(unsigned long)s.dropped,
    (unsigned long)s.restarts,int(s.volts[0]*1000),int(s.volts[1]*1000));
  for (int i=0;i<4;i++) {
    Tire &t=s.tires[i];
    t.expire(now);
    if (used<0 || size_t(used)>=sizeof json) return "{}";
    used+=snprintf(json+used,sizeof json-used,
      "%s{\"state\":\"%s\",\"psi10\":%d,\"f10\":%d,\"age\":%lu,\"count\":%lu,\"bad\":%lu}",
      i?",":"",t.valid?(t.low?"LOW":"OK"):(t.packets?"STALE":"WAITING"),
      t.valid?int(roundf(t.psi*10)):0,t.valid?int(roundf(t.fahrenheit*10)):0,
      (unsigned long)((now-t.seen)/1000),(unsigned long)t.packets,(unsigned long)t.rejected);
  }
  if (used<0 || size_t(used)+3>sizeof json) return "{}";
  strcpy(json+used,"]}");
  return json;
}

// POST body is four 17-byte addresses separated by commas, LF, then the password.
static const char *applyRequest(char *request,int used,bool password) {
  if (!allowEdit) return "403 Forbidden";
  char *end=strstr(request,"\r\n\r\n");
  if (!end) return "400 Bad Request";
  *end=0;
  char *body=end+4;
  int length=used-int(body-request);
  int expected=-1;
  bool custom=false;
  for (char *h=strtok(request,"\r\n");h;h=strtok(nullptr,"\r\n")) {
    if (!strncasecmp(h,"Content-Length:",15)) {
      char *tail;
      long n=strtol(h+15,&tail,10);
      if (*tail || expected!=-1 || n<(password?17:80) || n>136) return "400 Bad Request";
      expected=n;
    }
    if (!strcasecmp(h,"X-TPMS-Edit: 1")) custom=true;
    if (!strncasecmp(h,"Transfer-Encoding:",18)) return "400 Bad Request";
  }
  if (!custom || expected!=length) return "400 Bad Request";
  if (password) return changePassword(body,length);
  if (body[71]!='\n') return "400 Bad Request";
  if (length!=72+int(strlen(sharedKey)) ||
      memcmp(body+72,sharedKey,strlen(sharedKey))) return "403 Forbidden";
  Mapping m{};
  for (int i=0;i<4;i++) {
    if (i && body[i*18-1]!=',') return "400 Bad Request";
    memcpy(m.mac[i],body+i*18,17);
  }
  if (!normalize(m)) return "422 Invalid Addresses";
  return saveAddresses(m) ? "200 OK" : "500 Storage Error";
}

#include "Firmware.h"

static uint32_t apStarts=0,apQueryFailures=0;
static void serve() {
  uint32_t now=millis();
  if (due(now,nextWifi)) {
    nextWifi=now+10000;
    if (online) {
      // WiFi.status() is an event code shared with station mode. A client
      // disconnect or a failed query is not grounds to restart a working AP.
      static unsigned misses=0;
      IPAddress ap=WiFi.softAPIP();
      if (ap!=IPAddress(0,0,0,0)) misses=0;
      else { ++misses; ++apQueryFailures; }
      if (misses>=3) {
        misses=0;
        Serial.println("AP address unavailable three times; restarting AP");
        server.end();
        online=false;
        return;
      }
    }
    if (!online) {
      WiFi.config(IPAddress(192,168,4,1));
      int status=WiFi.beginAP(TPMS_SSID,sharedKey);
      online=status==WL_AP_LISTENING || status==WL_AP_CONNECTED;
      if (online) {
        ++apStarts;
        server.begin();
        Serial.print("AP started: ");
        Serial.println(WiFi.softAPIP());
      } else Serial.println("AP start failed");
    }
  }
  if (!online) return;
  static uint32_t poll;
  if (!due(now,poll)) return;
  poll=now+50;
  WiFiClient c=server.available();
  if (!c) return;
  static char request[1536];
  request[0]=0;
  uint32_t start=millis();
  int used=0;
  while (millis()-start<1200 && used<1535) {
    int count=c.available();
    if (count<=0) { vTaskDelay(pdMS_TO_TICKS(5)); continue; }
    int n=c.read((uint8_t*)request+used,min(count,1535-used));
    if (n<=0) break;
    used+=n;
    request[used]=0;
    char *end=strstr(request,"\r\n\r\n");
    if (!end) continue;
    if (strncmp(request,"POST /addresses HTTP/",21) &&
        strncmp(request,"POST /password HTTP/",20)) break;
    int expected=0;
    for (char *line=strstr(request,"\r\n"); line && line<end; line=strstr(line+2,"\r\n"))
      if (!strncasecmp(line+2,"Content-Length:",15)) expected=atoi(line+17);
    if (expected<=0 || expected>136 || request+used-(end+4)>=expected) break;
  }
  bool api=!strncmp(request,"GET /api HTTP/",14);
  bool firmware=!strncmp(request,"POST /firmware HTTP/",20);
  bool password=!strncmp(request,"POST /password HTTP/",20);
  bool prepare=!strncmp(request,"POST /firmware/prepare HTTP/",28);
  if (prepare || firmware || password || !strncmp(request,"POST /addresses HTTP/",21)) {
    if (firmware) modem.timeout(3000);
    const char *status=prepare ? prepareUpload(request) :
                       firmware ? uploadImage(c,request,used) : applyRequest(request,used,password);
    if (firmware) modem.timeout(800);
    c.print("HTTP/1.1 "); c.print(status);
    c.print("\r\nCache-Control: no-store\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
  } else if (api || !strncmp(request,"GET / HTTP/",11)) {
    c.print(api?"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n":
                "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n");
    c.print("X-Frame-Options: DENY\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n");
    const char *body=api?telemetry():dashboard;
    size_t remaining=strlen(body);
    while (remaining) {
      size_t chunk=remaining>512 ? 512 : remaining;
      if (c.write((const uint8_t*)body,chunk)!=chunk) break;
      body+=chunk;
      remaining-=chunk;
    }
  } else c.print("HTTP/1.1 404 Not Found\r\nConnection: close\r\n\r\n");
  c.stop();
  memset(request,0,sizeof request);
  if (restartPending) {
    // Let the success response leave the modem before dropping clients.
    vTaskDelay(pdMS_TO_TICKS(1000));
    server.end();
    WiFi.end();
    NVIC_SystemReset();
  }
  if (firmware && stageFirmware) {
    stageFirmware=false;
    vTaskDelay(pdMS_TO_TICKS(350));
    serviceWatchdog();
    modem.timeout(MODEM_TIMEOUT);
    OTAUpdate ota;
    int result=ota.update(imagePath);
    modem.timeout(800);
    Serial.print("Bridge flash result ");
    Serial.println(result);
  }
  // Successful programming resets the board. All returning paths release BLE.
  if (firmware) finishUpdatePause();
}
