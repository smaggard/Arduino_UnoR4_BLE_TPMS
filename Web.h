#pragma once
static char json[850];
static const char *telemetry() {
  static State s;
  taskENTER_CRITICAL();
  s=state;
  uint32_t now=millis();
  taskEXIT_CRITICAL();
  int used=snprintf(json,sizeof json,
    "{\"ble\":%d,\"can\":%d,\"wdt\":%d,\"errors\":%lu,\"drops\":%lu,\"starts\":%lu,\"mv\":[%d,%d],\"tires\":[",
    s.scanning,s.canReady,s.watchdog,(unsigned long)s.errors,(unsigned long)s.dropped,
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

static void serve() {
  uint32_t now=millis();
  if (due(now,nextWifi)) {
    nextWifi=now+3000;
    bool connected=WiFi.status()==WL_CONNECTED;
    if (connected!=online) {
      online=connected;
      if (online) { server.begin(); Serial.println(WiFi.localIP()); }
      else server.end();
    }
    if (!online && due(now,nextJoin)) {
      nextJoin=now+30000;
      WiFi.begin(WIFI_NAME,WIFI_PASSWORD);
    }
  }
  if (!online) return;
  static uint32_t poll;
  if (!due(now,poll)) return;
  poll=now+50;
  WiFiClient c=server.available();
  if (!c) return;
  char request[48]={};
  uint32_t start=millis();
  int used=0;
  while (millis()-start<300 && used<47) {
    int count=c.available();
    if (count<=0) { vTaskDelay(pdMS_TO_TICKS(5)); continue; }
    int n=c.read((uint8_t*)request+used,min(count,47-used));
    if (n<=0) break;
    used+=n;
    if (strchr(request,'\n')) break;
  }
  bool api=!strncmp(request,"GET /api HTTP/",14);
  if (api || !strncmp(request,"GET / HTTP/",11)) {
    c.print(api?"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n":
                "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n");
    c.print("Cache-Control: no-store\r\nConnection: close\r\n\r\n");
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
}