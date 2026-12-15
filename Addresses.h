#pragma once
#include <EEPROM.h>

struct Mapping { char mac[4][18]; };
struct Record { uint32_t magic, sequence; Mapping mapping; uint32_t crc; };
static Mapping activeMap;
static int currentSlot=-1;
static uint32_t revision, wheelRevision[4];
static constexpr int stride=256;
static_assert(sizeof(Record)<=stride,"Overlapping EEPROM slots");

static constexpr bool sameAddress(const char *a,const char *b) {
  for (int j=0;j<17;j++) if (a[j]!=b[j]) return false;
  return true;
}
static constexpr bool normalize(Mapping &m) {
  for (int i=0;i<4;i++) {
    char *s=m.mac[i];
    if (s[17]) return false;
    for (int j=0;j<17;j++) {
      char &c=s[j];
      if (j%3==2) { if (c!=':' && c!='-') return false; c=':'; continue; }
      if (c>='a' && c<='f') c-='a'-'A';
      if (!(c>='0' && c<='9') && !(c>='A' && c<='F')) return false;
    }
    if (sameAddress(s,"00:00:00:00:00:00") || sameAddress(s,"FF:FF:FF:FF:FF:FF")) return false;
    for (int j=0;j<i;j++) if (sameAddress(s,m.mac[j])) return false;
  }
  return true;
}

template<typename T>
static uint32_t checksum(const T &r) {
  uint32_t crc=0xffffffffU;
  const uint8_t *bytes=reinterpret_cast<const uint8_t*>(&r);
  for (size_t i=0;i<offsetof(T,crc);i++) {
    crc^=bytes[i];
    for (int b=0;b<8;b++) crc=(crc>>1)^((crc&1)?0xedb88320U:0);
  }
  return ~crc;
}

static void loadAddresses() {
  for (int i=0;i<4;i++) strcpy(activeMap.mac[i],wheels[i].address);
  for (int slot=0;slot<2;slot++) {
    Record r{};
    EEPROM.get(slot*stride,r);
    if (r.magic!=0x54504d31 || checksum(r)!=r.crc || !normalize(r.mapping)) continue;
    if (currentSlot<0 || int32_t(r.sequence-revision)>0) {
      activeMap=r.mapping;
      revision=r.sequence;
      currentSlot=slot;
    }
  }
}

// Radio task owns the map. Publish the revision and reset changed wheels together.
static bool saveAddresses(const Mapping &m) {
  if (!memcmp(&m,&activeMap,sizeof m)) return true;
  int slot=currentSlot==0 ? 1 : 0;
  Record r{0x54504d31,revision+1,m,0}, check{};
  r.crc=checksum(r);
  EEPROM.put(slot*stride,r);
  EEPROM.get(slot*stride,check);
  if (memcmp(&r,&check,sizeof r)) return false;
  taskENTER_CRITICAL();
  for (int i=0;i<4;i++)
    if (strcmp(activeMap.mac[i],m.mac[i])) {
      state.tires[i]=Tire{};
      ++wheelRevision[i];
    }
  activeMap=m;
  revision=r.sequence;
  currentSlot=slot;
  taskEXIT_CRITICAL();
  return true;
}

constexpr bool addressChecks() {
  Mapping m{{"ab-cd-00-12-34-56","98:58:8A:18:61:05","98:58:8A:18:64:F1","98:58:8A:18:61:35"}};
  if (!normalize(m) || !sameAddress(m.mac[0],"AB:CD:00:12:34:56")) return false;
  m.mac[1][0]='Z';
  if (normalize(m)) return false;
  for (int i=0;i<18;i++) m.mac[1][i]=m.mac[0][i];
  return !normalize(m);
}
static_assert(addressChecks(),"Address validation regression");
