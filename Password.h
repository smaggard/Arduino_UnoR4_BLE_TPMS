#pragma once
// Slots 0 and 1 belong to the wheel map. Keep credentials separate.
struct PasswordRecord { uint32_t magic, sequence; char key[64]; uint32_t crc; };
static_assert(sizeof(PasswordRecord)<=stride,"Password record too large");
static char sharedKey[64]=TPMS_PASSWORD;
static int keySlot=-1;
static uint32_t keySequence;
static bool restartPending;

static void loadPassword() {
  for (int slot=2;slot<=3;slot++) {
    PasswordRecord r{};
    EEPROM.get(slot*stride,r);
    if (r.magic!=0x4b455931 || r.crc!=checksum(r) || r.key[63] ||
        strlen(r.key)<8 || !validSetting(r.key)) continue;
    if (keySlot<0 || int32_t(r.sequence-keySequence)>0) {
      memcpy(sharedKey,r.key,sizeof sharedKey);
      keySlot=slot;
      keySequence=r.sequence;
    }
  }
}

static const char *changePassword(char *body,int len) {
  if (memchr(body,0,len)) return "400 Invalid body";
  char *split=(char*)memchr(body,'\n',len);
  if (!split) return "400 Missing password";
  *split=0;
  if (strcmp(body,sharedKey)) return "403 Forbidden";
  const char *next=split+1;
  size_t n=strlen(next);
  if (n<8 || n>63 || !validSetting(next) || !strcmp(sharedKey,next))
    return "422 Invalid password";
  int slot=keySlot==2 ? 3 : 2;
  PasswordRecord r{0x4b455931,keySequence+1,{},0},check{};
  memcpy(r.key,next,n);
  r.crc=checksum(r);
  EEPROM.put(slot*stride,r);
  EEPROM.get(slot*stride,check);
  if (memcmp(&r,&check,sizeof r)) return "500 Storage error";
  restartPending=true;
  return "200 OK";
}
