#pragma once
#include "Arduino.h"
#include "tal_kv.h"
// Заглушка TuyaIoT: события приходят из Python (имитация облака), отправленные DP запоминаются.
typedef int tuya_event_id_t;
enum {
  TUYA_EVENT_BIND_START = 1, TUYA_EVENT_ACTIVATE_SUCCESSED = 2, TUYA_EVENT_MQTT_CONNECTED = 3,
  TUYA_EVENT_MQTT_DISCONNECT = 4, TUYA_EVENT_TIMESTAMP_SYNC = 5, TUYA_EVENT_DP_RECEIVE_OBJ = 6
};
struct tuya_event_msg_t {
  tuya_event_id_t id;
  struct { long asInteger; } value;
  int dpnum; uint8_t dpid[8]; int dpval[8];
};
struct tuya_iot_license_t { char* uuid; char* authkey; };
class TuyaIoTClass {
 public:
  void setEventCallback(void (*cb)(tuya_event_msg_t*)) { callback = cb; }
  int readBoardLicense(tuya_iot_license_t*) { return -1; }   // на плате лицензии нет: берутся ключи из скетча
  void setLicense(const char* u, const char* a) { lic_ok = (u && a && *u && *a); }
  void begin(const char*, const char*) { hw::tuya_begin_n++; began = true; }
  void remove() { hw::tuya_remove_n++; }
  void write(uint8_t dpid, bool v) { rec(dpid, v ? 1 : 0); }
  void write(uint8_t dpid, int v) { rec(dpid, v); }
  tuya_event_id_t eventGetId(tuya_event_msg_t* e) { return e->id; }
  uint16_t eventGetDpNum(tuya_event_msg_t* e) { return (uint16_t)e->dpnum; }
  uint8_t eventGetDpId(tuya_event_msg_t* e, uint16_t i) { return e->dpid[i]; }
  void read(tuya_event_msg_t* e, uint8_t dpid, int& out) { for (int i = 0; i < e->dpnum; i++) if (e->dpid[i] == dpid) out = e->dpval[i]; }
  void read(tuya_event_msg_t* e, uint8_t dpid, bool& out) { for (int i = 0; i < e->dpnum; i++) if (e->dpid[i] == dpid) out = e->dpval[i] != 0; }
  void (*callback)(tuya_event_msg_t*) = nullptr;
  bool began = false, lic_ok = false;
 private:
  void rec(int dpid, int v) {
    hw::dp_val[dpid & 255] = v; hw::dp_stamp[dpid & 255] = (int64_t)hw::us;
    hw::dp_log.push_back({(int64_t)hw::us, dpid, v}); if (hw::dp_log.size() > 400) hw::dp_log.pop_front();
  }
};
inline TuyaIoTClass TuyaIoT;
