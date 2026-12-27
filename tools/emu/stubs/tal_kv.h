#pragma once
#include "Arduino.h"
#ifndef OPRT_OK
#define OPRT_OK 0
#endif
// Флеш-память (tal_kv): хранится в hw::kv, сохраняется между «перезагрузками» эмулятора
inline int tal_kv_get(const char* key, uint8_t** value, size_t* len) {
  auto it = hw::kv.find(key);
  if (it == hw::kv.end()) { *value = NULL; *len = 0; return -1; }
  *value = (uint8_t*)malloc(it->second.size() ? it->second.size() : 1);
  memcpy(*value, it->second.data(), it->second.size());
  *len = it->second.size();
  return OPRT_OK;
}
inline int tal_kv_set(const char* key, const uint8_t* value, size_t len) {
  hw::kv[key] = std::vector<uint8_t>(value, value + len);
  hw::kv_writes++;
  return OPRT_OK;
}
inline void tal_kv_free(uint8_t* p) { free(p); }
inline void tal_time_set_posix(long, int) {}
