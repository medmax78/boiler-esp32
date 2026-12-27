// Хост-обвязка: компилирует настоящий Boiler.ino вместе с моделью железа и отдаёт C-интерфейс для Python.
// Путь к скетчу задаётся макросом EMU_SKETCH (его пишет boiler_fw_sim.py).
#include "stubs/Arduino.h"
#include "stubs/Wire.h"
#include "stubs/max6675.h"
#include "stubs/TuyaIoT.h"
#include "stubs/Log.h"
#include "stubs/tal_kv.h"
#include "stubs/esp_log.h"

#ifdef EMU_PROTOTYPES
#include EMU_PROTOTYPES
#endif
#include EMU_SKETCH

#if defined(_WIN32)
#define EMU_API extern "C" __declspec(dllexport)
#else
#define EMU_API extern "C" __attribute__((visibility("default")))
#endif

namespace {
std::deque<tuya_event_msg_t> g_events;
bool g_booted = false;

void half_cb(double f) {
  if (dimEnabled && dimTargetPower > 0 && dimTargetPower < 98 && f <= 0.0005) hw::hc_missed++;
}

void deliver_events() {
  while (!g_events.empty()) {
    tuya_event_msg_t ev = g_events.front(); g_events.pop_front();
    if (TuyaIoT.callback) TuyaIoT.callback(&ev);
  }
}

struct Var { const char* name; void* p; char t; };
Var g_vars[] = {
  {"tempSupply", &tempSupply, 'f'}, {"tempReturn", &tempReturn, 'f'}, {"tempFlue", &tempFlue, 'f'},
  {"currentFanPower", &currentFanPower, 'i'}, {"pumpState", &pumpState, 'b'}, {"alarmActive", &alarmActive, 'b'},
  {"overheatLatched", &overheatLatched, 'b'}, {"testAlarmForced", &testAlarmForced, 'b'},
  {"supplySensorOk", &supplySensorOk, 'b'}, {"returnSensorOk", &returnSensorOk, 'b'}, {"flueSensorOk", &flueSensorOk, 'b'},
  {"faultSupply", &sensFault[0], 'b'}, {"faultReturn", &sensFault[1], 'b'}, {"faultFlue", &sensFault[2], 'b'},
  {"zcFault", &zcFault, 'b'}, {"dimEnabled", (void*)&dimEnabled, 'b'}, {"dimTargetPower", (void*)&dimTargetPower, 'i'},
  {"isPurging", &isPurging, 'b'}, {"boilerMode", &boilerMode, 'c'}, {"boilerEnabled", &settings.boilerEnabled, 'b'}, {"targetTemp", &settings.targetTemp, 'i'},
  {"pumpStartTemp", &settings.pumpStartTemp, 'i'}, {"alarmHysteresis", &settings.alarmHysteresis, 'i'}, {"fanMax", &settings.fanMax, 'i'}, {"kindleTemp", &settings.kindleTemp, 'i'}, {"kindleHoldMin", &settings.kindleHoldMin, 'i'}, {"kindleTimeMin", &settings.kindleTimeMin, 'i'}, {"extTemp", &settings.extTemp, 'i'}, {"extTimeMin", &settings.extTimeMin, 'i'}, {"flueFanCap", &flueFanCap, 'i'}, {"fanUserOff", &fanUserOff, 'b'}, {"supervision", &supervision, 'b'}, {"pidI", &pidI, 'f'}, {"kindleFailed", &kindleFailed, 'b'}, {"burnedOut", &burnedOut, 'b'},
  {"uiMode", &uiMode, 'c'}, {"uiPage", &uiPage, 'c'}, {"uiItem", &uiItem, 'c'}, {"uiEditVal", &uiEditVal, 'i'},
  {"lcdReady", &lcdReady, 'b'}, {"lcdAddr", &lcdAddr, 'c'},
  {"tuyaInitialized", &tuyaInitialized, 'b'}, {"tuyaConnected", &tuyaConnected, 'b'},
  {"hasSupplyRom", &hasSupplyRom, 'b'}, {"hasReturnRom", &hasReturnRom, 'b'},
};
const int NVARS = sizeof(g_vars) / sizeof(g_vars[0]);

double read_var(const Var& v) {
  switch (v.t) {
    case 'f': return *(float*)v.p;
    case 'i': return *(volatile int*)v.p;
    case 'b': return *(volatile bool*)v.p ? 1 : 0;
    case 'c': return *(uint8_t*)v.p;
  }
  return 0;
}
}  // namespace

EMU_API int emu_config(const char* key, double val) {
  struct C { const char* k; uint32_t* p; };
  static C tbl[] = {
    {"cost_dw", &hw::cfg_cost_dw}, {"cost_dr", &hw::cfg_cost_dr}, {"cost_pm", &hw::cfg_cost_pm},
    {"loop_us", &hw::cfg_loop_us}, {"i2c_overhead", &hw::cfg_i2c_overhead}, {"zc_period", &hw::cfg_zc_period},
    {"zc_width", &hw::cfg_zc_width}, {"min_gate_us", &hw::cfg_min_gate_us}, {"lcd_addr", &hw::cfg_lcd_addr},
    {"lcd_present", &hw::cfg_lcd_present}, {"zc_enabled", &hw::cfg_zc_enabled}, {"ow_short", &hw::cfg_ow_short},
    {"tc_open", &hw::cfg_tc_open},
  };
  for (auto& c : tbl) if (!strcmp(c.k, key)) { *c.p = (uint32_t)val; return 0; }
  return -1;
}

EMU_API void emu_boot() {
  hw::dev_init();
  hw::half_hook = half_cb;
  if (!g_booted) { g_booted = true; }
  setup();
}

EMU_API uint64_t emu_run(uint64_t span_us) {
  uint64_t start = hw::us, end = start + span_us;
  while (hw::us < end) {
    deliver_events();
    loop();
    hw::advance(hw::cfg_loop_us ? hw::cfg_loop_us : 1);
  }
  return hw::us - start;
}

EMU_API uint64_t emu_time_us() { return hw::us; }
EMU_API void emu_set_pin(int pin, int level) { if (pin >= 0 && pin < 40) hw::pins[pin].ext = level ? 1 : 0; }
EMU_API int emu_get_pin(int pin) { return (pin >= 0 && pin < 40) ? hw::pins[pin].latch : 0; }
EMU_API int emu_pin_mode(int pin) { return (pin >= 0 && pin < 40) ? hw::pins[pin].mode : 0; }
EMU_API uint32_t emu_pin_writes(int pin) { return (pin >= 0 && pin < 40) ? hw::pin_writes[pin] : 0; }

EMU_API void emu_ow_set(int i, float temp, int present, int crc_bad) {
  if (i < 0 || i > 1) return;
  hw::devs[i].temp = temp; hw::devs[i].present = present != 0; hw::devs[i].crc_bad = crc_bad != 0;
}
EMU_API void emu_ow_rom(int i, uint8_t* out) { if (i >= 0 && i <= 1) memcpy(out, hw::devs[i].rom, 8); }
EMU_API void emu_fw_rom(int which, uint8_t* out) { memcpy(out, which == 0 ? ROM_SUPPLY : ROM_RETURN, 8); }
EMU_API void emu_tc_set(float t) { hw::tc_temp = t; }

// Мощность на вентиляторе за период с прошлого вызова: сумма долей, число полупериодов, пропущенных, полных
EMU_API void emu_power(double* out) {
  out[0] = hw::hc_sum; out[1] = hw::hc_n; out[2] = hw::hc_zero; out[3] = hw::hc_full; out[4] = hw::hc_missed;
  hw::hc_sum = 0; hw::hc_n = 0; hw::hc_zero = 0; hw::hc_full = 0; hw::hc_missed = 0;
}

EMU_API void emu_lcd(uint8_t* cells, uint8_t* glyphs, int* flags) {
  for (int c = 0; c < 16; c++) { cells[c] = hw::lcd.ddram[c]; cells[16 + c] = hw::lcd.ddram[0x40 + c]; }
  memcpy(glyphs, hw::lcd.cgram, 64);
  flags[0] = hw::lcd.four; flags[1] = hw::lcd.func_ok; flags[2] = hw::lcd.disp_on;
  flags[3] = (int)hw::lcd.violations; flags[4] = (int)hw::lcd.writes; flags[5] = (int)hw::lcd.early;
  flags[6] = (int)hw::lcd.cmds;
}
EMU_API const char* emu_lcd_violation() { return hw::lcd.last_violation.c_str(); }

EMU_API int emu_serial_read(char* buf, int n) {
  int k = (int)std::min<size_t>((size_t)n, hw::serial_out.size());
  memcpy(buf, hw::serial_out.data(), k);
  hw::serial_out.erase(0, k);
  return k;
}
EMU_API void emu_serial_write(const char* s, int n) { hw::serial_in.append(s, n); }

EMU_API void emu_tuya_event(int id, long value) {
  tuya_event_msg_t e; memset(&e, 0, sizeof e); e.id = id; e.value.asInteger = value; g_events.push_back(e);
}
EMU_API void emu_tuya_dp(int dpid, int value) {
  tuya_event_msg_t e; memset(&e, 0, sizeof e); e.id = TUYA_EVENT_DP_RECEIVE_OBJ;
  e.dpnum = 1; e.dpid[0] = (uint8_t)dpid; e.dpval[0] = value; g_events.push_back(e);
}
EMU_API int emu_dp_value(int dpid, long long* stamp) {
  *stamp = hw::dp_stamp[dpid & 255]; return hw::dp_val[dpid & 255];
}
EMU_API void emu_dp_init() { for (int i = 0; i < 256; i++) { hw::dp_stamp[i] = -1; hw::dp_val[i] = 0; } }
EMU_API int emu_tuya_counts(int which) { return which == 0 ? (int)hw::tuya_begin_n : which == 1 ? (int)hw::tuya_remove_n : (int)hw::kv_writes; }

EMU_API int emu_var_count() { return NVARS; }
EMU_API const char* emu_var_name(int i) { return g_vars[i].name; }
EMU_API double emu_var_value(int i) { return read_var(g_vars[i]); }

// Счётчики и статистика модели
EMU_API double emu_stat(int which) {
  switch (which) {
    case 0: return hw::ow_resets; case 1: return hw::ow_conv; case 2: return hw::ow_reads;
    case 3: return hw::tc_reads; case 4: return hw::zc_pulses; case 5: return hw::lcd.violations;
    default: return 0;
  }
}

// Флеш: выгрузка и загрузка для сохранения между перезагрузками
EMU_API int emu_kv_count() { return (int)hw::kv.size(); }
EMU_API const char* emu_kv_key(int i) { auto it = hw::kv.begin(); std::advance(it, i); return it->first.c_str(); }
EMU_API int emu_kv_get(const char* k, uint8_t* out, int n) {
  auto it = hw::kv.find(k); if (it == hw::kv.end()) return -1;
  int m = (int)std::min<size_t>((size_t)n, it->second.size()); memcpy(out, it->second.data(), m); return (int)it->second.size();
}
EMU_API void emu_kv_set(const char* k, const uint8_t* d, int n) { hw::kv[k] = std::vector<uint8_t>(d, d + n); }
EMU_API void emu_kv_clear() { hw::kv.clear(); }
