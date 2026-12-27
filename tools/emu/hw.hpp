// Модель железа для запуска Boiler.ino на ПК (виртуальное время, микросекундная точность).
// Всё в одном заголовке: подключается заглушкой Arduino.h, компилируется одной единицей.
#pragma once
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <string>
#include <vector>
#include <map>
#include <deque>

namespace hw {

// ---------------------------------------------------------------- время
inline uint64_t us = 0;                 // виртуальное время, мкс с запуска
inline bool in_isr = false;

// Стоимость вызовов в виртуальном времени (мкс): настраивается из Python
inline uint32_t cfg_cost_dw = 1;        // digitalWrite
inline uint32_t cfg_cost_dr = 1;        // digitalRead
inline uint32_t cfg_cost_pm = 3;        // pinMode
inline uint32_t cfg_loop_us = 50;       // накладные расходы одного прохода loop()
inline uint32_t cfg_i2c_overhead = 120; // накладные расходы одной I2C-транзакции (драйвер), мкс
inline uint32_t cfg_zc_period = 10000;  // период нуля сети (100 Гц для 50 Гц сети), мкс
inline uint32_t cfg_zc_width = 300;     // ширина импульса Zero-Cross, мкс
inline uint32_t cfg_min_gate_us = 10;   // минимальная ширина импульса управления симистором
inline uint32_t cfg_lcd_addr = 0x27;
inline uint32_t cfg_lcd_present = 1;
inline uint32_t cfg_zc_enabled = 1;     // 0 = сигнал Zero-Cross до МК не доходит
inline uint32_t cfg_ow_short = 0;       // 1 = шина 1-Wire замкнута на землю
inline uint32_t cfg_tc_open = 0;        // 1 = термопара оборвана

void advance(uint64_t d);
inline void charge(uint32_t c) { if (c && !in_isr) advance(c); }

// ---------------------------------------------------------------- GPIO
struct Pin { uint8_t mode = 0; uint8_t latch = 0; uint8_t ext = 1; };   // mode: 0 IN, 1 OUT, 2 IN_PULLUP
inline Pin pins[40];
inline void (*isr_fn)(void) = nullptr;
inline int isr_pin = -1;
inline int isr_mode = 0;
inline uint32_t pin_writes[40];

inline uint8_t crc8(const uint8_t* a, int n) {
  uint8_t crc = 0;
  for (int i = 0; i < n; i++) {
    uint8_t in = a[i];
    for (int b = 0; b < 8; b++) {
      uint8_t mix = (crc ^ in) & 1; crc >>= 1; if (mix) crc ^= 0x8C; in >>= 1;
    }
  }
  return crc;
}

// ---------------------------------------------------------------- сеть: нуль и симистор
inline uint64_t mains_next = 3700;      // следующий переход через ноль (физический)
inline uint64_t mains_cycle_start = 0;
inline uint64_t zc_fall_t = 0;
inline uint8_t  zc_level = 0;
inline uint64_t zc_last_rise = 0;
inline uint32_t zc_pulses = 0;
inline double   cycle_start_off = -1;   // момент включения симистора в текущем полупериоде, мкс от нуля (-1 = нет)
inline uint8_t  gate_level = 0;
inline uint64_t gate_rise = 0;
inline double   pending_prev = -1;
inline void (*half_hook)(double) = nullptr;
inline double   hc_sum = 0; inline uint32_t hc_n = 0, hc_zero = 0, hc_full = 0;
inline double   hc_last = 0;
inline uint32_t hc_missed = 0;

inline double conduction(double start_us, double T) {
  if (start_us < 0) return 0.0;
  double a = M_PI * start_us / T;
  if (a > M_PI) return 0.0;
  return 1.0 - a / M_PI + sin(2 * a) / (2 * M_PI);
}

inline void gate_changed(uint8_t level) {
  if (level == gate_level) return;
  if (level) {
    gate_level = 1; gate_rise = us;
    pending_prev = cycle_start_off;
    if (cycle_start_off < 0) cycle_start_off = (double)(us - mains_cycle_start);
  } else {
    gate_level = 0;
    if ((double)(us - gate_rise) < cfg_min_gate_us && pending_prev < 0 && gate_rise >= mains_cycle_start) {
      cycle_start_off = -1;              // слишком короткий импульс: симистор не открылся
    }
  }
}

inline void on_mains_cross() {
  double T = (double)cfg_zc_period;
  double f = conduction(cycle_start_off, T);
  hc_last = f; hc_sum += f; hc_n++;
  if (f <= 0.0005) hc_zero++;
  if (f >= 0.9995) hc_full++;
  if (half_hook) half_hook(f);
  mains_cycle_start = us;
  cycle_start_off = gate_level ? 0.0 : -1.0;
  if (cfg_zc_enabled) {
    zc_level = 1; zc_fall_t = us + cfg_zc_width; zc_last_rise = us; zc_pulses++;
    if (isr_fn && isr_mode == 1 && !in_isr) { in_isr = true; isr_fn(); in_isr = false; }
  }
}

// ---------------------------------------------------------------- 1-Wire: DS18B20
enum { PH_ROMCMD = 1, PH_SEARCH, PH_MATCH, PH_FUNC, PH_TX, PH_IGNORE };
struct Dev {
  bool present = true; uint8_t rom[8]; float temp = 20.0f; bool crc_bad = false;
  uint8_t scratch[9]; bool conv = false; uint64_t conv_done = 0;
  int phase = PH_IGNORE; int bitcnt = 0; uint8_t cmd = 0; uint8_t buf[8];
  int sp = 0, sstep = 0; uint8_t tx[9]; int txbits = 0, txpos = 0;
  uint64_t low_from = 0, low_until = 0, pres_from = 0, pres_until = 0;
};
inline Dev devs[2];
inline uint64_t ow_t_fall = 0;
inline bool ow_prev_low = false;
inline uint32_t ow_resets = 0, ow_conv = 0, ow_reads = 0;

inline void dev_build_scratch(Dev& d) {
  int raw = (int)lroundf(d.temp * 16.0f);
  if (raw < -880) raw = -880; if (raw > 2000) raw = 2000;
  d.scratch[0] = raw & 0xFF; d.scratch[1] = (raw >> 8) & 0xFF;
  d.scratch[2] = 0x4B; d.scratch[3] = 0x46; d.scratch[4] = 0x7F;
  d.scratch[5] = 0xFF; d.scratch[6] = 0x0C; d.scratch[7] = 0x10;
  d.scratch[8] = crc8(d.scratch, 8);
}
inline void dev_init() {
  static const uint8_t r0[7] = {0x28, 0xAA, 0x31, 0x4F, 0x52, 0x14, 0x01};
  static const uint8_t r1[7] = {0x28, 0xFF, 0x64, 0x1E, 0x0F, 0x3C, 0x7A};
  memcpy(devs[0].rom, r0, 7); devs[0].rom[7] = crc8(r0, 7);
  memcpy(devs[1].rom, r1, 7); devs[1].rom[7] = crc8(r1, 7);
  for (int i = 0; i < 2; i++) {          // после включения в scratchpad лежит 85 °C
    memset(devs[i].scratch, 0, 9);
    devs[i].scratch[0] = 0x50; devs[i].scratch[1] = 0x05; devs[i].scratch[2] = 0x4B; devs[i].scratch[3] = 0x46;
    devs[i].scratch[4] = 0x7F; devs[i].scratch[5] = 0xFF; devs[i].scratch[6] = 0x0C; devs[i].scratch[7] = 0x10;
    devs[i].scratch[8] = crc8(devs[i].scratch, 8);
  }
}
inline int rombit(const Dev& d, int pos) { return (d.rom[pos >> 3] >> (pos & 7)) & 1; }

inline void dev_fall(Dev& d, uint64_t t) {
  d.low_from = d.low_until = 0;
  if (!d.present) return;
  if (d.phase == PH_SEARCH) {
    if (d.sstep == 0) { if (!rombit(d, d.sp)) { d.low_from = t; d.low_until = t + 35; } }
    else if (d.sstep == 1) { if (rombit(d, d.sp)) { d.low_from = t; d.low_until = t + 35; } }
  } else if (d.phase == PH_TX) {
    int bit = (d.tx[d.txpos >> 3] >> (d.txpos & 7)) & 1;
    if (!bit) { d.low_from = t; d.low_until = t + 35; }
    if (d.txpos < d.txbits - 1) d.txpos++;
  }
}

inline void dev_func_cmd(Dev& d, uint64_t t) {
  switch (d.cmd) {
    case 0x44: d.conv = true; d.conv_done = t + 750000; ow_conv++; d.phase = PH_IGNORE; break;
    case 0xBE:
      if (d.conv && t >= d.conv_done) { dev_build_scratch(d); d.conv = false; }
      memcpy(d.tx, d.scratch, 9);
      if (d.crc_bad) d.tx[8] ^= 0xFF;
      d.txbits = 72; d.txpos = 0; d.phase = PH_TX; ow_reads++; break;
    default: d.phase = PH_IGNORE;
  }
}

inline void dev_rise(Dev& d, uint64_t t, uint64_t dur) {
  if (dur >= 480) {                       // импульс сброса
    d.phase = PH_ROMCMD; d.bitcnt = 0; d.cmd = 0; d.low_from = d.low_until = 0;
    if (d.present) { d.pres_from = t + 20; d.pres_until = t + 140; }
    return;
  }
  if (!d.present) return;
  int wbit = (dur < 15) ? 1 : 0;
  switch (d.phase) {
    case PH_ROMCMD:
      d.cmd |= (uint8_t)(wbit << d.bitcnt);
      if (++d.bitcnt == 8) {
        d.bitcnt = 0;
        if (d.cmd == 0xF0) { d.phase = PH_SEARCH; d.sp = 0; d.sstep = 0; }
        else if (d.cmd == 0x33) { memcpy(d.tx, d.rom, 8); d.txbits = 64; d.txpos = 0; d.phase = PH_TX; }
        else if (d.cmd == 0x55) { d.phase = PH_MATCH; memset(d.buf, 0, 8); }
        else if (d.cmd == 0xCC) { d.phase = PH_FUNC; d.cmd = 0; }
        else d.phase = PH_IGNORE;
      }
      break;
    case PH_MATCH:
      if (wbit) d.buf[d.bitcnt >> 3] |= (uint8_t)(1 << (d.bitcnt & 7));
      if (++d.bitcnt == 64) {
        d.bitcnt = 0; d.cmd = 0;
        d.phase = (memcmp(d.buf, d.rom, 8) == 0) ? PH_FUNC : PH_IGNORE;
      }
      break;
    case PH_FUNC:
      d.cmd |= (uint8_t)(wbit << d.bitcnt);
      if (++d.bitcnt == 8) { d.bitcnt = 0; dev_func_cmd(d, t); }
      break;
    case PH_SEARCH:
      if (d.sstep < 2) d.sstep++;
      else {
        if (wbit != rombit(d, d.sp)) d.phase = PH_IGNORE;
        else { d.sp++; d.sstep = 0; if (d.sp == 64) d.phase = PH_IGNORE; }
      }
      break;
    default: break;
  }
}

inline bool dev_low(const Dev& d, uint64_t t) {
  if (!d.present) return false;
  return (t >= d.pres_from && t < d.pres_until) || (t >= d.low_from && t < d.low_until);
}
inline bool fw_low_ow() { return pins[4].mode == 1 && pins[4].latch == 0; }
inline void ow_update() {
  bool fl = fw_low_ow();
  if (fl == ow_prev_low) return;
  ow_prev_low = fl;
  if (fl) { ow_t_fall = us; for (auto& d : devs) dev_fall(d, us); }
  else {
    uint64_t dur = us - ow_t_fall;
    if (dur >= 480) ow_resets++;
    for (auto& d : devs) dev_rise(d, us, dur);
  }
}
inline uint8_t ow_level() {
  if (fw_low_ow() || cfg_ow_short) return 0;
  for (auto& d : devs) if (dev_low(d, us)) return 0;
  return 1;
}

// ---------------------------------------------------------------- термопара MAX6675
inline float tc_temp = 20.0f;
inline float tc_val = NAN;
inline uint64_t tc_last = 0;
inline uint32_t tc_reads = 0;

// ---------------------------------------------------------------- HD44780 за PCF8574
struct Lcd {
  bool four = false, have_hi = false, func_ok = false, disp_on = false, inc = true, cg = false;
  uint8_t hi = 0, addr = 0, prev = 0;
  uint8_t ddram[128]; uint8_t cgram[64];
  uint64_t busy_until = 0;
  uint32_t violations = 0, writes = 0, cmds = 0, early = 0;
  uint64_t first_t = 0; bool seen = false;
  std::string last_violation;
  Lcd() { memset(ddram, 0x20, sizeof ddram); memset(cgram, 0, sizeof cgram); }
};
inline Lcd lcd;

inline void lcd_exec(uint8_t v, bool rs, uint64_t t) {
  if (t < lcd.busy_until) { lcd.violations++; char b[96]; snprintf(b, sizeof b, "%s 0x%02X в t=%llu мкс (занят до %llu)", rs ? "данные" : "команда", v, (unsigned long long)t, (unsigned long long)lcd.busy_until); lcd.last_violation = b; return; }
  uint32_t busy = 37;
  if (rs) {
    lcd.writes++;
    if (lcd.cg) { lcd.cgram[lcd.addr & 0x3F] = v & 0x1F; lcd.addr = (lcd.addr + (lcd.inc ? 1 : 63)) & 0x3F; }
    else { lcd.ddram[lcd.addr & 0x7F] = v; lcd.addr = (lcd.addr + (lcd.inc ? 1 : 127)) & 0x7F; }
    busy = 41;
  } else {
    lcd.cmds++;
    if (v == 0x01) { memset(lcd.ddram, 0x20, sizeof lcd.ddram); lcd.addr = 0; lcd.cg = false; busy = 1520; }
    else if (v == 0x02) { lcd.addr = 0; lcd.cg = false; busy = 1520; }
    else if ((v & 0xFC) == 0x04) lcd.inc = (v & 2) != 0;
    else if ((v & 0xF8) == 0x08) lcd.disp_on = (v & 4) != 0;
    else if ((v & 0xE0) == 0x20) lcd.func_ok = (v == 0x28);
    else if ((v & 0xC0) == 0x40) { lcd.cg = true; lcd.addr = v & 0x3F; }
    else if (v & 0x80) { lcd.cg = false; lcd.addr = v & 0x7F; }
  }
  lcd.busy_until = t + busy;
}

inline void pcf_byte(uint8_t b, uint64_t t) {
  bool en_fall = (lcd.prev & 0x04) && !(b & 0x04);
  lcd.prev = b;
  if (!en_fall) return;
  uint8_t nib = b >> 4; bool rs = b & 1;
  if (!lcd.seen) { lcd.seen = true; lcd.first_t = t; if (t < 15000) lcd.early++; }
  if (!lcd.four) {                         // режим 8 бит после включения: приходит только старший полубайт
    if (nib == 0x2) { lcd.four = true; lcd.have_hi = false; lcd.busy_until = t + 37; }
    return;
  }
  if (!lcd.have_hi) { lcd.hi = nib; lcd.have_hi = true; return; }
  lcd.have_hi = false;
  lcd_exec((uint8_t)((lcd.hi << 4) | nib), rs, t);
}

// ---------------------------------------------------------------- Serial
inline std::string serial_out;       // всё, что напечатала прошивка (UTF-8)
inline uint64_t serial_total = 0;
inline std::string serial_in; inline size_t serial_in_pos = 0;

// ---------------------------------------------------------------- Tuya / KV
struct DpRec { int64_t us; int dpid; int value; };
inline std::deque<DpRec> dp_log;
inline int dp_val[256]; inline int64_t dp_stamp[256];
inline std::map<std::string, std::vector<uint8_t>> kv;
inline uint32_t kv_writes = 0, tuya_begin_n = 0, tuya_remove_n = 0;

// ---------------------------------------------------------------- движок времени
inline void advance(uint64_t d) {
  uint64_t target = us + d;
  while (us < target) {
    uint64_t nx = target;
    if (mains_next < nx) nx = mains_next;
    if (zc_fall_t && zc_fall_t < nx) nx = zc_fall_t;
    us = nx;
    if (zc_fall_t && us == zc_fall_t) { zc_level = 0; zc_fall_t = 0; }
    if (us == mains_next) { on_mains_cross(); mains_next += cfg_zc_period; }
  }
}

// ---------------------------------------------------------------- вызовы Arduino
inline void pin_mode(int p, int m) {
  if (p < 0 || p > 39) return;
  pins[p].mode = (uint8_t)m;
  if (p == 4) ow_update();
  if (p == 26) { gate_changed((m == 1 && pins[p].latch) ? 1 : 0); }
  charge(cfg_cost_pm);
}
inline void dwrite(int p, int v) {
  if (p < 0 || p > 39) return;
  pins[p].latch = v ? 1 : 0; pin_writes[p]++;
  if (p == 4) ow_update();
  if (p == 26 && pins[p].mode == 1) gate_changed(pins[p].latch);
  charge(cfg_cost_dw);
}
inline int dread(int p) {
  int r;
  if (p < 0 || p > 39) r = 0;
  else if (p == 4) r = ow_level();
  else if (pins[p].mode == 1) r = pins[p].latch;
  else if (p == 27) r = zc_level;
  else r = pins[p].ext;
  charge(cfg_cost_dr);
  return r;
}

}  // namespace hw
