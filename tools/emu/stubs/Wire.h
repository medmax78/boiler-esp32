#pragma once
#include "Arduino.h"
#include <vector>
class TwoWire {
 public:
  bool begin(int sda = 21, int scl = 22) { (void)sda; (void)scl; return true; }
  void setClock(uint32_t c) { clk = c ? c : 100000; }
  void beginTransmission(uint8_t a) { addr = a; buf.clear(); }
  size_t write(uint8_t b) { buf.push_back(b); return 1; }
  size_t write(const uint8_t* d, size_t n) { for (size_t i = 0; i < n; i++) buf.push_back(d[i]); return n; }
  uint8_t endTransmission(bool stop = true) {
    (void)stop;
    uint64_t byte_us = (uint64_t)(9000000.0 / clk + 0.5);
    bool present = hw::cfg_lcd_present && addr == (uint8_t)hw::cfg_lcd_addr;
    uint64_t base = hw::us + hw::cfg_i2c_overhead / 2;
    if (!present) { hw::advance(hw::cfg_i2c_overhead + byte_us); return 2; }
    for (size_t k = 0; k < buf.size(); k++) hw::pcf_byte(buf[k], base + (k + 2) * byte_us);
    hw::advance(hw::cfg_i2c_overhead + (buf.size() + 1) * byte_us);
    return 0;
  }
 private:
  uint8_t addr = 0; std::vector<uint8_t> buf; uint32_t clk = 100000;
};
inline TwoWire Wire;
