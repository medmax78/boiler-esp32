// Заглушка Arduino.h для запуска Boiler.ino на ПК
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <algorithm>
#include "../hw.hpp"

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define RISING 1
#define FALLING 2
#define CHANGE 3
#define IRAM_ATTR
#define PROGMEM
#define F(x) (x)
typedef uint8_t byte;
typedef bool boolean;

#define constrain(x, a, b) (((x) < (a)) ? (a) : (((x) > (b)) ? (b) : (x)))

inline void pinMode(uint8_t p, uint8_t m) { hw::pin_mode(p, m); }
inline void digitalWrite(uint8_t p, uint8_t v) { hw::dwrite(p, v); }
inline int digitalRead(uint8_t p) { return hw::dread(p); }
inline unsigned long millis() { return (unsigned long)(uint32_t)(hw::us / 1000ULL); }
inline unsigned long micros() { return (unsigned long)(uint32_t)hw::us; }
inline void delay(unsigned long ms) { hw::advance((uint64_t)ms * 1000ULL); }
inline void delayMicroseconds(unsigned int u) { hw::advance(u); }
inline void yield() {}
inline void attachInterrupt(uint8_t pin, void (*fn)(void), int mode) { hw::isr_fn = fn; hw::isr_pin = pin; hw::isr_mode = mode; }
inline void detachInterrupt(uint8_t) { hw::isr_fn = nullptr; }
inline long map(long x, long in_min, long in_max, long out_min, long out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

struct SerialClass {
  void begin(unsigned long) {}
  void put(const char* s, size_t n) { hw::serial_out.append(s, n); hw::serial_total += n; }
  void print(const char* s) { if (s) put(s, strlen(s)); }
  void print(char* s) { print((const char*)s); }
  void print(char c) { put(&c, 1); }
  void print(unsigned char v) { print((unsigned long)v); }
  void print(int v) { print((long)v); }
  void print(unsigned int v) { print((unsigned long)v); }
  void print(long v) { char b[32]; int n = snprintf(b, sizeof b, "%ld", v); put(b, n); }
  void print(unsigned long v) { char b[32]; int n = snprintf(b, sizeof b, "%lu", v); put(b, n); }
  void print(double v, int d = 2) { char b[48]; int n = snprintf(b, sizeof b, "%.*f", d, v); put(b, n); }
  template <typename T> void println(T v) { print(v); put("\n", 1); }
  void println() { put("\n", 1); }
  int available() { return (int)(hw::serial_in.size() - hw::serial_in_pos); }
  int read() { if (available() <= 0) return -1; return (unsigned char)hw::serial_in[hw::serial_in_pos++]; }
  void flush() {}
};
inline SerialClass Serial;
