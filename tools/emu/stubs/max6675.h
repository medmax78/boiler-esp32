#pragma once
#include "Arduino.h"
// Заглушка библиотеки MAX6675: ведёт себя как микросхема (шаг 0,25 °C, обновление раз в 220 мс,
// отрицательные температуры не измеряет, при обрыве термопары возвращает NAN).
class MAX6675 {
 public:
  MAX6675(int8_t sck, int8_t cs, int8_t so) { (void)sck; (void)cs; (void)so; }
  float readCelsius() {
    hw::advance(60);                         // побитовое чтение 16 бит
    hw::tc_reads++;
    if (hw::cfg_tc_open) return NAN;
    if (hw::tc_last == 0 || hw::us - hw::tc_last >= 220000) {
      float t = hw::tc_temp < 0 ? 0.0f : (hw::tc_temp > 1023.75f ? 1023.75f : hw::tc_temp);
      hw::tc_val = floorf(t * 4.0f) / 4.0f;
      hw::tc_last = hw::us;
    }
    return hw::tc_val;
  }
};
