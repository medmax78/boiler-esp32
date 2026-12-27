#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Эмулятор котла для настройки меню и логики управления (Boiler.ino).

Что внутри
  * модель котла: топка, вода в котле, контур отопления, насос, дымовые газы;
  * логика прошивки, перенесённая из Boiler.ino: управление вентилятором и насосом,
    продувка, авария перегрева с гистерезисом, неисправности датчиков, потеря Zero-Cross;
  * дисплей 1602 с кириллицей (8 пользовательских символов, как в прошивке) и 4 кнопки меню;
  * веб-интерфейс на localhost: дисплей, кнопки, графики, метрики, все экраны разом.

Запуск (нужен только Python 3.8+, сторонние пакеты не нужны):
    python3 boiler_sim.py                 открыть эмулятор в браузере (http://127.0.0.1:8765)
    python3 boiler_sim.py --selftest      проверка логики без браузера
    python3 boiler_sim.py --scenario холодный --hours 3     прогон сценария и таблица метрик

Эмулятор повторяет логику скетча, но не заменяет проверку на железе: параметры модели
(мощность, объёмы, потери) ориентировочные, подгоняйте их под свой котёл.
"""
import argparse
import collections
import json
import math
import random
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from types import SimpleNamespace

# ======================================================================
# Константы прошивки (как в Boiler.ino)
# ======================================================================
MAX_ALARM_TEMP = 88.0
MIN_FAN, MAX_FAN = 25, 100
SENSOR_FAULT_TIMEOUT_MS = 3000
SENSOR_RECOVER_READS = 3
STOP_ON_RETURN_FAULT = 1
STOP_ON_FLUE_FAULT = 1
ZC_RECOVER_MS = 1000
PURGE_PERIOD_MS = 600000
PURGE_LEN_MS = 15000
PURGE_POWER = 40

# Параметры меню (их можно менять в панели эмулятора и переносить в скетч)
UI_DEFAULTS = {
    "IDLE_HOME_MS": 30000,   # UI_IDLE_HOME_MS
    "DEBOUNCE_MS": 30,       # дребезг кнопок
    "REPEAT_START_MS": 600,  # через сколько начинается автоповтор ВВЕРХ/ВНИЗ
    "REPEAT_PERIOD_MS": 120, # период автоповтора
    "REDRAW_MS": 500,        # период обновления экрана
}

UI_NAMES = ["ТЕМП ОТОПЛЕНИЯ", "СТАРТ НАСОСА", "ГИСТЕРЕЗИС", "НАДДУВ", "СВЯЗЬ TUYA"]
UI_ITEM_COUNT = 5

# ======================================================================
# Дисплей 1602: кириллица через CGRAM (порт lcdCommit из скетча)
# ======================================================================
LCD_GLYPHS = {
    0x0411: [0x1F, 0x10, 0x10, 0x1E, 0x11, 0x11, 0x1E, 0x00],  # Б
    0x0413: [0x1F, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x00],  # Г
    0x0414: [0x07, 0x09, 0x09, 0x09, 0x09, 0x1F, 0x11, 0x11],  # Д
    0x0416: [0x15, 0x15, 0x15, 0x0E, 0x15, 0x15, 0x15, 0x00],  # Ж
    0x0418: [0x11, 0x11, 0x13, 0x15, 0x19, 0x11, 0x11, 0x00],  # И
    0x0419: [0x0A, 0x04, 0x11, 0x13, 0x15, 0x19, 0x11, 0x00],  # Й
    0x041B: [0x07, 0x09, 0x09, 0x09, 0x09, 0x09, 0x11, 0x00],  # Л
    0x041F: [0x1F, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x00],  # П
    0x0424: [0x04, 0x0E, 0x15, 0x15, 0x15, 0x0E, 0x04, 0x00],  # Ф
    0x0426: [0x12, 0x12, 0x12, 0x12, 0x12, 0x1F, 0x01, 0x00],  # Ц
    0x0427: [0x11, 0x11, 0x11, 0x0F, 0x01, 0x01, 0x01, 0x00],  # Ч
    0x0428: [0x15, 0x15, 0x15, 0x15, 0x15, 0x15, 0x1F, 0x00],  # Ш
    0x0429: [0x15, 0x15, 0x15, 0x15, 0x15, 0x15, 0x1F, 0x01],  # Щ
    0x042A: [0x18, 0x08, 0x08, 0x0E, 0x09, 0x09, 0x0E, 0x00],  # Ъ
    0x042B: [0x11, 0x11, 0x11, 0x19, 0x15, 0x15, 0x19, 0x00],  # Ы
    0x042C: [0x10, 0x10, 0x10, 0x1E, 0x11, 0x11, 0x1E, 0x00],  # Ь
    0x042D: [0x0E, 0x11, 0x01, 0x07, 0x01, 0x11, 0x0E, 0x00],  # Э
    0x042E: [0x12, 0x15, 0x15, 0x1D, 0x15, 0x15, 0x12, 0x00],  # Ю
    0x042F: [0x0F, 0x11, 0x11, 0x0F, 0x05, 0x09, 0x11, 0x00],  # Я
}
LOOKALIKE = {0x0410: 'A', 0x0412: 'B', 0x0415: 'E', 0x041A: 'K', 0x041C: 'M', 0x041D: 'H',
             0x041E: 'O', 0x0420: 'P', 0x0421: 'C', 0x0422: 'T', 0x0425: 'X', 0x0423: 'Y',
             0x0417: '3'}


def lcd_fold(cp):
    if 0x0430 <= cp <= 0x044F:
        return cp - 0x20
    if cp in (0x0451, 0x0401):
        return 0x0415
    return cp


class Lcd:
    """Буфер 16x2 и распределение 8 пользовательских символов, как в lcdCommit()."""

    def __init__(self):
        self.want = [[32] * 16 for _ in range(2)]
        self.cell = [[32] * 16 for _ in range(2)]
        self.slot = [0] * 8
        self.unmapped = 0

    def set_line(self, row, s):
        self.want[row] = [32] * 16
        self.put(row, 0, s)

    def put(self, row, col, s):
        for ch in s:
            if col >= 16:
                break
            self.want[row][col] = lcd_fold(ord(ch))
            col += 1

    def commit(self):
        used = [False] * 8
        self.unmapped = 0
        need = []
        for r in range(2):
            for c in range(16):
                cp = self.want[r][c]
                if 0x20 <= cp < 0x7F and cp != 0x5C:
                    out = cp
                elif cp in LOOKALIKE:
                    out = ord(LOOKALIKE[cp])
                elif cp in LCD_GLYPHS:
                    out = None
                    for s in range(8):
                        if self.slot[s] == cp:
                            used[s] = True
                            out = s
                            break
                    if out is None:
                        need.append((r, c))
                else:
                    out = ord('?')
                    self.unmapped += 1
                self.cell[r][c] = out if out is not None else 0xFE
        for r, c in need:
            cp = self.want[r][c]
            found = None
            for s in range(8):
                if self.slot[s] == cp:
                    found = s
                    break
            if found is None:
                for s in range(8):
                    if not used[s]:
                        found = s
                        self.slot[s] = cp
                        break
            if found is None:
                self.cell[r][c] = ord('?')
                self.unmapped += 1
            else:
                used[found] = True
                self.cell[r][c] = found

    def custom_count(self):
        seen = set()
        for r in range(2):
            for c in range(16):
                cp = self.want[r][c]
                if cp in LCD_GLYPHS:
                    seen.add(cp)
        return len(seen)

    def snapshot(self):
        glyphs = [LCD_GLYPHS.get(cp, [0] * 8) for cp in self.slot]
        return {"cells": [row[:] for row in self.cell], "glyphs": glyphs,
                "customs": self.custom_count(), "unmapped": self.unmapped}


def fmt_temp(t, ok):
    return "%5.1f" % t if ok else " --.-"


def ui_render(c, lcd):
    """Порт uiRender(): c = объект с полями состояния."""
    if c.ui_mode == 0:
        if c.alarmActive:
            a = "АВАРИЯ! %s C" % fmt_temp(c.tempSupply, c.supplyOk)
            why = "АВАРИЯ"
            if c.testAlarmForced:
                why = "ТЕСТ АВАРИИ"
            elif c.overheatLatched:
                why = "ПЕРЕГРЕВ"
            elif c.sensFault[0]:
                why = "ДАТЧИК ПОДАЧИ"
            elif c.sensFault[1]:
                why = "ДАТЧИК ОБРАТКИ"
            elif c.sensFault[2]:
                why = "ДАТЧИК ДЫМА"
            elif c.zcFault:
                why = "НЕТ ZERO-CROSS"
            b = why
        elif c.ui_page == 0:
            a = "КОТЕЛ %s C" % fmt_temp(c.tempSupply, c.supplyOk)
            b = "SET:%2d ВЕНТ%3d%%" % (c.settings["targetTemp"], c.fan)
        else:
            a = "ОБРАТКА%s C" % fmt_temp(c.tempReturn, c.returnOk)
            pump = '+' if c.pump else '-'
            if c.flueOk:
                b = "ДЫМ %3.0f C НАСОС%s" % (c.tempFlue, pump)
            else:
                b = "ДЫМ --- C НАСОС%s" % pump
        lcd.set_line(0, a)
        lcd.set_line(1, b)
    else:
        item = c.ui_item
        lcd.set_line(0, "%d %s" % (item + 1, UI_NAMES[item]))
        if c.ui_mode == 1:
            if item == 4:
                lcd.set_line(1, "ПОДКЛЮЧЕНО" if c.tuyaConnected else "НЕТ СВЯЗИ")
            else:
                lcd.set_line(1, ui_value_text(item, ui_item_value(c, item)))
                lcd.put(1, 9, "[ENTER]")
        else:
            lcd.set_line(1, "< %s >" % ui_value_text(item, c.ui_edit))
            lcd.put(1, 10, "OK/ESC")
    lcd.commit()


def ui_value_text(item, val):
    if item == 3:
        return "ВКЛ" if val else "ВЫКЛ"
    return "%d C" % val


def ui_item_value(c, item):
    s = c.settings
    return [s["targetTemp"], s["pumpStartTemp"], s["alarmHysteresis"], 1 if s["boilerEnabled"] else 0, 0][item]


UI_RANGES = [(45, 85), (30, 65), (2, 20), (0, 1), (0, 0)]


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


# ======================================================================
# Модель котла (физика)
# ======================================================================
DEFAULT_PLANT = {
    "ambient": 15.0,      # температура в котельной, °C
    "room": 20.0,         # температура в доме, °C
    "load_kw": 9.0,       # отдача радиаторов при 70 °C в контуре, кВт
    "draft": 0.12,        # доля горения без вентилятора (естественная тяга), 0..1
    "pmax": 25.0,         # тепловая мощность топки на полном наддуве, кВт
    "eta": 0.85,          # КПД
    "vol_boiler": 150.0,  # вода в котле, л
    "vol_system": 200.0,  # вода в системе, л
    "pump_flow": 0.25,    # расход насоса, кг/с
    "ua": 0.012,          # потери котла в котельную, кВт/К
    "cal": 14000.0,       # теплотворность топлива, кДж/кг
}
CP = 4.186


class Plant:
    def __init__(self, params):
        self.p = params
        self.reset()

    def reset(self):
        p = self.p
        self.tb = p["room"]          # вода в котле (подача)
        self.ts = p["room"]          # вода в системе (обратка)
        self.fire = 0.25             # интенсивность горения 0..1
        self.fuel = 30.0             # топливо в топке, кг
        self.fuel_used = 0.0
        self.flue = p["ambient"]

    def step(self, dt, fan_pct, pump_on):
        p = self.p
        f_target = 0.0 if self.fuel <= 0 else clamp(p["draft"] + (1 - p["draft"]) * fan_pct / 100.0, 0, 1)
        tau = 40.0 if f_target > self.fire else 120.0
        self.fire += (f_target - self.fire) * dt / tau
        p_fire = p["pmax"] * self.fire
        burn = p_fire / p["cal"] * dt
        burn = min(burn, self.fuel)
        self.fuel -= burn
        self.fuel_used += burn
        cb = p["vol_boiler"] * CP
        cs = p["vol_system"] * CP
        m = p["pump_flow"] if pump_on else 0.0
        q_tr = m * CP * (self.tb - self.ts)
        q_loss = p["ua"] * (self.tb - p["ambient"])
        q_rad = p["load_kw"] * max(0.0, self.ts - p["room"]) / max(1.0, 70.0 - p["room"])
        self.tb += (p["eta"] * p_fire - q_tr - q_loss) * dt / cb
        self.ts += (q_tr - q_rad) * dt / cs
        flue_t = p["ambient"] + ((25.0 + 150.0 * self.fire) if self.fire > 0.02 else 0.0)
        self.flue += (flue_t - self.flue) * dt / 30.0


# ======================================================================
# Прошивка (порт логики Boiler.ino) + стенд
# ======================================================================
class Firmware:
    def __init__(self, plant, faults, ui_cfg, log):
        self.plant = plant
        self.faults = faults      # dict: supply, ret, flue, zc, tuya
        self.ui_cfg = ui_cfg
        self.log = log
        self.rng = random.Random(1)
        self.reset()

    def reset(self):
        self.now = 0
        self.settings = {"boilerEnabled": True, "targetTemp": 65, "pumpStartTemp": 45, "alarmHysteresis": 8}
        self.tempSupply = self.tempReturn = self.tempFlue = 20.0
        self.fan = 0
        self.pump = False
        self.buzzer = False
        self.alarmActive = False
        self.overheatLatched = False
        self.testAlarmForced = False
        self.supplyOk = self.returnOk = self.flueOk = False
        self.sensFault = [False, False, False]
        self.lastGood = [0, 0, 0]
        self.streak = [0, 0, 0]
        self.zcFault = False
        self.zcGoodSince = 0
        self.dimEnabled = False
        self.isPurging = False
        self.lastPurge = -PURGE_PERIOD_MS
        self.lastLogic = -2000
        self.lastBuzz = 0
        self.nextRead = 750
        self.lastFlue = 0
        self.lastZc = 0
        self.tuyaConnected = True
        self.pin = [True, True, True, True]   # True = отпущена (HIGH)
        self.ui_mode = 0
        self.ui_page = 0
        self.ui_item = 0
        self.ui_edit = 0
        self.ui_last_act = 0
        self.ui_last_draw = 0
        self.ui_raw = [True] * 4
        self.ui_state = [True] * 4
        self.ui_chg = [0] * 4
        self.ui_press = [0] * 4
        self.ui_rep = [0] * 4
        self.lcd = Lcd()
        self.lcd.set_line(0, "КОТЕЛ")
        self.lcd.set_line(1, "ЗАПУСК...")
        self.lcd.commit()
        self.settings_saved_events = 0
        self.last_alarm_log = -10**9
        self.last_zc_log = -10**9

    # --- журнал -------------------------------------------------------
    def say(self, text):
        self.log.append((self.now / 1000.0, text))

    # --- датчики ------------------------------------------------------
    def sensor_report(self, idx, ok):
        names = ["подачи", "обратки", "дымовых газов"]
        if ok:
            self.lastGood[idx] = self.now
            self.streak[idx] = min(255, self.streak[idx] + 1)
            if self.sensFault[idx] and self.streak[idx] >= SENSOR_RECOVER_READS:
                self.sensFault[idx] = False
                self.say("[FAULT] Датчик %s восстановлен" % names[idx])
        else:
            self.streak[idx] = 0

    def service_faults(self):
        names = ["подачи", "обратки", "дымовых газов"]
        for i in range(3):
            if not self.sensFault[i] and self.now - self.lastGood[i] > SENSOR_FAULT_TIMEOUT_MS:
                self.sensFault[i] = True
                self.say("[FAULT] НЕИСПРАВЕН датчик %s (обрыв, ошибка CRC или нет датчика)" % names[i])

    def poll_ds18b20(self):
        if self.now < self.nextRead:
            return
        self.nextRead = self.now + 750
        pl = self.plant
        if not self.faults["supply"]:
            t = pl.tb + self.rng.gauss(0, 0.08)
            self.tempSupply = round(t * 16) / 16.0
            self.supplyOk = True
        else:
            self.supplyOk = False
        self.sensor_report(0, self.supplyOk)
        if not self.faults["ret"]:
            t = pl.ts + self.rng.gauss(0, 0.08)
            self.tempReturn = round(t * 16) / 16.0
            self.returnOk = True
        else:
            self.returnOk = False
        self.sensor_report(1, self.returnOk)

    def poll_flue(self):
        if self.now - self.lastFlue < 1000:
            return
        self.lastFlue = self.now
        if self.faults["flue"]:
            tf = float("nan")
        else:
            tf = round((self.plant.flue + self.rng.gauss(0, 0.6)) * 4) / 4.0
        if not math.isnan(tf) and 0.0 < tf < 1000.0:
            self.tempFlue = tf
            self.flueOk = True
        else:
            self.flueOk = False
        self.sensor_report(2, self.flueOk)

    # --- Zero-Cross ---------------------------------------------------
    def set_fan(self, state, power):
        self.dimEnabled = state

    def service_zc(self):
        fresh = not self.faults["zc"]
        if fresh:
            if self.zcFault:
                if self.zcGoodSince == 0:
                    self.zcGoodSince = self.now or 1
                elif self.now - self.zcGoodSince >= ZC_RECOVER_MS:
                    self.zcFault = False
                    self.zcGoodSince = 0
                    self.say("[ZC] Сигнал Zero-Cross восстановлен, вентилятор разрешён")
            return
        self.zcGoodSince = 0
        if self.dimEnabled:
            self.set_fan(False, 0)
            self.fan = 0
            if not self.zcFault:
                self.zcFault = True
                self.say("[ZC] ПОТЕРЯ Zero-Cross: вентилятор принудительно выключен")

    # --- зуммер -------------------------------------------------------
    def update_buzzer(self, active):
        if not active:
            self.buzzer = False
            return
        if self.now - self.lastBuzz >= 400:
            self.lastBuzz = self.now
            self.buzzer = not self.buzzer

    # --- основной алгоритм (controlBoiler) -----------------------------
    def control(self):
        s = self.settings
        if self.supplyOk:
            if self.tempSupply >= MAX_ALARM_TEMP:
                self.overheatLatched = True
            elif self.overheatLatched and self.tempSupply <= MAX_ALARM_TEMP - s["alarmHysteresis"]:
                self.overheatLatched = False
                self.say("[ALARM] Перегрев снят: подача остыла")
        sensor_fault = (self.sensFault[0] or (STOP_ON_RETURN_FAULT and self.sensFault[1])
                        or (STOP_ON_FLUE_FAULT and self.sensFault[2]))
        if self.testAlarmForced or sensor_fault or self.overheatLatched:
            self.alarmActive = True
            self.fan = 0
            self.set_fan(False, 0)
            self.isPurging = False
            self.pump = True
            self.update_buzzer(True)
            if self.now - self.last_alarm_log > 3000:
                self.last_alarm_log = self.now
                if self.testAlarmForced:
                    self.say("[ALARM] Тестовая авария активна")
                elif self.overheatLatched:
                    self.say("[ALARM] Перегрев подачи: %.1f °C, сброс при <= %.1f °C" %
                             (self.tempSupply, MAX_ALARM_TEMP - s["alarmHysteresis"]))
                else:
                    self.say("[ALARM] Неисправность датчика, котёл остановлен")
            return
        self.alarmActive = False
        self.update_buzzer(False)
        if self.tempSupply >= s["pumpStartTemp"]:
            self.pump = True
        elif self.tempSupply <= s["pumpStartTemp"] - 2.0:
            self.pump = False
        if self.zcFault:
            self.fan = 0
            self.set_fan(False, 0)
            self.isPurging = False
            self.alarmActive = True
            self.update_buzzer(True)
            if self.now - self.last_zc_log > 3000:
                self.last_zc_log = self.now
                self.say("[ALARM] Нет сигнала Zero-Cross: вентилятор заблокирован")
            return
        if not s["boilerEnabled"]:
            self.fan = 0
            self.set_fan(False, 0)
            self.isPurging = False
            return
        if self.tempSupply >= s["targetTemp"]:
            if not self.isPurging and self.now - self.lastPurge >= PURGE_PERIOD_MS:
                self.isPurging = True
                self.lastPurge = self.now
            if self.isPurging:
                if self.now - self.lastPurge < PURGE_LEN_MS:
                    self.fan = PURGE_POWER
                    self.set_fan(True, self.fan)
                else:
                    self.isPurging = False
                    self.fan = 0
                    self.set_fan(False, 0)
            else:
                self.fan = 0
                self.set_fan(False, 0)
            return
        self.isPurging = False
        error = s["targetTemp"] - self.tempSupply
        if error >= 10.0:
            self.fan = MAX_FAN
        else:
            x = int(error * 10.0)
            self.fan = x * (MAX_FAN - MIN_FAN) // 100 + MIN_FAN
        self.set_fan(True, self.fan)

    # --- меню ----------------------------------------------------------
    def ui_poll(self):
        cfg = self.ui_cfg
        now = self.now
        for i in range(4):
            raw = self.pin[i]
            if raw != self.ui_raw[i]:
                self.ui_raw[i] = raw
                self.ui_chg[i] = now
            if now - self.ui_chg[i] >= cfg["DEBOUNCE_MS"] and self.ui_state[i] != self.ui_raw[i]:
                self.ui_state[i] = self.ui_raw[i]
                if not self.ui_state[i]:
                    self.ui_press[i] = now
                    self.ui_rep[i] = now
                    return i + 1
            if (i < 2 and not self.ui_state[i] and now - self.ui_press[i] >= cfg["REPEAT_START_MS"]
                    and now - self.ui_rep[i] >= cfg["REPEAT_PERIOD_MS"]):
                self.ui_rep[i] = now
                return i + 1
        return 0

    def ui_handle(self, ev):
        s = self.settings
        if self.ui_mode == 0:
            if ev in (1, 2):
                self.ui_page ^= 1
            elif ev == 3:
                self.ui_mode, self.ui_item = 1, 0
            elif ev == 4:
                self.ui_page = 0
        elif self.ui_mode == 1:
            if ev == 1:
                self.ui_item = (self.ui_item + UI_ITEM_COUNT - 1) % UI_ITEM_COUNT
            elif ev == 2:
                self.ui_item = (self.ui_item + 1) % UI_ITEM_COUNT
            elif ev == 3:
                if self.ui_item < 4:
                    self.ui_edit = ui_item_value(self, self.ui_item)
                    self.ui_mode = 2
            elif ev == 4:
                self.ui_mode = 0
        else:
            lo, hi = UI_RANGES[self.ui_item]
            if ev == 1:
                self.ui_edit = self.ui_edit + 1 if self.ui_edit < hi else hi
            elif ev == 2:
                self.ui_edit = self.ui_edit - 1 if self.ui_edit > lo else lo
            elif ev == 3:
                self.ui_commit(self.ui_item, self.ui_edit)
                self.ui_mode = 1
            elif ev == 4:
                self.ui_mode = 1

    def ui_commit(self, item, val):
        s = self.settings
        if item == 0:
            s["targetTemp"] = clamp(val, 45, 85)
        elif item == 1:
            s["pumpStartTemp"] = clamp(val, 30, 65)
        elif item == 2:
            s["alarmHysteresis"] = clamp(val, 2, 20)
        elif item == 3:
            s["boilerEnabled"] = bool(val)
        else:
            return
        self.settings_saved_events += 1
        self.say("[MENU] Сохранено: %s = %s" % (UI_NAMES[item], ui_value_text(item, val)))

    def ui_view(self):
        return SimpleNamespace(
            ui_mode=self.ui_mode, ui_page=self.ui_page, ui_item=self.ui_item, ui_edit=self.ui_edit,
            alarmActive=self.alarmActive, testAlarmForced=self.testAlarmForced,
            overheatLatched=self.overheatLatched, sensFault=self.sensFault, zcFault=self.zcFault,
            tempSupply=self.tempSupply, supplyOk=self.supplyOk, tempReturn=self.tempReturn,
            returnOk=self.returnOk, tempFlue=self.tempFlue, flueOk=self.flueOk, fan=self.fan,
            pump=self.pump, settings=self.settings, tuyaConnected=self.tuyaConnected)

    def ui_service(self):
        now = self.now
        ev = self.ui_poll()
        if ev:
            self.ui_last_act = now
            self.ui_handle(ev)
            ui_render(self.ui_view(), self.lcd)
            self.ui_last_draw = now
        elif now - self.ui_last_draw >= self.ui_cfg["REDRAW_MS"]:
            self.ui_last_draw = now
            ui_render(self.ui_view(), self.lcd)
        if self.ui_mode != 0 and now - self.ui_last_act > self.ui_cfg["IDLE_HOME_MS"]:
            self.ui_mode = 0
            ui_render(self.ui_view(), self.lcd)

    # --- один проход loop() -------------------------------------------
    def loop(self, now_ms):
        self.now = int(now_ms)
        self.tuyaConnected = bool(self.faults["tuya"])
        self.poll_ds18b20()
        self.service_zc()
        self.poll_flue()
        self.service_faults()
        self.ui_service()
        if self.now - self.lastLogic >= 2000:
            self.lastLogic = self.now
            self.control()
        # зуммер при аварии мигает чаще, чем раз в 2 с
        if self.alarmActive:
            self.update_buzzer(True)
        else:
            self.buzzer = False

    def app_set(self, name, value):
        """Изменение уставки из приложения Tuya (applyDpValue)."""
        s = self.settings
        if name == "boilerEnabled":
            s["boilerEnabled"] = bool(value)
        elif name == "targetTemp":
            s["targetTemp"] = clamp(int(value), 45, 85)
        elif name == "pumpStartTemp":
            s["pumpStartTemp"] = clamp(int(value), 30, 65)
        elif name == "alarmHysteresis":
            s["alarmHysteresis"] = clamp(int(value), 2, 20)


# ======================================================================
# Симуляция: время, история, метрики
# ======================================================================
class Sim:
    HIST_STEP = 10.0   # с модельного времени между точками графика
    HIST_MAX = 1440

    def __init__(self):
        self.lock = threading.Lock()
        self.params = dict(DEFAULT_PLANT)
        self.ui_cfg = dict(UI_DEFAULTS)
        self.faults = {"supply": False, "ret": False, "flue": False, "zc": False, "tuya": True}
        self.log = collections.deque(maxlen=200)
        self.plant = Plant(self.params)
        self.fw = Firmware(self.plant, self.faults, self.ui_cfg, self.log)
        self.speed = 1.0
        self.running = True
        self.reset_all()

    def reset_all(self):
        self.plant.reset()
        self.fw.reset()
        self.t = 0.0
        self.hist = collections.deque(maxlen=self.HIST_MAX)
        self.next_hist = 0.0
        self.m = {"t_reach": None, "max_supply": 0.0, "pump_switch": 0, "fan_sum": 0.0, "n": 0,
                  "alarm_s": 0.0, "above_s": 0.0, "recent": collections.deque(maxlen=60), "last_pump": False, "purges": 0, "last_purging": False}
        self.log.clear()
        self.say_boot()

    def say_boot(self):
        self.log.append((0.0, "[BOOT] Эмулятор запущен: холодный котёл, топка растоплена"))

    def step(self, dt):
        fw, pl = self.fw, self.plant
        self.t += dt
        fw.loop(self.t * 1000.0)
        pl.step(dt, fw.fan if fw.dimEnabled else 0, fw.pump)
        m = self.m
        m["max_supply"] = max(m["max_supply"], pl.tb)
        if m["t_reach"] is None and pl.tb >= fw.settings["targetTemp"] - 1.0:
            m["t_reach"] = self.t
        if fw.pump != m["last_pump"]:
            m["pump_switch"] += 1
            m["last_pump"] = fw.pump
        if fw.isPurging and not m["last_purging"]:
            m["purges"] += 1
        m["last_purging"] = fw.isPurging
        m["fan_sum"] += (fw.fan if fw.dimEnabled else 0) * dt
        m["n"] += dt
        if fw.alarmActive:
            m["alarm_s"] += dt
        if pl.tb > fw.settings["targetTemp"] + 5:
            m["above_s"] += dt
        if self.t >= self.next_hist:
            self.next_hist = self.t + self.HIST_STEP
            m["recent"].append(pl.tb - fw.settings["targetTemp"])
            self.hist.append([round(self.t, 1), round(pl.tb, 2), round(pl.ts, 2), round(pl.flue, 1),
                              fw.fan if fw.dimEnabled else 0, 1 if fw.pump else 0,
                              fw.settings["targetTemp"], 1 if fw.alarmActive else 0,
                              round(fw.tempSupply, 2) if fw.supplyOk else None])

    def advance(self, sim_seconds):
        dt = 0.025 if self.speed <= 10 else 0.1
        n = int(round(sim_seconds / dt))
        for _ in range(n):
            self.step(dt)

    def metrics(self):
        m = self.m
        return {
            "t_reach": m["t_reach"], "max_supply": m["max_supply"],
            "overshoot": (m["max_supply"] - self.fw.settings["targetTemp"]) if m["t_reach"] else None,
            "pump_switch": m["pump_switch"], "fan_avg": (m["fan_sum"] / m["n"]) if m["n"] else 0.0,
            "alarm_s": m["alarm_s"], "above_s": m["above_s"], "purges": m["purges"],
            "fuel_used": self.plant.fuel_used,
            "offset": (sum(m["recent"]) / len(m["recent"])) if len(m["recent"]) >= 30 else None,
        }

    def screens(self):
        """Все экраны меню для просмотра сразу (как отрисует прошивка)."""
        fw = self.fw
        base = fw.ui_view()
        out = []

        def mk(title, **kw):
            c = SimpleNamespace(**{**vars(base), **kw})
            c.settings = dict(fw.settings)
            lcd = Lcd()
            ui_render(c, lcd)
            snap = lcd.snapshot()
            snap["title"] = title
            out.append(snap)

        ok = dict(supplyOk=True, returnOk=True, flueOk=True, tempSupply=65.2, tempReturn=45.0,
                  tempFlue=120.0, fan=80, pump=True, alarmActive=False, testAlarmForced=False,
                  overheatLatched=False, sensFault=[False] * 3, zcFault=False, ui_mode=0)
        mk("Главный экран, страница 1", **{**ok, "ui_page": 0})
        mk("Главный экран, страница 2", **{**ok, "ui_page": 1})
        mk("Главный: датчик подачи неисправен", **{**ok, "ui_page": 0, "supplyOk": False})
        mk("Главный: дым неисправен", **{**ok, "ui_page": 1, "flueOk": False, "pump": False})
        for title, kw in [("Авария: перегрев", dict(overheatLatched=True)),
                          ("Авария: тест", dict(testAlarmForced=True)),
                          ("Авария: датчик подачи", dict(sensFault=[True, False, False])),
                          ("Авария: датчик обратки", dict(sensFault=[False, True, False])),
                          ("Авария: датчик дыма", dict(sensFault=[False, False, True])),
                          ("Авария: нет Zero-Cross", dict(zcFault=True))]:
            mk(title, **{**ok, "ui_page": 0, "alarmActive": True, "tempSupply": 90.0, **kw})
        s = fw.settings
        vals = [s["targetTemp"], s["pumpStartTemp"], s["alarmHysteresis"], 1 if s["boilerEnabled"] else 0, 0]
        for i in range(UI_ITEM_COUNT):
            mk("Меню, пункт %d" % (i + 1), **{**ok, "ui_mode": 1, "ui_item": i})
            if i < 4:
                mk("Изменение, пункт %d" % (i + 1), **{**ok, "ui_mode": 2, "ui_item": i, "ui_edit": vals[i]})
        mk("Меню, пункт 5: нет связи", **{**ok, "ui_mode": 1, "ui_item": 4, "tuyaConnected": False})
        return out

    def snapshot(self, with_hist=True):
        fw, pl = self.fw, self.plant
        snap = {
            "t": self.t, "speed": self.speed, "lcd": fw.lcd.snapshot(),
            "settings": dict(fw.settings),
            "true": {"supply": pl.tb, "ret": pl.ts, "flue": pl.flue, "fire": pl.fire, "fuel": pl.fuel},
            "meas": {"supply": fw.tempSupply, "supply_ok": fw.supplyOk, "ret": fw.tempReturn,
                     "ret_ok": fw.returnOk, "flue": fw.tempFlue, "flue_ok": fw.flueOk},
            "out": {"fan": fw.fan if fw.dimEnabled else 0, "pump": fw.pump, "buzzer": fw.buzzer,
                    "alarm": fw.alarmActive, "purge": fw.isPurging, "zc_fault": fw.zcFault,
                    "faults": fw.sensFault, "overheat": fw.overheatLatched, "test": fw.testAlarmForced},
            "ui": {"mode": fw.ui_mode, "page": fw.ui_page, "item": fw.ui_item},
            "params": self.params, "ui_cfg": self.ui_cfg, "ui_defaults": UI_DEFAULTS,
            "faults": self.faults, "metrics": self.metrics(),
            "log": [[round(t, 1), s] for t, s in list(self.log)[-40:]],
        }
        if with_hist:
            snap["hist"] = list(self.hist)
        return snap


SIM = None


def sim_thread():
    last = time.monotonic()
    while SIM.running:
        time.sleep(0.04)
        now = time.monotonic()
        real = now - last
        last = now
        with SIM.lock:
            SIM.advance(min(real, 0.2) * SIM.speed)


# ======================================================================
# Веб-интерфейс
# ======================================================================
HTML = r"""<!doctype html><html lang="ru"><head><meta charset="utf-8"><title>Эмулятор котла</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
:root{--bg:#14171c;--card:#1d2229;--ink:#e6e9ee;--mut:#8b95a3;--line:#2c3440;--ok:#3fb950;--warn:#f0883e;--bad:#f85149;--acc:#58a6ff}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:14px/1.4 system-ui,Segoe UI,Arial,sans-serif}
header{padding:12px 20px;border-bottom:1px solid var(--line);display:flex;gap:16px;align-items:baseline;flex-wrap:wrap}
header h1{font-size:18px;margin:0}header span{color:var(--mut)}
main{display:grid;grid-template-columns:470px minmax(0,1fr) 340px;gap:14px;padding:14px;align-items:start}
@media(max-width:1250px){main{grid-template-columns:1fr}}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:14px}
.card h2{font-size:13px;margin:0 0 10px;color:var(--mut);text-transform:uppercase;letter-spacing:.06em;font-weight:600}
#lcdwrap{background:#0b3b1a;border-radius:8px;padding:14px;display:inline-block;box-shadow:inset 0 0 0 3px #08290f}
canvas{display:block}
.btns{display:grid;grid-template-columns:repeat(4,1fr);gap:8px;margin-top:12px}
.btn{background:#2b323c;border:1px solid #3a4452;color:var(--ink);padding:12px 0;border-radius:8px;font-size:14px;cursor:pointer;user-select:none;touch-action:none;text-align:center}
.btn:active,.btn.on{background:#3b4656}.btn small{display:block;color:var(--mut);font-size:11px}
.kv{display:grid;grid-template-columns:1fr auto;gap:4px 10px}.kv div:nth-child(odd){color:var(--mut)}
.led{display:inline-block;width:10px;height:10px;border-radius:50%;background:#333;margin-right:6px;vertical-align:middle}
.led.on{background:var(--ok)}.led.bad{background:var(--bad)}.led.warn{background:var(--warn)}
label{display:block;margin:8px 0 2px;color:var(--mut);font-size:12px}
input[type=range]{width:100%}.row{display:flex;justify-content:space-between;gap:8px;align-items:center}
.row b{font-variant-numeric:tabular-nums}
button.s{background:#2b323c;color:var(--ink);border:1px solid #3a4452;border-radius:6px;padding:5px 10px;cursor:pointer}
button.s.act{background:var(--acc);color:#04121f;border-color:var(--acc)}
.log{font:12px ui-monospace,Consolas,monospace;max-height:170px;overflow:auto;color:#b6c0cd}
.log div{white-space:pre-wrap}
.chk{display:flex;gap:8px;align-items:center;margin:5px 0}
#gal{display:grid;grid-template-columns:repeat(auto-fill,minmax(345px,1fr));gap:12px}
.g small{display:block;color:var(--mut);margin-bottom:4px}.g .warnc{color:var(--bad)}
.num{width:100%;background:#12161b;color:var(--ink);border:1px solid #3a4452;border-radius:6px;padding:5px}
.cols{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.stack{display:grid;gap:14px}
td,th{padding:3px 8px;text-align:left;font-size:13px}table{border-collapse:collapse}
</style></head><body>
<header><h1>Упрощённая модель котла</h1><span style="color:#f0883e">это не проверка прошивки: для настоящего Boiler.ino запускайте boiler_fw_sim.py (порт 8766)</span><span>логика Boiler.ino, дисплей 1602 с кириллицей, 4 кнопки меню</span>
<span id="clock"></span></header>
<main>
<div class="stack">
 <div class="card"><h2>Дисплей и кнопки</h2>
  <div id="lcdwrap"><canvas id="lcd"></canvas></div>
  <div class="btns">
   <div class="btn" data-b="up">ВВЕРХ<small>↑ GPIO32</small></div>
   <div class="btn" data-b="down">ВНИЗ<small>↓ GPIO33</small></div>
   <div class="btn" data-b="enter">ВВОД<small>Enter GPIO16</small></div>
   <div class="btn" data-b="exit">ВЫХОД<small>Esc GPIO17</small></div>
  </div>
  <div style="margin-top:8px;color:var(--mut);font-size:12px">Клавиатура: стрелки вверх/вниз, Enter, Esc. Для проверки меню ставьте скорость ×1.</div>
 </div>
 <div class="card"><h2>Выходы и датчики</h2>
  <div class="kv" id="kv"></div>
 </div>
 <div class="card"><h2>Журнал</h2><div class="log" id="log"></div></div>
</div>
<div class="stack">
 <div class="card"><h2>Графики</h2><canvas id="ch1" style="width:100%;height:250px"></canvas><canvas id="ch2" style="width:100%;height:170px;margin-top:8px"></canvas>
  <div style="color:var(--mut);font-size:12px;margin-top:6px">Сверху: подача (синяя), обратка (бирюзовая), цель (пунктир), порог аварии 88 °C (красный). Снизу: вентилятор % (зелёная область), дым °C (оранжевая), насос (серые полосы), авария (красные полосы).</div></div>
 <div class="card"><h2>Метрики прогона</h2><table id="metrics"></table></div>
 <div class="card"><h2>Все экраны дисплея</h2><div style="color:var(--mut);font-size:12px;margin-bottom:8px">Так прошивка отрисует каждый экран. Красная подпись: на экране больше 8 разных нарисованных букв или есть «?».</div><div id="gal"></div></div>
</div>
<div class="stack">
 <div class="card"><h2>Время</h2>
  <div class="row"><span>Скорость</span><span id="spd"></span></div>
  <div style="display:flex;gap:6px;flex-wrap:wrap;margin-top:6px" id="speeds"></div>
  <div style="display:flex;gap:6px;margin-top:10px"><button class="s" id="pause">Пауза</button><button class="s" id="reset">Сначала</button></div>
 </div>
 <div class="card"><h2>Котёл и дом</h2><div id="plant"></div>
  <div style="display:flex;gap:6px;margin-top:10px;flex-wrap:wrap"><button class="s" data-fuel="5">+5 кг топлива</button><button class="s" data-fuel="-100">Топливо кончилось</button></div></div>
 <div class="card"><h2>Неисправности</h2>
  <label class="chk"><input type="checkbox" data-f="supply"> обрыв датчика подачи</label>
  <label class="chk"><input type="checkbox" data-f="ret"> обрыв датчика обратки</label>
  <label class="chk"><input type="checkbox" data-f="flue"> обрыв термопары дыма</label>
  <label class="chk"><input type="checkbox" data-f="zc"> пропал Zero-Cross</label>
  <label class="chk"><input type="checkbox" data-f="tuya"> Tuya подключена</label>
  <div style="margin-top:8px"><button class="s" data-cmd="alarmtest">alarmtest</button> <button class="s" data-cmd="alarmoff">alarmoff</button></div>
 </div>
 <div class="card"><h2>Изменить из приложения Tuya</h2>
  <div class="cols"><div><label>Цель 45..85</label><input class="num" type="number" id="a_t" min="45" max="85"></div>
  <div><label>Насос 30..65</label><input class="num" type="number" id="a_p" min="30" max="65"></div>
  <div><label>Гистерезис 2..20</label><input class="num" type="number" id="a_h" min="2" max="20"></div>
  <div><label>Наддув</label><select class="num" id="a_e"><option value="1">вкл</option><option value="0">выкл</option></select></div></div>
  <button class="s" id="a_ok" style="margin-top:8px">Применить</button></div>
 <div class="card"><h2>Параметры меню (для скетча)</h2><div id="uicfg"></div>
  <div style="color:var(--mut);font-size:12px;margin-top:6px">Это значения #define и констант в скетче: подберите здесь, затем перенесите.</div></div>
</div>
</main>
<script>
// Шрифт 5x7 (столбцы, младший бит сверху), символы 0x20..0x60
const F=[[0,0,0,0,0],[0,0,0x5f,0,0],[0,7,0,7,0],[0x14,0x7f,0x14,0x7f,0x14],[0x24,0x2a,0x7f,0x2a,0x12],[0x23,0x13,8,0x64,0x62],[0x36,0x49,0x56,0x20,0x50],[0,8,7,3,0],[0,0x1c,0x22,0x41,0],[0,0x41,0x22,0x1c,0],[0x2a,0x1c,0x7f,0x1c,0x2a],[8,8,0x3e,8,8],[0,0x80,0x70,0x30,0],[8,8,8,8,8],[0,0,0x60,0x60,0],[0x20,0x10,8,4,2],
[0x3e,0x51,0x49,0x45,0x3e],[0,0x42,0x7f,0x40,0],[0x72,0x49,0x49,0x49,0x46],[0x21,0x41,0x49,0x4d,0x33],[0x18,0x14,0x12,0x7f,0x10],[0x27,0x45,0x45,0x45,0x39],[0x3c,0x4a,0x49,0x49,0x31],[0x41,0x21,0x11,9,7],[0x36,0x49,0x49,0x49,0x36],[0x46,0x49,0x49,0x29,0x1e],
[0,0,0x14,0,0],[0,0x40,0x34,0,0],[0,8,0x14,0x22,0x41],[0x14,0x14,0x14,0x14,0x14],[0,0x41,0x22,0x14,8],[2,1,0x59,9,6],[0x3e,0x41,0x5d,0x59,0x4e],
[0x7c,0x12,0x11,0x12,0x7c],[0x7f,0x49,0x49,0x49,0x36],[0x3e,0x41,0x41,0x41,0x22],[0x7f,0x41,0x41,0x41,0x3e],[0x7f,0x49,0x49,0x49,0x41],[0x7f,9,9,9,1],[0x3e,0x41,0x41,0x51,0x73],[0x7f,8,8,8,0x7f],[0,0x41,0x7f,0x41,0],[0x20,0x40,0x41,0x3f,1],[0x7f,8,0x14,0x22,0x41],[0x7f,0x40,0x40,0x40,0x40],[0x7f,2,0x1c,2,0x7f],[0x7f,4,8,0x10,0x7f],[0x3e,0x41,0x41,0x41,0x3e],[0x7f,9,9,9,6],[0x3e,0x41,0x51,0x21,0x5e],[0x7f,9,0x19,0x29,0x46],[0x26,0x49,0x49,0x49,0x32],[3,1,0x7f,1,3],[0x3f,0x40,0x40,0x40,0x3f],[0x1f,0x20,0x40,0x20,0x1f],[0x3f,0x40,0x38,0x40,0x3f],[0x63,0x14,8,0x14,0x63],[3,4,0x78,4,3],[0x61,0x59,0x49,0x4d,0x43],[0,0x7f,0x41,0x41,0x41],[2,4,8,0x10,0x20],[0,0x41,0x41,0x41,0x7f],[4,2,1,2,4],[0x40,0x40,0x40,0x40,0x40],[0,3,7,8,0]];
function glyph(code,glyphs){ // возвращает 8 строк по 5 бит
  if(code<8) return glyphs[code];
  let c=code; if(c>=0x61&&c<=0x7a)c-=32;
  const g=F[c-0x20]||F[0x1f]; const rows=[];
  for(let r=0;r<8;r++){let v=0;for(let x=0;x<5;x++){if(r<7&&(g[x]>>r)&1)v|=1<<(4-x);}rows.push(v);} return rows;}
function drawLcd(cv,snap,scale,bg){
  const px=scale;
  cv.width=16*(5*px+10)+0;cv.height=2*(8*px+12);
  const ctx=cv.getContext('2d');ctx.fillStyle=bg||'#7fd13b';ctx.fillRect(0,0,cv.width,cv.height);
  for(let r=0;r<2;r++)for(let c=0;c<16;c++){
    const rows=glyph(snap.cells[r][c],snap.glyphs);
    const ox=c*(5*px+10)+5, oy=r*(8*px+12)+4;
    for(let y=0;y<8;y++)for(let x=0;x<5;x++){
      const on=(rows[y]>>(4-x))&1;
      ctx.fillStyle=on?'#10300a':'rgba(16,48,10,.10)';
      ctx.fillRect(ox+x*px,oy+y*px,px-1,px-1);}
  }
}
const $=s=>document.querySelector(s);let state=null,lastHist=null;
async function api(p,b){const r=await fetch(p,b?{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(b)}:{});return r.json();}
const speeds=[1,5,30,120,600];
$('#speeds').innerHTML=speeds.map(s=>`<button class="s" data-sp="${s}">×${s}</button>`).join('');
document.addEventListener('click',e=>{const t=e.target;
 if(t.dataset.sp)api('/api/param',{speed:+t.dataset.sp});
 if(t.dataset.fuel)api('/api/fuel',{kg:+t.dataset.fuel});
 if(t.dataset.cmd)api('/api/cmd',{cmd:t.dataset.cmd});});
$('#pause').onclick=()=>api('/api/param',{speed:0});
$('#reset').onclick=()=>api('/api/reset',{});
document.querySelectorAll('[data-f]').forEach(el=>el.onchange=()=>api('/api/fault',{name:el.dataset.f,value:el.checked}));
$('#a_ok').onclick=()=>api('/api/app',{targetTemp:+$('#a_t').value,pumpStartTemp:+$('#a_p').value,alarmHysteresis:+$('#a_h').value,boilerEnabled:+$('#a_e').value});
// кнопки: нажатие/отпускание
const keymap={ArrowUp:'up',ArrowDown:'down',Enter:'enter',Escape:'exit'};
function press(b,d){api('/api/btn',{btn:b,down:d});document.querySelector(`[data-b=${b}]`).classList.toggle('on',d);}
document.querySelectorAll('.btn').forEach(el=>{const b=el.dataset.b;
 el.addEventListener('pointerdown',e=>{e.preventDefault();press(b,true)});
 ['pointerup','pointerleave','pointercancel'].forEach(ev=>el.addEventListener(ev,()=>{if(el.classList.contains('on'))press(b,false)}));});
addEventListener('keydown',e=>{if(e.target.tagName==='INPUT'||e.target.tagName==='SELECT')return;const b=keymap[e.key];if(b&&!e.repeat){e.preventDefault();press(b,true)}});
addEventListener('keyup',e=>{const b=keymap[e.key];if(b){e.preventDefault();press(b,false)}});
// панели параметров
const PL=[['ambient','Температура в котельной, °C',-20,35,1],['room','Температура в доме, °C',10,28,1],['load_kw','Отдача радиаторов при 70 °C, кВт',0,40,0.5],['draft','Горение без вентилятора, доля',0,0.5,0.01],['pmax','Мощность топки, кВт',5,60,1],['vol_boiler','Вода в котле, л',30,500,5],['vol_system','Вода в системе, л',30,2000,10],['pump_flow','Расход насоса, кг/с',0.05,1,0.01]];
$('#plant').innerHTML=PL.map(p=>`<label>${p[1]}: <b id="v_${p[0]}"></b></label><input type="range" data-p="${p[0]}" min="${p[2]}" max="${p[3]}" step="${p[4]}">`).join('');
document.querySelectorAll('[data-p]').forEach(el=>el.oninput=()=>api('/api/param',{[el.dataset.p]:+el.value}));
const UC=[['IDLE_HOME_MS','Возврат на главный экран, мс',5000,120000,1000],['DEBOUNCE_MS','Дребезг, мс',5,100,5],['REPEAT_START_MS','Начало автоповтора, мс',200,2000,50],['REPEAT_PERIOD_MS','Период автоповтора, мс',40,500,10],['REDRAW_MS','Обновление экрана, мс',100,2000,50]];
$('#uicfg').innerHTML=UC.map(p=>`<label>${p[1]}: <b id="u_${p[0]}"></b></label><input type="range" data-u="${p[0]}" min="${p[2]}" max="${p[3]}" step="${p[4]}">`).join('');
document.querySelectorAll('[data-u]').forEach(el=>el.oninput=()=>api('/api/ui',{[el.dataset.u]:+el.value}));
let inited=false;
function fmt(t){t=Math.round(t);const h=Math.floor(t/3600),m=Math.floor(t%3600/60),s=t%60;return `${h}:${String(m).padStart(2,'0')}:${String(s).padStart(2,'0')}`}
function led(on,cls){return `<span class="led ${on?(cls||'on'):''}"></span>`}
function render(s){
 state=s;drawLcd($("#lcd"),s.lcd,3);
 $('#clock').textContent='время модели '+fmt(s.t)+(s.speed? '  ×'+s.speed:'  пауза');
 $('#spd').textContent=s.speed?'×'+s.speed:'пауза';
 document.querySelectorAll('[data-sp]').forEach(b=>b.classList.toggle('act',+b.dataset.sp===s.speed));
 const o=s.out,m=s.meas,t=s.true;
 const f=(v,ok)=>ok?v.toFixed(1)+' °C':'нет данных';
 $('#kv').innerHTML=[
  ['Подача (датчик / вода)',f(m.supply,m.supply_ok)+' / '+t.supply.toFixed(1)],
  ['Обратка (датчик / вода)',f(m.ret,m.ret_ok)+' / '+t.ret.toFixed(1)],
  ['Дым (термопара / газ)',f(m.flue,m.flue_ok)+' / '+t.flue.toFixed(0)],
  ['Вентилятор',o.fan+' %'+(o.purge?' (продувка)':'')],
  ['Насос',led(o.pump)+(o.pump?'включён':'выключен')],
  ['Зуммер',led(o.buzzer,'warn')+(o.buzzer?'звучит':'тихо')],
  ['Авария',led(o.alarm,'bad')+(o.alarm?(o.test?'тестовая':o.overheat?'перегрев':o.zc_fault?'нет Zero-Cross':'датчик'):'нет')],
  ['Горение в топке',(t.fire*100).toFixed(0)+' %'],['Топливо',t.fuel.toFixed(1)+' кг'],
  ['Уставки',`цель ${s.settings.targetTemp}, насос ${s.settings.pumpStartTemp}, гист. ${s.settings.alarmHysteresis}, наддув ${s.settings.boilerEnabled?'вкл':'выкл'}`]
 ].map(r=>`<div>${r[0]}</div><div>${r[1]}</div>`).join('');
 $('#log').innerHTML=s.log.slice().reverse().map(l=>`<div>[${fmt(l[0])}] ${l[1]}</div>`).join('');
 const M=s.metrics;
 $('#metrics').innerHTML=[['Выход на цель (−1 °C)',M.t_reach===null?'ещё нет':fmt(M.t_reach)],['Максимум подачи',M.max_supply.toFixed(1)+' °C'],['Перерегулирование',M.overshoot===null?'—':(M.overshoot>=0?'+':'')+M.overshoot.toFixed(1)+' °C'],['Отклонение от цели за последние 10 мин',M.offset===null?'—':(M.offset>=0?'+':'')+M.offset.toFixed(1)+' °C'],['Время выше цели +5 °C',fmt(M.above_s)],['Включений/выключений насоса',M.pump_switch],['Продувок',M.purges],['Средняя мощность вентилятора',M.fan_avg.toFixed(0)+' %'],['Время в аварии',fmt(M.alarm_s)],['Сожжено топлива',M.fuel_used.toFixed(2)+' кг']].map(r=>`<tr><th>${r[0]}</th><td>${r[1]}</td></tr>`).join('');
 document.querySelectorAll('[data-f]').forEach(el=>el.checked=!!s.faults[el.dataset.f]);
 for(const p of PL){$('#v_'+p[0]).textContent=s.params[p[0]];if(document.activeElement!==document.querySelector(`[data-p=${p[0]}]`))document.querySelector(`[data-p=${p[0]}]`).value=s.params[p[0]];}
 for(const p of UC){$('#u_'+p[0]).textContent=s.ui_cfg[p[0]]+(s.ui_cfg[p[0]]!==s.ui_defaults[p[0]]?' (по умолч. '+s.ui_defaults[p[0]]+')':'');if(document.activeElement!==document.querySelector(`[data-u=${p[0]}]`))document.querySelector(`[data-u=${p[0]}]`).value=s.ui_cfg[p[0]];}
 if(!inited){inited=true;$('#a_t').value=s.settings.targetTemp;$('#a_p').value=s.settings.pumpStartTemp;$('#a_h').value=s.settings.alarmHysteresis;$('#a_e').value=s.settings.boilerEnabled?1:0;}
 if(s.hist)drawCharts(s);
}
function setup(cv){const r=cv.getBoundingClientRect(),d=devicePixelRatio||1;cv.width=r.width*d;cv.height=r.height*d;const c=cv.getContext('2d');c.setTransform(d,0,0,d,0,0);return [c,r.width,r.height];}
function drawCharts(s){
 const H=s.hist;{
 const [c,w,h]=setup($('#ch1'));c.clearRect(0,0,w,h);if(H.length<2)return;
 const L=40,R=10,T=10,B=22,t0=H[0][0],t1=H[H.length-1][0]||1,span=Math.max(t1-t0,60);
 const X=t=>L+(t-t0)/span*(w-L-R);let lo=10,hi=100;const Y=v=>h-B-(v-lo)/(hi-lo)*(h-T-B);
 c.strokeStyle='#2c3440';c.fillStyle='#8b95a3';c.font='11px system-ui';
 for(let v=10;v<=100;v+=10){c.beginPath();c.moveTo(L,Y(v));c.lineTo(w-R,Y(v));c.stroke();c.fillText(v,6,Y(v)+4);}
 const ticks=6;for(let i=0;i<=ticks;i++){const t=t0+span*i/ticks;c.fillText(fmt(t),X(t)-14,h-6);}
 const line=(i,col,dash)=>{c.strokeStyle=col;c.setLineDash(dash||[]);c.lineWidth=1.8;c.beginPath();let st=false;for(const p of H){const v=p[i];if(v===null){st=false;continue}const x=X(p[0]),y=Y(v);if(!st){c.moveTo(x,y);st=true}else c.lineTo(x,y)}c.stroke();c.setLineDash([])};
 line(6,'#8b95a3',[5,4]);
 c.strokeStyle='#f85149';c.setLineDash([2,4]);c.beginPath();c.moveTo(L,Y(88));c.lineTo(w-R,Y(88));c.stroke();c.setLineDash([]);
 line(2,'#3fc1c9');line(1,'#58a6ff');}
 {const [c,w,h]=setup($('#ch2'));c.clearRect(0,0,w,h);
 const L=40,R=40,T=8,B=20,t0=H[0][0],t1=H[H.length-1][0]||1,span=Math.max(t1-t0,60);
 const X=t=>L+(t-t0)/span*(w-L-R),Yf=v=>h-B-v/100*(h-T-B),Yg=v=>h-B-v/300*(h-T-B);
 c.fillStyle='#8b95a3';c.font='11px system-ui';c.strokeStyle='#2c3440';
 for(const v of [0,50,100]){c.beginPath();c.moveTo(L,Yf(v));c.lineTo(w-R,Yf(v));c.stroke();c.fillText(v+'%',4,Yf(v)+4);}
 for(const v of [0,100,200,300]){c.fillText(v,w-R+6,Yg(v)+4);}
 for(let i=1;i<H.length;i++){const x0=X(H[i-1][0]),x1=X(H[i][0]);
  if(H[i][5]){c.fillStyle='rgba(139,149,163,.18)';c.fillRect(x0,T,x1-x0,h-T-B);}
  if(H[i][7]){c.fillStyle='rgba(248,81,73,.28)';c.fillRect(x0,T,x1-x0,h-T-B);}}
 c.fillStyle='rgba(63,185,80,.35)';c.beginPath();c.moveTo(X(H[0][0]),Yf(0));for(const p of H)c.lineTo(X(p[0]),Yf(p[4]));c.lineTo(X(H[H.length-1][0]),Yf(0));c.fill();
 c.strokeStyle='#f0883e';c.lineWidth=1.6;c.beginPath();H.forEach((p,i)=>{const x=X(p[0]),y=Yg(p[3]);i?c.lineTo(x,y):c.moveTo(x,y)});c.stroke();}
}
async function poll(){try{render(await api('/api/state'))}catch(e){}setTimeout(poll,250)}
(async()=>{const g=await api('/api/screens');$('#gal').innerHTML=g.map((s,i)=>`<div class="g"><small class="${s.customs>8||s.unmapped?'warnc':''}">${s.title}: нарисованных букв ${s.customs}${s.unmapped?', «?»: '+s.unmapped:''}</small><canvas id="g${i}"></canvas></div>`).join('');g.forEach((s,i)=>drawLcd(document.getElementById('g'+i),s,2));poll();})();
setInterval(async()=>{if(!state)return;const g=await api('/api/screens');g.forEach((s,i)=>{const c=document.getElementById('g'+i);if(c)drawLcd(c,s,2)})},5000);
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json; charset=utf-8"):
        data = body if isinstance(body, bytes) else body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path == "/" or self.path.startswith("/index"):
            return self._send(200, HTML, "text/html; charset=utf-8")
        with SIM.lock:
            if self.path.startswith("/api/state"):
                return self._send(200, json.dumps(SIM.snapshot()))
            if self.path.startswith("/api/screens"):
                return self._send(200, json.dumps(SIM.screens()))
        self._send(404, "{}")

    def do_POST(self):
        n = int(self.headers.get("Content-Length", "0") or 0)
        try:
            body = json.loads(self.rfile.read(n) or b"{}")
        except ValueError:
            body = {}
        with SIM.lock:
            path = self.path
            fw = SIM.fw
            if path == "/api/btn":
                idx = {"up": 0, "down": 1, "enter": 2, "exit": 3}.get(body.get("btn"))
                if idx is not None:
                    fw.pin[idx] = not bool(body.get("down"))
            elif path == "/api/param":
                for k, v in body.items():
                    if k == "speed":
                        SIM.speed = float(v)
                    elif k in SIM.params:
                        SIM.params[k] = float(v)
            elif path == "/api/ui":
                for k, v in body.items():
                    if k in SIM.ui_cfg:
                        SIM.ui_cfg[k] = int(v)
            elif path == "/api/fault":
                if body.get("name") in SIM.faults:
                    SIM.faults[body["name"]] = bool(body.get("value"))
            elif path == "/api/fuel":
                SIM.plant.fuel = max(0.0, SIM.plant.fuel + float(body.get("kg", 0)))
                if body.get("kg", 0) > 0 and SIM.plant.fire < 0.2:
                    SIM.plant.fire = 0.2
            elif path == "/api/cmd":
                fw.testAlarmForced = (body.get("cmd") == "alarmtest")
                fw.say("[COM] " + str(body.get("cmd")))
            elif path == "/api/app":
                for k in ("targetTemp", "pumpStartTemp", "alarmHysteresis", "boilerEnabled"):
                    if k in body:
                        fw.app_set(k, body[k])
                fw.say("[TUYA] Уставки изменены из приложения")
            elif path == "/api/reset":
                SIM.reset_all()
            return self._send(200, json.dumps({"ok": True}))


# ======================================================================
# Автономные режимы: самопроверка и сценарии
# ======================================================================
def press(sim, idx, hold_ms=80):
    sim.fw.pin[idx] = False
    sim.advance(hold_ms / 1000.0)
    sim.fw.pin[idx] = True
    sim.advance(0.15)


def run_selftest():
    ok = True

    def check(cond, text):
        nonlocal ok
        print(("  OK   " if cond else "  FAIL ") + text)
        ok = ok and cond

    print("Проверка логики эмулятора")
    # 1. все экраны укладываются в 8 нарисованных букв
    sim = Sim()
    screens = sim.screens()
    check(all(s["customs"] <= 8 and s["unmapped"] == 0 for s in screens),
          "все %d экранов: не больше 8 нарисованных букв, нет «?»" % len(screens))
    # 2. выход на цель и удержание
    sim = Sim()
    sim.advance(3 * 3600)
    mt = sim.metrics()
    check(mt["t_reach"] is not None, "котёл выходит на цель (в пределах 1 °C) (за %s)" % (
        "%.0f мин" % (mt["t_reach"] / 60) if mt["t_reach"] else "—"))
    check(mt["max_supply"] < MAX_ALARM_TEMP, "без срабатывания аварии, максимум %.1f °C" % mt["max_supply"])
    # 3. меню: ВВОД, ВВЕРХ, ВВОД меняет цель
    sim = Sim()
    sim.advance(2.0)
    press(sim, 2)
    check(sim.fw.ui_mode == 1, "ВВОД открывает меню")
    press(sim, 2)
    check(sim.fw.ui_mode == 2, "ВВОД на пункте 1 включает изменение")
    for _ in range(3):
        press(sim, 0)
    press(sim, 2)
    check(sim.fw.settings["targetTemp"] == 68 and sim.fw.ui_mode == 1, "цель стала 68 после 3 нажатий ВВЕРХ и ВВОД")
    press(sim, 3)
    check(sim.fw.ui_mode == 0, "ВЫХОД возвращает на главный экран")
    # 4. автоповтор
    press(sim, 2); press(sim, 2)
    sim.fw.pin[0] = False
    sim.advance(1.7)
    sim.fw.pin[0] = True
    sim.advance(0.2)
    check(sim.fw.ui_edit > 69 + 3, "удержание ВВЕРХ даёт автоповтор (значение %d)" % sim.fw.ui_edit)
    press(sim, 3)
    check(sim.fw.settings["targetTemp"] == 68, "ВЫХОД отменяет изменение")
    # 5. таймаут меню
    sim.advance(31.0)
    check(sim.fw.ui_mode == 0, "меню само возвращается на главный экран через 30 с")
    # 6. аварии
    sim = Sim()
    sim.advance(30)
    sim.faults["supply"] = True
    sim.advance(6)
    check(sim.fw.alarmActive and sim.fw.sensFault[0] and sim.fw.pump, "обрыв датчика подачи: авария, насос включён")
    sim.faults["supply"] = False
    sim.advance(6)
    check(not sim.fw.alarmActive, "после восстановления датчика авария снимается")
    sim = Sim()
    sim.advance(10)
    sim.plant.tb = 90.0
    sim.advance(5)
    check(sim.fw.overheatLatched and sim.fw.fan == 0, "перегрев 88 °C: вентилятор выключен")
    sim.plant.tb = 83.0
    sim.advance(5)
    check(sim.fw.overheatLatched, "авария держится при 83 °C (сброс при <= 80)")
    sim.plant.tb = 79.0
    sim.advance(6)
    check(not sim.fw.overheatLatched, "авария снята при 79 °C")
    sim = Sim()
    sim.advance(20)
    sim.faults["zc"] = True
    sim.advance(4)
    check(sim.fw.zcFault and sim.fw.fan == 0, "потеря Zero-Cross: вентилятор выключен")
    sim.faults["zc"] = False
    sim.advance(4)
    check(not sim.fw.zcFault, "Zero-Cross восстановлен через 1 с")
    print("ИТОГ:", "всё в порядке" if ok else "есть ошибки")
    return 0 if ok else 1


SCENARIOS = {
    "холодный": {},
    "мороз": {"ambient": -15.0, "load_kw": 18.0},
    "слабая_нагрузка": {"load_kw": 3.0},
    "мощная_топка": {"pmax": 45.0},
    "без_тяги": {"draft": 0.0},
}


def run_scenario(name, hours):
    sim = Sim()
    sim.params.update(SCENARIOS[name])
    sim.plant.reset()
    sim.advance(hours * 3600)
    m = sim.metrics()
    print("Сценарий «%s», %.1f ч модельного времени" % (name, hours))
    print("  выход на цель      :", "%.0f мин" % (m["t_reach"] / 60) if m["t_reach"] else "не вышел")
    print("  максимум подачи    : %.1f °C" % m["max_supply"])
    print("  отклонение от цели (последние 10 мин):", "—" if m["offset"] is None else "%+.1f °C" % m["offset"])
    print("  перерегулирование  :", "—" if m["overshoot"] is None else "%+.1f °C" % m["overshoot"])
    print("  включений насоса   :", m["pump_switch"])
    print("  продувок           :", m["purges"])
    print("  мощность вентилятора: %.0f %% в среднем" % m["fan_avg"])
    print("  время в аварии     : %.0f с" % m["alarm_s"])
    print("  топлива сожжено    : %.2f кг" % m["fuel_used"])


def main():
    global SIM
    ap = argparse.ArgumentParser(description="Эмулятор котла для настройки меню и логики")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--selftest", action="store_true", help="проверить логику без браузера")
    ap.add_argument("--scenario", choices=sorted(SCENARIOS), help="прогнать сценарий и показать метрики")
    ap.add_argument("--hours", type=float, default=3.0)
    args = ap.parse_args()
    if args.selftest:
        sys.exit(run_selftest())
    if args.scenario:
        run_scenario(args.scenario, args.hours)
        return
    SIM = Sim()
    SIM.speed = 5.0
    threading.Thread(target=sim_thread, daemon=True).start()
    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    url = "http://%s:%d" % (args.host, args.port)
    print("Эмулятор котла: %s (остановить: Ctrl+C)" % url)
    if not args.no_browser:
        threading.Timer(0.6, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        SIM.running = False


if __name__ == "__main__":
    main()
