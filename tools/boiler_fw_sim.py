#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Эмулятор ВСЕГО устройства: запускает настоящий Boiler.ino на ПК (Windows, Linux, macOS).

Как это устроено
  * Boiler.ino компилируется вместе с моделью железа (tools/emu) в библиотеку (DLL/so).
    Прошивка не переписывается: работает тот же код, что и на ESP32.
  * Модель железа с микросекундным временем: GPIO, Zero-Cross 100 Гц и симистор вентилятора,
    шина 1-Wire с двумя DS18B20 (поиск ROM, CRC, 750 мс на измерение), MAX6675, I2C и HD44780
    с PCF8574 (инициализация, CGRAM, занятость контроллера), Serial, флеш, события Tuya.
  * Котёл (топка, вода, радиаторы, дым) замыкает обратную связь: датчики видят физику,
    вентилятор и насос влияют на неё.

Запуск
    python boiler_fw_sim.py                 веб-интерфейс http://127.0.0.1:8766
    python boiler_fw_sim.py --selftest      автопроверка прошивки без браузера
    python boiler_fw_sim.py --sketch путь\\к\\Boiler.ino      свой скетч

Нужен Python 3.8+ и компилятор C++: g++ (MSYS2/MinGW, `winget install MSYS2.MSYS2` или w64devkit),
clang++, MSVC (cl) либо, без установки, `pip install ziglang`. Скрипт выберет сам.
"""
import argparse
import collections
import ctypes
import hashlib
import json
import math
import os
import random
import re
import shutil
import subprocess
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import boiler_sim as bs  # физика котла, шрифт и график из первого эмулятора

EMU = os.path.join(HERE, "emu")
BUILD = os.path.join(EMU, "_build")
IS_WIN = os.name == "nt"

PIN = {"up": 32, "down": 33, "enter": 16, "exit": 17, "pair": 14}
PUMP_PIN, BUZZER_PIN, GATE_PIN = 25, 13, 26
DP_NAMES = {101: "Работа наддува", 102: "Температура отопления", 103: "Старт насоса", 104: "Температура подачи",
            105: "Температура обратки", 106: "Температура дыма", 107: "Вентилятор, %", 108: "Насос",
            109: "Авария", 110: "Гистерезис аварии", 111: "Неисправность: подача", 112: "Неисправность: обратка",
            113: "Неисправность: дым", 114: "Нет Zero-Cross", 115: "Режим работы", 116: "Максимум вентилятора, %",
            117: "Растопка: температура, °C", 118: "Растопка: удержание, мин", 119: "Растопка: время, мин",
            120: "Тушение: температура, °C", 121: "Тушение: время, мин"}
EV_BIND, EV_ACTIVATED, EV_CONNECTED, EV_DISCONNECTED, EV_TIME, EV_DP = 1, 2, 3, 4, 5, 6


# ======================================================================
# Сборка библиотеки
# ======================================================================
def find_compilers():
    """Все пригодные компиляторы по порядку предпочтения."""
    res = []
    for n in ("g++", "clang++"):
        p = shutil.which(n)
        if p:
            res.append(([p], "gnu", n))
    # cl годится только из «Developer Command Prompt» (там задана переменная INCLUDE)
    if shutil.which("cl") and os.environ.get("INCLUDE"):
        res.append((["cl"], "msvc", "cl"))
    try:
        import ziglang  # noqa: F401
        res.append(([sys.executable, "-m", "ziglang", "c++"], "gnu", "zig c++"))
    except ImportError:
        pass
    return res


def build_lib(sketch, force=False):
    sketch = os.path.abspath(sketch)
    files = [os.path.join(EMU, "hw.hpp"), os.path.join(EMU, "host.cpp"), sketch]
    stubs = os.path.join(EMU, "stubs")
    files += [os.path.join(stubs, f) for f in sorted(os.listdir(stubs))]
    h = hashlib.sha1()
    for f in files:
        with open(f, "rb") as fh:
            h.update(fh.read())
    ext = ".dll" if IS_WIN else (".dylib" if sys.platform == "darwin" else ".so")
    os.makedirs(BUILD, exist_ok=True)
    out = os.path.join(BUILD, "boiler_fw_%s%s" % (h.hexdigest()[:10], ext))
    if os.path.exists(out) and not force:
        return out
    comps = find_compilers()
    if not comps:
        sys.exit("Не найден компилятор C++. Установите один из вариантов:\n"
                 "  1) pip install ziglang   (проще всего, ничего больше не нужно)\n"
                 "  2) MSYS2 или w64devkit (g++), добавьте в PATH\n"
                 "  3) Visual Studio Build Tools (cl), запускайте из «Developer Command Prompt»")
    gen = os.path.join(BUILD, "unit.cpp")
    with open(gen, "w", encoding="utf-8") as fh:
        fh.write('#define EMU_SKETCH "%s"\n#include "%s"\n' % (sketch.replace("\\", "/"), os.path.join(EMU, "host.cpp").replace("\\", "/")))
    errors = []
    for cc, kind, name in comps:
        if kind == "gnu":
            cmd = cc + ["-std=gnu++17", "-O2", "-shared", "-w", "-Wno-narrowing", "-I", stubs, gen, "-o", out]
            if not IS_WIN:
                # hidden: иначе inline-переменные модели железа становятся общими для всех загруженных копий
                cmd[len(cc):len(cc)] = ["-fPIC", "-fvisibility=hidden"]
            else:
                cmd += ["-static-libgcc", "-static-libstdc++"]
        else:
            cmd = cc + ["/nologo", "/LD", "/EHsc", "/std:c++17", "/utf-8", "/O2", "/w", "/I", stubs, gen, "/Fe:" + out]
        print("Сборка прошивки для ПК (%s)..." % name, flush=True)
        r = subprocess.run(cmd, cwd=BUILD, capture_output=True, text=True, encoding="utf-8", errors="replace")
        if r.returncode == 0 and os.path.exists(out):
            break
        errors.append("--- %s ---\n%s%s" % (name, r.stdout or "", r.stderr or ""))
        print("  не получилось, пробую следующий компилятор" if name != comps[-1][2] else "  не получилось", flush=True)
    else:
        sys.exit("Ошибка компиляции:\n" + "\n".join(errors) +
                 "\n\nПроще всего: pip install ziglang  и запустить снова.")
    for f in os.listdir(BUILD):
        if f.startswith("boiler_fw_") and f.endswith(ext) and os.path.join(BUILD, f) != out and "_inst" not in f:
            try:
                os.remove(os.path.join(BUILD, f))
            except OSError:
                pass
    return out


# ======================================================================
# Обёртка над библиотекой
# ======================================================================
class Fw:
    _n = 0

    def __init__(self, libpath):
        Fw._n += 1
        inst = os.path.join(BUILD, "inst")
        os.makedirs(inst, exist_ok=True)
        base, ext = os.path.splitext(os.path.basename(libpath))
        self.path = os.path.join(inst, "%s_%d_%d%s" % (base, os.getpid(), Fw._n, ext))
        shutil.copyfile(libpath, self.path)
        L = self.L = ctypes.CDLL(self.path)
        c = ctypes
        L.emu_config.argtypes = [c.c_char_p, c.c_double]
        L.emu_run.argtypes = [c.c_uint64]; L.emu_run.restype = c.c_uint64
        L.emu_time_us.restype = c.c_uint64
        L.emu_set_pin.argtypes = [c.c_int, c.c_int]
        L.emu_get_pin.argtypes = [c.c_int]
        L.emu_pin_writes.argtypes = [c.c_int]; L.emu_pin_writes.restype = c.c_uint32
        L.emu_ow_set.argtypes = [c.c_int, c.c_float, c.c_int, c.c_int]
        L.emu_ow_rom.argtypes = [c.c_int, c.c_void_p]
        L.emu_fw_rom.argtypes = [c.c_int, c.c_void_p]
        L.emu_tc_set.argtypes = [c.c_float]
        L.emu_power.argtypes = [c.c_void_p]
        L.emu_lcd.argtypes = [c.c_void_p, c.c_void_p, c.c_void_p]
        L.emu_lcd_violation.restype = c.c_char_p
        L.emu_serial_read.argtypes = [c.c_void_p, c.c_int]
        L.emu_serial_write.argtypes = [c.c_char_p, c.c_int]
        L.emu_tuya_event.argtypes = [c.c_int, c.c_long]
        L.emu_tuya_dp.argtypes = [c.c_int, c.c_int]
        L.emu_dp_value.argtypes = [c.c_int, c.POINTER(c.c_longlong)]
        L.emu_tuya_counts.argtypes = [c.c_int]
        L.emu_var_name.argtypes = [c.c_int]; L.emu_var_name.restype = c.c_char_p
        L.emu_var_value.argtypes = [c.c_int]; L.emu_var_value.restype = c.c_double
        L.emu_stat.argtypes = [c.c_int]; L.emu_stat.restype = c.c_double
        L.emu_kv_key.argtypes = [c.c_int]; L.emu_kv_key.restype = c.c_char_p
        L.emu_kv_get.argtypes = [c.c_char_p, c.c_void_p, c.c_int]
        L.emu_kv_set.argtypes = [c.c_char_p, c.c_char_p, c.c_int]
        self.names = [L.emu_var_name(i).decode() for i in range(L.emu_var_count())]
        self.idx = {n: i for i, n in enumerate(self.names)}
        L.emu_dp_init()

    def cfg(self, k, v):
        self.L.emu_config(k.encode(), float(v))

    def var(self, name):
        return self.L.emu_var_value(self.idx[name])

    def vars(self):
        return {n: self.L.emu_var_value(i) for i, n in enumerate(self.names)}

    def run(self, us):
        return self.L.emu_run(int(us))

    def power(self):
        a = (ctypes.c_double * 5)()
        self.L.emu_power(a)
        return list(a)

    def lcd(self):
        cells = (ctypes.c_uint8 * 32)(); gl = (ctypes.c_uint8 * 64)(); fl = (ctypes.c_int * 8)()
        self.L.emu_lcd(cells, gl, fl)
        return list(cells), [list(gl[i * 8:(i + 1) * 8]) for i in range(8)], list(fl)

    def serial(self):
        buf = ctypes.create_string_buffer(65536)
        n = self.L.emu_serial_read(buf, 65536)
        return buf.raw[:n].decode("utf-8", "replace")

    def say(self, text):
        b = (text + "\n").encode("utf-8")
        self.L.emu_serial_write(b, len(b))

    def rom(self, which, fwside):
        b = (ctypes.c_uint8 * 8)()
        (self.L.emu_fw_rom if fwside else self.L.emu_ow_rom)(which, b)
        return bytes(b)

    def kv_dump(self):
        out = {}
        for i in range(self.L.emu_kv_count()):
            k = self.L.emu_kv_key(i)
            buf = (ctypes.c_uint8 * 256)()
            n = self.L.emu_kv_get(k, buf, 256)
            out[k.decode()] = bytes(buf[:min(n, 256)]).hex()
        return out

    def kv_load(self, d):
        for k, v in d.items():
            b = bytes.fromhex(v)
            self.L.emu_kv_set(k.encode(), b, len(b))

    def dp(self, dpid):
        st = ctypes.c_longlong()
        v = self.L.emu_dp_value(dpid, ctypes.byref(st))
        return v, st.value


L_SIMPLE = ctypes  # для читаемости


# ======================================================================
# Стенд: котёл + прошивка
# ======================================================================
def nominal_conduction(p):
    """Мощность по формуле прошивки (быстрый режим времени): задержка 8500..500 мкс на 1..97 %."""
    if p <= 0:
        return 0.0
    if p >= 98:
        return 1.0
    d = (p - 1) * (500 - 8500) // 96 + 8500
    a = math.pi * d / 10000.0
    return 1 - a / math.pi + math.sin(2 * a) / (2 * math.pi)


DEFAULT_HW = {"cost_pm": 3, "cost_dw": 1, "cost_dr": 1, "i2c_overhead": 120, "zc_period": 10000,
              "min_gate_us": 10, "lcd_addr": 0x27, "lcd_present": 1}


class Sim:
    HIST_STEP = 10.0

    def __init__(self, libpath, flash_file=None):
        self.libpath = libpath
        self.version = "?"
        self.flash_file = flash_file
        self.lock = threading.Lock()
        self.params = dict(bs.DEFAULT_PLANT)
        self.hwcfg = dict(DEFAULT_HW)
        self.faults = {"supply": False, "ret": False, "flue": False, "zc": False, "supply_crc": False,
                       "ow_short": False, "lcd_gone": False, "cloud": True}
        self.plant = bs.Plant(self.params)
        self.kv = {}
        if flash_file and os.path.exists(flash_file):
            try:
                with open(flash_file, encoding="utf-8") as fh:
                    self.kv = json.load(fh)
            except (OSError, ValueError):
                self.kv = {}
        self.speed = 1.0
        self.running = True
        self.serial = collections.deque(maxlen=4000)   # (n, text)
        self.serial_n = 0
        self.fw = None
        self.btn = {k: False for k in PIN}
        self.manual = {"supply": None, "flue": None}   # ручное задание температур (None = считает модель котла)
        self.reset_all(keep_flash=True)

    # --- запуск и перезагрузка -----------------------------------------
    def boot(self):
        old = self.fw
        if old is not None:
            self.kv = old.kv_dump() or self.kv
        self.fw = Fw(self.libpath)
        fw = self.fw
        for k, v in self.hwcfg.items():
            fw.cfg(k, v)
        fw.kv_load(self.kv)
        self.cloud_state = 0
        self.cloud_t = 0.0
        self.last_remove = 0
        self.last_begin = 0
        self._apply_hw()
        self._push_sensors()
        for name, pin in PIN.items():
            fw.L.emu_set_pin(pin, 0 if self.btn[name] else 1)
        fw.L.emu_boot()
        self.sup_idx = 0 if fw.rom(0, False) == fw.rom(0, True) else 1
        self.say("[SIM] Контроллер перезагружен", local=True)
        self.drain()
        self.save_flash()

    def save_flash(self):
        if self.flash_file and self.fw:
            try:
                self.kv = self.fw.kv_dump()
                with open(self.flash_file, "w", encoding="utf-8") as fh:
                    json.dump(self.kv, fh)
            except OSError:
                pass

    def wipe_flash(self):
        self.kv = {}
        if self.flash_file and os.path.exists(self.flash_file):
            try:
                os.remove(self.flash_file)
            except OSError:
                pass

    def reset_all(self, keep_flash=True):
        self.plant.reset()
        self.t = 0.0
        self.hist = collections.deque(maxlen=1440)
        self.next_hist = 0.0
        self.m = {"t_reach": None, "max_supply": 0.0, "pump_switch": 0, "fan_sum": 0.0, "n": 0, "alarm_s": 0.0,
                  "above_s": 0.0, "last_pump": False, "purges": 0, "last_purging": False,
                  "recent": collections.deque(maxlen=60), "miss": 0, "cycles": 0}
        self.fan_eff = 0.0
        self.fan_prev = 0.0
        self.pwr = {"n": 0, "zero": 0, "full": 0, "missed": 0}
        if self.fw is not None and not keep_flash:
            self.wipe_flash()
        if self.fw is not None or True:
            self.serial.clear()
            self.boot()

    def say(self, text, local=False):
        self.serial_n += 1
        self.serial.append((self.serial_n, text + ("\n" if not text.endswith("\n") else "")))

    def drain(self):
        s = self.fw.serial()
        if s:
            self.serial_n += 1
            self.serial.append((self.serial_n, s))

    # --- связь стенда и модели железа -------------------------------------
    def _apply_hw(self):
        f = self.fw
        f.cfg("zc_enabled", 0 if self.faults["zc"] else 1)
        f.cfg("ow_short", 1 if self.faults["ow_short"] else 0)
        f.cfg("tc_open", 1 if self.faults["flue"] else 0)
        f.cfg("lcd_present", 0 if self.faults["lcd_gone"] else self.hwcfg["lcd_present"])

    def _push_sensors(self):
        f, pl = self.fw, self.plant
        if self.manual["supply"] is not None:
            pl.tb = self.manual["supply"]
        if self.manual["flue"] is not None:
            pl.flue = self.manual["flue"]
        sup = getattr(self, "sup_idx", 0)
        ret = 1 - sup
        f.L.emu_ow_set(sup, pl.tb, 0 if self.faults["supply"] else 1, 1 if self.faults["supply_crc"] else 0)
        f.L.emu_ow_set(ret, pl.ts, 0 if self.faults["ret"] else 1, 0)
        f.L.emu_tc_set(pl.flue)

    def loop_cost(self):
        s = self.speed
        return 50 if s <= 2 else 100 if s <= 10 else 400 if s <= 60 else 1500 if s <= 300 else 3000

    def chunk_len(self):
        s = self.speed
        return 0.02 if s <= 5 else 0.1 if s <= 60 else 0.5

    def step(self, span):
        f = self.fw
        self._apply_hw()
        self._push_sensors()
        f.cfg("loop_us", self.loop_cost())
        # события «облака» Tuya
        self.cloud_logic()
        got = f.run(span * 1e6) / 1e6
        pw = f.power()
        pump = bool(f.L.emu_get_pin(PUMP_PIN))
        if self.loop_cost() <= 100 and pw[1] > 0:
            eff = pw[0] / pw[1]
        else:
            eff = nominal_conduction(int(f.var("dimTargetPower"))) if f.var("dimEnabled") else 0.0
        self.pwr["n"] += pw[1]; self.pwr["zero"] += pw[2]; self.pwr["full"] += pw[3]; self.pwr["missed"] += pw[4]
        self.fan_eff = eff
        pl = self.plant
        pl.step(got, eff * 100.0, pump)
        if self.manual["supply"] is not None:
            pl.tb = self.manual["supply"]
        if self.manual["flue"] is not None:
            pl.flue = self.manual["flue"]
        self.t += got
        m = self.m
        sp = self.settings_target
        m["max_supply"] = max(m["max_supply"], pl.tb)
        if m["t_reach"] is None and pl.tb >= sp - 1.0:
            m["t_reach"] = self.t
        if pump != m["last_pump"]:
            m["pump_switch"] += 1; m["last_pump"] = pump
        purging = bool(f.var("isPurging"))
        if purging and not m["last_purging"]:
            m["purges"] += 1
        m["last_purging"] = purging
        m["fan_sum"] += eff * 100.0 * got; m["n"] += got
        if f.var("alarmActive"):
            m["alarm_s"] += got
        if pl.tb > sp + 5:
            m["above_s"] += got
        if self.t >= self.next_hist:
            self.next_hist = self.t + self.HIST_STEP
            m["recent"].append(pl.tb - sp)
            self.hist.append([round(self.t, 1), round(pl.tb, 2), round(pl.ts, 2), round(pl.flue, 1),
                              round(eff * 100.0, 1), 1 if pump else 0, sp, 1 if f.var("alarmActive") else 0,
                              round(f.var("tempSupply"), 2) if f.var("supplySensorOk") else None])
        return got

    @property
    def settings_target(self):
        return int(self.fw.var("targetTemp"))

    def cloud_logic(self):
        f = self.fw
        rem, beg = f.L.emu_tuya_counts(1), f.L.emu_tuya_counts(0)
        if rem != self.last_remove:                 # привязка сброшена: ждём новое сопряжение
            self.last_remove = rem
            f.L.emu_tuya_event(EV_BIND, 0)
            self.cloud_state = 1; self.cloud_t = self.t
        if self.cloud_state == 0 and beg > 0 and self.faults["cloud"] and not f.var("tuyaConnected"):
            self.cloud_state = 1; self.cloud_t = self.t
        if self.cloud_state == 1 and self.faults["cloud"] and self.t - self.cloud_t >= 3.0:
            f.L.emu_tuya_event(EV_ACTIVATED, 0)
            f.L.emu_tuya_event(EV_CONNECTED, 0)
            f.L.emu_tuya_event(EV_TIME, 1767225600)
            self.cloud_state = 2
        if self.cloud_state == 2 and not self.faults["cloud"]:
            f.L.emu_tuya_event(EV_DISCONNECTED, 0)
            self.cloud_state = 0

    def advance(self, secs):
        ch = self.chunk_len()
        done = 0.0
        while secs - done > 2e-6:
            done += max(self.step(min(ch, secs - done)), 1e-6)
        self.drain()
        sv = self.fw.L.emu_tuya_counts(2)
        if sv != getattr(self, "_kvw", 0):
            self._kvw = sv
            self.save_flash()

    def press(self, name, down):
        self.btn[name] = bool(down)
        self.fw.L.emu_set_pin(PIN[name], 0 if down else 1)

    def tap(self, name, hold=0.12, after=0.15):
        self.press(name, True); self.advance(hold); self.press(name, False); self.advance(after)

    def serial_in(self, text):
        self.fw.say(text)

    def metrics(self):
        m = self.m
        sp = self.settings_target
        return {"t_reach": m["t_reach"], "max_supply": m["max_supply"],
                "overshoot": (m["max_supply"] - sp) if m["t_reach"] else None,
                "offset": (sum(m["recent"]) / len(m["recent"])) if len(m["recent"]) >= 30 else None,
                "pump_switch": m["pump_switch"], "purges": m["purges"],
                "fan_avg": (m["fan_sum"] / m["n"]) if m["n"] else 0.0, "alarm_s": m["alarm_s"],
                "above_s": m["above_s"], "fuel_used": self.plant.fuel_used}

    def snapshot(self, hist=True):
        f, pl = self.fw, self.plant
        v = f.vars()
        cells, glyphs, fl = f.lcd()
        dps = []
        for k, name in DP_NAMES.items():
            val, st = f.dp(k)
            dps.append({"id": k, "name": name, "value": val if st >= 0 else None,
                        "age": ((f.L.emu_time_us() - st) / 1e6) if st >= 0 else None})
        n = self.pwr["n"] or 1
        snap = {
            "t": self.t, "speed": self.speed, "fw_ms": f.L.emu_time_us() / 1000.0,
            "lcd": {"cells": [cells[:16], cells[16:]], "glyphs": glyphs, "init": bool(fl[0] and fl[1]),
                    "on": bool(fl[2]), "viol": fl[3], "writes": fl[4], "early": fl[5], "cmds": fl[6],
                    "last": f.L.emu_lcd_violation().decode("utf-8", "replace")},
            "fw": v,
            "true": {"supply": pl.tb, "ret": pl.ts, "flue": pl.flue, "fire": pl.fire, "fuel": pl.fuel},
            "pins": {"pump": f.L.emu_get_pin(PUMP_PIN), "buzzer": f.L.emu_get_pin(BUZZER_PIN),
                     "gate_writes": f.L.emu_pin_writes(GATE_PIN)},
            "fan_eff": self.fan_eff * 100.0,
            "pwr": {"cycles": self.pwr["n"], "missed": self.pwr["missed"], "zero": self.pwr["zero"],
                    "full": self.pwr["full"]},
            "stats": {"resets": f.L.emu_stat(0), "conv": f.L.emu_stat(1), "reads": f.L.emu_stat(2),
                      "tc": f.L.emu_stat(3), "zc": f.L.emu_stat(4), "kvw": f.L.emu_tuya_counts(2),
                      "loop_us": self.loop_cost()},
            "version": self.version, "dps": dps, "manual": self.manual, "params": self.params, "hw": self.hwcfg, "faults": self.faults,
            "metrics": self.metrics(), "cloud": self.cloud_state,
        }
        if hist:
            snap["hist"] = list(self.hist)
        return snap


# ======================================================================
# Веб-интерфейс
# ======================================================================
def build_html():
    old = bs.HTML
    a = old.index("// Шрифт 5x7")
    b = old.index("const $=s=>document.querySelector")
    font_lcd = old[a:b]
    c = old.index("function setup(cv)")
    d = old.index("async function poll()")
    charts = old[c:d]
    return (PAGE_HEAD + "<script>\n" + font_lcd + charts + PAGE_JS + "</script></body></html>")


PAGE_HEAD = r"""<!doctype html><html lang="ru"><head><meta charset="utf-8"><title>Эмулятор устройства: Boiler.ino</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
:root{--bg:#14171c;--card:#1d2229;--ink:#e6e9ee;--mut:#8b95a3;--line:#2c3440;--ok:#3fb950;--warn:#f0883e;--bad:#f85149;--acc:#58a6ff}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:14px/1.4 system-ui,Segoe UI,Arial,sans-serif}
header{padding:12px 20px;border-bottom:1px solid var(--line);display:flex;gap:16px;align-items:baseline;flex-wrap:wrap}
header h1{font-size:18px;margin:0}header span{color:var(--mut)}
main{display:grid;grid-template-columns:470px minmax(0,1fr) 350px;gap:14px;padding:14px;align-items:start}
@media(max-width:1300px){main{grid-template-columns:1fr}}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:14px}
.card h2{font-size:13px;margin:0 0 10px;color:var(--mut);text-transform:uppercase;letter-spacing:.06em;font-weight:600}
#lcdwrap{background:#0b3b1a;border-radius:8px;padding:14px;display:inline-block;box-shadow:inset 0 0 0 3px #08290f}
canvas{display:block}
.btns{display:grid;grid-template-columns:repeat(4,1fr);gap:8px;margin-top:12px}
.btn{background:#2b323c;border:1px solid #3a4452;color:var(--ink);padding:12px 0;border-radius:8px;cursor:pointer;user-select:none;touch-action:none;text-align:center}
.btn.on{background:#3b4656}.btn small{display:block;color:var(--mut);font-size:11px}
.kv{display:grid;grid-template-columns:1fr auto;gap:4px 10px}.kv div:nth-child(odd){color:var(--mut)}
.led{display:inline-block;width:10px;height:10px;border-radius:50%;background:#333;margin-right:6px;vertical-align:middle}
.led.on{background:var(--ok)}.led.bad{background:var(--bad)}.led.warn{background:var(--warn)}
label{display:block;margin:8px 0 2px;color:var(--mut);font-size:12px}
input[type=range]{width:100%}
button.s{background:#2b323c;color:var(--ink);border:1px solid #3a4452;border-radius:6px;padding:5px 10px;cursor:pointer}
button.s.act{background:var(--acc);color:#04121f;border-color:var(--acc)}
.term{font:12px ui-monospace,Consolas,monospace;height:300px;overflow:auto;background:#0f1216;border:1px solid var(--line);border-radius:6px;padding:8px;color:#b6c0cd;white-space:pre-wrap}
.chk{display:flex;gap:8px;align-items:center;margin:5px 0}
.num{width:100%;background:#12161b;color:var(--ink);border:1px solid #3a4452;border-radius:6px;padding:5px}
.cols{display:grid;grid-template-columns:1fr 1fr;gap:10px}.stack{display:grid;gap:14px}
td,th{padding:3px 8px;text-align:left;font-size:13px}table{border-collapse:collapse}
.bad{color:var(--bad)}.okc{color:var(--ok)}
</style></head><body>
<header><h1>Эмулятор устройства</h1><span id="ver" style="color:var(--acc)"></span><span>настоящий Boiler.ino на ПК: 1-Wire, MAX6675, Zero-Cross + симистор, LCD1602 по I2C, Tuya</span><span id="clock"></span></header>
<main>
<div class="stack">
 <div class="card"><h2>Дисплей и кнопки</h2>
  <div id="lcdwrap"><canvas id="lcd"></canvas></div><div id="lcdinfo" style="margin-top:6px;font-size:12px;color:var(--mut)"></div>
  <div class="btns">
   <div class="btn" data-b="up">ВВЕРХ<small>GPIO32</small></div>
   <div class="btn" data-b="down">ВНИЗ<small>GPIO33</small></div>
   <div class="btn" data-b="enter">ВВОД<small>GPIO16</small></div>
   <div class="btn" data-b="exit">ВЫХОД<small>GPIO17</small></div>
  </div>
  <div class="btn" data-b="pair" style="margin-top:8px">Кнопка сопряжения Tuya (держать 3 с)<small>GPIO14</small></div>
  <div style="margin-top:8px;color:var(--mut);font-size:12px">Клавиатура: стрелки вверх/вниз, Enter, Esc. Нажатия идут в виртуальное время: на паузе кнопки не работают, для меню ставьте ×1 или ×5. Дребезг и автоповтор обрабатывает сама прошивка.</div>
 </div>
 <div class="card"><h2>Выходы и датчики</h2><div class="kv" id="kv"></div></div>
 <div class="card"><h2>Модель железа</h2><div class="kv" id="hwkv"></div></div>
</div>
<div class="stack">
 <div class="card"><h2>Графики</h2><canvas id="ch1" style="width:100%;height:240px"></canvas><canvas id="ch2" style="width:100%;height:160px;margin-top:8px"></canvas>
  <div style="color:var(--mut);font-size:12px;margin-top:6px">Сверху: подача, обратка, цель, предел аварии (уставка + 10 °C). Снизу: мощность вентилятора на нагрузке (измерена по импульсам симистора), дым, насос и авария полосами.</div></div>
 <div class="card"><h2>Консоль COM (Serial 115200)</h2><div class="term" id="term"></div>
  <div style="display:flex;gap:6px;margin-top:6px"><input class="num" id="cmd" placeholder="команда: help, status, scan, purge, alarmtest, alarmoff, set 65 45, hyst 8, lcd, pair"><button class="s" id="send">Отправить</button></div></div>
 <div class="card"><h2>Метрики прогона</h2><table id="metrics"></table></div>
</div>
<div class="stack">
 <div class="card"><h2>Время</h2><div style="display:flex;justify-content:space-between"><span>Скорость</span><span id="spd"></span></div>
  <div style="display:flex;gap:6px;flex-wrap:wrap;margin-top:6px" id="speeds"></div>
  <div style="color:var(--mut);font-size:12px;margin-top:6px" id="speednote"></div>
  <div style="display:flex;gap:6px;margin-top:10px;flex-wrap:wrap"><button class="s" id="pause">Пауза</button><button class="s" id="reboot">Перезагрузка МК</button><button class="s" id="reset">Сначала</button><button class="s" id="wipe">Стереть флеш и сначала</button></div></div>
 <div class="card"><h2>Режим работы</h2><div style="display:flex;gap:6px;flex-wrap:wrap">
  <button class="s" data-mode="work">Работа</button><button class="s" data-mode="kindle">Растопка</button><button class="s" data-mode="stop">Тушение</button><button class="s" data-mode="restart">Перезапуск</button><button class="s" data-mode="off">Отключено</button></div>
  <div style="display:flex;gap:6px;flex-wrap:wrap;margin-top:8px"><button class="s" data-fan="off">Вентилятор выкл (засыпка)</button><button class="s" data-fan="on">Вентилятор вкл</button></div>
  <div style="color:var(--mut);font-size:12px;margin-top:6px">То же, что команда COM «mode …», пункт меню «РЕЖИМ» и DP115 из приложения. «Вентилятор выкл» работает только в режиме РАБОТА и сам отключается через 10 минут (команда «fan on|off», пункт меню 6).</div></div>
 <div class="card"><h2>Ограничения вентилятора</h2>
  <div class="kv" style="margin-bottom:8px"><div>Потолок по дыму (при &gt; 130 °C)</div><div id="cap_flue"></div><div>Максимум (пункт меню 5, DP116)</div><div id="cap_max"></div><div>Действует</div><div id="cap_eff"></div></div>
  <label>Максимум вентилятора: <b id="fm_v"></b> %</label><input type="range" id="fm" min="5" max="100" step="1" value="100">
  <div style="color:var(--mut);font-size:12px;margin-top:6px">Ползунок отправляет прошивке команду <code>fanmax N</code>. Потолок по дыму прошивка считает сама: 100 % до 130 °C, 40 % при 150 °C, 5 % от 162 °C. Задайте температуру дыма ползунком «Температуры вручную».</div></div>
 <div class="card"><h2>Неисправности и обстоятельства</h2>
  <label class="chk"><input type="checkbox" data-f="supply"> обрыв DS18B20 подачи</label>
  <label class="chk"><input type="checkbox" data-f="ret"> обрыв DS18B20 обратки</label>
  <label class="chk"><input type="checkbox" data-f="supply_crc"> ошибки CRC у датчика подачи</label>
  <label class="chk"><input type="checkbox" data-f="ow_short"> шина 1-Wire замкнута на землю</label>
  <label class="chk"><input type="checkbox" data-f="flue"> обрыв термопары дыма</label>
  <label class="chk"><input type="checkbox" data-f="zc"> пропал сигнал Zero-Cross</label>
  <label class="chk"><input type="checkbox" data-f="lcd_gone"> дисплей отключён от I2C</label>
  <label class="chk"><input type="checkbox" data-f="cloud"> облако Tuya доступно</label></div>
 <div class="card"><h2>Облако Tuya (DP)</h2><table id="dps"></table>
  <div class="cols" style="margin-top:8px"><div><label>DP</label><select class="num" id="dp_id"><option value="101">101 работа наддува</option><option value="102" selected>102 температура отопления</option><option value="103">103 старт насоса</option><option value="115">115 режим (0..4)</option><option value="116">116 максимум вентилятора</option><option value="110">110 гистерезис</option><option value="117">117 растопка: температура</option><option value="118">118 растопка: удержание, мин</option><option value="119">119 растопка: время, мин</option><option value="120">120 тушение: температура</option><option value="121">121 тушение: время, мин</option></select></div><div><label>Значение</label><input class="num" id="dp_v" type="number" value="70"></div></div>
  <button class="s" id="dp_send" style="margin-top:8px">Отправить в прошивку</button></div>
 <div class="card"><h2>Температуры вручную</h2>
  <label class="chk"><input type="checkbox" id="m_supply_on"> котёл (подача): <b id="m_supply_v"></b> °C</label>
  <input type="range" id="m_supply" min="0" max="110" step="0.5" value="60">
  <label class="chk"><input type="checkbox" id="m_flue_on"> дымовые газы: <b id="m_flue_v"></b> °C</label>
  <input type="range" id="m_flue" min="-20" max="400" step="1" value="120">
  <div style="color:var(--mut);font-size:12px;margin-top:6px">Пока галочка стоит, температура удерживается на заданном значении, модель котла её не меняет. Снимите галочку, и физика продолжит с этой точки.</div></div>
 <div class="card"><h2>Котёл и дом</h2><div id="plant"></div>
  <div style="display:flex;gap:6px;margin-top:10px;flex-wrap:wrap"><button class="s" data-fuel="5">+5 кг топлива</button><button class="s" data-fuel="-100">Топливо кончилось</button></div></div>
 <div class="card"><h2>Параметры железа</h2>
  <label>Стоимость pinMode, мкс: <b id="h_cost_pm"></b></label><input type="range" data-h="cost_pm" min="0" max="60" step="1">
  <label>Накладные расходы I2C-транзакции, мкс: <b id="h_i2c_overhead"></b></label><input type="range" data-h="i2c_overhead" min="0" max="800" step="10">
  <label>Мин. ширина импульса на симистор, мкс: <b id="h_min_gate_us"></b></label><input type="range" data-h="min_gate_us" min="1" max="60" step="1">
  <div class="cols"><div><label>Сеть</label><select class="num" data-hs="zc_period"><option value="10000">50 Гц</option><option value="8333">60 Гц</option></select></div>
  <div><label>Адрес LCD (после перезагрузки)</label><select class="num" data-hs="lcd_addr"><option value="39">0x27</option><option value="63">0x3F</option></select></div></div>
  <div style="color:var(--mut);font-size:12px;margin-top:6px">Эти параметры показывают запас прошивки по таймингам: например, при pinMode 30 мкс чтение 1-Wire перестаёт работать.</div></div>
</div>
</main>
"""

PAGE_JS = r"""
const $=s=>document.querySelector(s);let state=null;
async function api(p,b){const r=await fetch(p,b?{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(b)}:{});return r.json();}
function fmt(t){t=Math.round(t);const h=Math.floor(t/3600),m=Math.floor(t%3600/60),s=t%60;return h+':'+String(m).padStart(2,'0')+':'+String(s).padStart(2,'0')}
function led(on,cls){return '<span class="led '+(on?(cls||'on'):'')+'"></span>'}
const speeds=[1,5,30,120,600];
$('#speeds').innerHTML=speeds.map(s=>'<button class="s" data-sp="'+s+'">×'+s+'</button>').join('');
document.addEventListener('click',e=>{const t=e.target;
 if(t.dataset.sp)api('/api/param',{speed:+t.dataset.sp});
 if(t.dataset.mode)api('/api/serial_in',{text:'mode '+t.dataset.mode});
 if(t.dataset.fan)api('/api/serial_in',{text:'fan '+t.dataset.fan});
 if(t.dataset.fuel)api('/api/fuel',{kg:+t.dataset.fuel});});
$('#pause').onclick=()=>api('/api/param',{speed:0});
$('#reboot').onclick=()=>api('/api/reboot',{});
$('#reset').onclick=()=>api('/api/reset',{});
$('#wipe').onclick=()=>api('/api/reset',{wipe:1});
document.querySelectorAll('[data-f]').forEach(el=>el.onchange=()=>api('/api/fault',{name:el.dataset.f,value:el.checked}));
document.querySelectorAll('[data-h]').forEach(el=>el.oninput=()=>api('/api/hw',{[el.dataset.h]:+el.value}));
document.querySelectorAll('[data-hs]').forEach(el=>el.onchange=()=>api('/api/hw',{[el.dataset.hs]:+el.value}));
$('#send').onclick=()=>{const v=$('#cmd').value;if(v){api('/api/serial_in',{text:v});$('#cmd').value=''}};
$('#cmd').addEventListener('keydown',e=>{e.stopPropagation();if(e.key==='Enter')$('#send').click()});
$('#dp_send').onclick=()=>api('/api/dp',{id:+$('#dp_id').value,value:+$('#dp_v').value});
for(const n of ['supply','flue']){const on=$('#m_'+n+'_on'),sl=$('#m_'+n);
 const send=()=>{$('#m_'+n+'_v').textContent=sl.value;api('/api/manual',{name:n,value:on.checked?+sl.value:null})};
 on.onchange=send;sl.oninput=()=>{if(on.checked)send();else $('#m_'+n+'_v').textContent=sl.value};$('#m_'+n+'_v').textContent=sl.value;}
$('#fm').oninput=()=>{$('#fm_v').textContent=$('#fm').value;api('/api/serial_in',{text:'fanmax '+$('#fm').value})};
const keymap={ArrowUp:'up',ArrowDown:'down',Enter:'enter',Escape:'exit'};
function press(b,d){api('/api/btn',{btn:b,down:d});document.querySelector('[data-b='+b+']').classList.toggle('on',d);}
document.querySelectorAll('.btn').forEach(el=>{const b=el.dataset.b;
 el.addEventListener('pointerdown',e=>{e.preventDefault();press(b,true)});
 ['pointerup','pointerleave','pointercancel'].forEach(ev=>el.addEventListener(ev,()=>{if(el.classList.contains('on'))press(b,false)}));});
addEventListener('keydown',e=>{if(['INPUT','SELECT','TEXTAREA'].includes(e.target.tagName))return;const b=keymap[e.key];if(b&&!e.repeat){e.preventDefault();press(b,true)}});
addEventListener('keyup',e=>{const b=keymap[e.key];if(b){e.preventDefault();press(b,false)}});
const PL=[['ambient','Температура в котельной, °C',-20,35,1],['room','Температура в доме, °C',10,28,1],['load_kw','Отдача радиаторов при 70 °C, кВт',0,40,0.5],['draft','Горение без вентилятора, доля',0,0.5,0.01],['pmax','Мощность топки, кВт',5,60,1],['vol_boiler','Вода в котле, л',30,500,5],['vol_system','Вода в системе, л',30,2000,10],['pump_flow','Расход насоса, кг/с',0.05,1,0.01]];
$('#plant').innerHTML=PL.map(p=>'<label>'+p[1]+': <b id="v_'+p[0]+'"></b></label><input type="range" data-p="'+p[0]+'" min="'+p[2]+'" max="'+p[3]+'" step="'+p[4]+'">').join('');
document.querySelectorAll('[data-p]').forEach(el=>el.oninput=()=>api('/api/param',{[el.dataset.p]:+el.value}));
function lcdDraw(s){const L=s.lcd;const snap={cells:L.cells,glyphs:L.glyphs};
 const cv=$('#lcd');drawLcd(cv,snap,3,L.init&&L.on?'#7fd13b':'#3f6a25');
 $('#lcdinfo').innerHTML=(L.init?(L.on?'контроллер HD44780 инициализирован':'дисплей выключен'):'<span class="bad">контроллер не инициализирован (дисплей не найден или сбой инициализации)</span>')+' · записей '+L.writes+', команд '+L.cmds+(L.viol?' · <span class="bad">нарушений времени занятости: '+L.viol+' ('+L.last+')</span>':' · нарушений времени нет');}
function render(s){
 state=s;lcdDraw(s);$('#ver').textContent='Version '+s.version;document.title='Эмулятор устройства, Version '+s.version;
 $('#clock').textContent='время модели '+fmt(s.t)+(s.speed?'  ×'+s.speed:'  пауза');
 $('#spd').textContent=s.speed?'×'+s.speed:'пауза';
 document.querySelectorAll('[data-sp]').forEach(b=>b.classList.toggle('act',+b.dataset.sp===s.speed));
 $('#speednote').textContent=s.stats.loop_us>100?'Быстрый режим: проход loop() условно '+s.stats.loop_us+' мкс, мощность вентилятора берётся по формуле прошивки. Для проверки тайминга ставьте ×1 или ×5.':'Точный режим: мощность вентилятора измеряется по импульсам симистора.';
 const v=s.fw,t=s.true,f=s.fan_eff;
 const tc=(x,ok)=>ok?x.toFixed(2)+' °C':'нет данных';
 $('#kv').innerHTML=[
  ['Подача (прошивка / вода)',tc(v.tempSupply,v.supplySensorOk)+' / '+t.supply.toFixed(2)],
  ['Обратка (прошивка / вода)',tc(v.tempReturn,v.returnSensorOk)+' / '+t.ret.toFixed(2)],
  ['Дым (прошивка / газ)',tc(v.tempFlue,v.flueSensorOk)+' / '+t.flue.toFixed(0)],
  ['Вентилятор: команда / на нагрузке',v.currentFanPower+' % / '+f.toFixed(0)+' %'+(v.isPurging?' (продувка)':'')],
  ['Насос (GPIO25)',led(s.pins.pump)+(s.pins.pump?'включён':'выключен')],
  ['Зуммер (GPIO13)',led(s.pins.buzzer,'warn')+(s.pins.buzzer?'звучит':'тихо')],
  ['Авария',led(v.alarmActive,'bad')+(v.alarmActive?(v.testAlarmForced?'тестовая':v.overheatLatched?'перегрев':v.zcFault?'нет Zero-Cross':'датчик'):'нет')],
  ['Неисправности',['подача','обратка','дым'].map((n,i)=>[v.faultSupply,v.faultReturn,v.faultFlue][i]?'<span class="bad">'+n+'</span>':n).join(' · ')],
  ['Режим работы',['РАБОТА','РАСТОПКА','ТУШЕНИЕ','ПЕРЕЗАПУСК','ОТКЛЮЧЕНО'][v.boilerMode]+(v.supervision?', контрольный режим':'')+(v.fanUserOff?', вентилятор выключен вручную':'')+(v.burnedOut?', ГАШЕНИЕ':'')+(v.kindleFailed?', РАСТОПКА НЕ УДАЛАСЬ':'')],
  ['ПИД: интегральная часть',v.pidI.toFixed(1)+' %'],
  ['Меню (uiMode / пункт)',v.uiMode+' / '+(v.uiItem+1)],
  ['Tuya',v.tuyaConnected?'подключено':(v.tuyaInitialized?'нет связи':'не запущено')],
  ['Уставки',v.targetTemp+' / '+v.pumpStartTemp+' / '+v.alarmHysteresis+' / макс. вент. '+v.fanMax+' %'],
  ['Потолок вентилятора: дым / максимум',v.flueFanCap+' % / '+v.fanMax+' %'],
  ['Горение / топливо',(t.fire*100).toFixed(0)+' % / '+t.fuel.toFixed(1)+' кг']
 ].map(r=>'<div>'+r[0]+'</div><div>'+r[1]+'</div>').join('');
 const P=s.pwr,miss=P.cycles?(100*P.missed/P.cycles):0;
 $('#hwkv').innerHTML=[['Время прошивки (millis)',(s.fw_ms/1000).toFixed(1)+' с'],['1-Wire: сбросов / измерений / чтений',s.stats.resets+' / '+s.stats.conv+' / '+s.stats.reads],['MAX6675: чтений',s.stats.tc],['Zero-Cross: импульсов',s.stats.zc],
  ['Полупериодов: всего / без открытия / полных',P.cycles+' / '+P.zero+' / '+P.full],['Пропущено импульсов симистора',(P.missed)+' ('+miss.toFixed(1)+' %)'],['Записей во флеш',s.stats.kvw]].map(r=>'<div>'+r[0]+'</div><div>'+r[1]+'</div>').join('');
 $('#dps').innerHTML='<tr><th>DP</th><th>Параметр</th><th>Значение</th><th>Давность</th></tr>'+s.dps.map(d=>'<tr><td>'+d.id+'</td><td>'+d.name+'</td><td>'+(d.value===null?'—':d.value)+'</td><td>'+(d.age===null?'—':d.age.toFixed(0)+' с')+'</td></tr>').join('');
 const M=s.metrics;
 $('#metrics').innerHTML=[['Выход на цель (−1 °C)',M.t_reach===null?'ещё нет':fmt(M.t_reach)],['Максимум подачи',M.max_supply.toFixed(1)+' °C'],['Перерегулирование',M.overshoot===null?'—':(M.overshoot>=0?'+':'')+M.overshoot.toFixed(1)+' °C'],['Отклонение от цели за 10 мин',M.offset===null?'—':(M.offset>=0?'+':'')+M.offset.toFixed(1)+' °C'],['Включений насоса',M.pump_switch],['Продувок',M.purges],['Средняя мощность вентилятора',M.fan_avg.toFixed(0)+' %'],['Время в аварии',fmt(M.alarm_s)],['Сожжено топлива',M.fuel_used.toFixed(2)+' кг']].map(r=>'<tr><th>'+r[0]+'</th><td>'+r[1]+'</td></tr>').join('');
 document.querySelectorAll('[data-f]').forEach(el=>el.checked=!!s.faults[el.dataset.f]);
 for(const p of PL){$('#v_'+p[0]).textContent=s.params[p[0]];const el=document.querySelector('[data-p='+p[0]+']');if(document.activeElement!==el)el.value=s.params[p[0]];}
 for(const k of ['cost_pm','i2c_overhead','min_gate_us']){$('#h_'+k).textContent=s.hw[k];const el=document.querySelector('[data-h='+k+']');if(document.activeElement!==el)el.value=s.hw[k];}
 for(const k of ['zc_period','lcd_addr']){const el=document.querySelector('[data-hs='+k+']');if(document.activeElement!==el)el.value=s.hw[k];}
 for(const n of ['supply','flue']){const on=$('#m_'+n+'_on');if(document.activeElement!==on&&document.activeElement!==$('#m_'+n)){on.checked=s.manual[n]!==null;if(s.manual[n]!==null){$('#m_'+n).value=s.manual[n];$('#m_'+n+'_v').textContent=s.manual[n];}}}
 $('#cap_flue').textContent=v.flueFanCap+' %';$('#cap_max').textContent=v.fanMax+' %';$('#cap_eff').textContent=Math.min(v.flueFanCap,v.fanMax)+' %'+(v.flueFanCap<100?' (ограничено дымом)':v.fanMax<100?' (ограничено максимумом)':'');
 if(document.activeElement!==$('#fm')){$('#fm').value=v.fanMax;$('#fm_v').textContent=v.fanMax;}
 if(s.hist)drawCharts(s);
}
let serNext=0;
async function pollSerial(){try{const r=await api('/api/serial?from='+serNext);serNext=r.next;if(r.reset)$('#term').textContent='';if(r.text){const t=$('#term');const st=t.scrollTop+t.clientHeight>=t.scrollHeight-20;t.textContent+=r.text;if(t.textContent.length>60000)t.textContent=t.textContent.slice(-40000);if(st)t.scrollTop=t.scrollHeight;}}catch(e){}setTimeout(pollSerial,400)}
async function poll(){try{render(await api('/api/state'))}catch(e){}setTimeout(poll,300)}
poll();pollSerial();
"""


SIM = None
HTML_PAGE = None


def sim_thread():
    last = time.monotonic()
    while SIM.running:
        time.sleep(0.04)
        now = time.monotonic()
        real = min(now - last, 0.25)
        last = now
        with SIM.lock:
            if SIM.speed > 0:
                SIM.advance(real * SIM.speed)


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
            return self._send(200, HTML_PAGE, "text/html; charset=utf-8")
        with SIM.lock:
            if self.path.startswith("/api/state"):
                return self._send(200, json.dumps(SIM.snapshot()))
            if self.path.startswith("/api/serial"):
                try:
                    frm = int(self.path.split("from=")[1])
                except (IndexError, ValueError):
                    frm = 0
                items = [x for x in SIM.serial if x[0] > frm]
                reset = bool(SIM.serial) and frm > SIM.serial[-1][0]
                if reset:
                    items = list(SIM.serial)
                nxt = SIM.serial[-1][0] if SIM.serial else 0
                return self._send(200, json.dumps({"next": nxt, "reset": reset, "text": "".join(x[1] for x in items)}))
        self._send(404, "{}")

    def do_POST(self):
        n = int(self.headers.get("Content-Length", "0") or 0)
        try:
            body = json.loads(self.rfile.read(n) or b"{}")
        except ValueError:
            body = {}
        with SIM.lock:
            p = self.path
            if p == "/api/btn":
                if body.get("btn") in PIN:
                    SIM.press(body["btn"], body.get("down"))
            elif p == "/api/param":
                for k, v in body.items():
                    if k == "speed":
                        SIM.speed = float(v)
                    elif k in SIM.params:
                        SIM.params[k] = float(v)
            elif p == "/api/fault":
                if body.get("name") in SIM.faults:
                    SIM.faults[body["name"]] = bool(body.get("value"))
            elif p == "/api/hw":
                for k, v in body.items():
                    if k in SIM.hwcfg:
                        SIM.hwcfg[k] = int(v)
                        if k not in ("lcd_addr", "lcd_present"):
                            SIM.fw.cfg(k, int(v))
            elif p == "/api/manual":
                if body.get("name") in SIM.manual:
                    v = body.get("value")
                    SIM.manual[body["name"]] = None if v is None else float(v)
            elif p == "/api/fuel":
                SIM.plant.fuel = max(0.0, SIM.plant.fuel + float(body.get("kg", 0)))
                if body.get("kg", 0) > 0 and SIM.plant.fire < 0.2:
                    SIM.plant.fire = 0.2
            elif p == "/api/serial_in":
                SIM.serial_in(str(body.get("text", "")))
            elif p == "/api/dp":
                SIM.fw.L.emu_tuya_dp(int(body["id"]), int(body["value"]))
            elif p == "/api/reboot":
                SIM.boot()
            elif p == "/api/reset":
                SIM.reset_all(keep_flash=not body.get("wipe"))
            return self._send(200, json.dumps({"ok": True}))


# ======================================================================
# Самопроверка прошивки
# ======================================================================
def norm(s):
    """Буквы, которые на дисплее печатаются латинскими, приводим к латинице."""
    return "".join(bs.LOOKALIKE.get(ord(ch), ch) for ch in s)


def lcd_text(snap):
    """Расшифровка экрана: нарисованные буквы узнаются по картинке в CGRAM."""
    inv = {tuple(v): chr(k) for k, v in bs.LCD_GLYPHS.items()}
    rows = []
    for r in range(2):
        s = ""
        for code in snap["lcd"]["cells"][r]:
            if code < 8:
                g = tuple(x & 0x1F for x in snap["lcd"]["glyphs"][code])
                s += inv.get(g, "?")
            else:
                s += chr(code)
        rows.append(s)
    return rows


def run_selftest(sketch):
    lib = build_lib(sketch)
    ok_all = True

    def check(cond, text):
        nonlocal ok_all
        print(("  OK   " if cond else "  FAIL ") + text, flush=True)
        ok_all = ok_all and bool(cond)

    def fresh():
        s = Sim(lib, None)
        s.serial_in("mode work")      # после включения котёл ОТКЛЮЧЕН: для проверок включаем РАБОТУ
        return s

    print("Проверка настоящей прошивки на модели железа")
    s = Sim(lib, None)
    s.advance(0.5)
    log = "".join(x[1] for x in s.serial)
    check("Version " + sketch_version(sketch) in log, "версия в загрузочном сообщении: Version %s" % sketch_version(sketch))
    check("[LCD] Дисплей 1602 найден" in log, "дисплей найден на I2C 0x27, контроллер инициализирован: %s" % (s.fw.lcd()[2][:3],))
    check("Найдено DS18B20 с валидным CRC: 2" in log, "поиск 1-Wire нашёл оба DS18B20")
    check("[KV] Сохранённых уставок нет" in log, "флеш пуст: значения по умолчанию")
    s.advance(4)
    check(s.fw.var("boilerMode") == 4 and s.fw.var("currentFanPower") == 0, "после включения режим ОТКЛЮЧЕНО, вентилятор стоит, ждёт выбора режима")
    t0, t1 = lcd_text(s.snapshot(False))
    check(norm("ОТКЛЮЧЕНО") in norm(t1), "главный экран при включении: «%s» / «%s»" % (t0, t1))
    s.serial_in("mode work"); s.advance(2)
    v = s.fw.vars()
    check(abs(v["tempSupply"] - s.plant.tb) < 0.2 and v["supplySensorOk"], "температура подачи читается: %.3f (вода %.3f)" % (v["tempSupply"], s.plant.tb))
    check(abs(v["tempReturn"] - s.plant.ts) < 0.2 and v["returnSensorOk"], "температура обратки читается: %.3f" % v["tempReturn"])
    check(v["flueSensorOk"] and v["tempFlue"] > 0, "термопара MAX6675 читается: %.2f" % v["tempFlue"])
    snap = s.snapshot(False)
    t0, t1 = lcd_text(snap)
    check(t0.startswith("65C") and "C" in t0[6:12] and t0.rstrip().endswith("%") and norm(t1).startswith(norm("РАБОТА")) and t1.rstrip().endswith("C"), "главный экран: «%s» / «%s»" % (t0, t1))
    check(re.fullmatch(r"65C {3}\d\d\.\d C {0,3}\d{1,3}%", t0.rstrip()) is not None and re.search(r"\d{2,3}C$", t1.rstrip()) is not None, "формат главного экрана: «%s» / «%s»" % (t0, t1))
    check(snap["lcd"]["viol"] == 0, "контроллер дисплея ни разу не был занят при записи")
    # вентилятор и симистор
    s.advance(20)
    snap = s.snapshot(False)
    v = s.fw.vars()
    check(v["currentFanPower"] == 100 and snap["fan_eff"] > 90, "холодный котёл: вентилятор 100 %%, на нагрузке %.0f %%" % snap["fan_eff"])
    # мощность в середине диапазона: ставим подачу на 5 градусов ниже цели
    s.plant.tb = s.settings_target - 5.0
    s.pwr = {"n": 0, "zero": 0, "full": 0, "missed": 0}
    for _ in range(40):
        s.plant.tb = s.settings_target - 5.0
        s.advance(0.5)
    v = s.fw.vars()
    exp = nominal_conduction(int(v["dimTargetPower"])) * 100
    miss = 100.0 * s.pwr["missed"] / max(1, s.pwr["n"])
    check(38 <= v["currentFanPower"] <= 52, "ошибка 5 °C: ПИД даёт около 40–50 %%: %d %%" % v["currentFanPower"])
    check(abs(s.fan_eff * 100 - exp) < 12, "мощность на нагрузке %.0f %% (по формуле %.0f %%)" % (s.fan_eff * 100, exp))
    print("       пропущено импульсов симистора: %.1f %% полупериодов (блокирующее чтение 1-Wire)" % miss)
    check(miss < 15, "пропусков импульсов симистора меньше 15 %%")
    # меню по кнопкам
    s = fresh(); s.advance(5)
    s.tap("enter"); check(s.fw.var("uiMode") == 1, "ВВОД открывает меню")
    s.tap("enter"); check(s.fw.var("uiMode") == 2, "ВВОД на пункте 1 включает изменение")
    for _ in range(3):
        s.tap("up")
    s.tap("enter")
    check(s.fw.var("targetTemp") == 68, "цель стала 68 после 3 нажатий ВВЕРХ и ВВОД")
    s.tap("exit"); check(s.fw.var("uiMode") == 0, "ВЫХОД возвращает на главный экран")
    s.advance(3)
    check(s.fw.L.emu_tuya_counts(2) >= 1, "уставки записаны во флеш через 2 с")
    s.boot()
    s.advance(1)
    log = "".join(x[1] for x in s.serial)
    check(s.fw.var("targetTemp") == 68 and "[KV] Уставки прочитаны" in log, "после перезагрузки цель 68 восстановлена из флеш")
    s.tap("enter"); s.tap("enter")
    s.press("up", True); s.advance(1.7); s.press("up", False); s.advance(0.2)
    check(s.fw.var("uiEditVal") > 68 + 3, "автоповтор ВВЕРХ при удержании: значение %d" % s.fw.var("uiEditVal"))
    s.tap("exit"); s.tap("exit")
    s.tap("enter"); s.advance(31)
    check(s.fw.var("uiMode") == 0, "меню само уходит на главный экран через 30 с")
    # неисправности
    s = fresh(); s.advance(8)
    s.faults["supply"] = True
    s.advance(6)
    v = s.fw.vars()
    check(v["faultSupply"] and v["alarmActive"] and s.fw.L.emu_get_pin(PUMP_PIN) and v["currentFanPower"] == 0,
          "обрыв датчика подачи: авария, насос включён, вентилятор 0")
    t0, t1 = lcd_text(s.snapshot(False))
    check(norm("АВАРИЯ") in norm(t0) and norm("ДАТЧИК ПОДАЧИ") in norm(t1), "экран аварии: «%s» / «%s»" % (t0, t1))
    s.faults["supply"] = False
    s.advance(8)
    check(not s.fw.var("faultSupply") and not s.fw.var("alarmActive"), "датчик вернулся: авария снята")
    s.faults["supply_crc"] = True
    s.advance(6)
    check(s.fw.var("faultSupply"), "ошибки CRC у датчика подачи дают неисправность")
    s.faults["supply_crc"] = False
    s.advance(8)
    s.faults["ret"] = True
    s.advance(6)
    check(s.fw.var("faultReturn") and not s.fw.var("alarmActive") and s.fw.var("currentFanPower") > 0, "обрыв датчика обратки: неисправность отмечена, котёл продолжает работать")
    s.faults["ret"] = False
    s.advance(8)
    s.faults["flue"] = True
    s.advance(6)
    check(s.fw.var("faultFlue") and not s.fw.var("alarmActive") and s.fw.var("currentFanPower") > 0,
          "обрыв термопары дыма: неисправность отмечена, но котёл продолжает работать по подаче")
    s.faults["flue"] = False
    s.advance(8)
    check(not s.fw.var("faultFlue"), "после восстановления термопары неисправность снята")
    s.faults["zc"] = True
    s.advance(3.5)
    check(s.fw.var("zcFault") and s.fw.var("currentFanPower") == 0 and s.fw.var("alarmActive"), "потеря Zero-Cross: вентилятор выключен, авария")
    s.faults["zc"] = False
    s.advance(0.5)
    check(s.fw.var("zcFault"), "Zero-Cross вернулся, но блокировка держится до 1 с")
    s.advance(2.5)
    check(not s.fw.var("zcFault"), "блокировка снята после 1 с стабильного сигнала")
    s.faults["ow_short"] = True
    s.advance(6)
    check(s.fw.var("faultSupply") and s.fw.var("faultReturn"), "замыкание шины 1-Wire на землю: обе неисправности")
    s.faults["ow_short"] = False
    # перегрев
    s = fresh(); s.advance(8)
    s.plant.tb = 90.0
    s.advance(5)
    check(s.fw.var("overheatLatched") and s.fw.var("currentFanPower") == 0, "перегрев (подача 90 °C при уставке 65): защёлка, вентилятор выключен")
    s.plant.tb = 70.0; s.plant.fire = 0; s.plant.fuel = 0
    s.advance(5)
    check(s.fw.var("overheatLatched"), "при 70 °C авария держится (предел 75, сброс при ≤ 67)")
    s.plant.tb = 66.0
    s.advance(6)
    check(not s.fw.var("overheatLatched"), "при 66 °C авария снята")
    s.plant.fire = 0; s.plant.fuel = 0
    s.plant.tb = 74.0; s.advance(5)
    check(not s.fw.var("overheatLatched"), "74 °C при уставке 65 ещё не авария")
    s.plant.tb = 75.5; s.advance(5)
    check(s.fw.var("overheatLatched"), "уставка + 10 °C (75 °C): авария")
    s.plant.tb = 60.0; s.advance(6)
    s.serial_in("set 85 45"); s.advance(1)
    s.plant.tb = 94.0; s.advance(5)
    check(not s.fw.var("overheatLatched"), "уставка 85: 94 °C ещё не авария (предел 95)")
    s.plant.tb = 99.5; s.advance(5)
    check(s.fw.var("overheatLatched"), "выше 99 °C: авария")
    # Tuya и COM
    s = fresh(); s.advance(8)
    check(s.fw.var("tuyaConnected"), "облако Tuya подключилось после сопряжения")
    check(s.fw.dp(104)[1] >= 0 and s.fw.dp(102)[0] == 65, "телеметрия ушла: DP102 = %d" % s.fw.dp(102)[0])
    s.fw.L.emu_tuya_dp(102, 72)
    s.advance(1)
    check(s.fw.var("targetTemp") == 72, "цель изменена из приложения: 72")
    s.fw.L.emu_tuya_dp(110, 99)
    s.advance(0.5)
    check(s.fw.var("alarmHysteresis") == 20, "гистерезис из приложения ограничен до 20")
    s.serial_in("alarmtest"); s.advance(1)
    check(s.fw.var("alarmActive") and s.fw.var("testAlarmForced") is not None, "команда alarmtest включает аварию")
    s.serial_in("alarmoff"); s.advance(3)
    check(not s.fw.var("alarmActive"), "команда alarmoff снимает аварию")
    s.serial_in("status"); s.advance(0.5)
    check("[DBG] supply=" in "".join(x[1] for x in s.serial), "команда status отвечает")
    s.serial_in("pair"); s.advance(5)
    log = "".join(x[1] for x in s.serial)
    check("Сброс привязки" in log and s.fw.var("tuyaConnected"), "pair: сброс привязки и повторное подключение")
    s.faults["lcd_gone"] = False
    # ограничение вентилятора
    s = fresh(); s.advance(6)
    s.serial_in("fanmax 60"); s.advance(3)
    v = s.fw.vars()
    check(v["fanMax"] == 60 and v["currentFanPower"] == 60, "fanmax 60: холодный котёл, вентилятор ограничен 60 %%, команда %d %%" % v["currentFanPower"])
    check(abs(s.fan_eff * 100 - nominal_conduction(60) * 100) < 12, "на нагрузке %.0f %% (по формуле %.0f %%)" % (s.fan_eff * 100, nominal_conduction(60) * 100))
    s.serial_in("fanmax 1"); s.advance(1)
    check(s.fw.var("fanMax") == 5, "значение ниже 5 поднимается до 5")
    s.advance(3)
    check(s.fw.var("currentFanPower") == 5, "максимум 5 %%: вентилятор %d %%" % s.fw.var("currentFanPower"))
    s.serial_in("fanmax 10"); s.advance(3)
    check(s.fw.var("fanMax") == 10 and s.fw.var("currentFanPower") == 10, "максимум 10 %%")
    s.fw.L.emu_tuya_dp(116, 80); s.advance(3)
    check(s.fw.var("fanMax") == 80 and s.fw.var("currentFanPower") == 80, "из приложения (DP116): максимум 80 %%")
    s.serial_in("mode kindle"); s.advance(3)
    check(s.fw.var("currentFanPower") == 50, "растопка 50 %% не выше максимума 80 %%")
    s.serial_in("fanmax 40"); s.advance(3)
    check(s.fw.var("currentFanPower") == 40, "растопка ограничена максимумом 40 %%")
    s.serial_in("mode work"); s.advance(3)
    s.plant.tb = s.settings_target - 5.0; s.advance(3)
    check(s.fw.var("currentFanPower") <= 40, "в работе при ошибке 5 °C вентилятор не выше 40 %%: %d" % s.fw.var("currentFanPower"))
    s.advance(3); s.boot(); s.advance(2)
    check(s.fw.var("fanMax") == 40, "ограничение вентилятора сохранено во флеш")
    s = fresh(); s.advance(6)
    s.tap("enter")
    for _ in range(4):
        s.tap("down")
    check(s.fw.var("uiItem") == 4, "меню: пункт 5 МАКС ВЕНТ")
    s.tap("enter")
    for _ in range(10):
        s.tap("down")
    s.tap("enter")
    check(s.fw.var("fanMax") == 90, "меню: максимум вентилятора уменьшен до 90 %%")
    t0, t1 = lcd_text(s.snapshot(False))
    check("90" in t1, "экран меню: «%s» / «%s»" % (t0, t1))
    # ограничение по температуре дыма
    s = fresh(); s.advance(8)
    s.manual["flue"] = 200.0
    s.advance(6)
    v = s.fw.vars()
    check(v["flueFanCap"] == 5 and v["currentFanPower"] == 5, "дым 200 °C: потолок вентилятора сразу падает до минимума 5 %%, команда %d %%" % v["currentFanPower"])
    s.manual["flue"] = 145.0
    s.advance(60)
    check(abs(s.fw.var("flueFanCap") - 55) <= 3 and s.fw.var("currentFanPower") == s.fw.var("flueFanCap"), "дым 145 °C: потолок %d %% (по характеристике 55 %%)" % s.fw.var("flueFanCap"))
    s.manual["flue"] = 150.0
    s.advance(10)
    check(s.fw.var("flueFanCap") <= 40, "дым 150 °C: потолок не выше 40 %%")
    s.manual["flue"] = 120.0
    s.advance(20)
    check(5 < s.fw.var("flueFanCap") < 100, "дым 120 °C: потолок возвращается постепенно (%d %%)" % s.fw.var("flueFanCap"))
    s.advance(120)
    check(s.fw.var("flueFanCap") == 100, "потолок вернулся к 100 %%")
    s.manual["flue"] = 200.0; s.advance(6)
    s.faults["flue"] = True; s.manual["flue"] = None; s.advance(120)
    check(s.fw.var("flueFanCap") > 5 and not s.fw.var("alarmActive"), "обрыв термопары: потолок не залипает (%d %%), котёл работает" % s.fw.var("flueFanCap"))
    s.faults["flue"] = False
    # замкнутый контур: холодный пуск при ограничении дыма
    s = fresh(); s.speed = 60.0
    peak = 0.0
    for _ in range(40):
        s.advance(30)
        peak = max(peak, s.plant.flue)
    check(peak < 160 and s.plant.flue < 150, "холодный пуск: дым максимум %.0f °C, через 20 минут %.0f °C (предел 150)" % (peak, s.plant.flue))
    check(s.plant.tb > 40, "котёл при этом греется: подача %.1f °C за 20 минут" % s.plant.tb)
    # режимы работы
    s = fresh(); s.advance(8)
    s.manual["supply"] = 33.0; s.advance(3)
    s.serial_in("mode kindle"); s.advance(3)
    v = s.fw.vars()
    check(v["boilerMode"] == 1 and v["currentFanPower"] == 50, "РАСТОПКА: вентилятор 50 %%, режим %d" % v["boilerMode"])
    t0, t1 = lcd_text(s.snapshot(False))
    s.tap("down")
    t0, t1 = lcd_text(s.snapshot(False)); s.advance(1)
    t0, t1 = lcd_text(s.snapshot(False))
    s.manual["supply"] = 41.0
    s.advance(100)
    check(s.fw.var("boilerMode") == 1, "РАСТОПКА: подача 41 °C держится 100 с, ещё рано (нужны 2 минуты)")
    s.manual["supply"] = 39.0
    s.advance(10)
    s.manual["supply"] = 41.0
    s.advance(100)
    check(s.fw.var("boilerMode") == 1, "РАСТОПКА: падение ниже 40 °C сбросило отсчёт 2 минут")
    s.advance(30)
    check(s.fw.var("boilerMode") == 0, "РАСТОПКА: 40 °C удержаны 2 минуты, переход в РАБОТА")
    s.manual["supply"] = None
    # растопка не удалась
    s = fresh(); s.advance(8)
    s.manual["supply"] = 30.0
    s.serial_in("mode kindle"); s.advance(25 * 60)
    check(s.fw.var("boilerMode") == 1 and not s.fw.var("kindleFailed"), "РАСТОПКА: через 25 минут ещё идёт")
    s.advance(6 * 60)
    check(s.fw.var("boilerMode") == 4 and s.fw.var("kindleFailed"), "РАСТОПКА НЕ УДАЛАСЬ через 30 минут, котёл ОТКЛЮЧЕН")
    t0, t1 = lcd_text(s.snapshot(False))
    check(norm("РАСТОПКА") in norm(t0) and norm("НЕ УДАЛАСЬ") in norm(t1), "на дисплее: «%s» / «%s»" % (t0, t1))
    check(s.fw.var("currentFanPower") == 0, "после неудачной растопки вентилятор выключен")
    s.serial_in("mode kindle"); s.advance(2)
    check(s.fw.var("boilerMode") == 1 and not s.fw.var("kindleFailed"), "новая растопка сбрасывает сообщение")
    t0, t1 = lcd_text(s.snapshot(False))
    check("НЕ УДАЛ" not in t1, "сообщение убрано с дисплея: «%s»" % t1)
    s = fresh(); s.advance(8)
    s.plant.tb = 60.0; s.advance(2)
    s.serial_in("mode stop"); s.advance(3)
    v = s.fw.vars()
    check(v["boilerMode"] == 2 and v["currentFanPower"] == 0 and s.fw.L.emu_get_pin(PUMP_PIN) == 1, "ТУШЕНИЕ: вентилятор 0, насос включён")
    s.plant.fuel = 0.0
    s.plant.fire = 0.0
    s.plant.tb = 39.0
    s.advance(4)
    check(s.fw.var("boilerMode") == 4, "ТУШЕНИЕ заканчивается при подаче 40 °C и переходит в ОТКЛЮЧЕНО")
    s.advance(4)
    check(s.fw.var("currentFanPower") == 0 and s.fw.var("dimEnabled") == 0, "ОТКЛЮЧЕНО: вентилятор не работает")
    s.serial_in("mode restart"); s.plant.tb = 60.0; s.advance(3)
    check(s.fw.var("boilerMode") == 3 and s.fw.var("currentFanPower") == 0, "ПЕРЕЗАПУСК: сначала тушение")
    s.plant.fuel = 0.0; s.plant.fire = 0.0; s.plant.tb = 38.0
    s.advance(4)
    check(s.fw.var("boilerMode") == 1, "ПЕРЕЗАПУСК: после остывания растопка")
    s.serial_in("mode off"); s.advance(3)
    s.boot(); s.advance(2)
    check(s.fw.var("boilerMode") == 4, "после перезагрузки режим ОТКЛЮЧЕНО")
    s = fresh(); s.advance(8)
    check(s.fw.var("boilerMode") == 0, "режим РАБОТА включён")
    s.advance(3); s.boot(); s.advance(3)
    check(s.fw.var("boilerMode") == 4 and s.fw.var("currentFanPower") == 0, "после перезагрузки из РАБОТЫ котёл ОТКЛЮЧЕН и ждёт выбора режима")
    s.advance(25)
    check(s.fw.dp(115)[0] == 4 and s.fw.dp(101)[0] == 0, "в приложение уходит режим %s, выключатель %s" % (s.fw.dp(115)[0], s.fw.dp(101)[0]))
    s.advance(4)
    s.fw.L.emu_tuya_dp(115, 1); s.advance(1)
    check(s.fw.var("boilerMode") == 1 and s.fw.dp(115)[0] == 1, "режим из приложения (DP115) включает растопку")
    s = fresh(); s.advance(6)
    s.tap("enter"); s.tap("down"); s.tap("down"); s.tap("down"); s.tap("enter")
    s.tap("up"); s.tap("enter")
    check(s.fw.var("boilerMode") == 1, "режим выбирается из меню (пункт 4 РЕЖИМ)")
    # после включения: рост подачи на 10 °C за 2 минуты определяет растопку
    s = Sim(lib, None); s.manual["supply"] = 25.0; s.advance(60)
    check(s.fw.var("boilerMode") == 4, "котёл ждёт выбора режима (ОТКЛЮЧЕНО), подача 25 °C")
    s.manual["supply"] = 33.0; s.advance(30)
    check(s.fw.var("boilerMode") == 4, "рост на 8 °C: режим не меняется")
    s.manual["supply"] = 45.0; s.advance(3)
    check(s.fw.var("boilerMode") == 4, "одиночный выброс не включает растопку сразу")
    s.advance(10)
    check(s.fw.var("boilerMode") == 1, "рост на 10 °C и более за 2 минуты: включилась РАСТОПКА")
    s = Sim(lib, None); s.manual["supply"] = 25.0; s.advance(60)
    for i in range(1, 21):
        s.manual["supply"] = 25.0 + i * 1.5; s.advance(60)
    check(s.fw.var("boilerMode") == 4, "медленный рост (1,5 °C в минуту, до %.0f °C): режим не меняется" % s.manual["supply"])
    s = Sim(lib, None); s.manual["supply"] = 25.0; s.advance(60)
    s.manual["supply"] = 85.0; s.advance(3); s.manual["supply"] = 25.0; s.advance(20)
    check(s.fw.var("boilerMode") == 4, "кратковременный сбой датчика (85 °C) не включает растопку")
    # настройки растопки: температура, удержание, время
    s = fresh(); s.advance(8)
    check((s.fw.var("kindleTemp"), s.fw.var("kindleHoldMin"), s.fw.var("kindleTimeMin")) == (40, 2, 30), "настройки растопки по умолчанию: 40 °C, 2 мин, 30 мин")
    s.serial_in("kindle 50 3 20"); s.advance(2)
    check((s.fw.var("kindleTemp"), s.fw.var("kindleHoldMin"), s.fw.var("kindleTimeMin")) == (50, 3, 20), "команда kindle 50 3 20")
    s.serial_in("kindle 5 99 1"); s.advance(2)
    check((s.fw.var("kindleTemp"), s.fw.var("kindleHoldMin"), s.fw.var("kindleTimeMin")) == (30, 10, 10), "значения ограничиваются диапазонами 30..60, 1..10, 10..60")
    s.fw.L.emu_tuya_dp(117, 45); s.fw.L.emu_tuya_dp(118, 1); s.fw.L.emu_tuya_dp(119, 15); s.advance(3)
    check((s.fw.var("kindleTemp"), s.fw.var("kindleHoldMin"), s.fw.var("kindleTimeMin")) == (45, 1, 15), "из приложения (DP117, DP118, DP119)")
    check((s.fw.dp(117)[0], s.fw.dp(118)[0], s.fw.dp(119)[0]) == (45, 1, 15), "в приложение уходят те же значения")
    s.advance(3); s.boot(); s.advance(2)
    check((s.fw.var("kindleTemp"), s.fw.var("kindleHoldMin"), s.fw.var("kindleTimeMin")) == (45, 1, 15), "настройки растопки сохранены во флеш")
    s.serial_in("mode work"); s.manual["supply"] = 36.0; s.advance(5)
    s.serial_in("mode kindle"); s.advance(3)
    s.manual["supply"] = 44.0; s.advance(100)
    check(s.fw.var("boilerMode") == 1, "предел 45 °C: при 44 °C растопка продолжается")
    s.manual["supply"] = 45.5; s.advance(40)
    check(s.fw.var("boilerMode") == 1, "45,5 °C держатся 40 с: удержание 1 минута ещё не прошло")
    s.advance(30)
    check(s.fw.var("boilerMode") == 0, "45,5 °C держатся больше минуты: РАБОТА")
    s.serial_in("mode work"); s.manual["supply"] = 30.0; s.advance(5)
    s.serial_in("mode kindle"); s.advance(3)
    s.advance(14 * 60)
    check(s.fw.var("boilerMode") == 1, "время растопки 15 минут: через 14 минут ещё идёт")
    s.advance(2 * 60)
    check(s.fw.var("boilerMode") == 4 and s.fw.var("kindleFailed"), "время растопки 15 минут: «РАСТОПКА НЕ УДАЛАСЬ»")
    # настройки тушения: температура и время
    s = fresh(); s.advance(8)
    check((s.fw.var("extTemp"), s.fw.var("extTimeMin")) == (40, 60), "настройки тушения по умолчанию: 40 °C, 60 мин")
    s.serial_in("stopset 50 10"); s.advance(2)
    check((s.fw.var("extTemp"), s.fw.var("extTimeMin")) == (50, 10), "команда stopset 50 10")
    s.serial_in("stopset 1 999"); s.advance(2)
    check((s.fw.var("extTemp"), s.fw.var("extTimeMin")) == (30, 240), "значения ограничиваются диапазонами 30..60, 10..240")
    s.fw.L.emu_tuya_dp(120, 55); s.fw.L.emu_tuya_dp(121, 15); s.advance(3)
    check((s.fw.var("extTemp"), s.fw.var("extTimeMin")) == (55, 15) and (s.fw.dp(120)[0], s.fw.dp(121)[0]) == (55, 15), "из приложения (DP120, DP121) и обратно в приложение")
    s.advance(3); s.boot(); s.advance(2)
    check((s.fw.var("extTemp"), s.fw.var("extTimeMin")) == (55, 15), "настройки тушения сохранены во флеш")
    s.serial_in("mode work"); s.manual["supply"] = 70.0; s.advance(5)
    s.serial_in("mode stop"); s.advance(3)
    s.manual["supply"] = 56.0; s.advance(10)
    check(s.fw.var("boilerMode") == 2, "предел тушения 55 °C: при 56 °C тушение идёт")
    s.manual["supply"] = 54.0; s.advance(6)
    check(s.fw.var("boilerMode") == 4, "подача 54 °C <= 55 °C: ОТКЛЮЧЕНО")
    s.serial_in("mode work"); s.manual["supply"] = 70.0; s.advance(5)
    s.serial_in("mode stop"); s.advance(3)
    s.advance(14 * 60)
    check(s.fw.var("boilerMode") == 2 and s.fw.var("pumpState"), "время тушения 15 минут: через 14 минут идёт, насос включён")
    s.advance(2 * 60)
    check(s.fw.var("boilerMode") == 4, "через 15 минут ТУШЕНИЕ закончилось по времени: ОТКЛЮЧЕНО")
    # меню: пункты 7, 8, 9
    s = fresh(); s.advance(6)
    s.tap("enter")
    for _ in range(6):
        s.tap("down")
    t0, t1 = lcd_text(s.snapshot(False))
    check(norm("7 ТЕМП РАСТОПКИ") in norm(t0) and s.fw.var("uiItem") == 6, "меню: «%s» / «%s»" % (t0, t1))
    s.tap("enter"); s.tap("up"); s.tap("up"); s.tap("enter"); s.advance(1)
    check(s.fw.var("kindleTemp") == 42, "меню: температура растопки 42")
    s.tap("down"); s.tap("enter"); s.tap("up"); s.tap("enter")
    check(s.fw.var("kindleHoldMin") == 3, "меню: удержание 3 мин")
    s.tap("down"); s.tap("enter"); s.tap("down"); s.tap("down"); s.tap("enter"); s.advance(1)
    check(s.fw.var("kindleTimeMin") == 28, "меню: время растопки 28 мин")
    s.tap("down")
    t0, t1 = lcd_text(s.snapshot(False))
    check(norm("10 ТЕМП ТУШЕНИЯ") in norm(t0), "меню: «%s» / «%s»" % (t0, t1))
    s.tap("down")
    t0, t1 = lcd_text(s.snapshot(False))
    check(norm("11 ВРЕМЯ ТУШЕНИЯ") in norm(t0), "меню: «%s» / «%s»" % (t0, t1))
    s.tap("down")
    t0, t1 = lcd_text(s.snapshot(False))
    check(norm("СВЯЗЬ TUYA") in norm(t0) and s.fw.var("uiItem") == 11, "последний пункт: «%s» / «%s»" % (t0, t1))
    # быстрый рост: растопка сразу переходит в РАБОТУ при росте больше 10 °C
    s = fresh(); s.advance(8)
    s.manual["supply"] = 25.0; s.advance(5)
    s.serial_in("mode kindle"); s.advance(4)
    s.manual["supply"] = 34.0; s.advance(15)
    check(s.fw.var("boilerMode") == 1, "рост на 9 °C: растопка продолжается")
    s.manual["supply"] = 36.5; s.advance(10)
    check(s.fw.var("boilerMode") == 0, "рост больше чем на 10 °C: сразу РАБОТА (подача 36,5 < 40 °C)")
    # выбор режима со страницы РЕЖИМ: ВВОД, вверх/вниз, ВВОД
    s = fresh(); s.advance(6)
    s.tap("down"); s.tap("down"); s.advance(1)
    check(s.fw.var("uiPage") == 2, "страница РЕЖИМ открыта")
    s.tap("enter")
    check(s.fw.var("uiMode") == 2 and s.fw.var("uiItem") == 3, "ВВОД на странице РЕЖИМ открывает выбор режима")
    s.tap("up"); s.advance(1)
    t0, t1 = lcd_text(s.snapshot(False))
    check(norm("РАСТОПКА") in norm(t1), "на экране выбора: «%s» / «%s»" % (t0, t1))
    s.tap("enter"); s.advance(1)
    check(s.fw.var("boilerMode") == 1 and s.fw.var("uiMode") == 0 and s.fw.var("uiPage") == 2, "ВВОД применил режим РАСТОПКА и вернул на страницу РЕЖИМ")
    t0, t1 = lcd_text(s.snapshot(False))
    check(norm("РАСТОПКА") in norm(t1), "страница РЕЖИМ: «%s» / «%s»" % (t0, t1))
    s.tap("enter"); s.tap("up"); s.tap("exit"); s.advance(1)
    check(s.fw.var("boilerMode") == 1 and s.fw.var("uiMode") == 0, "ВЫХОД отменяет выбор режима")
    # ПИД-регулятор: холодный старт, подача выходит на уставку без перерегулирования и без остаточной ошибки
    s = fresh(); s.advance(8)
    peak = 0.0
    for _ in range(20):
        s.advance(300); peak = max(peak, s.plant.tb)
    tgt = s.settings_target
    check(abs(s.plant.tb - tgt) < 1.0, "ПИД: через 100 минут подача %.1f °C при уставке %d (остаточная ошибка < 1 °C)" % (s.plant.tb, tgt))
    check(peak < tgt + 3.0 and not s.fw.var("supervision"), "ПИД: максимум подачи %.1f °C, перерегулирование < 3 °C, контрольный режим не включался" % peak)
    check(5 <= s.fw.var("currentFanPower") <= 60, "ПИД: вентилятор на установившемся режиме %d %%" % s.fw.var("currentFanPower"))
    # контрольный режим
    s = fresh(); s.advance(8)
    tgt = s.settings_target
    s.manual["supply"] = tgt + 4.0; s.advance(25)
    check(not s.fw.var("supervision"), "контрольный режим не включается при уставка + 4 °C")
    s.manual["supply"] = tgt + 5.5; s.advance(25)
    check(s.fw.var("supervision") and s.fw.var("currentFanPower") == 0 and not s.fw.var("alarmActive"), "уставка + 5 °C: контрольный режим, вентилятор остановлен, аварии нет")
    t0, t1 = lcd_text(s.snapshot(False)); s.tap("down"); s.tap("down"); s.advance(1)
    t0, t1 = lcd_text(s.snapshot(False))
    check(norm("РАБОТА КОНТРОЛЬ") in norm(t1), "экран режима: «%s»" % t1)
    s.manual["supply"] = tgt + 4.0; s.advance(6)
    check(s.fw.var("supervision"), "при уставка + 4 °C контрольный режим держится (гистерезис)")
    s.manual["supply"] = tgt + 2.5; s.advance(6)
    check(not s.fw.var("supervision") and s.fw.var("currentFanPower") == 5, "уставка + 2.5 °C: контрольный режим закончен, ПИД держит минимум 5 %%: %d" % s.fw.var("currentFanPower"))
    s.manual["supply"] = tgt + 10.5; s.advance(6)
    check(s.fw.var("alarmActive") and s.fw.var("currentFanPower") == 0, "уставка + 10 °C: авария перегрева")
    # вентилятор вручную (засыпка топлива)
    s = fresh(); s.advance(8); s.manual["supply"] = 50.0; s.advance(6)
    check(s.fw.var("currentFanPower") > 0, "перед выключением вентилятор работает: %d %%" % s.fw.var("currentFanPower"))
    s.serial_in("fan off"); s.advance(4)
    check(s.fw.var("fanUserOff") and s.fw.var("currentFanPower") == 0 and s.fw.var("dimEnabled") == 0, "fan off: вентилятор остановлен")
    t0, t1 = lcd_text(s.snapshot(False))
    check(norm("ВЫКЛ") in norm(t0[12:]), "главный экран: «%s»" % t0)
    s.advance(9 * 60)
    check(s.fw.var("fanUserOff"), "через 9 минут вентилятор всё ещё выключен")
    s.advance(90)
    check(not s.fw.var("fanUserOff") and s.fw.var("currentFanPower") > 0, "через 10 минут вентилятор включился сам")
    s.serial_in("fan off"); s.advance(3); s.serial_in("fan on"); s.advance(3)
    check(not s.fw.var("fanUserOff") and s.fw.var("currentFanPower") > 0, "fan on включает вентилятор")
    s.tap("enter")
    for _ in range(5):
        s.tap("down")
    check(s.fw.var("uiItem") == 5, "меню: пункт 6 ВЕНТИЛЯТОР")
    s.tap("enter"); s.tap("down"); s.tap("enter"); s.advance(4)
    check(s.fw.var("fanUserOff") and s.fw.var("currentFanPower") == 0, "меню: вентилятор выключен")
    s.serial_in("mode kindle"); s.advance(3)
    check(not s.fw.var("fanUserOff") and s.fw.var("currentFanPower") == 50, "смена режима снимает ручное отключение")
    s.serial_in("fan off"); s.advance(3)
    check(not s.fw.var("fanUserOff"), "вне режима РАБОТА вентилятор выключить нельзя")
    # гашение: подача ниже 38 °C дольше 60 минут
    s = fresh(); s.advance(8)
    s.manual["supply"] = 39.0; s.advance(3600)
    check(s.fw.var("boilerMode") == 0, "39 °C не считается гашением")
    s.manual["supply"] = 37.0; s.advance(55 * 60)
    check(s.fw.var("boilerMode") == 0 and not s.fw.var("burnedOut"), "37 °C 55 минут: ещё работает")
    s.manual["supply"] = 38.5; s.advance(10)
    s.manual["supply"] = 37.0; s.advance(55 * 60)
    check(s.fw.var("boilerMode") == 0, "подъём выше 38 °C сбросил отсчёт 60 минут")
    s.advance(6 * 60)
    check(s.fw.var("boilerMode") == 2 and s.fw.var("burnedOut"), "60 минут ниже 38 °C: режим ТУШЕНИЕ, сообщение ГАШЕНИЕ")
    check(s.fw.var("currentFanPower") == 0 and s.fw.var("dimEnabled") == 0, "при гашении наддув остановлен")
    check(s.fw.L.emu_get_pin(PUMP_PIN) == 0, "при гашении насос принудительно не включается (котёл холодный)")
    t0, t1 = lcd_text(s.snapshot(False))
    check(norm("ГАШЕНИЕ") in norm(t0), "на дисплее: «%s» / «%s»" % (t0, t1))
    s.advance(50 * 60)
    check(s.fw.var("boilerMode") == 2, "через 50 минут после гашения ещё ТУШЕНИЕ (котёл уже холодный, но ждём ВРЕМЯ ТУШЕНИЯ)")
    s.advance(11 * 60)
    check(s.fw.var("boilerMode") == 4 and not s.fw.var("burnedOut"), "через 60 минут после гашения: ОТКЛЮЧЕНО, сообщение убрано")
    # гашение использует настройки ТЕМП ТУШЕНИЯ и ВРЕМЯ ТУШЕНИЯ
    s = fresh(); s.advance(8)
    s.serial_in("stopset 50 10"); s.advance(3)
    s.manual["supply"] = 49.0; s.advance(8 * 60)
    check(s.fw.var("boilerMode") == 0, "предел 50: 49 °C выше 48 °C, гашения нет")
    s.manual["supply"] = 47.0; s.advance(9 * 60)
    check(s.fw.var("boilerMode") == 0, "ВРЕМЯ ТУШЕНИЯ 10 минут: через 9 минут ещё работает")
    s.advance(2 * 60)
    check(s.fw.var("boilerMode") == 2 and s.fw.var("burnedOut"), "47 °C (< 48) десять минут: ТУШЕНИЕ, ГАШЕНИЕ")
    s.advance(9 * 60)
    check(s.fw.var("boilerMode") == 2, "после гашения ещё ТУШЕНИЕ через 9 минут")
    s.advance(2 * 60)
    check(s.fw.var("boilerMode") == 4, "через ВРЕМЯ ТУШЕНИЯ (10 минут) после гашения: ОТКЛЮЧЕНО")
    s.serial_in("mode kindle"); s.advance(2)
    check(not s.fw.var("burnedOut"), "новая растопка убирает сообщение «ГАШЕНИЕ»")
    # холодная котельная: MAX6675 не измеряет отрицательные температуры
    s = fresh(); s.params["ambient"] = -5.0; s.plant.reset(); s.plant.flue = -5.0; s.plant.fuel = 0.0; s.plant.fire = 0.0
    s.advance(8)
    check(not s.fw.var("flueSensorOk") and not s.fw.var("alarmActive"), "дым ниже 0 °C: MAX6675 даёт 0, прошивка отмечает неисправность термопары, но котёл не останавливается")
    print("ИТОГ:", "всё в порядке" if ok_all else "есть ошибки")
    return 0 if ok_all else 1


def run_scenario(sketch, name, hours):
    lib = build_lib(sketch)
    s = Sim(lib, None)
    s.serial_in("mode work")
    s.params.update(bs.SCENARIOS[name])
    s.plant.reset()
    s.speed = 120.0
    s.advance(hours * 3600)
    m = s.metrics()
    print("Сценарий «%s», %.1f ч, настоящая прошивка" % (name, hours))
    print("  выход на цель        :", "%.0f мин" % (m["t_reach"] / 60) if m["t_reach"] else "не вышел")
    print("  максимум подачи      : %.1f °C" % m["max_supply"])
    print("  отклонение от цели   :", "—" if m["offset"] is None else "%+.1f °C" % m["offset"])
    print("  включений насоса     :", m["pump_switch"], " продувок:", m["purges"])
    print("  мощность вентилятора : %.0f %%" % m["fan_avg"])
    print("  время в аварии       : %.0f с" % m["alarm_s"])


def sketch_version(path):
    try:
        with open(path, encoding="utf-8") as fh:
            m = re.search(r'#define\s+PROJECT_VERSION\s+"([^"]+)"', fh.read())
        return m.group(1) if m else "?"
    except OSError:
        return "?"


def default_sketch():
    for p in (os.path.join(HERE, "..", "Boiler", "Boiler.ino"), os.path.join(HERE, "Boiler.ino"), "Boiler.ino"):
        if os.path.exists(p):
            return os.path.abspath(p)
    return None


def main():
    global SIM, HTML_PAGE
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    ap = argparse.ArgumentParser(description="Эмулятор устройства: настоящий Boiler.ino на ПК")
    ap.add_argument("--sketch", help="путь к Boiler.ino")
    ap.add_argument("--port", type=int, default=8766)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--scenario", choices=sorted(bs.SCENARIOS))
    ap.add_argument("--hours", type=float, default=2.0)
    ap.add_argument("--fresh", action="store_true", help="не загружать сохранённый флеш")
    ap.add_argument("--rebuild", action="store_true", help="пересобрать библиотеку")
    args = ap.parse_args()
    sketch = args.sketch or default_sketch()
    if not sketch or not os.path.exists(sketch):
        sys.exit("Не найден Boiler.ino. Укажите путь: --sketch путь/к/Boiler.ino")
    if args.selftest:
        sys.exit(run_selftest(sketch))
    if args.scenario:
        return run_scenario(sketch, args.scenario, args.hours)
    lib = build_lib(sketch, force=args.rebuild)
    flash = os.path.join(BUILD, "flash.json")
    if args.fresh and os.path.exists(flash):
        os.remove(flash)
    SIM = Sim(lib, flash)
    SIM.version = sketch_version(sketch)
    SIM.speed = 1.0
    HTML_PAGE = build_html()
    threading.Thread(target=sim_thread, daemon=True).start()
    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    url = "http://%s:%d" % (args.host, args.port)
    print("Эмулятор устройства: %s (остановить: Ctrl+C)" % url, flush=True)
    if not args.no_browser:
        threading.Timer(0.8, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        SIM.running = False
        with SIM.lock:
            SIM.save_flash()


if __name__ == "__main__":
    main()
