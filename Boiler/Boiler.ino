// Version 1.0.10
// История версий: CHANGELOG.md в репозитории. При каждом изменении прошивки увеличивайте номер ниже.
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <max6675.h>
#include <Wire.h>
#include "TuyaIoT.h"
#include <Log.h>

// Для отключения спама драйвера GPIO ("I (...) gpio: GPIO[4]| InputEn...") от 1-Wire
#if defined(__has_include)
#if __has_include("esp_log.h")
#include "esp_log.h"
#define BOILER_HAS_ESP_LOG 1
#endif
#endif

#if defined(__has_include)
#if __has_include("tal_kv.h")
#include "tal_kv.h"
#define BOILER_HAS_KV 1
#endif
#endif

// ==========================================
// 1. НАСТРОЙКИ TUYA (TuyaIoT, штатное сопряжение)
// ==========================================
// Wi-Fi вводится в приложении Tuya/Smart Life при сопряжении, в коде его нет.
#define BTN_LONGPRESS_MS  3000UL        // Долгое нажатие кнопки = сброс привязки Tuya

#define TUYA_PRODUCT_ID   "snvsg2uufkfzlpxs"
#define TUYA_DEVICE_UUID  "YOUR_DEVICE_UUID"
#define TUYA_DEVICE_AUTH  "YOUR_DEVICE_AUTH_KEY"
#ifndef PROJECT_VERSION
#define PROJECT_VERSION "1.0.10"   // Version 1.0.10
#endif

// ==========================================
// 2. ПИНЫ ПОДКЛЮЧЕНИЯ
// ==========================================
#define ONE_WIRE_BUS      4   // Датчики DS18B20 (подача и обратка)
#define PUMP_RELAY_PIN    25  // Твердотельное реле насоса (SSR)
#define DIMMER_PWM_PIN    26  // Диммер вентилятора (PWM / Gate)
#define DIMMER_ZC_PIN     27  // Диммер вентилятора (Zero-Cross)
#define BUZZER_PIN        13  // Аварийный зуммер
// Кнопка сброса привязки: между пином и GND, внутренняя подтяжка к 3,3 В включена.
// Нельзя GPIO34..39 (нет внутренней подтяжки). Если пин читается как LOW без нажатия,
// выберите другой, например 32 или 33.
#ifndef PAIR_BTN_PIN
#define PAIR_BTN_PIN      14
#endif
static_assert(PAIR_BTN_PIN < 34 || PAIR_BTN_PIN > 39,
              "PAIR_BTN_PIN: GPIO34..39 have no internal pull-up, choose another pin");

// Термопара дымовых газов MAX6675
#define MAX6675_SO        19
#define MAX6675_CS        5
#define MAX6675_SCK       18

// ЖК-дисплей 1602 с I2C-переходником (PCF8574) и 4 кнопки меню (между пином и GND)
#define LCD_SDA_PIN       21
#define LCD_SCL_PIN       22
#define UI_BTN_UP         32
#define UI_BTN_DOWN       33
#define UI_BTN_ENTER      16
#define UI_BTN_EXIT       17

// ==========================================
// 3. ТОЧКИ ДАННЫХ TUYA (CUSTOM FUNCTIONS 101-109)
// ==========================================
#define DPID_POWER        101 // Bool (Send and Report) - Работа наддува
#define DPID_TARGET_TEMP  102 // Value (Send and Report) - Температура отопления (целевая подача)
#define DPID_PUMP_TEMP    103 // Value (Send and Report) - Старт насоса
#define DPID_TEMP_SUPPLY  104 // Value (Report Only) - Температура подачи
#define DPID_TEMP_RETURN  105 // Value (Report Only) - Температура обратки
#define DPID_TEMP_FLUE    106 // Value (Report Only) - Температура дыма
#define DPID_FAN_POWER    107 // Value (Report Only) - Обороты вентилятора (%)
#define DPID_PUMP_STATE   108 // Bool (Report Only) - Статус насоса
#define DPID_ALARM        109 // Bool (Report Only) - Авария перегрева
#define DPID_MODE         115 // Value (Send and Report) - Режим: 0 работа, 1 растопка, 2 тушение, 3 перезапуск, 4 отключено
#define DPID_FAN_MAX      116 // Value (Send and Report) - Максимальная мощность вентилятора, % (5..100)
#define DPID_KINDLE_TEMP  117 // Value (Send and Report) - Растопка: температура подачи для перехода в РАБОТА (предел погасания), °C (30..60)
#define DPID_KINDLE_HOLD  118 // Value (Send and Report) - Растопка: сколько минут подача должна держаться на пределе (1..10)
#define DPID_KINDLE_TIME  119 // Value (Send and Report) - Растопка: максимальное время растопки, минут (10..60)
#define DPID_EXT_TEMP     120 // Value (Send and Report) - Тушение: заканчивается при подаче <= этой температуры, °C (30..60)
#define DPID_EXT_TIME     121 // Value (Send and Report) - Тушение: максимальное время, минут (10..240)
#define DPID_ALARM_HYST   110 // Value (Send and Report) - Гистерезис аварии, °C (сброс при T <= предел аварии - гистерезис)
#define DPID_FAULT_SUPPLY 111 // Bool (Report Only) - Неисправность датчика подачи (обрыв/CRC/нет датчика)
#define DPID_FAULT_RETURN 112 // Bool (Report Only) - Неисправность датчика обратки
#define DPID_FAULT_FLUE   113 // Bool (Report Only) - Неисправность термопары дымовых газов
#define DPID_FAULT_ZC     114 // Bool (Report Only) - Нет сигнала Zero-Cross (вентилятор заблокирован)

// ==========================================
// 4. ВСТРОЕННЫЙ ДРАЙВЕР DS18B20 (1-WIRE + CRC-8)
// ==========================================
static uint8_t ROM_SUPPLY[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static uint8_t ROM_RETURN[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

static bool hasSupplyRom = false;
static bool hasReturnRom = false;

static inline void owDelayUs(uint32_t us) {
  delayMicroseconds(us);
}

static inline void owDriveLow(uint8_t pin) {
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
}

static inline void owReleaseHigh(uint8_t pin) {
  pinMode(pin, INPUT_PULLUP);
}

static inline uint8_t owReadPin(uint8_t pin) {
  return (digitalRead(pin) != 0) ? 1U : 0U;
}

bool owReset(uint8_t pin) {
  owReleaseHigh(pin);
  owDelayUs(5);

  owDriveLow(pin);
  owDelayUs(480);

  owReleaseHigh(pin);
  owDelayUs(70);

  uint8_t presence = (owReadPin(pin) == 0U);
  owDelayUs(410);
  return presence;
}

void owWriteBit(uint8_t pin, uint8_t bitVal) {
  if (bitVal) {
    owDriveLow(pin);
    owDelayUs(6);
    owReleaseHigh(pin);
    owDelayUs(64);
  } else {
    owDriveLow(pin);
    owDelayUs(60);
    owReleaseHigh(pin);
    owDelayUs(10);
  }
}

uint8_t owReadBit(uint8_t pin) {
  uint8_t r = 0U;
  owDriveLow(pin);
  owDelayUs(6);
  owReleaseHigh(pin);
  owDelayUs(9);
  r = owReadPin(pin);
  owDelayUs(55);
  return r;
}

void owWriteByte(uint8_t pin, uint8_t data) {
  for (uint8_t i = 0U; i < 8U; i++) {
    owWriteBit(pin, (data >> i) & 0x01U);
  }
}

uint8_t owReadByte(uint8_t pin) {
  uint8_t data = 0U;
  for (uint8_t i = 0U; i < 8U; i++) {
    if (owReadBit(pin)) {
      data |= (uint8_t)(1U << i);
    }
  }
  return data;
}

uint8_t owCrc8(const uint8_t* addr, uint8_t len) {
  uint8_t crc = 0U;
  for (uint8_t i = 0U; i < len; i++) {
    uint8_t inbyte = addr[i];
    for (uint8_t j = 0U; j < 8U; j++) {
      uint8_t mix = (crc ^ inbyte) & 0x01U;
      crc >>= 1;
      if (mix) {
        crc ^= 0x8CU;
      }
      inbyte >>= 1;
    }
  }
  return crc;
}

bool isRomNonZero(const uint8_t rom[8]) {
  for (uint8_t i = 0U; i < 8U; i++) {
    if (rom[i] != 0x00U) return true;
  }
  return false;
}

void printRomAddress(const char* tag, const uint8_t rom[8]) {
  char buf[96];
  snprintf(buf, sizeof(buf),
           "[1W] %s ROM: %02X:%02X:%02X:%02X:%02X:%02X:%02X:%02X\n",
           tag, rom[0], rom[1], rom[2], rom[3], rom[4], rom[5], rom[6], rom[7]);
  Serial.print(buf);
  snprintf(buf, sizeof(buf),
           "[1W]   для кода: {0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X}\n",
           rom[0], rom[1], rom[2], rom[3], rom[4], rom[5], rom[6], rom[7]);
  Serial.print(buf);
}

uint8_t ds18b20ScanRom(uint8_t pin, uint8_t romList[][8], uint8_t maxDevices) {
  uint8_t lastDiscrepancy = 0U;
  uint8_t lastFamilyDiscrepancy = 0U;
  bool lastDeviceFlag = false;
  uint8_t romNo[8] = {0};
  uint8_t found = 0U;

  while (!lastDeviceFlag && found < maxDevices) {
    if (!owReset(pin)) break;

    uint8_t idBitNumber = 1U;
    uint8_t lastZero = 0U;
    uint8_t romByteNumber = 0U;
    uint8_t romByteMask = 1U;
    bool searchResult = false;

    owWriteByte(pin, 0xF0U);

    do {
      uint8_t idBit = owReadBit(pin);
      uint8_t cmpIdBit = owReadBit(pin);

      if (idBit == 1U && cmpIdBit == 1U) {
        break;
      }

      uint8_t searchDirection = 0U;
      if (idBit != cmpIdBit) {
        searchDirection = idBit;
      } else {
        if (idBitNumber < lastDiscrepancy) {
          searchDirection = ((romNo[romByteNumber] & romByteMask) > 0U) ? 1U : 0U;
        } else {
          searchDirection = (idBitNumber == lastDiscrepancy) ? 1U : 0U;
        }

        if (searchDirection == 0U) {
          lastZero = idBitNumber;
          if (lastZero < 9U) {
            lastFamilyDiscrepancy = lastZero;
          }
        }
      }

      if (searchDirection == 1U) {
        romNo[romByteNumber] |= romByteMask;
      } else {
        romNo[romByteNumber] &= (uint8_t)(~romByteMask);
      }

      owWriteBit(pin, searchDirection);

      idBitNumber++;
      romByteMask <<= 1;
      if (romByteMask == 0U) {
        romByteNumber++;
        romByteMask = 1U;
      }
    } while (romByteNumber < 8U);

    if (idBitNumber >= 65U) {
      lastDiscrepancy = lastZero;
      if (lastDiscrepancy == 0U) {
        lastDeviceFlag = true;
      }
      searchResult = true;
    }

    if (!searchResult || romNo[0] == 0U) {
      lastDiscrepancy = 0U;
      lastDeviceFlag = false;
      lastFamilyDiscrepancy = 0U;
      break;
    }

    if (owCrc8(romNo, 7U) == romNo[7] && romNo[0] == 0x28U) {
      for (uint8_t i = 0U; i < 8U; i++) {
        romList[found][i] = romNo[i];
      }
      found++;
    }
  }

  return found;
}

bool ds18b20StartConversionAll(uint8_t pin) {
  if (!owReset(pin)) return false;
  owWriteByte(pin, 0xCCU);
  owWriteByte(pin, 0x44U);
  owReleaseHigh(pin);
  return true;
}

bool ds18b20ReadTempByRom(uint8_t pin, const uint8_t rom[8], float* outTempC) {
  if (!outTempC || !rom) return false;
  if (owCrc8(rom, 7U) != rom[7]) return false;

  if (!owReset(pin)) return false;
  owWriteByte(pin, 0x55U);
  for (uint8_t i = 0U; i < 8U; i++) {
    owWriteByte(pin, rom[i]);
  }
  owWriteByte(pin, 0xBEU);

  uint8_t scratchpad[9] = {0};
  for (uint8_t i = 0U; i < 9U; i++) {
    scratchpad[i] = owReadByte(pin);
  }

  if (owCrc8(scratchpad, 8U) != scratchpad[8]) {
    return false;
  }

  // Замкнутая на землю шина читается как одни нули, а CRC8 от нулей тоже 0: такой ответ выглядит
  // валидным (0.0 °C). У настоящего DS18B20 байт 5 всегда 0xFF, байт 7 всегда 0x10,
  // а в байте конфигурации старший бит и биты 0..4 фиксированы (маска 0x9F даёт 0x1F).
  if (scratchpad[5] != 0xFFU || scratchpad[7] != 0x10U || (scratchpad[4] & 0x9FU) != 0x1FU) {
    return false;
  }

  int16_t raw = (int16_t)(((uint16_t)scratchpad[1] << 8) | scratchpad[0]);
  float tempC = (float)raw / 16.0f;

  if (tempC < -55.0f || tempC > 125.0f) {
    return false;
  }

  *outTempC = tempC;
  return true;
}

void initDs18b20Sensors() {
  uint8_t scanned[4][8] = {{0}};
  uint8_t count = ds18b20ScanRom(ONE_WIRE_BUS, scanned, 4U);

  char buf[96];
  snprintf(buf, sizeof(buf), "[1W] Найдено DS18B20 с валидным CRC: %u\n", (unsigned int)count);
  Serial.print(buf);

  for (uint8_t i = 0U; i < count; i++) {
    char label[16];
    snprintf(label, sizeof(label), "DEV#%u", (unsigned int)i);
    printRomAddress(label, scanned[i]);
  }

  if (isRomNonZero(ROM_SUPPLY) && owCrc8(ROM_SUPPLY, 7U) == ROM_SUPPLY[7]) {
    hasSupplyRom = true;
  } else if (count >= 1U) {
    memcpy(ROM_SUPPLY, scanned[0], 8U);
    hasSupplyRom = true;
  }

  if (isRomNonZero(ROM_RETURN) && owCrc8(ROM_RETURN, 7U) == ROM_RETURN[7]) {
    hasReturnRom = true;
  } else if (count >= 2U) {
    memcpy(ROM_RETURN, scanned[1], 8U);
    hasReturnRom = true;
  }

  if (hasSupplyRom) printRomAddress("ПОДАЧА", ROM_SUPPLY);
  if (hasReturnRom) printRomAddress("ОБРАТКА", ROM_RETURN);

  ds18b20StartConversionAll(ONE_WIRE_BUS);
}

// ==========================================
// 5. УПРАВЛЕНИЕ СИМИСТОРОМ (50 Гц)
// ==========================================
volatile int dimTargetPower = 0;
volatile bool dimEnabled = false;
volatile uint32_t lastZeroCrossMs = 0;
volatile uint32_t fireAtMicros = 0;
volatile bool pulseArmed = false;

void onZeroCross() {
  uint32_t nowUs = micros();
  lastZeroCrossMs = millis();

  if (!dimEnabled || dimTargetPower <= 0) {
    digitalWrite(DIMMER_PWM_PIN, LOW);
    pulseArmed = false;
    return;
  }
  if (dimTargetPower >= 98) {
    digitalWrite(DIMMER_PWM_PIN, HIGH);
    pulseArmed = false;
    return;
  }

  uint32_t delayUs = (uint32_t)map(dimTargetPower, 1, 97, 8500, 500);
  fireAtMicros = nowUs + delayUs;
  pulseArmed = true;
}

void serviceDimmerPulse() {
  if (!pulseArmed) return;

  uint32_t nowUs = micros();
  if ((int32_t)(nowUs - fireAtMicros) >= 0) {
    pulseArmed = false;
    if (dimEnabled && dimTargetPower > 0 && dimTargetPower < 98) {
      digitalWrite(DIMMER_PWM_PIN, HIGH);
      delayMicroseconds(15);
      digitalWrite(DIMMER_PWM_PIN, LOW);
    }
  }
}

void setFanDimmer(bool state, int power) {
  dimEnabled = state;
  dimTargetPower = constrain(power, 0, 100);
  if (!state || dimTargetPower == 0) {
    pulseArmed = false;
    digitalWrite(DIMMER_PWM_PIN, LOW);
  }
}

// ==========================================
// 6. ОБЪЕКТЫ И ПЕРЕМЕННЫЕ КОТЛА
// ==========================================
MAX6675 thermocouple(MAX6675_SCK, MAX6675_CS, MAX6675_SO);

struct BoilerSettings {
  bool boilerEnabled;
  int targetTemp;
  int pumpStartTemp;
  int alarmHysteresis;
  int fanMax;          // ограничение максимальной мощности вентилятора, % (5..100)
  int kindleTemp;      // растопка: температура подачи для перехода в РАБОТА (предел погасания), °C (30..60)
  int kindleHoldMin;   // растопка: сколько минут подача держится на пределе (1..10)
  int kindleTimeMin;   // растопка: максимальное время растопки, минут (10..60)
  int extTemp;         // тушение: заканчивается при подаче <= этой температуры, °C (30..60)
  int extTimeMin;      // тушение: максимальное время, минут (10..240)
};

BoilerSettings settings = {
  .boilerEnabled = true,
  .targetTemp    = 65,
  .pumpStartTemp = 45,
  .alarmHysteresis = 8,
  .fanMax        = 100,
  .kindleTemp    = 40,
  .kindleHoldMin = 2,
  .kindleTimeMin = 30,
  .extTemp       = 40,
  .extTimeMin    = 60
};

// Авария перегрева: подача >= уставка + ALARM_OVER_SETPOINT или выше ALARM_ABS_MAX_TEMP
#define ALARM_OVER_SETPOINT  10
#define ALARM_ABS_MAX_TEMP   99.0f
const int minFanPower    = 5;     // минимальная мощность вентилятора в работе, %
const int maxFanPower    = 100;

// ------------------------------------------
// Режимы работы котла
// ------------------------------------------
#define MODE_WORK        0   // РАБОТА: автоматическое поддержание температуры
#define MODE_KINDLE      1   // РАСТОПКА: вентилятор фиксированной мощности до прогрева, затем РАБОТА
#define MODE_EXTINGUISH  2   // ТУШЕНИЕ: вентилятор выключен, насос включён, после остывания ОТКЛЮЧЕНО
#define MODE_RESTART     3   // ПЕРЕЗАПУСК: тушение, затем растопка, затем РАБОТА
#define MODE_OFF         4   // ОТКЛЮЧЕНО: вентилятор выключен, насос по своему порогу, защиты работают
#define MODE_COUNT       5
static const char* const MODE_NAMES[MODE_COUNT] = {"РАБОТА", "РАСТОПКА", "ТУШЕНИЕ", "ПЕРЕЗАПУСК", "ОТКЛЮЧЕНО"};

// Ограничение по температуре дымовых газов: потолок оборотов вентилятора снижается пропорционально,
// начиная с FLUE_MAX_TEMP - FLUE_SOFT_BAND, на FLUE_CAP_SLOPE % за каждый градус. При настройках
// по умолчанию (150, 20, 3) потолок 100 % до 130 °C, 40 % при 150 °C, 5 % (минимум) от 162 °C.
// Плавная характеристика не раскачивает регулирование, дым остаётся ниже 150 °C.
#define FLUE_MAX_TEMP      150.0f
#define FLUE_SOFT_BAND     20.0f
#define FLUE_CAP_SLOPE     3.0f
static int flueFanCap = 100;                        // текущий потолок оборотов по дыму, %

#define KINDLE_FAN_POWER   50                       // мощность вентилятора при растопке, %
// Растопка удалась, если подача >= settings.kindleTemp (предел погасания, по умолчанию 40 °C) и не опускалась
// ниже неё settings.kindleHoldMin минут (по умолчанию 2). Не удалось за settings.kindleTimeMin минут (по умолчанию 30):
// «РАСТОПКА НЕ УДАЛАСЬ», котёл переходит в ОТКЛЮЧЕНО. Все три значения настраиваются (меню, DP 117..119, команда kindle).
#define KINDLE_EXIT_TEMP   (settings.kindleTemp)
#define KINDLE_HOLD_MS     ((unsigned long)settings.kindleHoldMin * 60000UL)
#define KINDLE_TIMEOUT_MS  ((unsigned long)settings.kindleTimeMin * 60000UL)
// Тушение заканчивается при подаче <= settings.extTemp (по умолчанию 40 °C) или через settings.extTimeMin минут (по умолчанию 60), затем ОТКЛЮЧЕНО.
#define EXT_EXIT_SUPPLY    (settings.extTemp)
#define EXT_TIMEOUT_MS     ((unsigned long)settings.extTimeMin * 60000UL)

static uint8_t boilerMode = MODE_WORK;
// Режим РАБОТА: ПИД-регулятор вентилятора около уставки и контрольный режим.
#define PID_KP               8.0f      // %/°C
#define PID_KI               0.04f     // %/(°C·с)  (постоянная интегрирования около 200 с)
#define PID_KD               30.0f     // %·с/°C, по измеряемой температуре
#define SUPERVISION_OVER     5         // подача >= уставка + 5 °C: контрольный режим
#define SUPERVISION_EXIT     3         // выход из контрольного режима при подаче <= уставка + 3 °C
#define SUPERVISION_STOP_FAN 1         // 1: в контрольном режиме вентилятор стоит (продувка раз в 10 минут); 0: ПИД держит минимум
#define FAN_USER_OFF_MAX_MS  (10UL * 60UL * 1000UL)   // выключенный вручную вентилятор сам включится через это время
static float pidI = 0.0f, pidLastTemp = 0.0f;
static unsigned long pidLastMs = 0;
static bool pidReset = true;
static bool supervision = false;                     // контрольный режим
static bool fanUserOff = false;                      // вентилятор выключен пользователем (засыпка топлива)
static unsigned long fanUserOffMs = 0;
static unsigned long modeStartMs = 0;
static unsigned long kindleHotSinceMs = 0;           // с какого момента подача держится не ниже KINDLE_EXIT_TEMP (0 = не держится)
// Гашение (котёл погас): в РАБОТЕ подача ниже settings.extTemp (ТЕМП ТУШЕНИЯ) на 2 °C и не поднимается выше этого значения
// settings.extTimeMin минут (ВРЕМЯ ТУШЕНИЯ). Тогда режим ТУШЕНИЕ (наддув остановлен, на дисплее «ГАШЕНИЕ»),
// через те же ВРЕМЯ ТУШЕНИЯ минут ОТКЛЮЧЕНО.
#define EXTINCT_DELTA        2
static unsigned long extinctLowSinceMs = 0;          // с какого момента подача ниже порога гашения (0 = нет)
static bool burnedOut = false;                       // котёл погас: «ГАШЕНИЕ» на дисплее до смены режима
// Автоопределение растопки: в режиме ОТКЛЮЧЕНО, если подача выросла на 10 °C за 2 минуты, включается РАСТОПКА.
#define AUTOIGN_RISE         10.0f
#define AUTOIGN_SAMPLES      60                      // 60 отсчётов по 2 с = 2 минуты
#define AUTOIGN_CONFIRM      3                       // условие должно держаться 3 цикла (6 с), одиночный сбой датчика не считается
static float igHist[AUTOIGN_SAMPLES];
static uint8_t igCount = 0, igHead = 0, igHits = 0;
#define KINDLE_FAST_RISE     10.0f                   // подача выросла более чем на 10 °C с начала растопки: сразу РАБОТА
static float kindleStartTemp = 0.0f;
static uint8_t kindleRiseHits = 0;
static bool kindleFailed = false;                    // растопка не удалась (сообщение на дисплее до смены режима)

float tempSupply      = 20.0f;
float tempReturn      = 20.0f;
float tempFlue        = 20.0f;
int currentFanPower   = 0;
bool pumpState        = false;
bool alarmActive      = false;
bool overheatLatched  = false;   // авария перегрева удерживается до остывания
bool testAlarmForced  = false;
bool supplySensorOk   = false;
bool returnSensorOk   = false;
bool flueSensorOk     = false;
bool tuyaInitialized  = false;
bool verboseDebug     = true;

unsigned long lastLogicTime      = 0;
unsigned long lastTelemetryTime  = 0;
unsigned long lastPurgeTime      = 0;
unsigned long lastBuzzerToggleMs = 0;
unsigned long conversionStartMs  = 0;
bool conversionPending           = false;
bool isPurging                   = false;

char serialCmdBuf[96];
size_t serialCmdPos = 0;

// ------------------------------------------
// Неисправности датчиков (каждая = отдельный DP) и остановка котла
// ------------------------------------------
#define SENS_SUPPLY   0
#define SENS_RETURN   1
#define SENS_FLUE     2
#define SENS_COUNT    3

#define SENSOR_FAULT_TIMEOUT_MS  3000UL  // нет удачного чтения дольше этого времени = неисправность
#define SENSOR_RECOVER_READS     3       // столько удачных чтений подряд снимают неисправность

// 1 = при неисправности этого датчика котёл останавливается (вентилятор выключается,
// насос включается, звучит зуммер), 0 = только сообщение в Tuya.
// Датчик подачи защищает от перегрева, поэтому останавливает котёл всегда.
#define STOP_ON_RETURN_FAULT  0
#define STOP_ON_FLUE_FAULT    0

static unsigned long sensLastGoodMs[SENS_COUNT] = {0, 0, 0};
static uint8_t sensGoodStreak[SENS_COUNT] = {0, 0, 0};
static const char* const SENS_NAMES[SENS_COUNT] = {"подачи", "обратки", "дымовых газов"};
bool sensFault[SENS_COUNT] = {false, false, false};
bool faultsChanged = false;   // true = нужно сразу отправить состояние в Tuya

void sensorReportOk(int idx, bool ok) {
  if (idx < 0 || idx >= SENS_COUNT) return;

  if (ok) {
    sensLastGoodMs[idx] = millis();
    if (sensGoodStreak[idx] < 255) sensGoodStreak[idx]++;
    if (sensFault[idx] && sensGoodStreak[idx] >= SENSOR_RECOVER_READS) {
      sensFault[idx] = false;
      faultsChanged = true;
      Serial.print("[FAULT] Датчик ");
      Serial.print(SENS_NAMES[idx]);
      Serial.println(" восстановлен");
    }
  } else {
    sensGoodStreak[idx] = 0;
  }
}

void serviceSensorFaults() {
  unsigned long now = millis();
  for (int i = 0; i < SENS_COUNT; i++) {
    if (!sensFault[i] && (now - sensLastGoodMs[i] > SENSOR_FAULT_TIMEOUT_MS)) {
      sensFault[i] = true;
      faultsChanged = true;
      Serial.print("[FAULT] НЕИСПРАВЕН датчик ");
      Serial.print(SENS_NAMES[i]);
      Serial.println(" (обрыв, ошибка CRC или нет датчика)");
    }
  }
}

// Термопара дымовых газов читается независимо от шины 1-Wire (MAX6675: не чаще раза в 220 мс)
void pollFlueSensor() {
  static unsigned long lastReadMs = 0;
  unsigned long now = millis();
  if (now - lastReadMs < 1000UL) return;
  lastReadMs = now;

  float tf = thermocouple.readCelsius();
  if (!isnan(tf) && tf > 0.0f && tf < 1000.0f) {
    tempFlue = tf;
    flueSensorOk = true;
  } else {
    flueSensorOk = false;
  }
  sensorReportOk(SENS_FLUE, flueSensorOk);
}

// ------------------------------------------
// Защита от потери сигнала Zero-Cross
// ------------------------------------------
// Если сигнала нет, затвор симистора мог остаться в HIGH (мощность >= 98%),
// и вентилятор продолжил бы работать. Поэтому при пропаже ZC вентилятор
// принудительно выключается, а повторный пуск разрешается только после
// ZC_RECOVER_MS стабильного сигнала.
#define ZC_TIMEOUT_MS   100UL    // нет импульса дольше этого времени = сигнал потерян
#define ZC_RECOVER_MS   1000UL   // сигнал должен быть стабилен столько, чтобы снять неисправность

bool zcFault = false;
static unsigned long zcGoodSinceMs = 0;

static bool zeroCrossFresh() {
  uint32_t last = lastZeroCrossMs;
  return (last != 0U) && ((uint32_t)(millis() - last) <= ZC_TIMEOUT_MS);
}

void serviceZeroCrossWatchdog() {
  unsigned long now = millis();

  if (zeroCrossFresh()) {
    if (zcFault) {
      if (zcGoodSinceMs == 0) {
        zcGoodSinceMs = now;
      } else if (now - zcGoodSinceMs >= ZC_RECOVER_MS) {
        zcFault = false;
        faultsChanged = true;
        zcGoodSinceMs = 0;
        Serial.println("[ZC] Сигнал Zero-Cross восстановлен, вентилятор разрешён");
      }
    }
    return;
  }

  // Сигнала нет
  zcGoodSinceMs = 0;
  if (dimEnabled) {
    // Вентилятор был включён, а сигнала нет: немедленно выключаем и фиксируем неисправность
    setFanDimmer(false, 0);
    currentFanPower = 0;
    if (!zcFault) {
      zcFault = true;
      faultsChanged = true;
      Serial.println("[ZC] ПОТЕРЯ Zero-Cross: вентилятор принудительно выключен");
    }
  }
}

// ==========================================
// 7. ЭНЕРГОНЕЗАВИСИМОЕ ХРАНИЛИЩЕ (KV во флеш-памяти ESP32)
// ==========================================
#define SETTINGS_KV_KEY          "boiler_cfg"
#define SETTINGS_MAGIC           0xB011
#define SETTINGS_SAVE_DELAY_MS   2000UL   // запись во флеш через 2 с после последнего изменения

struct StoredSettings {
  uint16_t magic;
  uint8_t  boilerEnabled;
  uint8_t  fanMax;     // раньше было reserved = 0: ноль означает «не задано», берётся 100 %
  uint8_t  kindleTemp;
  uint8_t  kindleHoldMin;
  uint8_t  kindleTimeMin;
  uint8_t  extTemp;
  uint8_t  extTimeMin;
  uint8_t  pad[2];
  int16_t  targetTemp;
  int16_t  pumpStartTemp;
  int16_t  alarmHyst;
  uint16_t checksum;
};

static bool settingsDirty = false;
static unsigned long settingsDirtyMs = 0;

// Принимает сырые байты, а не StoredSettings: генератор прототипов Arduino
// вставляет прототипы функций выше определения структуры и ломал бы сборку.
static uint16_t settingsChecksum(const uint8_t* p, size_t len) {
  uint16_t sum = 0x5A5A;
  for (size_t i = 0; i < len; i++) {
    sum = (uint16_t)((sum << 1) ^ (sum >> 15) ^ p[i]);
  }
  return sum;
}

void loadBoilerSettings() {
  settings.boilerEnabled = true;
  settings.targetTemp    = 65;
  settings.pumpStartTemp = 45;
  settings.alarmHysteresis = 8;
  settings.fanMax = 100;
  settings.kindleTemp = 40;
  settings.kindleHoldMin = 2;
  settings.kindleTimeMin = 30;
  settings.extTemp = 40;
  settings.extTimeMin = 60;

#if defined(BOILER_HAS_KV)
  uint8_t* data = NULL;
  size_t len = 0;
  int rt = tal_kv_get(SETTINGS_KV_KEY, &data, &len);
  char msg[192];
  if (rt == 0 && data != NULL && len == sizeof(StoredSettings)) {
    StoredSettings st;
    memcpy(&st, data, sizeof(st));
    if (st.magic == SETTINGS_MAGIC && st.checksum == settingsChecksum((const uint8_t*)&st, offsetof(StoredSettings, checksum))) {
      settings.boilerEnabled = (st.boilerEnabled != 0);
      settings.targetTemp    = constrain((int)st.targetTemp, 45, 85);
      settings.pumpStartTemp = constrain((int)st.pumpStartTemp, 30, 65);
      settings.alarmHysteresis = constrain((int)st.alarmHyst, 2, 20);
      settings.fanMax = (st.fanMax == 0) ? 100 : constrain((int)st.fanMax, 5, 100);
      settings.kindleTemp    = (st.kindleTemp == 0)    ? 40 : constrain((int)st.kindleTemp, 30, 60);
      settings.kindleHoldMin = (st.kindleHoldMin == 0) ? 2  : constrain((int)st.kindleHoldMin, 1, 10);
      settings.kindleTimeMin = (st.kindleTimeMin == 0) ? 30 : constrain((int)st.kindleTimeMin, 10, 60);
      settings.extTemp       = (st.extTemp == 0)       ? 40 : constrain((int)st.extTemp, 30, 60);
      settings.extTimeMin    = (st.extTimeMin == 0)    ? 60 : constrain((int)st.extTimeMin, 10, 240);
      Serial.println("[KV] Уставки прочитаны из флеш-памяти");
    } else {
      Serial.println("[KV] Данные повреждены, значения по умолчанию");
    }
  } else {
    snprintf(msg, sizeof(msg), "[KV] Сохранённых уставок нет (rt=%d), значения по умолчанию\n", rt);
    Serial.print(msg);
  }
  if (data != NULL) {
    tal_kv_free(data);
  }
#else
  Serial.println("[KV] tal_kv.h не найден: сохранение во флеш недоступно, значения по умолчанию");
#endif

  // После включения питания котёл всегда ОТКЛЮЧЕН и ждёт, пока пользователь выберет режим
  // (меню, страница РЕЖИМ, команда COM или приложение). Защиты при этом работают.
  boilerMode = MODE_OFF;
  settings.boilerEnabled = false;
  modeStartMs = millis();

  char buf[192];
  snprintf(buf, sizeof(buf), "[KV] Уставки: power=%d, target=%d, pump=%d, hyst=%d\n",
           settings.boilerEnabled ? 1 : 0, settings.targetTemp, settings.pumpStartTemp, settings.alarmHysteresis);
  Serial.print(buf);
}

static void flushBoilerSettings() {
#if defined(BOILER_HAS_KV)
  StoredSettings st;
  memset(&st, 0, sizeof(st));
  st.magic         = SETTINGS_MAGIC;
  st.boilerEnabled = settings.boilerEnabled ? 1 : 0;
  st.fanMax        = (uint8_t)settings.fanMax;
  st.kindleTemp    = (uint8_t)settings.kindleTemp;
  st.kindleHoldMin = (uint8_t)settings.kindleHoldMin;
  st.kindleTimeMin = (uint8_t)settings.kindleTimeMin;
  st.extTemp       = (uint8_t)settings.extTemp;
  st.extTimeMin    = (uint8_t)settings.extTimeMin;
  st.targetTemp    = (int16_t)settings.targetTemp;
  st.pumpStartTemp = (int16_t)settings.pumpStartTemp;
  st.alarmHyst     = (int16_t)settings.alarmHysteresis;
  st.checksum      = settingsChecksum((const uint8_t*)&st, offsetof(StoredSettings, checksum));

  int rt = tal_kv_set(SETTINGS_KV_KEY, (const uint8_t*)&st, sizeof(st));
  char buf[192];
  snprintf(buf, sizeof(buf), "[KV] Запись во флеш: power=%d, target=%d, pump=%d, hyst=%d (rt=%d)\n",
           settings.boilerEnabled ? 1 : 0, settings.targetTemp, settings.pumpStartTemp, settings.alarmHysteresis, rt);
  Serial.print(buf);
#endif
}

// Помечает уставки изменёнными; фактическая запись — в serviceSettingsSave(),
// чтобы ползунок в приложении не изнашивал флеш-память частыми записями.
void saveBoilerSettings() {
  settingsDirty = true;
  settingsDirtyMs = millis();
}

void serviceSettingsSave() {
  if (settingsDirty && (millis() - settingsDirtyMs >= SETTINGS_SAVE_DELAY_MS)) {
    settingsDirty = false;
    flushBoilerSettings();
  }
}

// ==========================================
// 8. TUYA (TuyaIoT) И КНОПКА СБРОСА ПРИВЯЗКИ
// ==========================================
bool tuyaConnected = false;

void beepOnce(uint16_t ms) {
  digitalWrite(BUZZER_PIN, HIGH);
  delay(ms);
  digitalWrite(BUZZER_PIN, LOW);
}

// Сброс привязки: устройство снова входит в режим сопряжения
void resetTuyaBinding() {
  Serial.println("[TUYA] Сброс привязки, режим сопряжения");
  beepOnce(200);
  tuyaConnected = false;
  TuyaIoT.remove();
}

// Долгое нажатие кнопки (3 с) = сброс привязки (как в примере quickStart)
void buttonCheck() {
  static uint32_t pressMs = 0;
  static bool pressed = false;
  static bool fired = false;

  // Защита от ложного сброса привязки: кнопка "вооружается" только после того,
  // как на входе стабильно был высокий уровень (кнопка отпущена) не менее 300 мс.
  // Если вход после включения питания всё время LOW (кнопка зажата, замкнут на
  // землю или плавает), сброс привязки не выполняется.
  static bool armed = false;
  static uint32_t highSinceMs = 0;
  static bool warnedStuck = false;

  // Диагностика: печать каждого изменения уровня на входе кнопки
  static int lastLevel = -1;
  static uint32_t lastEdgeMs = 0;
  int level = digitalRead(PAIR_BTN_PIN);
  if (level != lastLevel && (millis() - lastEdgeMs) > 50UL) {
    if (lastLevel != -1) {
      Serial.println(level == LOW ? "[BTN] Уровень LOW (нажата)" : "[BTN] Уровень HIGH (отпущена)");
    }
    lastLevel = level;
    lastEdgeMs = millis();
  }

  // Кнопка была зажата уже в момент первой проверки после включения питания:
  // считаем это удержанием при включении (сброс привязки через BTN_LONGPRESS_MS от старта).
  static bool bootChecked = false;
  static bool bootHold = false;
  if (!bootChecked) {
    bootChecked = true;
    bootHold = (level == LOW);
  }

  if (!armed) {
    if (level != LOW) {
      bootHold = false;
      if (highSinceMs == 0) {
        highSinceMs = millis();
        if (highSinceMs == 0) highSinceMs = 1;
      } else if (millis() - highSinceMs >= 300UL) {
        armed = true;
        Serial.println("[BTN] Кнопка сопряжения активна (долгое нажатие 3 с = сброс привязки)");
      }
    } else {
      highSinceMs = 0;
      if (bootHold && !fired && millis() >= BTN_LONGPRESS_MS) {
        // Удержание с момента включения питания >= 3 с
        fired = true;
        Serial.println("[BTN] Удержание при включении: сброс привязки");
        resetTuyaBinding();
      }
    }
    return;
  }

  if (digitalRead(PAIR_BTN_PIN) == LOW) {
    if (!pressed) {
      pressed = true;
      fired = false;
      pressMs = millis();
    } else if (!fired && (millis() - pressMs >= BTN_LONGPRESS_MS)) {
      fired = true;
      resetTuyaBinding();
    }
  } else {
    pressed = false;
    fired = false;
  }
}

void sendTelemetryToTuya() {
  if (!tuyaInitialized || !tuyaConnected) return;

  TuyaIoT.write(DPID_POWER,       (bool)(boilerMode != MODE_OFF));
  TuyaIoT.write(DPID_MODE,        (int)boilerMode);
  TuyaIoT.write(DPID_FAN_MAX,     (int)settings.fanMax);
  TuyaIoT.write(DPID_KINDLE_TEMP, (int)settings.kindleTemp);
  TuyaIoT.write(DPID_KINDLE_HOLD, (int)settings.kindleHoldMin);
  TuyaIoT.write(DPID_KINDLE_TIME, (int)settings.kindleTimeMin);
  TuyaIoT.write(DPID_EXT_TEMP,    (int)settings.extTemp);
  TuyaIoT.write(DPID_EXT_TIME,    (int)settings.extTimeMin);
  TuyaIoT.write(DPID_TARGET_TEMP, (int)settings.targetTemp);
  TuyaIoT.write(DPID_PUMP_TEMP,   (int)settings.pumpStartTemp);
  TuyaIoT.write(DPID_TEMP_SUPPLY, (int)round(tempSupply));
  TuyaIoT.write(DPID_TEMP_RETURN, (int)round(tempReturn));
  TuyaIoT.write(DPID_TEMP_FLUE,   (int)round(tempFlue));
  TuyaIoT.write(DPID_FAN_POWER,   (int)currentFanPower);
  TuyaIoT.write(DPID_PUMP_STATE,  (bool)pumpState);
  TuyaIoT.write(DPID_ALARM,       (bool)alarmActive);
  TuyaIoT.write(DPID_ALARM_HYST,  (int)settings.alarmHysteresis);
  TuyaIoT.write(DPID_FAULT_SUPPLY, (bool)sensFault[SENS_SUPPLY]);
  TuyaIoT.write(DPID_FAULT_RETURN, (bool)sensFault[SENS_RETURN]);
  TuyaIoT.write(DPID_FAULT_FLUE,   (bool)sensFault[SENS_FLUE]);
  TuyaIoT.write(DPID_FAULT_ZC,     (bool)zcFault);

  if (verboseDebug) {
    Serial.println("[TUYA] Телеметрия отправлена");
  }
}

// Смена режима работы. РАБОТА и ОТКЛЮЧЕНО запоминаются во флеш: после включения питания котёл вернётся в них.
// РАСТОПКА, ТУШЕНИЕ и ПЕРЕЗАПУСК временные и сами переходят дальше.
void setBoilerMode(uint8_t m, const char* why) {
  if (m >= MODE_COUNT || m == boilerMode) return;
  boilerMode = m;
  modeStartMs = millis();
  kindleHotSinceMs = 0;
  kindleFailed = false;
  burnedOut = false;
  extinctLowSinceMs = 0;
  igCount = 0; igHead = 0; igHits = 0;
  kindleStartTemp = tempSupply;
  kindleRiseHits = 0;
  fanUserOff = false;
  supervision = false;
  pidReset = true;
  isPurging = false;
  if (m == MODE_OFF) settings.boilerEnabled = false;
  else if (m != MODE_EXTINGUISH) settings.boilerEnabled = true;
  saveBoilerSettings();
  sendTelemetryToTuya();
  char b[128];
  if (why && *why) snprintf(b, sizeof(b), "[MODE] Режим: %s (%s)\n", MODE_NAMES[m], why);
  else snprintf(b, sizeof(b), "[MODE] Режим: %s\n", MODE_NAMES[m]);
  Serial.print(b);
}

// Ручное выключение вентилятора (например, на время засыпки топлива). Только в режиме РАБОТА.
void setFanUser(bool on, const char* why) {
  if (!on && boilerMode != MODE_WORK) {
    Serial.println("[FAN] Выключить вентилятор можно только в режиме РАБОТА");
    return;
  }
  if (fanUserOff == !on) return;
  fanUserOff = !on;
  fanUserOffMs = millis();
  pidReset = true;
  char b[96];
  snprintf(b, sizeof(b), "[FAN] Вентилятор %s (%s)\n", on ? "включён" : "выключен", why);
  Serial.print(b);
}

void applyDpValue(int dpid, int value) {
  bool changed = false;

  if (dpid == DPID_POWER) {
    if (value == 0) setBoilerMode(MODE_OFF, "из приложения");
    else if (boilerMode == MODE_OFF) setBoilerMode(MODE_WORK, "из приложения");
    changed = true;
  } else if (dpid == DPID_MODE) {
    setBoilerMode((uint8_t)constrain(value, 0, MODE_COUNT - 1), "из приложения");
    changed = true;
  } else if (dpid == DPID_TARGET_TEMP) {
    settings.targetTemp = constrain(value, 45, 85);
    changed = true;
  } else if (dpid == DPID_PUMP_TEMP) {
    settings.pumpStartTemp = constrain(value, 30, 65);
    changed = true;
  } else if (dpid == DPID_FAN_MAX) {
    settings.fanMax = constrain(value, 5, 100);
    changed = true;
  } else if (dpid == DPID_KINDLE_TEMP) {
    settings.kindleTemp = constrain(value, 30, 60);
    changed = true;
  } else if (dpid == DPID_KINDLE_HOLD) {
    settings.kindleHoldMin = constrain(value, 1, 10);
    changed = true;
  } else if (dpid == DPID_KINDLE_TIME) {
    settings.kindleTimeMin = constrain(value, 10, 60);
    changed = true;
  } else if (dpid == DPID_EXT_TEMP) {
    settings.extTemp = constrain(value, 30, 60);
    changed = true;
  } else if (dpid == DPID_EXT_TIME) {
    settings.extTimeMin = constrain(value, 10, 240);
    changed = true;
  } else if (dpid == DPID_ALARM_HYST) {
    settings.alarmHysteresis = constrain(value, 2, 20);
    changed = true;
  }

  if (changed) {
    saveBoilerSettings();
    sendTelemetryToTuya();
  }
}

void tuyaIoTEventCallback(tuya_event_msg_t *event) {
  tuya_event_id_t eventId = TuyaIoT.eventGetId(event);

  switch (eventId) {
    case TUYA_EVENT_BIND_START:
      Serial.println("[TUYA] Режим сопряжения: добавьте устройство в приложении Tuya");
      break;

    case TUYA_EVENT_ACTIVATE_SUCCESSED:
      Serial.println("[TUYA] Устройство активировано");
      break;

    case TUYA_EVENT_MQTT_CONNECTED:
      Serial.println("[TUYA] Подключено к облаку Tuya");
      tuyaConnected = true;
      sendTelemetryToTuya();
      break;

    case TUYA_EVENT_TIMESTAMP_SYNC:
      tal_time_set_posix(event->value.asInteger, 1);
      break;

    case TUYA_EVENT_DP_RECEIVE_OBJ: {
      uint16_t dpNum = TuyaIoT.eventGetDpNum(event);
      for (uint16_t i = 0; i < dpNum; i++) {
        uint8_t dpid = TuyaIoT.eventGetDpId(event, i);
        if (dpid == DPID_POWER || dpid == DPID_MODE || dpid == DPID_FAN_MAX || dpid == DPID_KINDLE_TEMP || dpid == DPID_KINDLE_HOLD || dpid == DPID_KINDLE_TIME || dpid == DPID_EXT_TEMP || dpid == DPID_EXT_TIME || dpid == DPID_TARGET_TEMP || dpid == DPID_PUMP_TEMP || dpid == DPID_ALARM_HYST) {
          int value = 0;
          TuyaIoT.read(event, dpid, value);
          applyDpValue(dpid, value);
        }
      }
      break;
    }

    default:
      break;
  }
}

bool initTuyaClient() {
  if (tuyaInitialized) return true;

  TuyaIoT.setEventCallback(tuyaIoTEventCallback);

  tuya_iot_license_t license;
  int rt = TuyaIoT.readBoardLicense(&license);
  if (OPRT_OK != rt) {
    license.uuid    = (char *)TUYA_DEVICE_UUID;
    license.authkey = (char *)TUYA_DEVICE_AUTH;
  }
  TuyaIoT.setLicense(license.uuid, license.authkey);

  TuyaIoT.begin(TUYA_PRODUCT_ID, PROJECT_VERSION);

  tuyaInitialized = true;
  Serial.println("[TUYA] Клиент инициализирован");
  return true;
}

// ==========================================
// 9. МОНИТОРИНГ ОТЛАДКИ ЧЕРЕЗ COM-ПОРТ
// ==========================================
void lcdPrintInfo();

void printDebugHelp() {
  Serial.println("\n=== КОМАНДЫ ОТЛАДКИ COM (115200), Version " PROJECT_VERSION " ===");
  Serial.println("  help / ?           - список команд");
  Serial.println("  status / stat      - подробный снимок датчиков, выходов и Tuya");
  Serial.println("  pair               - сбросить привязку Tuya и войти в режим сопряжения");
  Serial.println("  scan               - пересканировать шину DS18B20 и вывести ROM");
  Serial.println("  btn                - показать текущий уровень на входе кнопки сопряжения");
  Serial.println("  purge              - принудительно запустить продувку 15 с");
  Serial.println("  alarmtest          - тестово включить аварию/зуммер/насос");
  Serial.println("  alarmoff           - снять тестовую аварию");
  Serial.println("  set <target> <pump>- задать целевую T (45..85) и старт насоса (30..65)");
  Serial.println("  hyst <2..20>       - гистерезис аварии: сброс при T <= (уставка + 10) - значение");
  Serial.println("  dbg <0|1>          - выключить/включить подробный лог цикла");
  Serial.println("  fan on|off         - вентилятор вручную (только РАБОТА, сам включится через 10 минут)");
  Serial.println("  kindle <темп 30..60> <удержание 1..10 мин> <время 10..60 мин> - настройки растопки");
  Serial.println("  stopset <темп 30..60> <время 10..240 мин> - настройки ТУШЕНИЯ");
  Serial.println("  fanmax <5..100>   - ограничение максимальной мощности вентилятора, %");
  Serial.println("  lcd                - состояние ЖК-дисплея 1602 и меню");
  Serial.println("  mode <0..4|work|kindle|stop|restart|off> - режим: работа, растопка, тушение, перезапуск, отключено");
  Serial.println("====================================\n");
}

void printFullDebugStatus() {
  uint32_t zcAge = (lastZeroCrossMs > 0) ? (millis() - lastZeroCrossMs) : 0U;
  char buf[560];
  snprintf(buf, sizeof(buf),
           "\n[DBG] uptime=%lu ms | tuyaInit=%s | act=%s\n"
           "[DBG] режим=%s | target=%d C | pumpStart=%d C | alarmMax=%.1f C | hyst=%d C | latched=%s\n"
           "[DBG] supply=%.1f C (%s) | return=%.1f C (%s) | flue=%.1f C (%s)\n"
           "[DBG] pump=%s | fan=%d%% (dimEn=%s, zcAge=%lu ms, zcFault=%s) | purge=%s | alarm=%s\n",
           millis(),
           tuyaInitialized ? "YES" : "NO",
           tuyaConnected ? "YES" : "NO",
           MODE_NAMES[boilerMode],
           settings.targetTemp,
           settings.pumpStartTemp,
           (float)(settings.targetTemp + ALARM_OVER_SETPOINT),
           settings.alarmHysteresis,
           overheatLatched ? "YES" : "NO",
           tempSupply, supplySensorOk ? "OK" : "ERR",
           tempReturn, returnSensorOk ? "OK" : "ERR",
           tempFlue, flueSensorOk ? "OK" : "ERR",
           pumpState ? "ON" : "OFF",
           currentFanPower,
           dimEnabled ? "ON" : "OFF",
           (unsigned long)zcAge,
           zcFault ? "YES" : "NO",
           isPurging ? "YES" : "NO",
           alarmActive ? "YES" : "NO");
  Serial.print(buf);
  Serial.print("[DBG] faults: подача=");
  Serial.print(sensFault[SENS_SUPPLY] ? "ДА" : "нет");
  Serial.print(" обратка=");
  Serial.print(sensFault[SENS_RETURN] ? "ДА" : "нет");
  Serial.print(" дым=");
  Serial.print(sensFault[SENS_FLUE] ? "ДА" : "нет");
  Serial.print(" zero-cross=");
  Serial.println(zcFault ? "ДА" : "нет");
}

void handleSerialCommand(char* line) {
  while (*line == ' ' || *line == '\t') line++;
  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == ' ' || line[len - 1] == '\t' ||
                     line[len - 1] == '\r' || line[len - 1] == '\n')) {
    line[--len] = '\0';
  }
  if (len == 0) return;

  char logBuf[128];
  snprintf(logBuf, sizeof(logBuf), "[COM] Команда: %s\n", line);
  Serial.print(logBuf);

  if (strcmp(line, "help") == 0 || strcmp(line, "?") == 0) {
    printDebugHelp();
  } else if (strcmp(line, "status") == 0 || strcmp(line, "stat") == 0) {
    printFullDebugStatus();
  } else if (strcmp(line, "pair") == 0) {
    if (tuyaInitialized) {
      Serial.println("[COM] Сброс привязки Tuya");
      resetTuyaBinding();
    } else {
      Serial.println("[COM] Tuya не инициализирован");
    }
  } else if (strcmp(line, "btn") == 0) {
    char bt[128];
    snprintf(bt, sizeof(bt), "[COM] Кнопка GPIO%d: %s\n", (int)PAIR_BTN_PIN,
             (digitalRead(PAIR_BTN_PIN) == LOW) ? "LOW" : "HIGH");
    Serial.print(bt);
  } else if (strcmp(line, "lcd") == 0) {
    lcdPrintInfo();
  } else if (strcmp(line, "scan") == 0) {
    initDs18b20Sensors();
  } else if (strcmp(line, "purge") == 0) {
    isPurging = true;
    lastPurgeTime = millis();
    Serial.println("[COM] Запущена тестовая продувка (15 с, 40%)");
  } else if (strcmp(line, "alarmtest") == 0) {
    testAlarmForced = true;
    Serial.println("[COM] Включён тестовый режим аварии");
  } else if (strcmp(line, "alarmoff") == 0) {
    testAlarmForced = false;
    Serial.println("[COM] Тестовый режим аварии отключён");
  } else if (strncmp(line, "mode ", 5) == 0) {
    const char* a = line + 5;
    int m = -1;
    if (strcmp(a, "work") == 0) m = MODE_WORK;
    else if (strcmp(a, "kindle") == 0) m = MODE_KINDLE;
    else if (strcmp(a, "stop") == 0) m = MODE_EXTINGUISH;
    else if (strcmp(a, "restart") == 0) m = MODE_RESTART;
    else if (strcmp(a, "off") == 0) m = MODE_OFF;
    else if (a[0] >= '0' && a[0] <= '4' && a[1] == '\0') m = a[0] - '0';
    if (m < 0) Serial.println("[COM] Формат: mode <0..4|work|kindle|stop|restart|off>");
    else if ((uint8_t)m == boilerMode) Serial.println("[COM] Этот режим уже включён");
    else setBoilerMode((uint8_t)m, "команда COM");
  } else if (strcmp(line, "fan on") == 0) {
    setFanUser(true, "команда COM");
  } else if (strcmp(line, "fan off") == 0) {
    setFanUser(false, "команда COM");
  } else if (strncmp(line, "fanmax ", 7) == 0) {
    settings.fanMax = constrain(atoi(line + 7), 5, 100);
    saveBoilerSettings();
    sendTelemetryToTuya();
    char fb[96];
    snprintf(fb, sizeof(fb), "[COM] Максимум вентилятора: %d %%\n", settings.fanMax);
    Serial.print(fb);
  } else if (strncmp(line, "dbg ", 4) == 0) {
    verboseDebug = (atoi(line + 4) != 0);
    Serial.println(verboseDebug ? "[COM] Подробный лог: ВКЛ" : "[COM] Подробный лог: ВЫКЛ");
  } else if (strcmp(line, "kindle") == 0 || strncmp(line, "kindle ", 7) == 0) {
    int kt = 0, kh = 0, kn = 0;
    if (line[6] == ' ' && sscanf(line + 7, "%d %d %d", &kt, &kh, &kn) == 3) {
      settings.kindleTemp = constrain(kt, 30, 60);
      settings.kindleHoldMin = constrain(kh, 1, 10);
      settings.kindleTimeMin = constrain(kn, 10, 60);
      saveBoilerSettings();
      sendTelemetryToTuya();
    } else if (line[6] != '\0') {
      Serial.println("[COM] Формат: kindle <темп 30..60> <удержание 1..10 мин> <время 10..60 мин>");
    }
    char kb[160];
    snprintf(kb, sizeof(kb), "[COM] Растопка: РАБОТА при подаче >= %d C, удержание %d мин, не дольше %d мин\n",
             settings.kindleTemp, settings.kindleHoldMin, settings.kindleTimeMin);
    Serial.print(kb);
  } else if (strcmp(line, "stopset") == 0 || strncmp(line, "stopset ", 8) == 0) {
    int et = 0, en = 0;
    if (line[7] == ' ' && sscanf(line + 8, "%d %d", &et, &en) == 2) {
      settings.extTemp = constrain(et, 30, 60);
      settings.extTimeMin = constrain(en, 10, 240);
      saveBoilerSettings();
      sendTelemetryToTuya();
    } else if (line[7] != '\0') {
      Serial.println("[COM] Формат: stopset <темп 30..60> <время 10..240 мин>");
    }
    char eb[128];
    snprintf(eb, sizeof(eb), "[COM] Тушение: ОТКЛЮЧЕНО при подаче <= %d C, не дольше %d мин\n", settings.extTemp, settings.extTimeMin);
    Serial.print(eb);
  } else if (strncmp(line, "hyst ", 5) == 0) {
    settings.alarmHysteresis = constrain(atoi(line + 5), 2, 20);
    saveBoilerSettings();
    sendTelemetryToTuya();
    char hb[192];
    snprintf(hb, sizeof(hb), "[COM] Гистерезис аварии: %d C (сброс при T <= %.1f C)\n",
             settings.alarmHysteresis, (float)(settings.targetTemp + ALARM_OVER_SETPOINT) - (float)settings.alarmHysteresis);
    Serial.print(hb);
  } else if (strncmp(line, "set ", 4) == 0) {
    int tVal = 0, pVal = 0;
    if (sscanf(line + 4, "%d %d", &tVal, &pVal) == 2) {
      settings.targetTemp = constrain(tVal, 45, 85);
      settings.pumpStartTemp = constrain(pVal, 30, 65);
      saveBoilerSettings();
      sendTelemetryToTuya();
    } else {
      Serial.println("[COM] Формат: set <target 45..85> <pump 30..65>");
    }
  } else {
    Serial.println("[COM] Неизвестная команда. Введите 'help'");
  }
}

void pollSerialDebug() {
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      serialCmdBuf[serialCmdPos] = '\0';
      handleSerialCommand(serialCmdBuf);
      serialCmdPos = 0;
    } else if (serialCmdPos < sizeof(serialCmdBuf) - 1U) {
      serialCmdBuf[serialCmdPos++] = ch;
    }
  }
}

// ==========================================
// 10. ЛОГИКА УПРАВЛЕНИЯ КОТЛОМ (АВТОНОМНАЯ)
// ==========================================
void updateBuzzerAlarm(bool active) {
  if (!active) {
    digitalWrite(BUZZER_PIN, LOW);
    return;
  }
  unsigned long now = millis();
  if (now - lastBuzzerToggleMs >= 400UL) {
    lastBuzzerToggleMs = now;
    digitalWrite(BUZZER_PIN, !digitalRead(BUZZER_PIN));
  }
}

void pollSensorsNonBlocking() {
  unsigned long now = millis();

  if (!conversionPending) {
    if (ds18b20StartConversionAll(ONE_WIRE_BUS)) {
      conversionStartMs = now;
      conversionPending = true;
    } else {
      supplySensorOk = false;
      returnSensorOk = false;
      sensorReportOk(SENS_SUPPLY, false);
      sensorReportOk(SENS_RETURN, false);
    }
    return;
  }

  if (now - conversionStartMs < 750UL) {
    return;
  }

  conversionPending = false;

  float tSup = 0.0f;
  if (hasSupplyRom && ds18b20ReadTempByRom(ONE_WIRE_BUS, ROM_SUPPLY, &tSup)) {
    tempSupply = tSup;
    supplySensorOk = true;
  } else {
    supplySensorOk = false;
  }
  sensorReportOk(SENS_SUPPLY, supplySensorOk);

  float tRet = 0.0f;
  if (hasReturnRom && ds18b20ReadTempByRom(ONE_WIRE_BUS, ROM_RETURN, &tRet)) {
    tempReturn = tRet;
    returnSensorOk = true;
  } else {
    returnSensorOk = false;
  }
  sensorReportOk(SENS_RETURN, returnSensorOk);

  if (ds18b20StartConversionAll(ONE_WIRE_BUS)) {
    conversionStartMs = millis();
    conversionPending = true;
  }

}

// Потолок оборотов по температуре дыма. Вызывается из controlBoiler() каждые 2 с.
static void updateFlueFanCap() {
  int old = flueFanCap;
  if (flueSensorOk) {
    float over = tempFlue - (FLUE_MAX_TEMP - FLUE_SOFT_BAND);
    int target = (over <= 0.0f) ? 100 : (int)(100.0f - FLUE_CAP_SLOPE * over);
    target = constrain(target, minFanPower, 100);
    if (target < flueFanCap) flueFanCap = target;               // снижаем сразу
    else flueFanCap = (flueFanCap + 2 < target) ? flueFanCap + 2 : target;  // возвращаем не быстрее 2 % за 2 с
  } else if (flueFanCap < 100) {
    flueFanCap++;       // термопара не работает: потолок медленно возвращается к 100 %
  }
  if (flueFanCap != old && (flueFanCap == 100 || old == 100 || (flueFanCap / 10) != (old / 10))) {
    char b[128];
    snprintf(b, sizeof(b), "[FLUE] Дым %.0f °C: потолок вентилятора %d %%\n", tempFlue, flueFanCap);
    Serial.print(b);
  }
}

void controlBoiler() {
  updateFlueFanCap();
  const int fanLimit = (settings.fanMax < flueFanCap) ? settings.fanMax : flueFanCap;
  // Перегрев: включается при подаче >= уставка + 10 °C или выше 99 °C, снимается только
  // при остывании до T <= (уставка + 10) - гистерезис.
  if (supplySensorOk) {
    const float alarmLimit = (float)(settings.targetTemp + ALARM_OVER_SETPOINT);
    if (tempSupply >= alarmLimit || tempSupply > ALARM_ABS_MAX_TEMP) {
      overheatLatched = true;
    } else if (overheatLatched && tempSupply <= (alarmLimit - (float)settings.alarmHysteresis) && tempSupply <= ALARM_ABS_MAX_TEMP) {
      overheatLatched = false;
      Serial.println("[ALARM] Перегрев снят: подача остыла");
    }
  }
  bool overheat = overheatLatched;
  bool sensorFault = sensFault[SENS_SUPPLY]
                     || (STOP_ON_RETURN_FAULT && sensFault[SENS_RETURN])
                     || (STOP_ON_FLUE_FAULT && sensFault[SENS_FLUE]);

  if (testAlarmForced || sensorFault || overheat) {
    alarmActive = true;
    currentFanPower = 0;
    setFanDimmer(false, 0);
    isPurging = false;

    pumpState = true;
    digitalWrite(PUMP_RELAY_PIN, HIGH);
    updateBuzzerAlarm(true);

    static unsigned long lastAlarmLogMs = 0;
    if (millis() - lastAlarmLogMs > 3000UL) {
      lastAlarmLogMs = millis();
      if (testAlarmForced) {
        Serial.println("[ALARM] Тестовая авария активна (команда alarmoff для снятия)");
      } else if (overheat) {
        char buf[192];
        snprintf(buf, sizeof(buf), "[ALARM] Перегрев подачи: %.1f °C, сброс при <= %.1f °C\n",
                 tempSupply, (float)(settings.targetTemp + ALARM_OVER_SETPOINT) - (float)settings.alarmHysteresis);
        Serial.print(buf);
      } else {
        Serial.print("[ALARM] Неисправность датчика, котёл остановлен:");
        if (sensFault[SENS_SUPPLY]) Serial.print(" подача");
        if (sensFault[SENS_RETURN]) Serial.print(" обратка");
        if (sensFault[SENS_FLUE])   Serial.print(" дым");
        Serial.println();
      }
    }
    return;
  }

  alarmActive = false;
  updateBuzzerAlarm(false);

  if (tempSupply >= (float)settings.pumpStartTemp) {
    pumpState = true;
  } else if (tempSupply <= ((float)settings.pumpStartTemp - 2.0f)) {
    pumpState = false;
  }
  digitalWrite(PUMP_RELAY_PIN, pumpState ? HIGH : LOW);

  // Нет сигнала Zero-Cross: вентилятор заблокирован, сигнализируем (зуммер + авария в Tuya)
  if (zcFault) {
    currentFanPower = 0;
    setFanDimmer(false, 0);
    isPurging = false;
    alarmActive = true;
    updateBuzzerAlarm(true);

    static unsigned long lastZcLogMs = 0;
    if (millis() - lastZcLogMs > 3000UL) {
      lastZcLogMs = millis();
      Serial.println("[ALARM] Нет сигнала Zero-Cross: вентилятор заблокирован");
    }
    return;
  }

  // Автоматические переходы между режимами
  {
    unsigned long nowM = millis();
    if (boilerMode == MODE_KINDLE) {
      if (supplySensorOk && tempSupply - kindleStartTemp > KINDLE_FAST_RISE) {
        if (++kindleRiseHits >= 3) {       // 3 цикла подряд (6 с): одиночный сбой датчика не считается
          char b[96];
          snprintf(b, sizeof(b), "[MODE] Подача выросла более чем на 10 °C (%.1f -> %.1f °C)\n", kindleStartTemp, tempSupply);
          Serial.print(b);
          setBoilerMode(MODE_WORK, "быстрый рост температуры, растопка удалась");
        }
      } else {
        kindleRiseHits = 0;
      }
    }
    if (boilerMode == MODE_KINDLE) {
      if (supplySensorOk && tempSupply >= (float)KINDLE_EXIT_TEMP) {
        if (kindleHotSinceMs == 0) kindleHotSinceMs = nowM ? nowM : 1;
        if (nowM - kindleHotSinceMs >= KINDLE_HOLD_MS) setBoilerMode(MODE_WORK, "котёл прогрет, растопка удалась");
      } else {
        kindleHotSinceMs = 0;           // опустилась ниже предела: отсчёт 2 минут начинается заново
      }
      if (boilerMode == MODE_KINDLE && nowM - modeStartMs >= KINDLE_TIMEOUT_MS) {
        setBoilerMode(MODE_OFF, "растопка не удалась");
        kindleFailed = true;
        Serial.println("[MODE] РАСТОПКА НЕ УДАЛАСЬ: подача не достигла предела и не удержалась за отведённое время. Начните растопку сначала.");
      }
    } else if (boilerMode == MODE_OFF) {
      // Ожидание выбора режима: быстрый рост температуры значит, что котёл растопили вручную
      if (supplySensorOk) {
        float lowest = tempSupply;
        for (uint8_t i = 0; i < igCount; i++) if (igHist[i] < lowest) lowest = igHist[i];
        if (igCount >= 5 && tempSupply - lowest >= AUTOIGN_RISE) {
          if (++igHits >= AUTOIGN_CONFIRM) {
            char b[96];
            snprintf(b, sizeof(b), "[MODE] Подача выросла на %.0f °C за 2 минуты (%.1f -> %.1f °C)\n", AUTOIGN_RISE, lowest, tempSupply);
            Serial.print(b);
            setBoilerMode(MODE_KINDLE, "растопка определена по росту температуры");
          }
        } else {
          igHits = 0;
        }
        if (boilerMode == MODE_OFF) {
          igHist[igHead] = tempSupply;
          igHead = (uint8_t)((igHead + 1) % AUTOIGN_SAMPLES);
          if (igCount < AUTOIGN_SAMPLES) igCount++;
        }
      } else {
        igCount = 0; igHead = 0; igHits = 0;
      }
    } else if (boilerMode == MODE_WORK) {
      // Гашение: подача на 2 °C ниже предела погасания и не поднимается выше 60 минут
      if (supplySensorOk && tempSupply < (float)(EXT_EXIT_SUPPLY - EXTINCT_DELTA)) {
        if (extinctLowSinceMs == 0) extinctLowSinceMs = nowM ? nowM : 1;
        if (nowM - extinctLowSinceMs >= EXT_TIMEOUT_MS) {
          setBoilerMode(MODE_EXTINGUISH, "гашение: котёл погас");
          burnedOut = true;
          {
            char gb[96];
            snprintf(gb, sizeof(gb), "[MODE] ГАШЕНИЕ: подача ниже %d °C более %d минут, наддув остановлен, через %d минут ОТКЛЮЧЕНО\n", EXT_EXIT_SUPPLY - EXTINCT_DELTA, settings.extTimeMin, settings.extTimeMin);
            Serial.print(gb);
          }
        }
      } else {
        extinctLowSinceMs = 0;
      }
    } else if (boilerMode == MODE_EXTINGUISH && burnedOut) {
      // Гашение: котёл уже остыл, ждём ВРЕМЯ ТУШЕНИЯ и переходим в ОТКЛЮЧЕНО
      if (nowM - modeStartMs >= EXT_TIMEOUT_MS) setBoilerMode(MODE_OFF, "гашение закончено");
    } else if (boilerMode == MODE_EXTINGUISH || boilerMode == MODE_RESTART) {
      bool cooled = supplySensorOk && tempSupply <= (float)EXT_EXIT_SUPPLY;
      if (cooled || nowM - modeStartMs >= EXT_TIMEOUT_MS) {
        if (boilerMode == MODE_RESTART) setBoilerMode(MODE_KINDLE, "котёл остыл, растопка");
        else setBoilerMode(MODE_OFF, "котёл остыл");
      }
    }
  }

  if (boilerMode == MODE_OFF) {
    currentFanPower = 0;
    setFanDimmer(false, 0);
    isPurging = false;
    return;
  }

  if (boilerMode == MODE_EXTINGUISH || boilerMode == MODE_RESTART) {
    // Тушение: воздух не подаём, насос включён, чтобы сбросить тепло в систему
    currentFanPower = 0;
    setFanDimmer(false, 0);
    isPurging = false;
    if (!burnedOut) {                    // при гашении котёл остыл: насос работает по своему порогу
      pumpState = true;
      digitalWrite(PUMP_RELAY_PIN, HIGH);
    }
    return;
  }

  if (boilerMode == MODE_KINDLE) {
    currentFanPower = (KINDLE_FAN_POWER < fanLimit) ? KINDLE_FAN_POWER : fanLimit;
    setFanDimmer(true, currentFanPower);
    isPurging = false;
    return;
  }

  // ---- РАБОТА ----
  unsigned long now = millis();
  if (fanUserOff && now - fanUserOffMs >= FAN_USER_OFF_MAX_MS) {
    fanUserOff = false;
    pidReset = true;
    Serial.println("[FAN] Вентилятор включён автоматически: прошло 10 минут");
  }
  if (fanUserOff) {
    currentFanPower = 0;
    setFanDimmer(false, 0);
    isPurging = false;
    return;
  }

  // Контрольный режим: подача выше уставки на 5 °C и более. Вентилятор выключен,
  // раз в 10 минут продувка 15 секунд на 40 %, чтобы топливо не погасло.
  const float over = tempSupply - (float)settings.targetTemp;
  if (!supervision && over >= (float)SUPERVISION_OVER) {
    supervision = true;
    Serial.println("[MODE] Контрольный режим: подача выше уставки на 5 °C");
  } else if (supervision && over <= (float)SUPERVISION_EXIT) {
    supervision = false;
    pidReset = true;
    Serial.println("[MODE] Контрольный режим закончен, ПИД-регулирование");
  }
  if (supervision && !SUPERVISION_STOP_FAN) {
    currentFanPower = minFanPower;
    setFanDimmer(true, currentFanPower);
    isPurging = false;
    return;
  }
  if (supervision) {
    if (!isPurging && (now - lastPurgeTime >= 600000UL)) {
      isPurging = true;
      lastPurgeTime = now;
    }
    if (isPurging && now - lastPurgeTime < 15000UL) {
      currentFanPower = (40 < fanLimit) ? 40 : fanLimit;
      setFanDimmer(true, currentFanPower);
    } else {
      isPurging = false;
      currentFanPower = 0;
      setFanDimmer(false, 0);
    }
    return;
  }
  isPurging = false;

  // ПИД-регулятор: вентилятор от minFanPower до fanLimit, температура колеблется около уставки.
  const float e = (float)settings.targetTemp - tempSupply;
  float dt = 2.0f;
  if (!pidReset && pidLastMs) {
    dt = (float)(now - pidLastMs) / 1000.0f;
    if (dt < 0.5f) dt = 0.5f;
    if (dt > 10.0f) dt = 10.0f;
  }
  const float d = pidReset ? 0.0f : (tempSupply - pidLastTemp) / dt;
  pidLastTemp = tempSupply;
  pidLastMs = now;
  pidReset = false;
  const float lo = (float)minFanPower;
  const float hi = (float)((fanLimit > minFanPower) ? fanLimit : minFanPower);
  const float pTerm = PID_KP * e;
  const float dTerm = -PID_KD * d;
  float out = pTerm + pidI + dTerm;
  const bool satHi = out >= hi, satLo = out <= lo;
  if (!((satHi && e > 0.0f) || (satLo && e < 0.0f))) {     // защита от накопления интеграла
    pidI += PID_KI * e * dt;
    if (pidI < 0.0f) pidI = 0.0f;
    if (pidI > 100.0f) pidI = 100.0f;
  }
  out = pTerm + pidI + dTerm;
  if (out < lo) out = lo;
  if (out > hi) out = hi;
  currentFanPower = (int)(out + 0.5f);
  setFanDimmer(true, currentFanPower);
}

// ==========================================
// 10б. ЖК-ДИСПЛЕЙ 1602 (I2C, PCF8574) С КИРИЛЛИЦЕЙ И МЕНЮ НА 4 КНОПКАХ
// ==========================================
// Кириллица работает на любом HD44780 (ПЗУ A00 и A02): буквы, похожие на латинские,
// выводятся латинскими, остальные рисуются в 8 пользовательских символах (CGRAM).
// Текст всегда выводится ЗАГЛАВНЫМИ. На одном экране может быть не более 8 разных
// «нарисованных» букв (Б Г Д Ж И Й Л П Ф Ц Ч Ш Щ Ъ Ы Ь Э Ю Я); лишние показываются как "?".
// Обновление экрана неблокирующее: за один проход цикла пишется один символ, чтобы
// не мешать диммеру (импульс симистора формируется в loop()).
#define LCD_COLS 16
#define LCD_ROWS 2
#define LCD_RS   0x01
#define LCD_EN   0x04
#define LCD_BL   0x08

static uint8_t  lcdAddr = 0;                        // 0 = дисплей не найден
static bool     lcdReady = false;
static uint16_t lcdWant[LCD_ROWS][LCD_COLS];        // нужный текст (коды Unicode)
static uint8_t  lcdCell[LCD_ROWS][LCD_COLS];        // байты для контроллера
static uint8_t  lcdShown[LCD_ROWS][LCD_COLS];       // что показано сейчас (0xFF = неизвестно)
static uint16_t lcdSlotCp[8];                       // какая буква лежит в каждом слоте CGRAM
static uint8_t  lcdSlotDirty = 0;                   // слоты, которые надо перезаписать
static uint8_t  lcdCgRow = 0;
static int8_t   lcdCurRow = -1, lcdCurCol = -1;
static uint8_t  lcdScan = 0;

struct LcdGlyph { uint16_t cp; uint8_t row[8]; };
static const LcdGlyph LCD_GLYPHS[] = {
  {0x0411, {0x1F, 0x10, 0x10, 0x1E, 0x11, 0x11, 0x1E, 0x00}},  // Б
  {0x0413, {0x1F, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x00}},  // Г
  {0x0414, {0x07, 0x09, 0x09, 0x09, 0x09, 0x1F, 0x11, 0x11}},  // Д
  {0x0416, {0x15, 0x15, 0x15, 0x0E, 0x15, 0x15, 0x15, 0x00}},  // Ж
  {0x0418, {0x11, 0x11, 0x13, 0x15, 0x19, 0x11, 0x11, 0x00}},  // И
  {0x0419, {0x0A, 0x04, 0x11, 0x13, 0x15, 0x19, 0x11, 0x00}},  // Й
  {0x041B, {0x07, 0x09, 0x09, 0x09, 0x09, 0x09, 0x11, 0x00}},  // Л
  {0x041F, {0x1F, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x00}},  // П
  {0x0424, {0x04, 0x0E, 0x15, 0x15, 0x15, 0x0E, 0x04, 0x00}},  // Ф
  {0x0426, {0x12, 0x12, 0x12, 0x12, 0x12, 0x1F, 0x01, 0x00}},  // Ц
  {0x0427, {0x11, 0x11, 0x11, 0x0F, 0x01, 0x01, 0x01, 0x00}},  // Ч
  {0x0428, {0x15, 0x15, 0x15, 0x15, 0x15, 0x15, 0x1F, 0x00}},  // Ш
  {0x0429, {0x15, 0x15, 0x15, 0x15, 0x15, 0x15, 0x1F, 0x01}},  // Щ
  {0x042A, {0x18, 0x08, 0x08, 0x0E, 0x09, 0x09, 0x0E, 0x00}},  // Ъ
  {0x042B, {0x11, 0x11, 0x11, 0x19, 0x15, 0x15, 0x19, 0x00}},  // Ы
  {0x042C, {0x10, 0x10, 0x10, 0x1E, 0x11, 0x11, 0x1E, 0x00}},  // Ь
  {0x042D, {0x0E, 0x11, 0x01, 0x07, 0x01, 0x11, 0x0E, 0x00}},  // Э
  {0x042E, {0x12, 0x15, 0x15, 0x1D, 0x15, 0x15, 0x12, 0x00}},  // Ю
  {0x042F, {0x0F, 0x11, 0x11, 0x0F, 0x05, 0x09, 0x11, 0x00}},  // Я
};
#define LCD_GLYPH_COUNT (sizeof(LCD_GLYPHS) / sizeof(LCD_GLYPHS[0]))

static const LcdGlyph* lcdGlyphFor(uint16_t cp) {
  for (size_t i = 0; i < LCD_GLYPH_COUNT; i++) {
    if (LCD_GLYPHS[i].cp == cp) return &LCD_GLYPHS[i];
  }
  return NULL;
}

// Буквы, которые выглядят как латинские
static char lcdLookalike(uint16_t cp) {
  switch (cp) {
    case 0x0410: return 'A';  case 0x0412: return 'B';  case 0x0415: return 'E';
    case 0x041A: return 'K';  case 0x041C: return 'M';  case 0x041D: return 'H';
    case 0x041E: return 'O';  case 0x0420: return 'P';  case 0x0421: return 'C';
    case 0x0422: return 'T';  case 0x0425: return 'X';  case 0x0423: return 'Y';
    case 0x0417: return '3';
    default: return 0;
  }
}

// строчные -> заглавные, Ё -> Е
static uint16_t lcdFold(uint16_t cp) {
  if (cp >= 0x0430 && cp <= 0x044F) return cp - 0x20;
  if (cp == 0x0451 || cp == 0x0401) return 0x0415;
  return cp;
}

static bool lcdNibble(uint8_t n) {
  uint8_t v = (n & 0xF0) | LCD_BL;
  Wire.beginTransmission(lcdAddr);
  Wire.write((uint8_t)(v | LCD_EN));
  Wire.write(v);
  return Wire.endTransmission() == 0;
}

// Один байт целиком за одну I2C-транзакцию (старший и младший полубайт)
static bool lcdSend(uint8_t val, uint8_t rs) {
  uint8_t hi = (val & 0xF0) | rs | LCD_BL;
  uint8_t lo = ((val << 4) & 0xF0) | rs | LCD_BL;
  Wire.beginTransmission(lcdAddr);
  Wire.write((uint8_t)(hi | LCD_EN));
  Wire.write(hi);
  Wire.write((uint8_t)(lo | LCD_EN));
  Wire.write(lo);
  return Wire.endTransmission() == 0;
}

static void lcdPutUtf8(uint8_t row, uint8_t col, const char* s) {
  while (*s && col < LCD_COLS) {
    uint8_t b = (uint8_t)*s++;
    uint16_t cp;
    if (b < 0x80) {
      cp = b;
    } else if ((b == 0xD0 || b == 0xD1) && *s) {
      cp = (uint16_t)(((b & 0x1F) << 6) | ((uint8_t)*s++ & 0x3F));
    } else if (b >= 0xC0) {
      while (((uint8_t)*s & 0xC0) == 0x80) s++;   // прочие многобайтные символы -> "?"
      cp = '?';
    } else {
      continue;                                    // лишний байт продолжения
    }
    lcdWant[row][col++] = lcdFold(cp);
  }
}

static void lcdSetLine(uint8_t row, const char* s) {
  for (uint8_t c = 0; c < LCD_COLS; c++) lcdWant[row][c] = ' ';
  lcdPutUtf8(row, 0, s);
}

// Превращает нужный текст в байты контроллера и распределяет слоты CGRAM
static void lcdCommit() {
  bool used[8] = {false, false, false, false, false, false, false, false};
  for (uint8_t r = 0; r < LCD_ROWS; r++) {
    for (uint8_t c = 0; c < LCD_COLS; c++) {
      uint16_t cp = lcdWant[r][c];
      uint8_t out;
      if (cp >= 0x20 && cp < 0x7F && cp != '\\') {
        out = (uint8_t)cp;
      } else if (lcdLookalike(cp)) {
        out = (uint8_t)lcdLookalike(cp);
      } else if (lcdGlyphFor(cp)) {
        out = 0xFE;                                // нужен слот, назначим ниже
        for (uint8_t s = 0; s < 8; s++) {
          if (lcdSlotCp[s] == cp) { used[s] = true; out = s; break; }
        }
      } else {
        out = '?';
      }
      lcdCell[r][c] = out;
    }
  }
  for (uint8_t r = 0; r < LCD_ROWS; r++) {
    for (uint8_t c = 0; c < LCD_COLS; c++) {
      if (lcdCell[r][c] != 0xFE) continue;
      uint16_t cp = lcdWant[r][c];
      uint8_t found = 0xFF;
      for (uint8_t s = 0; s < 8; s++) {
        if (lcdSlotCp[s] == cp) { found = s; break; }   // слот назначен в этом же проходе
      }
      if (found == 0xFF) {
        for (uint8_t s = 0; s < 8; s++) {
          if (!used[s]) { found = s; lcdSlotCp[s] = cp; lcdSlotDirty |= (uint8_t)(1U << s); lcdCgRow = 0; break; }
        }
      }
      if (found == 0xFF) { lcdCell[r][c] = '?'; }
      else { used[found] = true; lcdCell[r][c] = found; }
    }
  }
}

// Один шаг обновления экрана (не более одной короткой I2C-транзакции)
static void lcdTick() {
  if (!lcdReady) return;
  if (lcdSlotDirty) {
    uint8_t s = 0;
    while (!(lcdSlotDirty & (1U << s))) s++;
    const LcdGlyph* g = lcdGlyphFor(lcdSlotCp[s]);
    lcdSend((uint8_t)(0x40 | (s << 3) | lcdCgRow), 0);
    lcdSend(g ? g->row[lcdCgRow] : 0, LCD_RS);
    lcdCurRow = -1;
    if (++lcdCgRow >= 8) { lcdCgRow = 0; lcdSlotDirty &= (uint8_t)~(1U << s); }
    return;
  }
  for (uint8_t k = 0; k < LCD_ROWS * LCD_COLS; k++) {
    uint8_t i = (uint8_t)((lcdScan + k) % (LCD_ROWS * LCD_COLS));
    uint8_t r = i / LCD_COLS, c = i % LCD_COLS;
    if (lcdShown[r][c] == lcdCell[r][c]) continue;
    if (lcdCurRow != (int8_t)r || lcdCurCol != (int8_t)c) {
      lcdSend((uint8_t)(0x80 | (r ? 0x40 : 0x00) | c), 0);
    }
    lcdSend(lcdCell[r][c], LCD_RS);
    lcdShown[r][c] = lcdCell[r][c];
    lcdCurRow = (int8_t)r;
    lcdCurCol = (int8_t)(c + 1);
    if (lcdCurCol >= LCD_COLS) lcdCurRow = -1;
    lcdScan = (uint8_t)((i + 1) % (LCD_ROWS * LCD_COLS));
    return;
  }
}

static void lcdInit() {
  Wire.begin(LCD_SDA_PIN, LCD_SCL_PIN);
  Wire.setClock(100000);
  const uint8_t cands[2] = {0x27, 0x3F};
  lcdAddr = 0;
  for (uint8_t i = 0; i < 2; i++) {
    Wire.beginTransmission(cands[i]);
    if (Wire.endTransmission() == 0) { lcdAddr = cands[i]; break; }
  }
  if (!lcdAddr) {
    Serial.println("[LCD] Дисплей не найден на I2C (адреса 0x27 и 0x3F): проверьте SDA=GPIO21, SCL=GPIO22, питание 5 В");
    return;
  }
  delay(50);
  lcdNibble(0x30); delay(5);
  lcdNibble(0x30); delay(1);
  lcdNibble(0x30); delay(1);
  lcdNibble(0x20); delay(1);
  lcdSend(0x28, 0);              // 4 бита, 2 строки, шрифт 5x8
  lcdSend(0x08, 0);              // дисплей выключен
  lcdSend(0x01, 0); delay(3);    // очистка
  lcdSend(0x06, 0);              // курсор вправо
  lcdSend(0x0C, 0);              // дисплей включён, курсор скрыт
  for (uint8_t r = 0; r < LCD_ROWS; r++) {
    for (uint8_t c = 0; c < LCD_COLS; c++) { lcdShown[r][c] = 0xFF; lcdWant[r][c] = ' '; lcdCell[r][c] = ' '; }
  }
  for (uint8_t s = 0; s < 8; s++) lcdSlotCp[s] = 0;
  lcdReady = true;
  char b[64];
  snprintf(b, sizeof(b), "[LCD] Дисплей 1602 найден, I2C 0x%02X\n", (unsigned)lcdAddr);
  Serial.print(b);
}

// ------------------------------------------
// Меню: 4 кнопки (вверх, вниз, ввод, выход)
// ------------------------------------------
#define UI_ITEM_COUNT   12
#define UI_IDLE_HOME_MS 30000UL

static const uint8_t UI_PINS[4] = {UI_BTN_UP, UI_BTN_DOWN, UI_BTN_ENTER, UI_BTN_EXIT};
static const char* const UI_NAMES[UI_ITEM_COUNT] = {"ТЕМП ОТОПЛЕНИЯ", "СТАРТ НАСОСА", "ГИСТЕРЕЗИС", "РЕЖИМ", "МАКС ВЕНТ", "ВЕНТИЛЯТОР", "ТЕМП РАСТОПКИ", "УДЕРЖ РАСТОПКИ", "ВРЕМЯ РАСТОПКИ", "ТЕМП ТУШЕНИЯ", "ВРЕМЯ ТУШЕНИЯ", "СВЯЗЬ TUYA"};

static uint8_t uiMode = 0;       // 0 = главный экран, 1 = меню, 2 = изменение значения
static uint8_t uiPage = 0;       // страница главного экрана
static uint8_t uiItem = 0;
static int     uiEditVal = 0;
static bool    uiFromModePage = false;   // выбор режима начат со страницы РЕЖИМ главного экрана
static unsigned long uiLastActMs = 0, uiLastDrawMs = 0;
static bool    uiBtnRaw[4] = {true, true, true, true};
static bool    uiBtnState[4] = {true, true, true, true};
static unsigned long uiBtnChg[4], uiBtnPress[4], uiBtnRep[4];

static int uiItemValue(uint8_t it) {
  switch (it) {
    case 0: return settings.targetTemp;
    case 1: return settings.pumpStartTemp;
    case 2: return settings.alarmHysteresis;
    case 3: return boilerMode;
    case 4: return settings.fanMax;
    case 5: return fanUserOff ? 0 : 1;
    case 6: return settings.kindleTemp;
    case 7: return settings.kindleHoldMin;
    case 8: return settings.kindleTimeMin;
    case 9: return settings.extTemp;
    case 10: return settings.extTimeMin;
    default: return 0;
  }
}

static void uiItemRange(uint8_t it, int* lo, int* hi) {
  switch (it) {
    case 0: *lo = 45; *hi = 85; break;
    case 1: *lo = 30; *hi = 65; break;
    case 2: *lo = 2;  *hi = 20; break;
    case 3: *lo = 0;  *hi = MODE_COUNT - 1; break;
    case 4: *lo = 5;  *hi = 100; break;
    case 6: *lo = 30; *hi = 60; break;
    case 7: *lo = 1;  *hi = 10; break;
    case 8: *lo = 10; *hi = 60; break;
    case 9: *lo = 30; *hi = 60; break;
    case 10: *lo = 10; *hi = 240; break;
    default: *lo = 0; *hi = 1; break;
  }
}

static void uiItemCommit(uint8_t it, int val) {
  switch (it) {
    case 0: settings.targetTemp = constrain(val, 45, 85); break;
    case 1: settings.pumpStartTemp = constrain(val, 30, 65); break;
    case 2: settings.alarmHysteresis = constrain(val, 2, 20); break;
    case 3: setBoilerMode((uint8_t)constrain(val, 0, MODE_COUNT - 1), "из меню"); return;
    case 4: settings.fanMax = constrain(val, 5, 100); break;
    case 5: setFanUser(val != 0, "из меню"); return;
    case 6: settings.kindleTemp = constrain(val, 30, 60); break;
    case 7: settings.kindleHoldMin = constrain(val, 1, 10); break;
    case 8: settings.kindleTimeMin = constrain(val, 10, 60); break;
    case 9: settings.extTemp = constrain(val, 30, 60); break;
    case 10: settings.extTimeMin = constrain(val, 10, 240); break;
    default: return;
  }
  saveBoilerSettings();
  sendTelemetryToTuya();
}

// Возвращает 1 вверх, 2 вниз, 3 ввод, 4 выход (нажатие; для вверх/вниз ещё автоповтор), 0 = нет событий
static int uiPollButtons(unsigned long now) {
  for (uint8_t i = 0; i < 4; i++) {
    bool raw = (digitalRead(UI_PINS[i]) != LOW);   // true = отпущена
    if (raw != uiBtnRaw[i]) { uiBtnRaw[i] = raw; uiBtnChg[i] = now; }
    if (now - uiBtnChg[i] >= 30UL && uiBtnState[i] != uiBtnRaw[i]) {
      uiBtnState[i] = uiBtnRaw[i];
      if (!uiBtnState[i]) { uiBtnPress[i] = now; uiBtnRep[i] = now; return i + 1; }
    }
    if (i < 2 && !uiBtnState[i] && now - uiBtnPress[i] >= 600UL && now - uiBtnRep[i] >= 120UL) {
      uiBtnRep[i] = now;
      return i + 1;
    }
  }
  return 0;
}

static void uiHandle(int ev) {
  if (uiMode == 0) {
    if (ev == 1) uiPage = (uint8_t)((uiPage + 2) % 3);
    else if (ev == 2) uiPage = (uint8_t)((uiPage + 1) % 3);
    else if (ev == 3) {
      if (uiPage == 2) {       // ВВОД на странице РЕЖИМ: сразу выбор режима работы
        uiItem = 3; uiEditVal = boilerMode; uiMode = 2; uiFromModePage = true;
      } else { uiMode = 1; uiItem = 0; uiFromModePage = false; }
    }
    else if (ev == 4) uiPage = 0;
  } else if (uiMode == 1) {
    if (ev == 1) uiItem = (uint8_t)((uiItem + UI_ITEM_COUNT - 1) % UI_ITEM_COUNT);
    else if (ev == 2) uiItem = (uint8_t)((uiItem + 1) % UI_ITEM_COUNT);
    else if (ev == 3) { if (uiItem < 11) { uiEditVal = uiItemValue(uiItem); uiMode = 2; uiFromModePage = false; } }
    else if (ev == 4) uiMode = 0;
  } else {
    int lo, hi;
    uiItemRange(uiItem, &lo, &hi);
    if (ev == 1) uiEditVal = (uiEditVal < hi) ? uiEditVal + 1 : hi;
    else if (ev == 2) uiEditVal = (uiEditVal > lo) ? uiEditVal - 1 : lo;
    else if (ev == 3) { uiItemCommit(uiItem, uiEditVal); uiMode = uiFromModePage ? 0 : 1; uiFromModePage = false; }
    else if (ev == 4) { uiMode = uiFromModePage ? 0 : 1; uiFromModePage = false; }
  }
}

static void uiFmtTemp(char* out, size_t n, float t, bool ok) {
  if (ok) snprintf(out, n, "%5.1f", t);
  else snprintf(out, n, " --.-");
}

static void uiValueText(char* out, size_t n, uint8_t it, int val) {
  if (it == 3) snprintf(out, n, "%s", MODE_NAMES[constrain(val, 0, MODE_COUNT - 1)]);
  else if (it == 4) snprintf(out, n, "%d %%", val);
  else if (it == 5) snprintf(out, n, "%s", val ? "ВКЛ" : "ВЫКЛ");
  else if (it == 7 || it == 8 || it == 10) snprintf(out, n, "%d МИН", val);
  else snprintf(out, n, "%d C", val);
}

static void uiRender() {
  char a[64], b[64], t1[16], r0[16] = "", r1[16] = "";
  if (uiMode == 0) {
    if (alarmActive) {
      uiFmtTemp(t1, sizeof(t1), tempSupply, supplySensorOk);
      snprintf(a, sizeof(a), "АВАРИЯ! %s C", t1);
      const char* why = "АВАРИЯ";
      if (testAlarmForced) why = "ТЕСТ АВАРИИ";
      else if (overheatLatched) why = "ПЕРЕГРЕВ";
      else if (sensFault[SENS_SUPPLY]) why = "ДАТЧИК ПОДАЧИ";
      else if (sensFault[SENS_RETURN]) why = "ДАТЧИК ОБРАТКИ";
      else if (sensFault[SENS_FLUE]) why = "ДАТЧИК ДЫМА";
      else if (zcFault) why = "НЕТ ZERO-CROSS";
      snprintf(b, sizeof(b), "%s", why);
    } else if (burnedOut) {
      snprintf(a, sizeof(a), "ГАШЕНИЕ");
      uiFmtTemp(t1, sizeof(t1), tempSupply, supplySensorOk);
      snprintf(b, sizeof(b), "КОТЕЛ %s C", t1);
    } else if (kindleFailed) {
      snprintf(a, sizeof(a), "РАСТОПКА");
      snprintf(b, sizeof(b), "НЕ УДАЛАСЬ");
    } else if (uiPage == 0) {
      // 65C   31.5C   40%      уставка, подача, вентилятор
      // РАСТОПКА        146C   режим, температура дыма
      char tg[8], su[12];
      snprintf(tg, sizeof(tg), "%dC", settings.targetTemp);
      if (supplySensorOk) snprintf(su, sizeof(su), "%.1fC", tempSupply);
      else snprintf(su, sizeof(su), "--.-C");
      snprintf(a, sizeof(a), "%-6s%s", tg, su);
      if (fanUserOff) snprintf(r0, sizeof(r0), "ВЫКЛ");
      else snprintf(r0, sizeof(r0), "%3d%%", currentFanPower);
      snprintf(b, sizeof(b), "%s", (boilerMode == MODE_WORK && supervision) ? "КОНТРОЛЬ" : MODE_NAMES[boilerMode]);
      if (flueSensorOk) snprintf(r1, sizeof(r1), "%3.0fC", tempFlue);
      else snprintf(r1, sizeof(r1), "---C");
    } else if (uiPage == 2) {
      snprintf(a, sizeof(a), "РЕЖИМ");
      if (boilerMode == MODE_WORK && fanUserOff) snprintf(b, sizeof(b), "РАБОТА ВЕНТ ВЫКЛ");
      else if (boilerMode == MODE_WORK && supervision) snprintf(b, sizeof(b), "РАБОТА КОНТРОЛЬ");
      else if (boilerMode == MODE_WORK || boilerMode == MODE_OFF) snprintf(b, sizeof(b), "%s", MODE_NAMES[boilerMode]);
      else snprintf(b, sizeof(b), "%s %lu М", MODE_NAMES[boilerMode], (unsigned long)((millis() - modeStartMs) / 60000UL));
    } else {
      uiFmtTemp(t1, sizeof(t1), tempReturn, returnSensorOk);
      snprintf(a, sizeof(a), "ОБРАТКА%s C", t1);
      if (flueSensorOk) snprintf(b, sizeof(b), "ДЫМ %3.0f C НАСОС%c", tempFlue, pumpState ? '+' : '-');
      else snprintf(b, sizeof(b), "ДЫМ --- C НАСОС%c", pumpState ? '+' : '-');
    }
    lcdSetLine(0, a);
    lcdSetLine(1, b);
    if (r0[0]) lcdPutUtf8(0, 12, r0);
    if (r1[0]) lcdPutUtf8(1, 12, r1);
  } else {
    char v[32];
    snprintf(a, sizeof(a), "%d %s", (int)uiItem + 1, UI_NAMES[uiItem]);
    lcdSetLine(0, a);
    if (uiMode == 1) {
      if (uiItem == 11) {
        snprintf(b, sizeof(b), "%s", tuyaConnected ? "ПОДКЛЮЧЕНО" : "НЕТ СВЯЗИ");
        lcdSetLine(1, b);
      } else {
        uiValueText(v, sizeof(v), uiItem, uiItemValue(uiItem));
        lcdSetLine(1, v);
        if (uiItem != 3) lcdPutUtf8(1, 9, "[ENTER]");
      }
    } else {
      uiValueText(v, sizeof(v), uiItem, uiEditVal);
      snprintf(b, sizeof(b), "< %s >", v);
      lcdSetLine(1, b);
      if (uiItem != 3) lcdPutUtf8(1, 10, "OK/ESC");
    }
  }
  lcdCommit();
}

static void uiInit() {
  for (uint8_t i = 0; i < 4; i++) pinMode(UI_PINS[i], INPUT_PULLUP);
  lcdInit();
  if (lcdReady) {
    lcdSetLine(0, "КОТЕЛ");
    lcdSetLine(1, "ЗАПУСК V" PROJECT_VERSION);
    lcdCommit();
  }
  uiLastActMs = millis();
}

static void uiService() {
  if (!lcdReady) return;
  unsigned long now = millis();
  int ev = uiPollButtons(now);
  if (ev) {
    uiLastActMs = now;
    uiHandle(ev);
    uiRender();
    uiLastDrawMs = now;
  } else if (now - uiLastDrawMs >= 500UL) {
    uiLastDrawMs = now;
    uiRender();
  }
  if (uiMode != 0 && now - uiLastActMs > UI_IDLE_HOME_MS) {
    uiMode = 0;
    uiRender();
  }
  lcdTick();
}

void lcdPrintInfo() {
  char b[96];
  if (lcdReady) snprintf(b, sizeof(b), "[COM] LCD: I2C 0x%02X, режим меню=%d\n", (unsigned)lcdAddr, (int)uiMode);
  else snprintf(b, sizeof(b), "[COM] LCD: не найден (SDA=GPIO%d, SCL=GPIO%d)\n", (int)LCD_SDA_PIN, (int)LCD_SCL_PIN);
  Serial.print(b);
}

// ==========================================
// 11. ЗАПУСК И ОСНОВНОЙ ЦИКЛ
// ==========================================
void setup() {
  Serial.begin(115200);
  Log.begin();
#if defined(BOILER_HAS_ESP_LOG)
  // Драйвер GPIO пишет INFO-строку на каждый pinMode(); 1-Wire делает это на каждый бит.
  // Оставляем только предупреждения и ошибки.
  esp_log_level_set("gpio", ESP_LOG_WARN);
#endif
  delay(200);
  Serial.println("\n[BOOT] Запуск Boiler_2 на платформе tuya_open, Version " PROJECT_VERSION);

  // Выходы в безопасное состояние
  pinMode(PUMP_RELAY_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(DIMMER_PWM_PIN, OUTPUT);
  digitalWrite(PUMP_RELAY_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(DIMMER_PWM_PIN, LOW);

  pinMode(PAIR_BTN_PIN, INPUT_PULLUP);
  {
    char bb[160];
    snprintf(bb, sizeof(bb), "[BOOT] Кнопка сопряжения: GPIO%d, уровень=%s\n",
             (int)PAIR_BTN_PIN, (digitalRead(PAIR_BTN_PIN) == LOW) ? "LOW" : "HIGH");
    Serial.print(bb);
  }

  printDebugHelp();
  loadBoilerSettings();
  uiInit();

  owReleaseHigh(ONE_WIRE_BUS);
  initDs18b20Sensors();

  pinMode(DIMMER_ZC_PIN, INPUT_PULLUP);
  attachInterrupt(DIMMER_ZC_PIN, onZeroCross, RISING);

  initTuyaClient();

  unsigned long startMillis = millis();
  lastPurgeTime = startMillis - 600000UL;
  lastLogicTime = startMillis - 2000UL;
}

void loop() {
  pollSerialDebug();
  serviceDimmerPulse();
  pollSensorsNonBlocking();
  serviceZeroCrossWatchdog();
  pollFlueSensor();
  serviceSensorFaults();
  buttonCheck();
  uiService();
  serviceSettingsSave();

  // Сообщить о неисправностях в Tuya сразу при изменении
  if (faultsChanged) {
    faultsChanged = false;
    sendTelemetryToTuya();
  }

  unsigned long now = millis();

  if (now - lastLogicTime >= 2000UL) {
    lastLogicTime = now;
    controlBoiler();
  }

  if (now - lastTelemetryTime >= 15000UL) {
    lastTelemetryTime = now;
    sendTelemetryToTuya();
    char buf[220];
    snprintf(buf, sizeof(buf),
             "[STAT] Подача: %.1f (%s) | Обратка: %.1f (%s) | Дым: %.1f (%s) | Насос: %s | Вент: %d%% | Авария: %s\n",
             tempSupply, supplySensorOk ? "OK" : "ERR",
             tempReturn, returnSensorOk ? "OK" : "ERR",
             tempFlue, flueSensorOk ? "OK" : "ERR",
             pumpState ? "ON" : "OFF",
             currentFanPower,
             alarmActive ? "YES" : "NO");
    Serial.print(buf);
  }
}
