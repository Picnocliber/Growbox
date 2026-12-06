#include <Arduino.h>
#include <Wire.h>               // для DS3231
#include <string.h>
#include <LovyanGFX.hpp>        // для дисплея ILI9341
#include <RTClib.h>             // DS3231
#include <OneWire.h>            // 1-Wire
#include <DallasTemperature.h>  // DS18B20
#include <DHT.h>                // DHT11
#include "Font_Cyrillic.h"      // шрифт с кириллицей
#include <Keypad.h>

// --------------------------------------------------------------------------
//  Дисплей ILI9341 (SPI)
// --------------------------------------------------------------------------
class LGFX : public lgfx::LGFX_Device
{
  lgfx::Panel_ILI9341 _panel_instance;
  lgfx::Bus_SPI       _bus_instance;

public:
  LGFX(void)
  {
    { // --- SPI-шина ---
      auto cfg = _bus_instance.config();
      cfg.spi_host    = SPI2_HOST;      // ESP32-S3: SPI2_HOST
      cfg.spi_mode    = 0;              // режим 0 для ILI9341
      cfg.freq_write  = 27000000;       // 27 МГц (при артефактах — 10000000)
      cfg.freq_read   = 16000000;
      cfg.spi_3wire   = false;          // MISO не подключен
      cfg.use_lock    = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk = 12;                // SCK  дисплея
      cfg.pin_mosi = 11;                // MOSI (SDI) дисплея
      cfg.pin_miso = -1;                // MISO не подключен
      cfg.pin_dc   = 9;                 // DC (RS, A0)
      _bus_instance.config(cfg);
      _panel_instance.setBus(&_bus_instance);
    }
    { // --- Панель ---
      auto cfg = _panel_instance.config();
      cfg.pin_cs   = 10;                // CS
      cfg.pin_rst  = 8;                 // RST
      cfg.pin_busy = -1;
      cfg.panel_width      = 240;
      cfg.panel_height     = 320;
      cfg.offset_x         = 0;
      cfg.offset_y         = 0;
      cfg.offset_rotation  = 0;
      cfg.dummy_read_pixel = 8;
      cfg.dummy_read_bits  = 1;
      cfg.readable         = true;
      cfg.invert           = false;     // если цвета как «негатив» — true
      cfg.rgb_order        = false;     // если красный<->синий перепутаны — true
      cfg.dlen_16bit       = false;
      cfg.bus_shared       = false;     // SD-карты на шине нет
      _panel_instance.config(cfg);
    }
    setPanel(&_panel_instance);
  }
};
static LGFX tft;


// --------------------------------------------------------------------------
//  Пины
// --------------------------------------------------------------------------
static constexpr int8_t PIN_DS3231_SDA      = 1;   // SDA от DS3231
static constexpr int8_t PIN_DS3231_SCL      = 2;   // SCL от DS3231
static constexpr int8_t PIN_LDR_RAW         = 3;   // Фоторезистор №2 обычный двухпиновый
static constexpr int8_t PIN_DS18b20_OneWire = 4;   // DS18B20
static constexpr int8_t PIN_DHT_1           = 5;   // DHT11 №1
static constexpr int8_t PIN_DHT_2           = 6;   // DHT11 №2
static constexpr int8_t PIN_LDR_MODULE      = 7;   // фоторезистор №1 модулем
// ILI9341: RST=8, DC=9, CS=10, SDI=11, SCK=12 (настроено в классе LGFX ниже)
static constexpr int8_t PIN_RELAY_PUMP      = 13;  // реле 1 — помпа
static constexpr int8_t PIN_RELAY_HEAT      = 14;  // реле 2 — нагреватель
static constexpr int8_t PIN_SONAR_TRIG      = 15;  // HC-SR04 TRIG
static constexpr int8_t PIN_SONAR_ECHO      = 16;  // HC-SR04 ECHO 
static constexpr int8_t PIN_TDS_SIGNAL      = 17;  // TDS
static constexpr int8_t PIN_BUZZER          = 47;  // пищалка: активный модуль (HIGH = звук)
static constexpr int8_t PIN_PUMP_DRV        = 21;  // насос через драйвер (HIGH = работа) 

// --------------------------------------------------------------------------
//  Управления устройствами
// --------------------------------------------------------------------------
#define RELAY_ON   HIGH    // модуль реле с джампером на HIGH
#define RELAY_OFF  LOW
#define BUZZER_ON  HIGH   // активная пищалка    
#define BUZZER_OFF LOW    
#define PUMP_ON    HIGH   // драйвер насоса 
#define PUMP_OFF   LOW
#define ROWS  5           // количество строк клавиатуры
#define COLS  4           // количество столбцов клавиатуры

// --------------------------------------------------------------------------
//  Объекты датчиков
// --------------------------------------------------------------------------
static RTC_DS3231        rtc;                           // DS3231
static OneWire           oneWire(PIN_DS18b20_OneWire);  // DS18B20
static DallasTemperature ds18b20(&oneWire);             // DS18B20
static DHT               dht1(PIN_DHT_1, DHT11);        // DHT11 №1 
static DHT               dht2(PIN_DHT_2, DHT11);        // DHT11 №2


// --------------------------------------------------------------------------
//  Состояние   
// --------------------------------------------------------------------------
static bool  rtcFound = false;      // DS3231 отвечает по I2C 
static bool  ds18b20Found  = false;      // DS18B20 найден на шине 1-Wire

// --------------------------------------------------------------------------
// Показания (последнее значение)
// --------------------------------------------------------------------------
static float ds18b20Temp = NAN;            // температура с DS18B в °C
static float dht1Temp = NAN;               // температура с DHT111 №1 в °C
static float dht2Temp = NAN;               // температура с DHT11 №2 в °C
static float dht1Hum = NAN;                // влажность с DHT11 №1 в %
static float dht2Hum = NAN;                // влажность с DHT11 №2 в %
static float sonarDistCm = NAN;            // расстояние с HC-SR04 в см
static float tdsPPM = NAN;                 // TDS в ppm
static float ldrRaw1 = NAN, ldrRaw2 = NAN;  // фоторезисторы в люксах

struct DeviceStatus {
  bool heaterOn = false;
  bool waterPumpOn = false;
  bool oxygenPumpOn = false;  
  bool fanOn = false;
  bool fan1On = false;
  bool fan2On = false;
};

static DeviceStatus deviceStatus;

// --------------------------------------------------------------------------
//  Обновления данных с датчиков
// --------------------------------------------------------------------------
// --- Период ---
static const uint32_t PERIOD_DS18B20 = 2000;   // DS18B20
static const uint32_t PERIOD_DHT     = 2000;   // DHT11 
static const uint32_t PERIOD_SONAR   = 500;    // HC-SR04
static const uint32_t PERIOD_TDS     = 5000;   // TDS (питание включается только на замер)
static const uint32_t PERIOD_LDR     = 500;    // фоторезисторы
static const uint32_t PERIOD_TIME    = 1000;   // время
static const uint32_t PERIOD_TIME_UPDATE = 500;   // время

// --- Время последнего обновления ---
static uint32_t ds18b20_last_update = 0;     // DS18B20
static uint32_t dht_last_update = 0;         // DHT11
static uint32_t tds_last_update = 0;         // TDS
static uint32_t sonar_last_update = 0;       // HC-SR04
static uint32_t ldr_last_update = 0;         // фоторезисторы
static uint32_t time_last_update = 0;        // время


// --------------------------------------------------------------------------
//  Геометрия экрана (320x240, поворот 1)
// --------------------------------------------------------------------------
static constexpr int16_t SCR_W        = 320;  // ширина экрана
static constexpr int16_t SCR_H        = 240;  // высота экрана
static constexpr int16_t TIME_Y       = 4;    // строка времени (шрифт 24 px) для главного меню
static constexpr int16_t DATE_Y       = 34;   // строка даты   (шрифт 16 px) для главного меню
static constexpr int16_t MAIN_TITLE_Y = 60;   // заголовок «ГЛАВНОЕ МЕНЮ» (шрифт 24 px)
static constexpr int16_t SUB_TITLE_Y  = 20;   // заголовок меню (шрифт 24 px)
static constexpr int16_t LIST_X       = 8;    // левый отступ строк меню
static constexpr int16_t VALUE_X      = 200;  // левый край зоны значений
static constexpr int16_t VALUE_Y      = 50;   // верхний край зоны значений

static constexpr int16_t MAIN_MENU_LINES [] = {
    100,  // строка 1
    130,  // строка 2
    160,  // строка 3
};

static constexpr int16_t SUB_MENU_LINES [] = {
    50,  // строка 1
    69,  // строка 2
    88,  // строка 3
    107,  // строка 4
    126,  // строка 5
    145,  // строка 6
    164,  // строка 7
    183,  // строка 8
    202,  // строка 9
    221,  // строка 10
};

// --------------------------------------------------------------------------
//  Меню
// --------------------------------------------------------------------------
enum MenuId : uint8_t {
  MENU_MAIN,       // главное меню
  MENU_SENSORS,    // меню датчиков
  MENU_DEVICES,    // меню устройств
  MENU_SETTINGS,   // меню параметров установки
};

static MenuId currentMenu = MENU_MAIN; // текущее меню


// --------------------------------------------------------------------------
//  Отрисовка: часы и дата (верхний блок, в обоих меню)
// --------------------------------------------------------------------------
static void drawClock(bool position)
{
    static int8_t s_lastSec = -1, s_lastDay = -1;
    static bool prevPosition = 0;
    tft.setTextColor(TFT_WHITE);

    if (rtcFound) 
    {
       const DateTime t = rtc.now();
       const int8_t sec = t.second(), day = t.day();

       if (sec != s_lastSec || position != prevPosition) {                       // время — раз в секунду или если изменилось меню
            s_lastSec = sec;
            String str = String(t.hour()) + ":" + (t.minute() < 10 ? "0" : "") + String(t.minute()) + ":" + (sec < 10 ? "0" : "") + String(sec);
            if (position)
            {
                tft.setFont(&Font_Cyr16);
                tft.fillRect(0, 0, tft.textWidth(str), 16, TFT_BLACK);  
                tft.drawString(str, 0, 0);
            }
            else
            {
                tft.setFont(&Font_Cyr24);
                tft.fillRect(0, TIME_Y, SCR_W, 24, TFT_BLACK);
                tft.drawString(str, (SCR_W - tft.textWidth(str)) / 2, TIME_Y);
            }
            
       }
        if (day != s_lastDay && !position || position != prevPosition && !position) {                       // дата — раз в сутки или если изменилось меню
            s_lastDay = day;
            String str = (day < 10 ? "0" : "") + String(day) + "." + (t.month() < 10 ? "0" : "") + String(t.month()) + "." + String(t.year());
            tft.setFont(&Font_Cyr16);
            tft.setTextColor(TFT_WHITE);
            tft.fillRect(0, DATE_Y, SCR_W, 16, TFT_BLACK);
            tft.drawString(str, (SCR_W - tft.textWidth(str)) / 2, DATE_Y);
        }  
    } 
    else  {
        if (position) {
          tft.setFont(&Font_Cyr16);
          tft.fillRect(0, 0, tft.textWidth("--:--:--"), 16, TFT_BLACK);
          tft.drawString("--:--:--", 0, 0);
        }
        else {
          tft.setFont(&Font_Cyr24);
          tft.fillRect(0, TIME_Y, SCR_W, 24, TFT_BLACK);
          tft.drawString("--:--:--", (SCR_W - tft.textWidth("--:--:--")) / 2, TIME_Y);
          tft.fillRect(0, DATE_Y, SCR_W, 16, TFT_BLACK);
          tft.setFont(&Font_Cyr16);
          tft.drawString("--.--.----", (SCR_W - tft.textWidth("--.--.----")) / 2, DATE_Y);
        }
    }
    prevPosition = position;
}

// --------------------------------------------------------------------------
// Получение показаний HC-SR04
// --------------------------------------------------------------------------
static float getSonarDistance()
{
    digitalWrite(PIN_SONAR_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_SONAR_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_SONAR_TRIG, LOW);

    // таймаут 30 мс ~ 5 м; pulseIn вернёт 0, если эхо не пришло
    const unsigned long us = pulseIn(PIN_SONAR_ECHO, HIGH, 30000);
    if (us == 0) return NAN;
    return (us * 0.0343) / 2;     // скорость звука ~ 343 м/с
}

// --------------------------------------------------------------------------
// Получение показаний TDS
// --------------------------------------------------------------------------
static float getTDS()
{
    uint16_t sum = 0;
    for (int i = 0; i < 10; i++) {
        sum += analogRead(PIN_TDS_SIGNAL);
        delay(5);
    }
    float avg = sum / 10; // усреднение 10 измерений
    if (avg < 0.1) return NAN; // если среднее значение слишком мало, считаем TDS равным 0

    float voltage = avg * 3.3 / 4095; // перевод АЦП в напряжение
    float compVolt;
    if (ds18b20Temp == NAN || ds18b20Temp < 0 || ds18b20Temp > 80) compVolt = voltage; // если температура некорректна, не делаем компенсацию
    else compVolt = voltage / (1.0 + 0.02 * (ds18b20Temp - 25.0)); // компенсация напряжения с учётом температуры

    float ppm = (133.42 * compVolt * compVolt * compVolt - 255.86 * compVolt * compVolt + 857.39 * compVolt) * 0.5; // пересчёт в ppm
    return ppm;
}

// --------------------------------------------------------------------------
// Получение показаний фоторезисторов
// --------------------------------------------------------------------------
static void getLDR()
{
    float ldr1 = (float)analogRead(PIN_LDR_MODULE) / 4095 * 3.3; // перевод АЦП в напряжение
    float ldr2 = (float)analogRead(PIN_LDR_RAW) / 4095 * 3.3; // перевод АЦП в напряжение
    Serial.println("LDR1: "+String(ldr1)+", LDR2: "+String(ldr2));
    if (ldr1 > 0 && ldr1 < 3.3) {
      float res1 = (3.3 * 10000 / ldr1) - 10000;
      ldrRaw1 = pow(250593.6168 / res1, 1.4285714286);
    } 
    else ldrRaw1 = NAN;

    if (ldr2 > 0 && ldr2 < 3.3) {
      float res2 = (3.3 * 10000 / ldr2) - 10000;
      ldrRaw2 = pow(250593.6168 / res2, 1.4285714286);
    } 
    else ldrRaw2 = NAN;
}

// --------------------------------------------------------------------------
// Инициализация клавиатуры
// --------------------------------------------------------------------------
char keymap[ROWS][COLS]=
{
  {'A','B','#','*'},
  {'1','2','3','U'},
  {'4','5','6','D'},
  {'7','8','9','C'},
  {'L','0','R','E'}
};
static uint8_t rowPins[ROWS] = {48, 45, 46, 18, 38}; // пины строк клавиатуры
static uint8_t colPins[COLS] = {42, 41, 40, 39}; // пины столбцов клавиатуры
Keypad keypad = Keypad(makeKeymap(keymap), rowPins, colPins, ROWS, COLS);

// --------------------------------------------------------------------------
// Меню
// --------------------------------------------------------------------------
void drawMainMenu()
{
  currentMenu = MENU_MAIN;
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE);
  tft.setFont(&Font_Cyr24);
  tft.drawString("ГЛАВНОЕ МЕНЮ", (SCR_W - tft.textWidth("ГЛАВНОЕ МЕНЮ")) / 2, MAIN_TITLE_Y);
  tft.drawString("1. Датчики", LIST_X, MAIN_MENU_LINES[0]);
  tft.drawString("2. Устройства", LIST_X, MAIN_MENU_LINES[1]);
  tft.drawString("3. Параметры установки", LIST_X, MAIN_MENU_LINES[2]);
}

void drawSensorsMenu()
{
  if (currentMenu != MENU_SENSORS) { 
    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(TFT_WHITE);
    tft.setFont(&Font_Cyr24);
    tft.drawString("Датчики", (SCR_W - tft.textWidth("Датчики")) / 2, SUB_TITLE_Y);
    tft.setFont(&Font_Cyr16);
    tft.drawString("1. Влажность (1 эт.)", LIST_X, SUB_MENU_LINES[0]);
    tft.drawString("2. Температура (1 эт.)", LIST_X, SUB_MENU_LINES[1]);
    tft.drawString("3. Освещенность (1 эт.)", LIST_X, SUB_MENU_LINES[2]);
    tft.drawString("4. Влажность (2 эт.)", LIST_X, SUB_MENU_LINES[3]);
    tft.drawString("5. Температура (2 эт.)", LIST_X, SUB_MENU_LINES[4]);
    tft.drawString("6. Освещенность (2 эт.)", LIST_X, SUB_MENU_LINES[5]);
    tft.drawString("7. Уровень воды", LIST_X, SUB_MENU_LINES[6]);
    tft.drawString("8. TDS", LIST_X, SUB_MENU_LINES[7]);
    tft.drawString("9. Температура воды", LIST_X, SUB_MENU_LINES[8]);
    tft.drawString("Esc. Выход", LIST_X, SUB_MENU_LINES[9]);
  }
  currentMenu = MENU_SENSORS;
  
  tft.fillRect(VALUE_X, VALUE_Y, SCR_W - VALUE_X, SCR_H - VALUE_Y, TFT_BLACK);
  tft.setTextColor(TFT_WHITE);
  tft.setFont(&Font_Cyr16);
  if (isnan(dht1Hum)) {
    tft.drawString("N/A", VALUE_X, SUB_MENU_LINES[0]);
  } else {
    tft.drawString(String(dht1Hum) + "%", VALUE_X, SUB_MENU_LINES[0]);
  }
  if (isnan(dht1Temp)) {
    tft.drawString("N/A", VALUE_X, SUB_MENU_LINES[1]);
  } else {
    tft.drawString(String(dht1Temp) + "°C", VALUE_X, SUB_MENU_LINES[1]);
  }
  if (isnan(ldrRaw1)) {
    tft.drawString("N/A", VALUE_X, SUB_MENU_LINES[2]);
  } else {
    tft.drawString(String(ldrRaw1) + "лк", VALUE_X, SUB_MENU_LINES[2]);
  }
  if (isnan(dht2Hum)) {
    tft.drawString("N/A", VALUE_X, SUB_MENU_LINES[3]);
  } else {
    tft.drawString(String(dht2Hum) + "%", VALUE_X, SUB_MENU_LINES[3]);
  }
  if (isnan(dht2Temp)) {
    tft.drawString("N/A", VALUE_X, SUB_MENU_LINES[4]);
  } else {
    tft.drawString(String(dht2Temp) + "°C", VALUE_X, SUB_MENU_LINES[4]);
  }
  if (isnan(ldrRaw2)) {
    tft.drawString("N/A", VALUE_X, SUB_MENU_LINES[5]);
  } else {
    tft.drawString(String(ldrRaw2) + "лк", VALUE_X, SUB_MENU_LINES[5]);
  }
  if (isnan(sonarDistCm)) {
    tft.drawString("N/A", VALUE_X, SUB_MENU_LINES[6]);
  } else {
    tft.drawString(String(sonarDistCm) + "см", VALUE_X, SUB_MENU_LINES[6]);
  }
  if (isnan(tdsPPM)) {
    tft.drawString("N/A", VALUE_X, SUB_MENU_LINES[7]);
  } else {
    tft.drawString(String(tdsPPM) + "ppm", VALUE_X, SUB_MENU_LINES[7]);
  }
  if (isnan(ds18b20Temp)) {
    tft.drawString("N/A", VALUE_X, SUB_MENU_LINES[8]);
  } else {
    tft.drawString(String(ds18b20Temp) + "°C", VALUE_X, SUB_MENU_LINES[8]);
  }
}

void drawDevicesMenu() {
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE);
  // Заголовок
  tft.setFont(&Font_Cyr24);
  tft.drawString("Устройства", (SCR_W - tft.textWidth("Устройства")) / 2, SUB_TITLE_Y);
  // Пункты меню
  tft.setFont(&Font_Cyr16);
  tft.drawString("1. Помпа", LIST_X, SUB_MENU_LINES[0]);
  tft.drawString("2. Нагреватель", LIST_X, SUB_MENU_LINES[1]);
  tft.drawString("3. Насос", LIST_X, SUB_MENU_LINES[2]);
  tft.drawString("4. Вентилятор", LIST_X, SUB_MENU_LINES[3]);
  tft.drawString("5. Вентилятор (1 эт.)", LIST_X, SUB_MENU_LINES[4]);
  tft.drawString("6. Вентилятор (2 эт.)", LIST_X, SUB_MENU_LINES[5]);
  tft.drawString("Esc. Выход", LIST_X, SUB_MENU_LINES[6]);
  // Статусы устройств
  tft.setFont(&Font_Cyr16);
  tft.drawString(deviceStatus.waterPumpOn ? "Вкл" : "Выкл", VALUE_X, SUB_MENU_LINES[0]);
  tft.drawString(deviceStatus.heaterOn ? "Вкл" : "Выкл", VALUE_X, SUB_MENU_LINES[1]);
  tft.drawString(deviceStatus.oxygenPumpOn ? "Вкл" : "Выкл", VALUE_X, SUB_MENU_LINES[2]);
  tft.drawString(deviceStatus.fanOn ? "Вкл" : "Выкл", VALUE_X, SUB_MENU_LINES[3]);
  tft.drawString(deviceStatus.fan1On ? "Вкл" : "Выкл", VALUE_X, SUB_MENU_LINES[4]);
  tft.drawString(deviceStatus.fan2On ? "Вкл" : "Выкл", VALUE_X, SUB_MENU_LINES[5]);
  currentMenu = MENU_DEVICES;
}

void drawSettingsMenu() {
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE);
  tft.setFont(&Font_Cyr24);
  tft.drawString("Параметры", (SCR_W - tft.textWidth("Параметры")) / 2, SUB_TITLE_Y);
  tft.setFont(&Font_Cyr16);
  tft.drawString("1. Температура воздуха", LIST_X, SUB_MENU_LINES[0]);
  tft.drawString("2. Влажность воздуха", LIST_X, SUB_MENU_LINES[1]);
  tft.drawString("3. Температура воды", LIST_X, SUB_MENU_LINES[2]);
  tft.drawString("4. Освещение", LIST_X, SUB_MENU_LINES[3]);
  tft.drawString("5. Удобрения", LIST_X, SUB_MENU_LINES[4]);
  tft.drawString("Esc. Выход", LIST_X, SUB_MENU_LINES[5]);
  currentMenu = MENU_SETTINGS;
}

void setup()
{
  Serial.begin(115200);
  analogReadResolution(12);  // значения 0..4095

  // --- Инициализация реле, пищалки и насоса ---
  digitalWrite(PIN_RELAY_PUMP, RELAY_OFF);
  digitalWrite(PIN_RELAY_HEAT, RELAY_OFF);
  digitalWrite(PIN_BUZZER,     BUZZER_OFF);
  digitalWrite(PIN_PUMP_DRV,   PUMP_OFF);
  pinMode(PIN_RELAY_PUMP, OUTPUT);
  pinMode(PIN_RELAY_HEAT, OUTPUT);
  pinMode(PIN_BUZZER,     OUTPUT);
  pinMode(PIN_PUMP_DRV,   OUTPUT);

  // --- HC-SR04 ---
  pinMode(PIN_SONAR_TRIG, OUTPUT);
  pinMode(PIN_SONAR_ECHO, INPUT);
  digitalWrite(PIN_SONAR_TRIG, LOW);

  // --- Инициализация DS3231 --- 
  Wire.begin(PIN_DS3231_SDA, PIN_DS3231_SCL);
  Wire.setClock(400000);
  rtcFound = rtc.begin();
  if (rtcFound && (rtc.lostPower() || (rtc.now() < DateTime(__DATE__, __TIME__)))) {
    rtc.adjust(DateTime(__DATE__, __TIME__)); // время компиляции прошивки
  }

  // --- Инициализация дисплея ---
  tft.init();
  tft.setRotation(3);
  
  // --- Инициализация DS18B20 ---
  ds18b20.begin();
  ds18b20Found = (ds18b20.getDeviceCount() > 0);
  ds18b20.setWaitForConversion(false); //асинхронный режим, чтобы не блокировать выполнение программы во время измерения температуры
  ds18b20.setResolution(12); // разрешение 12 бит (0.0625 °C)
  if (ds18b20Found) {
    ds18b20.requestTemperatures(); // первый запрос температуры
    delay(800); // DS18B20 может обновляться только раз в 750 мс при этом разрешении
    float tempC = ds18b20.getTempCByIndex(0);
    if (tempC == DEVICE_DISCONNECTED_C) {
      ds18b20Temp = NAN; // если датчик не отвечает, помечаем его как не найденный
    }
    else {
      ds18b20Temp = tempC; // получаем температуру с датчика
    }
  }

  // --- DHT11 ---
  dht1.begin();
  dht2.begin();

  // --- Настройка антидребезга клавиатуры ---
  keypad.setDebounceTime(20);

  drawMainMenu();
}

void loop()
{ 
  // --- Вывод времени ---
  if (currentMenu == MENU_MAIN) drawClock(0);
  else drawClock(1);

  // --- Отрисовка интерфейса ---
  if (keypad.getKeys() && keypad.key[0].stateChanged && keypad.key[0].kstate == PRESSED) {
    char key = keypad.key[0].kchar;
    switch (key) {
      case 'C':
        if (currentMenu != MENU_MAIN) drawMainMenu();
        break;
      case '1':
        if (currentMenu == MENU_MAIN) {
          drawSensorsMenu();
        }
        if (currentMenu == MENU_DEVICES) {
          deviceStatus.waterPumpOn = !deviceStatus.waterPumpOn;
          digitalWrite(PIN_RELAY_PUMP, deviceStatus.waterPumpOn ? RELAY_ON : RELAY_OFF);
          drawDevicesMenu();
        }
        break;
      case '2':
        if (currentMenu == MENU_MAIN) {
          drawDevicesMenu();
        } else if (currentMenu == MENU_DEVICES) {
          deviceStatus.heaterOn = !deviceStatus.heaterOn;
          digitalWrite(PIN_RELAY_HEAT, deviceStatus.heaterOn ? RELAY_ON : RELAY_OFF);
          drawDevicesMenu();
        }
        break;
      case '3':
        if (currentMenu == MENU_MAIN) {
          drawSettingsMenu();
        }
        if (currentMenu == MENU_DEVICES) {
          deviceStatus.oxygenPumpOn = !deviceStatus.oxygenPumpOn;
          digitalWrite(PIN_PUMP_DRV, deviceStatus.oxygenPumpOn ? PUMP_ON : PUMP_OFF);
          drawDevicesMenu();
        }
        break;
      case '4':
        if (currentMenu == MENU_DEVICES) {
          deviceStatus.fanOn = !deviceStatus.fanOn;
          drawDevicesMenu();
        }
        break;
      case '5':
        if (currentMenu == MENU_DEVICES) {
          deviceStatus.fan1On = !deviceStatus.fan1On;
          drawDevicesMenu();
        }
        break;
      case '6':
        if (currentMenu == MENU_DEVICES) {
          deviceStatus.fan2On = !deviceStatus.fan2On;
          drawDevicesMenu();
        }
        break;
    }
  }

  const uint32_t now = millis(); // текущее время в миллисекундах (с момента запуска программы)

  // --- Обновление температуры с DS18B20 ---
  if (now - ds18b20_last_update >= PERIOD_DS18B20) {        // читаем прошлый замер
    ds18b20_last_update = now;                         // запускаем следующий
    if (ds18b20Found) {
      float tempC = ds18b20.getTempCByIndex(0);
      if (tempC == DEVICE_DISCONNECTED_C) {
        ds18b20Temp = NAN; // если датчик не отвечает, помечаем его как не найденный
      }
      else {
        ds18b20Temp = tempC; // получаем температуру с датчика
      }
      ds18b20.requestTemperatures();
    }
  }

  // --- DHT11 ---
  if (now - dht_last_update >= PERIOD_DHT) {
    dht_last_update = now;
    dht1Temp = dht1.readTemperature();
    dht1Hum = dht1.readHumidity();
    dht2Temp = dht2.readTemperature();
    dht2Hum = dht2.readHumidity();
  }

  // --- HC-SR04 ---
  if (now - sonar_last_update >= PERIOD_SONAR) {  
    sonar_last_update = now;
    sonarDistCm = getSonarDistance();
  }

  // --- TDS ---
  if (now - tds_last_update >= PERIOD_TDS) {
    tds_last_update = now;
    tdsPPM = getTDS();
  }

  // --- Фоторезистор ---
  if (now - ldr_last_update >= PERIOD_LDR) {  // фоторезисторы
    ldr_last_update = now;
    getLDR();
  }
  
  // --- Обновление показаний в меню датчиков ---
  if (currentMenu == MENU_SENSORS) {
    if (now - time_last_update >= PERIOD_TIME_UPDATE) {
      time_last_update = now;
      drawSensorsMenu();
    }
  } 

}