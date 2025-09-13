#include <Arduino.h>
#include <Wire.h>
#include "LSM6DS3.h"
#include <Nextion.h>
#include <SPI.h>
#include <SD.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <Preferences.h>
#include <vector>
#include <algorithm>
#include <math.h>

// NEW: WiFi/Web/FS/OTA
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <LittleFS.h>
#include <Update.h>

AsyncEventSource events("/events");
// ------------------------
// Config
// ------------------------
const char *ssid = "Offroad";
const char *password = "12345678";

AsyncWebServer server(80);

// ===== Enums & Globals (kept from your existing code) =====

enum Language : uint8_t
{
  LANG_DE = 0,
  LANG_EN,
  LANG_FR,
  LANG_IT
};
Language g_lang = LANG_DE;

enum BackgroundColor : uint16_t
{
  BG_COLOR_1 = 48631,
  BG_COLOR_2 = 42260,
  BG_COLOR_3 = 25388,
  BG_COLOR_4 = 12678,
  BG_COLOR_5 = 6371
};
BackgroundColor bg_Color = BG_COLOR_4;

enum AccentColor : uint16_t
{
  AC_COLOR_1 = 65535,
  AC_COLOR_2 = 13119,
  AC_COLOR_3 = 1024,
  AC_COLOR_4 = 63488,
  AC_COLOR_5 = 32799
};
AccentColor ac_Color = AC_COLOR_2;

enum UnitSystem : uint8_t
{
  IMPERIAL = 0,
  METRIC = 1
};
volatile UnitSystem g_units = METRIC;

unsigned long lastTime = 0;
static const char *DEG = "\xB0";

inline float psi_to_bar(float psi) { return psi * 0.0689475729f; }
inline float c_to_f(float c) { return c * 9.0f / 5.0f + 32.0f; }

int scanTime = 5; // seconds
BLEScan *pBLEScan;

HardwareSerial nextion(2); // RX2=17, TX2=18
#define SD_CS 5

int ACT_PAGE = 0;
#define STARTUP 0
#define MAIN_PAGE 1
#define BATTERY_PAGE 2
#define LIGHT_PAGE 3
#define SETTINGS_PAGE 4

// ---------- ADC config (kept) ----------
const int ADC_PIN_1 = 4;
const int ADC_PIN_2 = 5;
const float GAIN = 10.0;
const int SAMPLES = 1000;
const float ADC_MAX = 4095.0;
const float VREF = 3.3;

float readVoltage(int pin)
{
  long sum = 0;
  for (int i = 0; i < SAMPLES; i++)
  {
    sum += analogRead(pin);
    delayMicroseconds(50);
  }
  float adc_avg = sum / (float)SAMPLES;
  float voltage_adc = (adc_avg / ADC_MAX) * VREF;
  return voltage_adc * GAIN;
}

// ===== Data structs (kept) =====
struct Assignment
{
  String fl, fr, rl, rr, pitch_offset, roll_offset;
};
Preferences prefs;
Assignment assign;

struct SensorData
{
  float mainVoltage, mainCurrent, mainPower, mainSoc, mainUsedAh;
  float auxVoltage, auxCurrent, auxPower, auxSoc, auxUsedAh;
  float ax, ay, az, gx, gy, gz, temp;
} sensorData;

struct DisplayData
{
  float mainVoltage, mainCurrent, mainPower, mainSoc, mainUsedAh;
  int mainBatFrame, mainAmpFrame;
  float auxVoltage, auxCurrent, auxPower, auxSoc, auxUsedAh;
  int auxBatFrame, auxAmpFrame;
  float pitch, pitchRaw, roll, rollRaw, temp;
  int pitchFrame, rollFrame;
  float tpms_fl_pres, tpms_fl_temp, tpms_fl_pwr;
  float tpms_fr_pres, tpms_fr_temp, tpms_fr_pwr;
  float tpms_rl_pres, tpms_rl_temp, tpms_rl_pwr;
  float tpms_rr_pres, tpms_rr_temp, tpms_rr_pwr;
} displayData;

LSM6DS3 Gyro(I2C_MODE, 0x6A);

// ---- TPMS ----
struct TpmsSensor
{
  std::string addr;
  float voltage = NAN;
  int temperature = INT16_MIN;
  float pressurePsi = NAN;
  int rssi = 0;
  unsigned long lastSeen = 0;
};
std::vector<TpmsSensor> g_sensors;
int g_selectedIndex = -1;
int sliderIndex = -1;

// ---- Nextion helpers (kept) ----
void nextionSetTxt(const String &id, const String &v) { nextion.print(id + ".txt=\"" + v + "\"\xFF\xFF\xFF"); }
void nextionSetNum(const String &id, int v) { nextion.print(id + ".val=" + String(v) + "\xFF\xFF\xFF"); }
void nextionSetPic(const String &id, int v) { nextion.print(id + ".pic=" + String(v) + "\xFF\xFF\xFF"); }
void nextionSetTextColor(const String &id, int v) { nextion.print(id + ".pco=" + String(v) + "\xFF\xFF\xFF"); }
void nextionSetBackgroundColor(const String &id, int v) { nextion.print(id + ".bco=" + String(v) + "\xFF\xFF\xFF"); }
void nextionSetSliderColor(const String &id, int v)
{
  nextion.print(id + ".bco=" + String(v) + "\xFF\xFF\xFF");
  nextion.print(id + ".bco1=" + String(v) + "\xFF\xFF\xFF");
}
void nextionSetComboBoxColor(const String &id, int v) { nextion.print(id + ".bco2=" + String(v) + "\xFF\xFF\xFF"); }
void nextionSetPage(String p)
{
  nextion.print("page " + p + "\xFF\xFF\xFF");
  Serial.println("page " + p + "\xFF\xFF\xFF");
}

struct TpmsDisplayCache
{
  String p, pu, t, tu, v, vu;
};
TpmsDisplayCache cacheFL, cacheFR, cacheRL, cacheRR;

inline void tpmsInvalidateCache()
{
  cacheFL = TpmsDisplayCache{};
  cacheFR = TpmsDisplayCache{};
  cacheRL = TpmsDisplayCache{};
  cacheRR = TpmsDisplayCache{};
}

static inline void updateTxtIfChanged(const String &id, const String &val, String &cache)
{
  if (val != cache)
  {
    nextionSetTxt(id, val);
    cache = val;
  }
}

// ===== App logic reused =====
String buffer = "";
unsigned long lastLog = 0;
BLEAdvertisedDeviceCallbacks *g_cb = nullptr; // fwd

// Forward decls from your original code paths
// void renderTpmsPanels();
// void renderSensorList();
// void renderAssignments();
// void applyLanguageToNextion();
// void applyColorToNextion();
// void gyroCalibrate();

// ============ Persistence ============
void loadAssignments()
{
  prefs.begin("tpms", true);
  assign.fl = prefs.getString("fl", "");
  assign.fr = prefs.getString("fr", "");
  assign.rl = prefs.getString("rl", "");
  assign.rr = prefs.getString("rr", "");
  prefs.end();
  prefs.begin("gyro", true);
  assign.pitch_offset = prefs.getString("pitch_offset", "");
  assign.roll_offset = prefs.getString("roll_offset", "");
  prefs.end();
  prefs.begin("general", true);
  g_units = (UnitSystem)prefs.getUChar("units", METRIC);
  g_lang = (Language)prefs.getUChar("lang", LANG_DE);
  bg_Color = (BackgroundColor)prefs.getUShort("BgColor", BG_COLOR_4);
  ac_Color = (AccentColor)prefs.getUShort("AcColor", AC_COLOR_2);
  prefs.end();
}
void saveAssignments()
{
  prefs.begin("tpms", false);
  prefs.putString("fl", assign.fl);
  prefs.putString("fr", assign.fr);
  prefs.putString("rl", assign.rl);
  prefs.putString("rr", assign.rr);
  prefs.end();
  prefs.begin("gyro", false);
  prefs.putString("pitch_offset", assign.pitch_offset);
  prefs.putString("roll_offset", assign.roll_offset);
  prefs.end();
  prefs.begin("general", false);
  prefs.putUChar("units", (uint8_t)g_units);
  prefs.putUChar("lang", (uint8_t)g_lang);
  prefs.putUShort("BgColor", (uint16_t)bg_Color);
  prefs.putUShort("AcColor", (uint16_t)ac_Color);
  prefs.end();
}

// ===== Utilities =====
String shortAddr(const String &mac)
{
  if (mac.length() < 5)
    return mac;
  return mac.substring(mac.length() - 5);
}

const TpmsSensor *findByMac(const String &mac)
{
  if (!mac.length())
    return nullptr;
  for (const auto &s : g_sensors)
  {
    if (mac.equalsIgnoreCase(s.addr.c_str()))
      return &s;
  }
  return nullptr;
}

// ===== Tasks =====
void Task_Sensors(void *pv)
{
  const TickType_t imuPeriod = 20 / portTICK_PERIOD_MS;  // ~50 Hz
  const TickType_t adcPeriod = 250 / portTICK_PERIOD_MS; // ~4 Hz
  TickType_t lastImu = xTaskGetTickCount();
  TickType_t lastAdc = xTaskGetTickCount();

  for (;;)
  {
    TickType_t now = xTaskGetTickCount();

    if (now - lastImu >= imuPeriod)
    {
      sensorData.ax = Gyro.readFloatAccelX();
      sensorData.ay = Gyro.readFloatAccelY();
      sensorData.az = Gyro.readFloatAccelZ();
      sensorData.gx = Gyro.readFloatGyroX();
      sensorData.gy = Gyro.readFloatGyroY();
      sensorData.gz = Gyro.readFloatGyroZ();
      sensorData.temp = Gyro.readTempC();
      lastImu = now;
    }

    if (now - lastAdc >= adcPeriod)
    {
      sensorData.mainVoltage = readVoltage(ADC_PIN_1);
      sensorData.auxVoltage = readVoltage(ADC_PIN_2);
      lastAdc = now;
    }
    vTaskDelay(1);
  }
}

int mapPitchAngleToFrame(float angle, float minA, float maxA)
{
  angle = constrain(angle, minA, maxA);
  return map(angle, minA, maxA, 27, 45);
}
int mapRollAngleToFrame(float angle, float minA, float maxA)
{
  angle = constrain(angle, minA, maxA);
  return map(angle, minA, maxA, 8, 26);
}

void Task_Calculations(void *pv)
{
  for (;;)
  {
    unsigned long now = millis();
    float dt = (now - lastTime) / 1000.0f;
    lastTime = now;

    float accel_pitch = atan2(-sensorData.ax, sqrtf(sensorData.ay * sensorData.ay + sensorData.az * sensorData.az)) * 180.0f / PI;
    float accel_roll = atan2(sensorData.ay, sensorData.az) * 180.0f / PI;
    float alpha = 0.95f;

    // immer rechnen – Web braucht es unabhängig von der Nextion-Seite
    displayData.pitchRaw = alpha * (displayData.pitchRaw + sensorData.gx * dt) + (1 - alpha) * accel_pitch;
    displayData.rollRaw = alpha * (displayData.rollRaw + sensorData.gy * dt) + (1 - alpha) * accel_roll;
    displayData.pitch = displayData.pitchRaw - assign.pitch_offset.toFloat();
    displayData.roll = displayData.rollRaw - assign.roll_offset.toFloat();
    displayData.pitchFrame = mapPitchAngleToFrame(displayData.pitch, -45, 45);
    displayData.rollFrame = mapRollAngleToFrame(displayData.roll, -45, 45);

    vTaskDelay(10 / portTICK_PERIOD_MS);
  }
}

void setPair(const char *idP, const char *idPU,
             const char *idT, const char *idTU,
             const char *idV, const char *idVU,
             TpmsDisplayCache &cache,
             const TpmsSensor *s)
{
  String pText = "--", pUnit = "--", tText = "--", tUnit = "--", vText = "--", vUnit = "--";

  if (s)
  {
    if (!isnan(s->pressurePsi))
    {
      float p = (g_units == METRIC) ? psi_to_bar(s->pressurePsi) : s->pressurePsi;
      pText = String(p, (g_units == METRIC) ? 2 : 1);
      pUnit = (g_units == METRIC) ? "bar" : "psi";
    }
    if (s->temperature != INT16_MIN)
    {
      float tc = (float)s->temperature;
      float t = (g_units == METRIC) ? tc : c_to_f(tc);
      tText = String(t, 1);
      tUnit = String(DEG) + (g_units == METRIC ? "C" : "F");
    }
    if (!isnan(s->voltage))
    {
      vText = String(s->voltage, 2);
      vUnit = "V";
    }
  }

  updateTxtIfChanged(idP, pText, cache.p);
  updateTxtIfChanged(idPU, pUnit, cache.pu);
  updateTxtIfChanged(idT, tText, cache.t);
  updateTxtIfChanged(idTU, tUnit, cache.tu);
  updateTxtIfChanged(idV, vText, cache.v);
  updateTxtIfChanged(idVU, vUnit, cache.vu);
}

void renderTpmsPanels()
{
  setPair("tFLP", "tFLPU", "tFLT", "tFLTU", "tFLV", "tFLVU", cacheFL, findByMac(assign.fl));
  setPair("tFRP", "tFRPU", "tFRT", "tFRTU", "tFRV", "tFRVU", cacheFR, findByMac(assign.fr));
  setPair("tRLP", "tRLPU", "tRLT", "tRLTU", "tRLV", "tRLVU", cacheRL, findByMac(assign.rl));
  setPair("tRRP", "tRRPU", "tRRT", "tRRTU", "tRRV", "tRRVU", cacheRR, findByMac(assign.rr));
}

// Liste rendern: tS0..tS7
void renderSensorList()
{
  const int MAX_SHOW = 6;
  for (int i = 0; i < MAX_SHOW; ++i)
  {
    String id = "tS" + String(i);
    if (i < (int)g_sensors.size())
    {
      const auto &s = g_sensors[i];

      // Druck konvertieren
      float pDisp = NAN;
      if (!isnan(s.pressurePsi))
      {
        pDisp = (g_units == METRIC) ? psi_to_bar(s.pressurePsi) : s.pressurePsi;
      }
      float pShow = isnan(pDisp) ? -1.0f : pDisp;
      const char *pUnit = (g_units == METRIC) ? "bar" : "psi";

      // Temperatur konvertieren (Sensor liefert °C)
      int tShow;
      if (s.temperature == INT16_MIN)
      {
        tShow = -99;
      }
      else
      {
        float t = (g_units == METRIC) ? (float)s.temperature : c_to_f((float)s.temperature);
        tShow = (int)lroundf(t);
      }
      const char *tUnit = (g_units == METRIC) ? "C" : "F";

      // kurze MAC
      String mac = String(s.addr.c_str());

      char line[64];
      // Beispiel: [2] aa:bb:cc  P:2.34 bar  T:23 C  U:3.0V
      snprintf(line, sizeof(line), "[%d] %s  P:%.2f %s  T:%d %s  U:%.1fV",
               i, shortAddr(mac).c_str(), pShow, pUnit, tShow, tUnit,
               isnan(s.voltage) ? -1.0f : s.voltage);
      nextionSetTxt(id, line);
    }
    else
    {
      nextionSetTxt(id, "");
    }
  }

  switch (g_selectedIndex)
  {
  case 0:
    nextionSetNum("nSel", g_selectedIndex);
    nextionSetTextColor("tS0", 65535);
    nextionSetTextColor("tS1", 19049);
    nextionSetTextColor("tS2", 19049);
    nextionSetTextColor("tS3", 19049);
    nextionSetTextColor("tS4", 19049);
    nextionSetTextColor("tS5", 19049);
    break;
  case 1:
    nextionSetNum("nSel", g_selectedIndex);
    nextionSetTextColor("tS0", 19049);
    nextionSetTextColor("tS1", 65535);
    nextionSetTextColor("tS2", 19049);
    nextionSetTextColor("tS3", 19049);
    nextionSetTextColor("tS4", 19049);
    nextionSetTextColor("tS5", 19049);
    break;
  case 2:
    nextionSetNum("nSel", g_selectedIndex);
    nextionSetTextColor("tS0", 19049);
    nextionSetTextColor("tS1", 19049);
    nextionSetTextColor("tS2", 65535);
    nextionSetTextColor("tS3", 19049);
    nextionSetTextColor("tS4", 19049);
    nextionSetTextColor("tS5", 19049);
    break;
  case 3:
    nextionSetNum("nSel", g_selectedIndex);
    nextionSetTextColor("tS0", 19049);
    nextionSetTextColor("tS1", 19049);
    nextionSetTextColor("tS2", 19049);
    nextionSetTextColor("tS3", 65535);
    nextionSetTextColor("tS4", 19049);
    nextionSetTextColor("tS5", 19049);
    break;
  case 4:
    nextionSetNum("nSel", g_selectedIndex);
    nextionSetTextColor("tS0", 19049);
    nextionSetTextColor("tS1", 19049);
    nextionSetTextColor("tS2", 19049);
    nextionSetTextColor("tS3", 19049);
    nextionSetTextColor("tS4", 65535);
    nextionSetTextColor("tS5", 19049);
    break;
  case 5:
    nextionSetNum("nSel", g_selectedIndex);
    nextionSetTextColor("tS0", 19049);
    nextionSetTextColor("tS1", 19049);
    nextionSetTextColor("tS2", 19049);
    nextionSetTextColor("tS3", 19049);
    nextionSetTextColor("tS4", 19049);
    nextionSetTextColor("tS5", 65535);
    break;
  default:
    break;
  }
}
// Zuordnung rendern: tFL/tFR/tRL/tRR
void renderAssignments()
{
  nextionSetTxt("tFL", assign.fl.length() ? "FL: " + shortAddr(assign.fl) : "--");
  nextionSetTxt("tFR", assign.fr.length() ? "FR: " + shortAddr(assign.fr) : "--");
  nextionSetTxt("tRL", assign.rl.length() ? "RL: " + shortAddr(assign.rl) : "--");
  nextionSetTxt("tRR", assign.rr.length() ? "RR: " + shortAddr(assign.rr) : "--");
}
void applyLanguageToNextion()
{
  switch (g_lang)
  {
  case LANG_DE:
    // Main Page
    nextionSetTxt("tAngleMeter", "Einstellungen");
    nextionSetTxt("PitchText", "Einstellungen");
    nextionSetTxt("RollText", "Einstellungen");
    nextionSetTxt("tTirePressure", "Einstellungen");
    // Battery Page
    nextionSetTxt("tMainBat", "Einstellungen");
    nextionSetTxt("tMCR", "Einstellungen");
    nextionSetTxt("tMPF", "Einstellungen");
    nextionSetTxt("tMRTL", "Einstellungen");
    nextionSetTxt("tMSOC", "Einstellungen");
    nextionSetTxt("tMCYC", "Einstellungen");
    nextionSetTxt("tAuxBat", "Einstellungen");
    nextionSetTxt("tACR", "Einstellungen");
    nextionSetTxt("tAPF", "Einstellungen");
    nextionSetTxt("tARTL", "Einstellungen");
    nextionSetTxt("tASOC", "Einstellungen");
    nextionSetTxt("tACYC", "Einstellungen");
    // Light Page
    nextionSetTxt("tMainLight", "Einstellungen");

    nextionSetTxt("tUnits", "Einheiten");
    nextionSetTxt("tLang", "Sprache");
    break;
  case LANG_EN:
    nextionSetTxt("tTitle", "Settings");
    nextionSetTxt("tUnits", "Units");
    nextionSetTxt("tLang", "Language");
    break;
  case LANG_FR:
    nextionSetTxt("tTitle", "Parametres");
    nextionSetTxt("tUnits", "Unites");
    nextionSetTxt("tLang", "Langue");
    break;
  case LANG_IT:
    nextionSetTxt("tTitle", "Impostazioni");
    nextionSetTxt("tUnits", "Unita");
    nextionSetTxt("tLang", "Lingua");
    break;
  }
}

void applyColorToNextion()
{
  switch (bg_Color)
  {
  case BG_COLOR_1:
    nextionSetBackgroundColor("Start.Start", BG_COLOR_1);
    nextionSetBackgroundColor("Main.Main", BG_COLOR_1);
    nextionSetBackgroundColor("Batterie.Batterie", BG_COLOR_1);
    nextionSetBackgroundColor("Light.Light", BG_COLOR_1);
    nextionSetBackgroundColor("Settings.Settings", BG_COLOR_1);
    nextionSetBackgroundColor("General.General", BG_COLOR_1);
    nextionSetBackgroundColor("Bat_Setting.Bat_Setting", BG_COLOR_1);
    nextionSetBackgroundColor("Info.Info", BG_COLOR_1);
    break;
  case BG_COLOR_2:
    nextionSetBackgroundColor("Start.Start", BG_COLOR_2);
    nextionSetBackgroundColor("Main.Main", BG_COLOR_2);
    nextionSetBackgroundColor("Batterie.Batterie", BG_COLOR_2);
    nextionSetBackgroundColor("Light.Light", BG_COLOR_2);
    nextionSetBackgroundColor("Settings.Settings", BG_COLOR_2);
    nextionSetBackgroundColor("General.General", BG_COLOR_2);
    nextionSetBackgroundColor("Bat_Setting.Bat_Setting", BG_COLOR_2);
    nextionSetBackgroundColor("Info.Info", BG_COLOR_2);
    break;
  case BG_COLOR_3:
    nextionSetBackgroundColor("Start.Start", BG_COLOR_3);
    nextionSetBackgroundColor("Main.Main", BG_COLOR_3);
    nextionSetBackgroundColor("Batterie.Batterie", BG_COLOR_3);
    nextionSetBackgroundColor("Light.Light", BG_COLOR_3);
    nextionSetBackgroundColor("Settings.Settings", BG_COLOR_3);
    nextionSetBackgroundColor("General.General", BG_COLOR_3);
    nextionSetBackgroundColor("Bat_Setting.Bat_Setting", BG_COLOR_3);
    nextionSetBackgroundColor("Info.Info", BG_COLOR_3);
    break;
  case BG_COLOR_4:
    nextionSetBackgroundColor("Start.Start", BG_COLOR_4);
    nextionSetBackgroundColor("Main.Main", BG_COLOR_4);
    nextionSetBackgroundColor("Batterie.Batterie", BG_COLOR_4);
    nextionSetBackgroundColor("Light.Light", BG_COLOR_4);
    nextionSetBackgroundColor("Settings.Settings", BG_COLOR_4);
    nextionSetBackgroundColor("General.General", BG_COLOR_4);
    nextionSetBackgroundColor("Bat_Setting.Bat_Setting", BG_COLOR_4);
    nextionSetBackgroundColor("Info.Info", BG_COLOR_4);
    break;
  case BG_COLOR_5:
    nextionSetBackgroundColor("Start.Start", BG_COLOR_5);
    nextionSetBackgroundColor("Main.Main", BG_COLOR_5);
    nextionSetBackgroundColor("Batterie.Batterie", BG_COLOR_5);
    nextionSetBackgroundColor("Light.Light", BG_COLOR_5);
    nextionSetBackgroundColor("Settings.Settings", BG_COLOR_5);
    nextionSetBackgroundColor("General.General", BG_COLOR_5);
    nextionSetBackgroundColor("Bat_Setting.Bat_Setting", BG_COLOR_5);
    nextionSetBackgroundColor("Info.Info", BG_COLOR_5);
    break;
  }

  switch (ac_Color)
  {
  case AC_COLOR_1:
    nextionSetTextColor("Main.PitchDeg", ac_Color);
    nextionSetTextColor("Main.RollDeg", ac_Color);

    nextionSetTextColor("Main.tFLPU", ac_Color);
    nextionSetTextColor("Main.tFLTU", ac_Color);
    nextionSetTextColor("Main.tFLVU", ac_Color);

    nextionSetTextColor("Main.tFRPU", ac_Color);
    nextionSetTextColor("Main.tFRTU", ac_Color);
    nextionSetTextColor("Main.tFRVU", ac_Color);

    nextionSetTextColor("Main.tRLPU", ac_Color);
    nextionSetTextColor("Main.tRLTU", ac_Color);
    nextionSetTextColor("Main.tRLVU", ac_Color);

    nextionSetTextColor("Main.tRRPU", ac_Color);
    nextionSetTextColor("Main.tRRTU", ac_Color);
    nextionSetTextColor("Main.tRRVU", ac_Color);

    nextionSetTextColor("Batterie.MainVSign", ac_Color);
    nextionSetTextColor("Batterie.MainAmpSign", ac_Color);
    nextionSetTextColor("Batterie.MainAhSign", ac_Color);
    nextionSetTextColor("Batterie.MainWSign", ac_Color);
    nextionSetTextColor("Batterie.MainHSign", ac_Color);
    nextionSetTextColor("Batterie.MainSocSign", ac_Color);

    nextionSetTextColor("Batterie.AuxVSign", ac_Color);
    nextionSetTextColor("Batterie.AuxAmpSign", ac_Color);
    nextionSetTextColor("Batterie.AuxAhSign", ac_Color);
    nextionSetTextColor("Batterie.AuxWSign", ac_Color);
    nextionSetTextColor("Batterie.AuxHSign", ac_Color);
    nextionSetTextColor("Batterie.AuxSocSign", ac_Color);

    nextionSetTextColor("Settings.LogIntSign", ac_Color);
    nextionSetTextColor("Settings.SaveIntSign", ac_Color);

    nextionSetSliderColor("General.DaySlider", ac_Color);
    nextionSetSliderColor("General.NightSlider", ac_Color);
    break;
  case AC_COLOR_2:
    nextionSetTextColor("Main.PitchDeg", ac_Color);
    nextionSetTextColor("Main.RollDeg", ac_Color);

    nextionSetTextColor("Main.tFLPU", ac_Color);
    nextionSetTextColor("Main.tFLTU", ac_Color);
    nextionSetTextColor("Main.tFLVU", ac_Color);

    nextionSetTextColor("Main.tFRPU", ac_Color);
    nextionSetTextColor("Main.tFRTU", ac_Color);
    nextionSetTextColor("Main.tFRVU", ac_Color);

    nextionSetTextColor("Main.tRLPU", ac_Color);
    nextionSetTextColor("Main.tRLTU", ac_Color);
    nextionSetTextColor("Main.tRLVU", ac_Color);

    nextionSetTextColor("Main.tRRPU", ac_Color);
    nextionSetTextColor("Main.tRRTU", ac_Color);
    nextionSetTextColor("Main.tRRVU", ac_Color);

    nextionSetTextColor("Batterie.MainVSign", ac_Color);
    nextionSetTextColor("Batterie.MainAmpSign", ac_Color);
    nextionSetTextColor("Batterie.MainAhSign", ac_Color);
    nextionSetTextColor("Batterie.MainWSign", ac_Color);
    nextionSetTextColor("Batterie.MainHSign", ac_Color);
    nextionSetTextColor("Batterie.MainSocSign", ac_Color);

    nextionSetTextColor("Batterie.AuxVSign", ac_Color);
    nextionSetTextColor("Batterie.AuxAmpSign", ac_Color);
    nextionSetTextColor("Batterie.AuxAhSign", ac_Color);
    nextionSetTextColor("Batterie.AuxWSign", ac_Color);
    nextionSetTextColor("Batterie.AuxHSign", ac_Color);
    nextionSetTextColor("Batterie.AuxSocSign", ac_Color);

    nextionSetTextColor("Settings.LogIntSign", ac_Color);
    nextionSetTextColor("Settings.SaveIntSign", ac_Color);

    nextionSetSliderColor("General.DaySlider", ac_Color);
    nextionSetSliderColor("General.NightSlider", ac_Color);
    break;
  case AC_COLOR_3:
    nextionSetTextColor("Main.PitchDeg", ac_Color);
    nextionSetTextColor("Main.RollDeg", ac_Color);

    nextionSetTextColor("Main.tFLPU", ac_Color);
    nextionSetTextColor("Main.tFLTU", ac_Color);
    nextionSetTextColor("Main.tFLVU", ac_Color);

    nextionSetTextColor("Main.tFRPU", ac_Color);
    nextionSetTextColor("Main.tFRTU", ac_Color);
    nextionSetTextColor("Main.tFRVU", ac_Color);

    nextionSetTextColor("Main.tRLPU", ac_Color);
    nextionSetTextColor("Main.tRLTU", ac_Color);
    nextionSetTextColor("Main.tRLVU", ac_Color);

    nextionSetTextColor("Main.tRRPU", ac_Color);
    nextionSetTextColor("Main.tRRTU", ac_Color);
    nextionSetTextColor("Main.tRRVU", ac_Color);

    nextionSetTextColor("Batterie.MainVSign", ac_Color);
    nextionSetTextColor("Batterie.MainAmpSign", ac_Color);
    nextionSetTextColor("Batterie.MainAhSign", ac_Color);
    nextionSetTextColor("Batterie.MainWSign", ac_Color);
    nextionSetTextColor("Batterie.MainHSign", ac_Color);
    nextionSetTextColor("Batterie.MainSocSign", ac_Color);

    nextionSetTextColor("Batterie.AuxVSign", ac_Color);
    nextionSetTextColor("Batterie.AuxAmpSign", ac_Color);
    nextionSetTextColor("Batterie.AuxAhSign", ac_Color);
    nextionSetTextColor("Batterie.AuxWSign", ac_Color);
    nextionSetTextColor("Batterie.AuxHSign", ac_Color);
    nextionSetTextColor("Batterie.AuxSocSign", ac_Color);

    nextionSetTextColor("Settings.LogIntSign", ac_Color);
    nextionSetTextColor("Settings.SaveIntSign", ac_Color);

    nextionSetSliderColor("General.DaySlider", ac_Color);
    nextionSetSliderColor("General.NightSlider", ac_Color);
    break;
  case AC_COLOR_4:
    nextionSetTextColor("Main.PitchDeg", ac_Color);
    nextionSetTextColor("Main.RollDeg", ac_Color);

    nextionSetTextColor("Main.tFLPU", ac_Color);
    nextionSetTextColor("Main.tFLTU", ac_Color);
    nextionSetTextColor("Main.tFLVU", ac_Color);

    nextionSetTextColor("Main.tFRPU", ac_Color);
    nextionSetTextColor("Main.tFRTU", ac_Color);
    nextionSetTextColor("Main.tFRVU", ac_Color);

    nextionSetTextColor("Main.tRLPU", ac_Color);
    nextionSetTextColor("Main.tRLTU", ac_Color);
    nextionSetTextColor("Main.tRLVU", ac_Color);

    nextionSetTextColor("Main.tRRPU", ac_Color);
    nextionSetTextColor("Main.tRRTU", ac_Color);
    nextionSetTextColor("Main.tRRVU", ac_Color);

    nextionSetTextColor("Batterie.MainVSign", ac_Color);
    nextionSetTextColor("Batterie.MainAmpSign", ac_Color);
    nextionSetTextColor("Batterie.MainAhSign", ac_Color);
    nextionSetTextColor("Batterie.MainWSign", ac_Color);
    nextionSetTextColor("Batterie.MainHSign", ac_Color);
    nextionSetTextColor("Batterie.MainSocSign", ac_Color);

    nextionSetTextColor("Batterie.AuxVSign", ac_Color);
    nextionSetTextColor("Batterie.AuxAmpSign", ac_Color);
    nextionSetTextColor("Batterie.AuxAhSign", ac_Color);
    nextionSetTextColor("Batterie.AuxWSign", ac_Color);
    nextionSetTextColor("Batterie.AuxHSign", ac_Color);
    nextionSetTextColor("Batterie.AuxSocSign", ac_Color);

    nextionSetTextColor("Settings.LogIntSign", ac_Color);
    nextionSetTextColor("Settings.SaveIntSign", ac_Color);

    nextionSetSliderColor("General.DaySlider", ac_Color);
    nextionSetSliderColor("General.NightSlider", ac_Color);
    break;
  case AC_COLOR_5:
    nextionSetTextColor("Main.PitchDeg", ac_Color);
    nextionSetTextColor("Main.RollDeg", ac_Color);

    nextionSetTextColor("Main.tFLPU", ac_Color);
    nextionSetTextColor("Main.tFLTU", ac_Color);
    nextionSetTextColor("Main.tFLVU", ac_Color);

    nextionSetTextColor("Main.tFRPU", ac_Color);
    nextionSetTextColor("Main.tFRTU", ac_Color);
    nextionSetTextColor("Main.tFRVU", ac_Color);

    nextionSetTextColor("Main.tRLPU", ac_Color);
    nextionSetTextColor("Main.tRLTU", ac_Color);
    nextionSetTextColor("Main.tRLVU", ac_Color);

    nextionSetTextColor("Main.tRRPU", ac_Color);
    nextionSetTextColor("Main.tRRTU", ac_Color);
    nextionSetTextColor("Main.tRRVU", ac_Color);

    nextionSetTextColor("Batterie.MainVSign", ac_Color);
    nextionSetTextColor("Batterie.MainAmpSign", ac_Color);
    nextionSetTextColor("Batterie.MainAhSign", ac_Color);
    nextionSetTextColor("Batterie.MainWSign", ac_Color);
    nextionSetTextColor("Batterie.MainHSign", ac_Color);
    nextionSetTextColor("Batterie.MainSocSign", ac_Color);

    nextionSetTextColor("Batterie.AuxVSign", ac_Color);
    nextionSetTextColor("Batterie.AuxAmpSign", ac_Color);
    nextionSetTextColor("Batterie.AuxAhSign", ac_Color);
    nextionSetTextColor("Batterie.AuxWSign", ac_Color);
    nextionSetTextColor("Batterie.AuxHSign", ac_Color);
    nextionSetTextColor("Batterie.AuxSocSign", ac_Color);

    nextionSetTextColor("Settings.LogIntSign", ac_Color);
    nextionSetTextColor("Settings.SaveIntSign", ac_Color);

    nextionSetSliderColor("General.DaySlider", ac_Color);
    nextionSetSliderColor("General.NightSlider", ac_Color);
    break;
  }
}
void gyroCalibrate()
{
  assign.pitch_offset = displayData.pitchRaw;
  assign.roll_offset = displayData.rollRaw;
}

// Zuordnung: MAC → Index in g_sensors (oder -1)
int indexOfMac(const String &mac)
{
  for (size_t i = 0; i < g_sensors.size(); ++i)
  {
    if (mac.equalsIgnoreCase(g_sensors[i].addr.c_str()))
      return (int)i;
  }
  return -1;
}

// Sensorliste upsert nach MAC
// void upsertSensor(const BLEAdvertisedDevice &dev, float v, int t, float p)
void upsertSensor(BLEAdvertisedDevice &dev, float v, int t, float p)
{
  std::string mac = dev.getAddress().toString();
  int idx = -1;
  for (size_t i = 0; i < g_sensors.size(); ++i)
  {
    if (g_sensors[i].addr == mac)
    {
      idx = (int)i;
      break;
    }
  }
  if (idx < 0)
  {
    TpmsSensor s;
    s.addr = mac;
    s.rssi = dev.getRSSI();
    s.voltage = v;
    s.temperature = t;
    s.pressurePsi = p;
    s.lastSeen = millis();
    g_sensors.push_back(s);
  }
  else
  {
    g_sensors[idx].rssi = dev.getRSSI();
    g_sensors[idx].voltage = v;
    g_sensors[idx].temperature = t;
    g_sensors[idx].pressurePsi = p;
    g_sensors[idx].lastSeen = millis();
  }
}

// ---------- BLE Callback ----------
class MyAdvertisedDeviceCallbacks : public BLEAdvertisedDeviceCallbacks
{
  void onResult(BLEAdvertisedDevice advertisedDevice)
  {
    if (!advertisedDevice.haveName())
      return;
    if (advertisedDevice.getName() != "BR")
      return; // dein Sensorname

    // Optional: Serial.printf("Found BR Device: %s\n", advertisedDevice.toString().c_str());

    float voltage = NAN;
    int temperature = INT16_MIN;
    float pressurePsi = NAN;

    if (advertisedDevice.haveManufacturerData())
    {
      std::string mfg = advertisedDevice.getManufacturerData();
      String s(mfg.c_str());
      uint8_t bytes[100] = {0};
      size_t len = std::min((size_t)99, s.length());
      memcpy(bytes, s.c_str(), len);

      // Protokoll (wie in deinem Kommentar):
      // [80][bat][temp][p_hi][p_lo][chk1][chk2]
      voltage = (float)bytes[1] / 10.0f;
      temperature = bytes[2];
      uint16_t p10 = ((uint16_t)bytes[3] << 8) | bytes[4];
      pressurePsi = (float)p10 / 10.0f;
    }

    upsertSensor(advertisedDevice, voltage, temperature, pressurePsi);
  }
};

static String rgb565ToHex(uint16_t c)
{
  uint8_t r = (c >> 11) & 0x1F;
  uint8_t g = (c >> 5) & 0x3F;
  uint8_t b = c & 0x1F;
  r = (r * 527 + 23) >> 6; // 5→8 Bit
  g = (g * 259 + 33) >> 6; // 6→8 Bit
  b = (b * 527 + 23) >> 6; // 5→8 Bit
  char buf[8];
  snprintf(buf, sizeof(buf), "#%02X%02X%02X", r, g, b);
  return String(buf);
}

static String makeThemeJSON()
{
  String j = "{";
  j += "\"bg\":\"" + rgb565ToHex((uint16_t)bg_Color) + "\",";
  j += "\"accent\":\"" + rgb565ToHex((uint16_t)ac_Color) + "\"";
  j += "}";
  return j;
}

// ===== Nextion RX parser (commands from your HMI) =====
void processCommand(const String &cmd)
{
  if (cmd == "MainPage")
  {
    ACT_PAGE = MAIN_PAGE;
    nextionSetPage("Main");
    return;
  }
  if (cmd == "BatPage")
  {
    ACT_PAGE = BATTERY_PAGE;
    nextionSetPage("Batterie");
    return;
  }
  if (cmd == "LightPage")
  {
    ACT_PAGE = LIGHT_PAGE;
    nextionSetPage("Light");
    return;
  }
  if (cmd == "SetPage")
  {
    ACT_PAGE = SETTINGS_PAGE;
    nextionSetPage("Settings");
    return;
  }
  if (cmd.startsWith("sel="))
  {
    g_selectedIndex = cmd.substring(4).toInt();
    renderSensorList();
    return;
  }
  if (cmd.startsWith("set="))
  {
    if (g_selectedIndex < 0 || g_selectedIndex >= (int)g_sensors.size())
      return;
    String mac = String(g_sensors[g_selectedIndex].addr.c_str());
    String which = cmd.substring(4);
    which.toUpperCase();
    if (which == "FL")
      assign.fl = mac;
    else if (which == "FR")
      assign.fr = mac;
    else if (which == "RL")
      assign.rl = mac;
    else if (which == "RR")
      assign.rr = mac;
    renderAssignments();
    return;
  }
  if (cmd == "SaveGeneral")
  {
    saveAssignments();
    nextionSetPage("Settings");
    return;
  }
  if (cmd == "rescan")
  {
    nextionSetTxt("tMsg", "Neuscan ausgelöst");
    return;
  }
  if (cmd.startsWith("unit="))
  {
    String v = cmd.substring(5);
    v.toLowerCase();
    if (v == "toggle")
      g_units = (g_units == METRIC) ? IMPERIAL : METRIC;
    else if (v == "metric")
      g_units = METRIC;
    else if (v == "imperial")
      g_units = IMPERIAL;
    saveAssignments();
    renderSensorList();
    renderTpmsPanels();
    nextionSetTxt("tMsg", (g_units == METRIC) ? "Einheit: metrisch" : "Einheit: imperial");
    return;
  }
  if (cmd == "resetGyro")
  {
    gyroCalibrate();
    saveAssignments();
    return;
  }
  if (cmd.startsWith("Daylight=") || cmd.startsWith("Nightlight="))
  {
    sliderIndex = cmd.substring(cmd.indexOf('=') + 1).toInt();
    nextionSetTxt("t8", String(sliderIndex) + "%");
    return;
  }
  if (cmd.startsWith("lang="))
  {
    int idx = cmd.substring(5).toInt();
    if (idx >= (int)LANG_DE && idx <= (int)LANG_IT)
    {
      g_lang = (Language)idx;
      applyLanguageToNextion();
    }
    else
    {
      nextionSetTxt("tMsg", "Ungueltiger Sprachindex");
    }
    return;
  }
  if (cmd.startsWith("BcCol="))
  {
    bg_Color = (BackgroundColor)cmd.substring(6).toInt();
    applyColorToNextion();
    events.send(makeThemeJSON().c_str(), "theme", millis());
    return;
  }
  if (cmd.startsWith("AcCol="))
  {
    ac_Color = (AccentColor)cmd.substring(6).toInt();
    applyColorToNextion();
    events.send(makeThemeJSON().c_str(), "theme", millis());
    return;
  }
}

void Task_NextionRX(void *pv)
{
  static String rx;
  for (;;)
  {
    while (nextion.available())
    {
      uint8_t b = nextion.read();
      rx += (char)b;
      if (rx.endsWith("\xFF\xFF\xFF"))
      {
        rx.replace("\xFF\xFF\xFF", "");
        rx.trim();
        if (rx.length())
          processCommand(rx);
        rx = "";
      }
      else if (b == '\n')
      {
        rx.trim();
        if (rx.length())
          processCommand(rx);
        rx = "";
      }
    }
    vTaskDelay(10 / portTICK_PERIOD_MS);
  }
}

void Task_HMI_Update(void *pv)
{
  static uint8_t lastPage = 255;

  // falls du hier schon solche Statics hast, diese verwenden:
  static int lastPF = -1, lastRF = -1, lastPitch = 999, lastRoll = 999;
  static float lastMainV = NAN;

  for (;;)
  {
    // === NEU: Beim Seitenwechsel auf MAIN alles neu senden ===
    if (ACT_PAGE != lastPage)
    {
      if (ACT_PAGE == MAIN_PAGE)
      {
        tpmsInvalidateCache(); // TPMS-Zeilen einmal „vergessen“
        lastPF = lastRF = -1;  // Bildframes neu pushen
        lastPitch = lastRoll = 999;
        lastMainV = NAN;
        renderTpmsPanels(); // sofort einmal ausgeben
      }
      lastPage = ACT_PAGE;
    }

    char buf[10];
    switch (ACT_PAGE)
    {
    case STARTUP:
      applyLanguageToNextion();
      applyColorToNextion();
      nextion.print("ref 0\xFF\xFF\xFF");
      nextion.print("dim=100\xFF\xFF\xFF");
      nextion.print("tm0.en=1\xFF\xFF\xFF");
      break;
    case MAIN_PAGE:
      renderTpmsPanels();
      nextionSetTxt("tPitchAngle", String(displayData.pitch, 0));
      nextionSetTxt("tRollAngle", String(displayData.roll, 0));
      nextionSetPic("pPitchPic", displayData.pitchFrame);
      nextionSetPic("pRollPic", displayData.rollFrame);
      break;
    case BATTERY_PAGE:
      dtostrf(sensorData.mainVoltage, 4, 1, buf);
      nextionSetTxt("MainVolt", buf);
      break;
    case SETTINGS_PAGE:
      renderSensorList();
      renderAssignments();
      nextionSetTxt("tRRaw", String(displayData.rollRaw) + DEG);
      nextionSetTxt("tRoll", String(displayData.roll) + DEG);
      nextionSetTxt("tPRaw", String(displayData.pitchRaw) + DEG);
      nextionSetTxt("tPitch", String(displayData.pitch) + DEG);
      break;
    default:
      break;
    }
    vTaskDelay(100 / portTICK_PERIOD_MS);
  }
}

void Task_RelaisControl(void *pv)
{
  for (;;)
  { /* TODO: map lightsState -> GPIOs & maybe fetch /toggle from web */
    vTaskDelay(100 / portTICK_PERIOD_MS);
  }
}

void Task_TPMS(void *pv)
{
  for (;;)
  {
    BLEScanResults found = pBLEScan->start(scanTime, false);
    pBLEScan->clearResults();
    vTaskDelay(5000 / portTICK_PERIOD_MS);
  }
}

void Task_Logger(void *pv)
{
  for (;;)
  {
    char line[128];
    snprintf(line, sizeof(line), "%.2f,%.2f,%.2f,%.1f,%.2f\n", sensorData.mainVoltage, sensorData.mainCurrent, sensorData.mainPower, sensorData.mainSoc, sensorData.mainUsedAh);
    buffer += line; /* write every 10 min if SD enabled */
    vTaskDelay(1000 / portTICK_PERIOD_MS);
  }
}

// ====== Minimal JSON (no ArduinoJson needed) ======
String jsonEscape(const String &s)
{
  String o;
  for (size_t i = 0; i < s.length(); ++i)
  {
    char c = s[i];
    if (c == '"' || c == '\\')
      o += '\\', o += c;
    else if (c == '\n')
      o += "\\n";
    else
      o += c;
  }
  return o;
}

static inline float nz(float v) { return isfinite(v) ? v : 0.0f; }

String makeStatusJSON()
{
  String j = "{";
  j += "\"units\":\"";
  j += (g_units == METRIC ? "metric" : "imperial");
  j += "\",";
  j += "\"angles\":{\"pitch\":" + String(nz(displayData.pitch), 1) +
       ",\"roll\":" + String(nz(displayData.roll), 1) + "},";
  j += "\"pitchFrame\":" + String(displayData.pitchFrame) +
       ",\"rollFrame\":" + String(displayData.rollFrame) + ",";
  j += "\"batteries\":{\"mainV\":" + String(nz(sensorData.mainVoltage), 2) +
       ",\"auxV\":" + String(nz(sensorData.auxVoltage), 2) + "}";
  j += "}";
  return j;
}

String makeTpmsJSON()
{
  auto sensorToJson = [&](const String &mac) -> String
  {
    const TpmsSensor *s = findByMac(mac);
    String j = "{";
    j += "\"mac\":\"" + jsonEscape(mac) + "\"";
    if (s)
    {
      if (!isnan(s->pressurePsi))
      {
        float p = (g_units == METRIC) ? psi_to_bar(s->pressurePsi) : s->pressurePsi;
        j += ",\"pressure\":" + String(p, (g_units == METRIC) ? 2 : 1);
        j += ",\"p_unit\":\"" + String(g_units == METRIC ? "bar" : "psi") + "\"";
      }
      if (s->temperature != INT16_MIN)
      {
        float tc = (float)s->temperature;
        float t = (g_units == METRIC) ? tc : c_to_f(tc);
        j += ",\"temp\":" + String(t, 1);
        j += ",\"t_unit\":\"" + String(g_units == METRIC ? "C" : "F") + "\"";
      }
      if (!isnan(s->voltage))
      {
        j += ",\"voltage\":" + String(s->voltage, 2);
      }
    }
    j += "}";
    return j;
  };
  String j = "{";
  j += "\"fl\":" + sensorToJson(assign.fl) + ",";
  j += "\"fr\":" + sensorToJson(assign.fr) + ",";
  j += "\"rl\":" + sensorToJson(assign.rl) + ",";
  j += "\"rr\":" + sensorToJson(assign.rr) + "}";
  return j;
}

// ====== Web/AP & OTA ======
void setupWeb()
{
  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, password);
  Serial.println("AP gestartet: " + WiFi.softAPIP().toString());

  if (!LittleFS.begin())
  {
    Serial.println("LittleFS start failed");
  }

  // 1) APIs ZUERST
  server.on("/api/status", HTTP_GET, [](AsyncWebServerRequest *req)
            {
    String j = makeStatusJSON(); req->send(200, "application/json", j); });
  server.on("/api/tpms", HTTP_GET, [](AsyncWebServerRequest *req)
            {
    String j = makeTpmsJSON(); req->send(200, "application/json", j); });
  server.on("/api/unit", HTTP_POST, [](AsyncWebServerRequest *req)
            {
    if (req->hasParam("u", true)) {
      String u = req->getParam("u", true)->value(); u.toLowerCase();
      if (u=="metric") g_units=METRIC; else if (u=="imperial") g_units=IMPERIAL;
      saveAssignments();
    }
    req->send(200, "application/json", "{\"ok\":1}"); });
  server.on("/api/assign", HTTP_POST, [](AsyncWebServerRequest *req)
            {
    if (req->hasParam("pos",true) && req->hasParam("mac",true)) {
      String pos=req->getParam("pos",true)->value(); String mac=req->getParam("mac",true)->value();
      pos.toUpperCase();
      if(pos=="FL") assign.fl=mac; else if(pos=="FR") assign.fr=mac;
      else if(pos=="RL") assign.rl=mac; else if(pos=="RR") assign.rr=mac;
      saveAssignments();
    }
    req->send(200, "application/json", "{\"ok\":1}"); });

  // Optional zum Debuggen:
  server.onNotFound([](AsyncWebServerRequest *req)
                    {
    Serial.printf("404: %s\n", req->url().c_str());
    req->send(404, "text/plain", "Not found"); });

  // SSE bei Connect: einmal Theme & Status schicken
  events.onConnect([](AsyncEventSourceClient *c)
                   {
  c->send(makeThemeJSON().c_str(), "theme", millis());
  c->send(makeStatusJSON().c_str(), "status", millis()); });

  // WICHTIG: SSE-Handler registrieren
  server.addHandler(&events);

  // Theme-API
  server.on("/api/theme", HTTP_GET, [](AsyncWebServerRequest *req)
            { req->send(200, "application/json", makeThemeJSON()); });
  server.on("/api/tpms", HTTP_GET, [](AsyncWebServerRequest *req)
            { req->send(200, "application/json", makeTpmsJSON()); });

  // (optional, aber gut für Bild-Performance)
  server.serveStatic("/images", LittleFS, "/images")
      .setCacheControl("public, max-age=31536000");

  // danach dein:
  server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
  server.begin();
}

void Task_WebPush(void *)
{
  for (;;)
  {
    String j = makeStatusJSON();
    events.send(j.c_str(), "status", millis()); // event "status"
    vTaskDelay(50 / portTICK_PERIOD_MS);        // 20 Hz
  }
}

// ====== Boot helpers ======
bool waitReady(uint32_t ms = 2000)
{
  String line;
  uint32_t t0 = millis();
  while (millis() - t0 < ms)
  {
    while (nextion.available())
    {
      char c = nextion.read();
      if (c == '\n')
      {
        if (line == "READY")
          return true;
        line = "";
      }
      else if (c != '\r')
        line += c;
    }
  }
  return false;
}

// =========================
// setup / loop
// =========================
void setup()
{
  Serial.begin(9600);
  nextion.begin(921600, SERIAL_8N1, 17, 18);
  waitReady();

  BLEDevice::init("");
  pBLEScan = BLEDevice::getScan();
  pBLEScan->setAdvertisedDeviceCallbacks(new MyAdvertisedDeviceCallbacks());
  pBLEScan->setActiveScan(true);
  pBLEScan->setInterval(100);
  pBLEScan->setWindow(99);
  analogReadResolution(12);
  Gyro.begin(); // ignore error for brevity
  loadAssignments();

  // Start tasks
  xTaskCreatePinnedToCore(Task_Sensors, "Sensors", 4096, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(Task_Calculations, "Calc", 4096, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(Task_NextionRX, "NextionRX", 4096, NULL, 1, NULL, 1);
  xTaskCreatePinnedToCore(Task_HMI_Update, "HMI", 4096, NULL, 1, NULL, 1);
  xTaskCreatePinnedToCore(Task_Logger, "Logger", 4096, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(Task_RelaisControl, "Relais", 2048, NULL, 1, NULL, 1);
  xTaskCreatePinnedToCore(Task_TPMS, "TPMS", 4096, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(Task_WebPush, "SSE", 4096, NULL, 1, NULL, 0);
  // Web last so JSON sees initialized globals
  setupWeb();
}

void loop() { /* nothing – all tasks */ }
