/*
  ESP32 Lüftersteuerung (Platine ESP32 FAN CTRL v1.2) - Arduino v0.2.0 OTA
  für reversierende 0-10-V-Lüfter (LUNOS ego: 0 V / 5 V Stillstand / 10 V)

  Aufbau wie die Airodor-Firmware v0.6.x.

  Implementiert:
  - WLAN, MQTT, Home Assistant MQTT Discovery
  - OTA (startet erst mit WLAN, Neustart nach WLAN-Verlust)
  - Stufe 0..3, Volumenstrom je Stufe in HA einstellbar
  - Pendel (beide Lüfter gleichläufig, wird synchronisiert), Pendel_Single
    (Lüfter gegenläufig, Gerät allein ausgeglichen), Abluft, Zuluft
  - Master/Slave: nur Pendel wird invers synchronisiert. Protokoll und Zeitschema
    sind dieselben wie in der Airodor-Firmware v0.6.x, das Gerät kann also auch
    einem AirOdor-Master folgen.
  - Pendelverbund: Der Slave folgt dem Master nur, wenn er in HA eingeschaltet ist,
    mit eigenem Volumenstrom, und meldet das den AirOdor (ab v0.6.2). Diese passen
    dann ihre Stufe an, damit sich die Volumenströme aufheben.
  - 0-10-V-Ausgänge über DAC mit Rampe, Umkehrschutz und Kalibrierung je Kanal
  - 12-V-Lüfterversorgung und Klappe mit Vor- und Nachlauf
  - DS18B20 je Kanal, SGP40 (VOC-Index), optional SHT4x (Temperatur/Feuchte)
  - Filterlaufzeit + Filteralarm + Filterreset aus Home Assistant
  - P1 Feuchte (2 %rF Hysterese), P2 Temperatur (1 °C), P3 VOC (30 Punkte)
  - persistente Einstellungen im Flash (verzögert und nur bei Änderung)
  - Messung der Wärmerückgewinnung je Kanal im Pendelbetrieb (Außentemperatur aus HA)
  - Watchdog 30 s
*/

#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <PubSubClient.h>
#include <Wire.h>
#include <Preferences.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Adafruit_SGP40.h>   // nur für den Sensirion-VOC-Algorithmus
#include <esp_task_wdt.h>
#include "secrets.h"

static const char FW_VERSION[] = "0.2.0";

#ifndef DIRECTION_INVERT
#define DIRECTION_INVERT 0    // 1 = Zuluft und Abluft vertauscht
#endif

// ---------------- Hardware (Netzliste Platine v1.2, Schaltplan Rev. 1.1) ----------------
static constexpr uint8_t PIN_FAN_SUPPLY = 23;        // FAN_EN: Q2/Q1, 12 V an J2 + J4, Pull-down R24
static constexpr uint8_t PIN_DAMPER     = 4;         // DAMPER_EN: Q3, J13 Klappe 12 V, Pull-down R26
static constexpr uint8_t PIN_AOUT[2]    = {25, 26};  // DAC1/DAC2 -> J3 / J5 (0-10 V)
static constexpr uint8_t PIN_DQ[2]      = {32, 33};  // DS18B20 an J6 / J7, Pull-up R15/R16
static constexpr uint8_t PIN_SDA = 21;               // J8 VOC I2C, Pull-up R17/R18
static constexpr uint8_t PIN_SCL = 22;

static constexpr uint8_t SGP40_ADDR = 0x59;
static constexpr uint8_t SHT4X_ADDR = 0x44;

// DAC -> R5+R6 (2 x 10k) / R19 (1M) -> OPV mit 1 + R9/R10 = 3,2: Vollausschlag 10,35 V
static constexpr float AOUT_FULL_SCALE_V = 3.30f * 1000.0f / 1020.0f * 3.2f;

// LUNOS-Kennlinie wie im HA-Paket (angenommen), je Lüfter: 0 V = 20 m³/h Richtung A,
// 5 V = Stillstand, 10 V = 20 m³/h Richtung B, dazwischen linear.
// Ohne DIRECTION_INVERT ist Zuluft unter 5 V.
// Alle Volumenströme in HA gelten für das Gerät (Summe beider Lüfter).
static constexpr float V_NEUTRAL       = 5.0f;
static constexpr float FAN_FLOW_MAX    = 20.0f;               // m³/h je Lüfter bei 5 V Abstand
static constexpr float DEVICE_FLOW_MAX = 2.0f * FAN_FLOW_MAX; // m³/h, beide Lüfter
static constexpr float DEVICE_FLOW_MIN = 2.0f;                // kleinster Wert je Stufe
static constexpr float NEUTRAL_BAND_V  = 0.05f;

// ---------------- Zeiten und Grenzwerte ----------------

// Filterwechsel nach 90 Tagen Lüfterlaufzeit.
static constexpr uint32_t FILTER_LIMIT_MIN = 129600UL;

// Pendelzyklus wie Airodor-Firmware v0.6.x, d = Laufzeit je Richtung (abhängig von der Stufe):
//   0..2 s neutral | 2..2+d Phase A | 2+d..4+d neutral | 4+d..4+2d Phase B
//   Stufe 1: d = 70 s, Stufe 2: d = 60 s, Stufe 3: d = 50 s
// Pendel:        Phase A beide Lüfter Abluft, Phase B beide Zuluft (wie AirOdor).
//                Der Slave läuft mit derselben Uhr, aber mit vertauschten Phasen.
// Pendel_Single: Phase A Kanal 1 Abluft / Kanal 2 Zuluft, Phase B umgekehrt.
static constexpr uint32_t PENDEL_PAUSE_MS = 2000UL;
static constexpr uint32_t PENDEL_DIRECTION_MS[4] = {70000UL, 70000UL, 60000UL, 50000UL};  // Index = Stufe

// Die Steuerspannung ändert sich höchstens mit der Rampe aus HA. Vor einer
// Richtungsumkehr fährt der Kanal auf 5 V und steht dort mindestens REVERSAL_PAUSE_MS.
static constexpr uint32_t REVERSAL_PAUSE_MS = 1000UL;

// Versorgung und Klappe:
//   Klappe auf -> Vorlaufzeit (HA) -> 5 V anlegen -> 12 V ein -> Lüfter frei
//   Stufe 0/aus -> Rampe auf 5 V -> 2 s -> 12 V aus -> 5 s -> Klappe zu
static constexpr uint32_t SUPPLY_ON_DELAY_MS  = 300UL;
static constexpr uint32_t SUPPLY_SETTLE_MS    = 1000UL;
static constexpr uint32_t SUPPLY_OFF_DELAY_MS = 2000UL;
static constexpr uint32_t SUPPLY_MIN_OFF_MS   = 3000UL;
static constexpr uint32_t DAMPER_LAG_MS       = 5000UL;
static constexpr uint16_t DAMPER_LEAD_MAX_S   = 300;

static constexpr uint32_t SYNC_PUBLISH_MS = 1000UL;  // Master sendet Sync, Slave die Verbundmeldung
static constexpr uint32_t SYNC_TIMEOUT_MS = 5000UL;  // Slave: Anzeige "Synchron"
// Slave: Bleibt der Sync aus, läuft das Master-Pendel mit der eigenen Uhr weiter.
// Nach dieser Zeit fällt der Slave auf seine eigenen Einstellungen zurück.
static constexpr uint32_t SLAVE_OVERRIDE_TIMEOUT_MS = 300000UL;  // 5 min

// Wärmerückgewinnung (WRG) je Kanal: Der DS18B20 eines Kanals sieht in dessen
// Abluftphase Raumluft und in der folgenden Zuluftphase die Luft nach dem
// Wärmespeicher. Außentemperatur kommt per MQTT aus Home Assistant.
static constexpr uint32_t HR_SETTLE_MS       = 10000UL;    // Phasenbeginn verwerfen (Sensorträgheit)
static constexpr uint8_t  HR_MIN_SAMPLES     = 4;
static constexpr float    HR_MIN_DELTA_K     = 8.0f;       // min. Differenz innen/außen
static constexpr float    HR_SMOOTHING       = 0.3f;       // gleitender Mittelwert über Zyklen
static constexpr uint32_t OUTDOOR_MAX_AGE_MS = 1800000UL;  // Außentemperatur max. 30 min alt
static const char OUTDOOR_TOPIC[] = "airodor/outdoor_temperature";  // dasselbe Topic wie die AirOdor

static constexpr uint32_t CONTROL_INTERVAL_MS   = 20UL;     // Rampe und Pendeltakt
static constexpr uint32_t CHANNEL_TEMP_READ_MS  = 5000UL;   // DS18B20
static constexpr uint32_t DS18B20_CONVERSION_MS = 800UL;    // 12 Bit: 750 ms
static constexpr uint32_t AIR_SENSOR_MS         = 1000UL;   // SGP40-Algorithmus braucht 1 s Takt
static constexpr uint32_t AIR_SENSOR_WAIT_MS    = 40UL;     // SGP40 30 ms, SHT4x 9 ms
static constexpr uint32_t I2C_SCAN_MS           = 30000UL;  // fehlende Sensoren neu suchen
static constexpr uint32_t CLIMATE_PUBLISH_MS    = 90000UL;
static constexpr uint32_t SENSOR_STALE_MS       = 60000UL;
// Home Assistant setzt Messwerte auf "nicht verfügbar", wenn so lange kein Wert kommt.
static constexpr uint16_t CLIMATE_EXPIRE_S      = 600;

static constexpr float   P1_HYSTERESIS = 2.0f;  // %rF
static constexpr float   P2_HYSTERESIS = 1.0f;  // °C
static constexpr int32_t P3_HYSTERESIS = 30;    // VOC-Index-Punkte

static constexpr uint32_t STATE_CHECK_MS   = 1000UL;    // geänderte Statuswerte senden
static constexpr uint32_t STATE_REFRESH_MS = 300000UL;  // alle Statuswerte erneut senden
static constexpr uint32_t RSSI_PUBLISH_MS  = 60000UL;

static constexpr uint32_t CONFIG_SAVE_DELAY_MS    = 10000UL;     // nach der letzten Änderung
static constexpr uint32_t FILTER_SAVE_INTERVAL_MS = 21600000UL;  // Filterlaufzeit alle 6 h

static constexpr uint32_t WIFI_RETRY_MS     = 10000UL;
// Ein Verbindungsversuch blockiert loop() bis zu einige Sekunden (Rampe, Pendeltakt).
// Bei ausgefallenem Broker daher immer seltener versuchen.
static constexpr uint32_t MQTT_RETRY_MS     = 5000UL;   // erster Wiederholversuch
static constexpr uint32_t MQTT_RETRY_MAX_MS = 60000UL;  // verdoppelt sich bis hierhin

static constexpr uint32_t WATCHDOG_TIMEOUT_MS = 30000UL;

// ---------------- Typen und Zustand ----------------

enum OperatingMode : uint8_t { MODE_PENDEL=0, MODE_ABLUFT=1, MODE_ZULUFT=2, MODE_PENDEL_SINGLE=3 };
enum PendelPhase : uint8_t { PHASE_NEUTRAL=0, PHASE_A=1, PHASE_B=2 };
enum DeviceRole : uint8_t { ROLE_MASTER=0, ROLE_SLAVE=1 };
enum Automation : uint8_t { AUTO_NORMAL=0, AUTO_P1=1, AUTO_P2=2, AUTO_P3=3, AUTO_VERBUND=4 };
enum SupplyState : uint8_t { SUPPLY_OFF=0, SUPPLY_DAMPER, SUPPLY_STARTING, SUPPLY_ON, SUPPLY_STOPPING, SUPPLY_CLOSING };

struct PersistentConfig {
  uint32_t magic;
  uint8_t normalLevel;
  uint8_t normalMode;
  uint32_t filterMinutes;

  // P1: Feuchte (SHT4x)
  uint8_t p1Threshold;   // 0 = aus
  uint8_t p1Level;
  uint8_t p1Mode;

  // P2: Temperatur (SHT4x)
  int8_t p2Threshold;    // 0 = aus
  uint8_t p2Level;
  uint8_t p2Mode;

  // P3: VOC-Index (SGP40)
  uint16_t p3Threshold;  // 0 = aus
  uint8_t p3Level;
  uint8_t p3Mode;

  uint16_t damperLeadS;      // Klappen-Vorlauf in s
  uint16_t calPermille[2];   // Kalibrierung der 0-10-V-Ausgänge, 1000 = 1,000

  uint16_t flowDeci[3];      // Volumenstrom Stufe 1..3 in 0,1 m³/h (Summe beider Lüfter)
  uint16_t verbundFlowDeci;  // Volumenstrom im Pendelverbund, 0 = wie Stufe des Masters
  uint8_t verbund;           // 1 = Slave folgt dem Master-Pendel
  uint8_t rampDeci;          // Rampe in 0,1 V/s

  uint32_t checksum;
};

static constexpr uint32_t CFG_MAGIC = 0x46433032; // "FC02"
PersistentConfig cfg;

struct RuntimeState {
  bool power = true;  // bewusst nicht persistent: nach Stromausfall läuft die Lüftung wieder
  uint8_t effectiveLevel = 0;
  OperatingMode effectiveMode = MODE_PENDEL;
  PendelPhase phase = PHASE_NEUTRAL;
  float request[2] = {V_NEUTRAL, V_NEUTRAL};  // gewünschte Steuerspannung
  float voltage[2] = {0.0f, 0.0f};            // ausgegebene Steuerspannung (Rampe)
  SupplyState supply = SUPPLY_OFF;
  bool fanSupply = false, damperOpen = false;
  float channelTemp[2] = {NAN, NAN};          // DS18B20 je Kanal
  float temperature = NAN, humidity = NAN;    // SHT4x
  int32_t voc = -1;                           // SGP40, -1 = kein gültiger Wert
  float outdoorTemp = NAN;                    // aus Home Assistant
  float extractTemp[2] = {NAN, NAN};          // Mittel der letzten Abluftphase je Kanal
  float supplyTemp[2] = {NAN, NAN};           // Mittel der letzten Zuluftphase je Kanal
  float heatRecovery[2] = {NAN, NAN};         // WRG in %, geglättet
  bool syncOk = false;
  bool filterDue = false;
  Automation automation = AUTO_NORMAL;
} state;

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
Preferences prefs;

OneWire oneWire1(PIN_DQ[0]), oneWire2(PIN_DQ[1]);
DallasTemperature ds1(&oneWire1), ds2(&oneWire2);
DallasTemperature *dsBus[2] = {&ds1, &ds2};
DeviceAddress dsAddr[2];
bool dsFound[2] = {false, false};
uint8_t dsErrors[2] = {0, 0};

String deviceId, baseTopic, cmdPrefix, syncTopic, verbundTopic;
DeviceRole deviceRole = ROLE_MASTER;

// Pendeluhr
uint32_t pendelCycleStart = 0;

// Ausgänge, Rampe und Umkehrschutz
int16_t dacCode[2] = {-1, -1};
bool dacActive[2] = {false, false};
int8_t lastDirection[2] = {0, 0};
uint32_t neutralSince[2] = {0, 0};

// Versorgung und Klappe
uint32_t supplySince = 0, damperOpenSince = 0;

// Master/Slave
uint32_t syncSequence = 0;
uint32_t lastSyncTx = 0;
uint32_t lastSyncRx = 0;
bool slavePendelOverride = false;

// Netzwerk
uint32_t lastWifiAttempt = 0, lastMqttAttempt = 0;
uint32_t mqttRetryMs = MQTT_RETRY_MS;
bool otaStarted = false, otaConfigured = false;
bool discoveryPending = false;
uint32_t discoveryAt = 0;

// Sensoren / Automatik
bool sgpPresent = false, shtPresent = false;
bool sgpSeen = false, shtSeen = false;  // Entitäten in HA anlegen, sobald einmal gefunden
uint8_t sgpErrors = 0, shtErrors = 0;
uint32_t lastClimateOk = 0;
VocAlgorithmParams vocParams;
bool p1Active = false, p2Active = false, p3Active = false;

// Wärmerückgewinnung
uint32_t lastOutdoorRx = 0;
OperatingMode hrMode = MODE_PENDEL;
PendelPhase hrPhase = PHASE_NEUTRAL;
uint8_t hrPhaseLevel = 0;
uint32_t hrPhaseSince = 0;
float hrSum[2][3] = {{0, 0, 0}, {0, 0, 0}};   // [Kanal][PendelPhase]
uint16_t hrCount[2][3] = {{0, 0, 0}, {0, 0, 0}};
bool hrExtractValid[2] = {false, false};
float hrExtractAvg[2] = {NAN, NAN};

// Persistenz
PersistentConfig savedCfg;  // Stand im Flash
bool cfgDirty = false;
uint32_t cfgDirtySince = 0;
uint32_t lastConfigWrite = 0;
uint32_t lastFilterTick = 0;

// ---------------- Persistenz ----------------

static uint32_t configChecksum(const PersistentConfig &c) {
  const uint8_t *p = reinterpret_cast<const uint8_t*>(&c);
  uint32_t s = 2166136261UL;
  for (size_t i = 0; i < sizeof(PersistentConfig) - sizeof(uint32_t); ++i) {
    s ^= p[i];
    s *= 16777619UL;
  }
  return s;
}

static void defaults() {
  memset(&cfg, 0, sizeof(cfg));
  cfg.magic = CFG_MAGIC;
  cfg.normalLevel = 0;            // nach dem ersten Flashen steht der Lüfter (erst kalibrieren)
  cfg.normalMode = MODE_PENDEL_SINGLE;
  cfg.filterMinutes = 0;
  cfg.p1Threshold = 0;
  cfg.p1Level = 2;
  cfg.p1Mode = MODE_ABLUFT;
  cfg.p2Threshold = 0;
  cfg.p2Level = 2;
  cfg.p2Mode = MODE_ABLUFT;
  cfg.p3Threshold = 0;
  cfg.p3Level = 3;
  cfg.p3Mode = MODE_ABLUFT;
  cfg.damperLeadS = 15;
  cfg.calPermille[0] = 1000;
  cfg.calPermille[1] = 1000;
  cfg.flowDeci[0] = 100;          // 10 m³/h
  cfg.flowDeci[1] = 200;          // 20 m³/h
  cfg.flowDeci[2] = 300;          // 30 m³/h
  cfg.verbundFlowDeci = 0;        // wie Stufe des Masters
  cfg.verbund = 1;
  cfg.rampDeci = 25;              // 2,5 V/s: 5 V in 2 s, so lang wie die Pendelpause
}

// Schreibt nur, wenn sich der Inhalt gegenüber dem Flash tatsächlich unterscheidet.
static void writeConfig(bool force) {
  cfg.checksum = configChecksum(cfg);
  if (force || memcmp(&cfg, &savedCfg, sizeof(cfg)) != 0) {
    prefs.putBytes("cfg", &cfg, sizeof(cfg));
    memcpy(&savedCfg, &cfg, sizeof(cfg));
  }
  cfgDirty = false;
  lastConfigWrite = millis();
}

// Änderungen werden gesammelt und erst CONFIG_SAVE_DELAY_MS nach der letzten
// Änderung geschrieben (mehrere HA-Befehle = ein Schreibvorgang).
static void markConfigChanged() {
  cfgDirty = true;
  cfgDirtySince = millis();
}

static void handleConfigPersistence() {
  const uint32_t now = millis();
  const bool due = cfgDirty ? (now - cfgDirtySince >= CONFIG_SAVE_DELAY_MS)
                            : (now - lastConfigWrite >= FILTER_SAVE_INTERVAL_MS);
  if (due) writeConfig(false);
}

static bool flowValid(uint16_t deci, bool zeroAllowed) {
  return (zeroAllowed && deci == 0) ||
         (deci >= (uint16_t)(DEVICE_FLOW_MIN * 10) && deci <= (uint16_t)(DEVICE_FLOW_MAX * 10));
}

static void loadConfig() {
  prefs.begin("fanctrl", false);
  memset(&cfg, 0, sizeof(cfg));
  bool valid = prefs.getBytesLength("cfg") == sizeof(cfg) &&
               prefs.getBytes("cfg", &cfg, sizeof(cfg)) == sizeof(cfg);
  memcpy(&savedCfg, &cfg, sizeof(cfg));
  valid = valid && cfg.magic == CFG_MAGIC && cfg.checksum == configChecksum(cfg) &&
          cfg.normalLevel <= 3 && cfg.normalMode <= 3 &&
          cfg.p1Threshold <= 99 && cfg.p1Level <= 3 && cfg.p1Mode <= 3 &&
          cfg.p2Threshold >= 0 && cfg.p2Threshold <= 50 && cfg.p2Level <= 3 && cfg.p2Mode <= 3 &&
          cfg.p3Threshold <= 500 && cfg.p3Level <= 3 && cfg.p3Mode <= 3 &&
          cfg.damperLeadS <= DAMPER_LEAD_MAX_S &&
          cfg.calPermille[0] >= 800 && cfg.calPermille[0] <= 1200 &&
          cfg.calPermille[1] >= 800 && cfg.calPermille[1] <= 1200 &&
          flowValid(cfg.flowDeci[0], false) && flowValid(cfg.flowDeci[1], false) &&
          flowValid(cfg.flowDeci[2], false) && flowValid(cfg.verbundFlowDeci, true) &&
          cfg.verbund <= 1 && cfg.rampDeci >= 5 && cfg.rampDeci <= 50;
  if (!valid) {
    Serial.println("Flash: keine gültige Konfiguration, Standardwerte geladen");
    defaults();
    writeConfig(true);
  }
}

// ---------------- Hilfsfunktionen ----------------

static const char* roleName() { return deviceRole == ROLE_MASTER ? "Master" : "Slave"; }

static const char* modeName(OperatingMode m) {
  switch (m) {
    case MODE_ABLUFT: return "Abluft";
    case MODE_ZULUFT: return "Zuluft";
    case MODE_PENDEL_SINGLE: return "Pendel_Single";
    default: return "Pendel";
  }
}

static const char* phaseName(PendelPhase p) {
  if (p == PHASE_A) return "A";
  if (p == PHASE_B) return "B";
  return "Neutral";
}

static const char* automationName(Automation a) {
  switch (a) {
    case AUTO_P1: return "P1 Feuchte";
    case AUTO_P2: return "P2 Temperatur";
    case AUTO_P3: return "P3 VOC";
    case AUTO_VERBUND: return "Pendelverbund";
    default: return "Normal";
  }
}

static const char* supplyName(SupplyState s) {
  switch (s) {
    case SUPPLY_DAMPER: return "Klappe öffnet";
    case SUPPLY_STARTING: return "Anlauf";
    case SUPPLY_ON: return "Betrieb";
    case SUPPLY_STOPPING: return "Auslauf";
    case SUPPLY_CLOSING: return "Klappe schließt";
    default: return "Aus";
  }
}

static bool parseMode(const String &s, OperatingMode &m) {
  if (s.equalsIgnoreCase("Pendel")) m = MODE_PENDEL;
  else if (s.equalsIgnoreCase("Abluft")) m = MODE_ABLUFT;
  else if (s.equalsIgnoreCase("Zuluft")) m = MODE_ZULUFT;
  else if (s.equalsIgnoreCase("Pendel_Single") || s.equalsIgnoreCase("Pendel Single")) m = MODE_PENDEL_SINGLE;
  else return false;
  return true;
}

static bool parseLevel(const String &s, uint8_t &level) {
  if (s.length() != 1 || s[0] < '0' || s[0] > '3') return false;
  level = s[0] - '0';
  return true;
}

// Akzeptiert "45", "45.0", "-3.5" usw.; ungültige Eingaben ("", "unavailable")
// werden verworfen statt als 0 gewertet.
static bool parseFloatValue(const String &s, float &out) {
  const char *begin = s.c_str();
  char *end = nullptr;
  const float f = strtof(begin, &end);
  if (end == begin || !(fabsf(f) < 1.0e30f)) return false;  // auch NaN/inf
  while (*end == ' ') ++end;
  if (*end != '\0') return false;
  out = f;
  return true;
}

static bool parseNumber(const String &s, long minValue, long maxValue, long &out) {
  float f;
  if (!parseFloatValue(s, f)) return false;
  const float clamped = constrain(f, (float)minValue, (float)maxValue);
  out = (long)roundf(clamped);
  return true;
}

// Wert mit einer Nachkommastelle, gespeichert in Zehnteln.
static bool parseDeci(const String &s, float minValue, float maxValue, uint16_t &out) {
  float f;
  if (!parseFloatValue(s, f)) return false;
  out = (uint16_t)lroundf(constrain(f, minValue, maxValue) * 10.0f);
  return true;
}

static bool parseOnOff(const String &s, bool &on) {
  if (s.equalsIgnoreCase("ON") || s == "1" || s.equalsIgnoreCase("true")) { on = true; return true; }
  if (s.equalsIgnoreCase("OFF") || s == "0" || s.equalsIgnoreCase("false")) { on = false; return true; }
  return false;
}

static float meanValid(const float v[2]) {
  if (isnan(v[0])) return v[1];
  if (isnan(v[1])) return v[0];
  return 0.5f * (v[0] + v[1]);
}

static bool isPendelMode(OperatingMode m) { return m == MODE_PENDEL || m == MODE_PENDEL_SINGLE; }

// ---------------- Lüfterausgabe ----------------

// Richtung relativ zum Stillstand: -1 unter 5 V, +1 über 5 V, 0 = Stillstand.
static int8_t fanDirection(float v) {
  return v < V_NEUTRAL - NEUTRAL_BAND_V ? -1 : (v > V_NEUTRAL + NEUTRAL_BAND_V ? 1 : 0);
}

static float levelFlow(uint8_t level) {
  if (level == 0) return 0.0f;
  return cfg.flowDeci[(level <= 3 ? level : 3) - 1] / 10.0f;
}

// Wirksamer Volumenstrom des Geräts (Summe beider Lüfter). Im Pendelverbund gilt
// der eigene Verbund-Wert, sonst der Wert der wirksamen Stufe.
static float effectiveFlow() {
  if (!state.power || state.effectiveLevel == 0) return 0.0f;
  if (deviceRole == ROLE_SLAVE && slavePendelOverride && cfg.verbundFlowDeci > 0)
    return cfg.verbundFlowDeci / 10.0f;
  return levelFlow(state.effectiveLevel);
}

// Steuerspannung eines Lüfters für Zuluft (+1) oder Abluft (-1) mit fanFlow m³/h.
static float fanVoltage(int8_t airflow, float fanFlow) {
  const float offset = constrain(fanFlow / FAN_FLOW_MAX, 0.0f, 1.0f) * V_NEUTRAL;
  const bool supplyBelowNeutral = !DIRECTION_INVERT;
  const bool below = (airflow > 0) == supplyBelowNeutral;
  return below ? V_NEUTRAL - offset : V_NEUTRAL + offset;
}

static void writeDac(uint8_t ch, float volts) {
  const float cal = cfg.calPermille[ch] / 1000.0f;
  int code = (int)lroundf(volts / (AOUT_FULL_SCALE_V * cal) * 255.0f);
  code = constrain(code, 0, 255);
  if (code == dacCode[ch]) return;
  dacCode[ch] = code;
  if (code == 0) {
    // DAC abschalten: R19 (1M) zieht den Eingang sauber auf 0 V.
    if (dacActive[ch]) { dacDisable(PIN_AOUT[ch]); dacActive[ch] = false; }
    return;
  }
  dacWrite(PIN_AOUT[ch], (uint8_t)code);
  dacActive[ch] = true;
}

// Legt die gewünschte Spannung beider Kanäle fest. Rampe und Umkehrschutz
// übernimmt updateOutputs().
static void driveFans(float a, float b) {
  state.request[0] = a;
  state.request[1] = b;
}

static bool supplyPowered() {
  return state.supply == SUPPLY_STARTING || state.supply == SUPPLY_ON || state.supply == SUPPLY_STOPPING;
}

// Wird alle 20 ms aufgerufen. Würde ein Kanal direkt die Drehrichtung wechseln,
// fährt er zuerst auf 5 V und bleibt dort REVERSAL_PAUSE_MS.
static void updateOutputs(float dt) {
  const uint32_t now = millis();
  const bool released = state.supply == SUPPLY_ON;  // nur dann folgen die Lüfter den Wünschen
  const float step = cfg.rampDeci / 10.0f * dt;
  for (uint8_t ch = 0; ch < 2; ch++) {
    if (!supplyPowered()) {
      state.voltage[ch] = 0.0f;
      lastDirection[ch] = 0;
      neutralSince[ch] = 0;
      writeDac(ch, 0.0f);
      continue;
    }
    const float req = released ? state.request[ch] : V_NEUTRAL;
    const int8_t dOut = fanDirection(state.voltage[ch]);
    const int8_t dReq = fanDirection(req);

    if (dOut != 0) {
      lastDirection[ch] = dOut;
      neutralSince[ch] = 0;
    } else {
      if (neutralSince[ch] == 0) neutralSince[ch] = now | 1;
      if (now - neutralSince[ch] >= REVERSAL_PAUSE_MS) lastDirection[ch] = 0;  // lange genug gestanden
    }

    const bool reversing = dReq != 0 && dReq == -lastDirection[ch];
    const float target = reversing ? V_NEUTRAL : req;

    const float diff = target - state.voltage[ch];
    state.voltage[ch] = fabsf(diff) <= step ? target : state.voltage[ch] + (diff > 0 ? step : -step);
    writeDac(ch, state.voltage[ch]);
  }
}

static bool outputsAtNeutral() {
  return fabsf(state.voltage[0] - V_NEUTRAL) < 0.01f && fabsf(state.voltage[1] - V_NEUTRAL) < 0.01f;
}

// Volumenstrom aus den ausgegebenen Spannungen, Zuluft positiv, Abluft negativ.
static float netFlow() {
  if (state.supply != SUPPLY_ON && state.supply != SUPPLY_STOPPING) return 0.0f;
  float sum = 0.0f;
  for (uint8_t ch = 0; ch < 2; ch++) {
    const float q = (V_NEUTRAL - state.voltage[ch]) / V_NEUTRAL * FAN_FLOW_MAX;  // unter 5 V positiv
    sum += DIRECTION_INVERT ? -q : q;
  }
  return sum;
}

// ---------------- Versorgung und Klappe ----------------

static void setFanSupply(bool on) {
  state.fanSupply = on;
  digitalWrite(PIN_FAN_SUPPLY, on ? HIGH : LOW);
}

static void setDamper(bool open) {
  if (open && !state.damperOpen) damperOpenSince = millis();
  state.damperOpen = open;
  digitalWrite(PIN_DAMPER, open ? HIGH : LOW);
}

static void setSupplyState(SupplyState s) {
  if (s != state.supply) Serial.printf("Versorgung: %s\n", supplyName(s));
  state.supply = s;
  supplySince = millis();
}

static void handleSupply() {
  const uint32_t now = millis();
  const bool demand = state.power && state.effectiveLevel > 0;

  switch (state.supply) {
    case SUPPLY_OFF:
      if (demand) { setDamper(true); setSupplyState(SUPPLY_DAMPER); }
      break;

    case SUPPLY_DAMPER:
      if (!demand) { setSupplyState(SUPPLY_CLOSING); break; }
      if (now - damperOpenSince >= cfg.damperLeadS * 1000UL) {
        // Erst Stillstandsspannung anlegen, dann 12 V einschalten.
        state.voltage[0] = state.voltage[1] = V_NEUTRAL;
        setSupplyState(SUPPLY_STARTING);
      }
      break;

    case SUPPLY_STARTING:
      if (!state.fanSupply && now - supplySince >= SUPPLY_ON_DELAY_MS) setFanSupply(true);
      if (now - supplySince >= SUPPLY_ON_DELAY_MS + SUPPLY_SETTLE_MS) setSupplyState(SUPPLY_ON);
      break;

    case SUPPLY_ON:
      if (!demand) setSupplyState(SUPPLY_STOPPING);
      break;

    case SUPPLY_STOPPING:
      if (demand) { setSupplyState(SUPPLY_ON); break; }
      if (!outputsAtNeutral()) supplySince = now;  // Wartezeit läuft erst ab Stillstand
      else if (now - supplySince >= SUPPLY_OFF_DELAY_MS) {
        setFanSupply(false);
        setSupplyState(SUPPLY_CLOSING);
      }
      break;

    case SUPPLY_CLOSING:
      // Klappe ist noch offen: bei neuem Bedarf ohne erneuten Vorlauf wieder anlaufen.
      if (demand) { if (now - supplySince >= SUPPLY_MIN_OFF_MS) setSupplyState(SUPPLY_DAMPER); }
      else if (now - supplySince >= DAMPER_LAG_MS) { setDamper(false); setSupplyState(SUPPLY_OFF); }
      break;
  }
}

// ---------------- Pendeluhr ----------------

static PendelPhase inversePhase(PendelPhase p) {
  return p == PHASE_A ? PHASE_B : p == PHASE_B ? PHASE_A : PHASE_NEUTRAL;
}

static uint32_t pendelDirectionMs(uint8_t level) {
  return PENDEL_DIRECTION_MS[level <= 3 ? level : 0];
}

static uint32_t pendelCycleLength(uint8_t level) {
  return 2UL * (pendelDirectionMs(level) + PENDEL_PAUSE_MS);
}

// Position im Zyklus der wirksamen Stufe. Der Startpunkt wird dabei nachgeführt,
// damit die Differenz klein bleibt und der millis()-Überlauf nach 49,7 Tagen
// keinen Sprung erzeugt.
static uint32_t pendelCycleMs() {
  const uint32_t cycle = pendelCycleLength(state.effectiveLevel);
  uint32_t elapsed = millis() - pendelCycleStart;
  if (elapsed >= cycle) {
    pendelCycleStart += elapsed - (elapsed % cycle);
    elapsed %= cycle;
  }
  return elapsed;
}

static PendelPhase pendelPhaseAt(uint32_t cycleMs, uint8_t level) {
  const uint32_t d = pendelDirectionMs(level);
  if (cycleMs >= PENDEL_PAUSE_MS && cycleMs < PENDEL_PAUSE_MS + d) return PHASE_A;
  if (cycleMs >= 2 * PENDEL_PAUSE_MS + d) return PHASE_B;
  return PHASE_NEUTRAL;
}

// Am Slave gehört die Uhr während des Master-Pendels dem Master.
static void restartPendelClock() {
  if (deviceRole == ROLE_SLAVE && slavePendelOverride) return;
  pendelCycleStart = millis();
}

static bool pendelRunning() {
  return state.power && state.effectiveLevel > 0 && isPendelMode(state.effectiveMode);
}

// Nur das gleichläufige Pendel wird synchronisiert; Pendel_Single ist in sich ausgeglichen.
static bool syncPendelRunning() {
  return state.power && state.effectiveLevel > 0 && state.effectiveMode == MODE_PENDEL;
}

static void applyOperatingState() {
  if (!state.power || state.effectiveLevel == 0) {
    state.phase = PHASE_NEUTRAL;
    driveFans(V_NEUTRAL, V_NEUTRAL);
    return;
  }

  const float fanFlow = effectiveFlow() / 2.0f;
  const float zu = fanVoltage(1, fanFlow);
  const float ab = fanVoltage(-1, fanFlow);

  switch (state.effectiveMode) {
    case MODE_ABLUFT: state.phase = PHASE_NEUTRAL; driveFans(ab, ab); return;
    case MODE_ZULUFT: state.phase = PHASE_NEUTRAL; driveFans(zu, zu); return;
    default: break;
  }

  // Ohne WLAN/MQTT läuft die lokale Uhr einfach weiter.
  const PendelPhase own = pendelPhaseAt(pendelCycleMs(), state.effectiveLevel);
  if (state.effectiveMode == MODE_PENDEL) {
    // Gleichläufig wie eine AirOdor: Master nutzt die Phasen direkt, der Slave invers.
    state.phase = deviceRole == ROLE_MASTER ? own : inversePhase(own);
    if (state.phase == PHASE_A) driveFans(ab, ab);
    else if (state.phase == PHASE_B) driveFans(zu, zu);
    else driveFans(V_NEUTRAL, V_NEUTRAL);
  } else {
    // Pendel_Single: gegenläufig, das Gerät ist für sich allein ausgeglichen.
    state.phase = own;
    if (state.phase == PHASE_A) driveFans(ab, zu);
    else if (state.phase == PHASE_B) driveFans(zu, ab);
    else driveFans(V_NEUTRAL, V_NEUTRAL);
  }
}

// ---------------- Sensoren ----------------

static uint8_t sensirionCrc8(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0xFF;
  for (uint8_t n = 0; n < len; n++) {
    crc ^= data[n];
    for (uint8_t i = 0; i < 8; i++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
  }
  return crc;
}

static bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

static void scanI2c() {
  const bool sgpBefore = sgpSeen, shtBefore = shtSeen;
  if (!sgpPresent && i2cPresent(SGP40_ADDR)) {
    sgpPresent = sgpSeen = true;
    sgpErrors = 0;
    state.voc = -1;
    VocAlgorithm_init(&vocParams);
    Serial.println("SGP40 gefunden (0x59)");
  }
  if (!shtPresent && i2cPresent(SHT4X_ADDR)) {
    shtPresent = shtSeen = true;
    shtErrors = 0;
    Serial.println("SHT4x gefunden (0x44)");
  }
  if (sgpBefore != sgpSeen || shtBefore != shtSeen) {  // neue Entitäten in HA anlegen
    discoveryPending = true;
    discoveryAt = millis() + 1000;
  }
}

static void dsStart(uint8_t ch) {
  dsBus[ch]->begin();
  dsBus[ch]->setWaitForConversion(false);
  dsFound[ch] = dsBus[ch]->getAddress(dsAddr[ch], 0);
  if (dsFound[ch]) {
    dsBus[ch]->setResolution(dsAddr[ch], 12);
    dsErrors[ch] = 0;
  }
}

static bool readSht(float &t, float &rh) {
  if (Wire.requestFrom(SHT4X_ADDR, (uint8_t)6) != 6) return false;
  uint8_t b[6];
  for (uint8_t i = 0; i < 6; i++) b[i] = Wire.read();
  if (sensirionCrc8(b, 2) != b[2] || sensirionCrc8(b + 3, 2) != b[5]) return false;
  const uint16_t rt = ((uint16_t)b[0] << 8) | b[1], rr = ((uint16_t)b[3] << 8) | b[4];
  t = -45.0f + 175.0f * rt / 65535.0f;
  rh = constrain(-6.0f + 125.0f * rr / 65535.0f, 0.0f, 100.0f);
  return true;
}

static bool readSgpRaw(uint16_t &raw) {
  if (Wire.requestFrom(SGP40_ADDR, (uint8_t)3) != 3) return false;
  uint8_t b[3];
  for (uint8_t i = 0; i < 3; i++) b[i] = Wire.read();
  if (sensirionCrc8(b, 2) != b[2]) return false;
  raw = ((uint16_t)b[0] << 8) | b[1];
  return true;
}

// ---------------- Automatik P1/P2/P3 ----------------
//
// Priorität: P1 Feuchte > P2 Temperatur > P3 VOC > Normalbetrieb.
// Hysterese: Feuchte 2 %rF, Temperatur 1 °C, VOC 30 Punkte.
// Ohne gültige Messwerte ist die jeweilige Automatik inaktiv; der Normalbetrieb
// (Stufe/Betriebsart aus HA) funktioniert trotzdem.

static void evaluateAutomation() {
  // Master-Pendel (Pendelverbund) hat am Slave Vorrang vor dessen lokaler Regelung.
  if (deviceRole == ROLE_SLAVE && slavePendelOverride) return;

  if (cfg.p1Threshold > 0 && !isnan(state.humidity)) {
    if (!p1Active && state.humidity >= cfg.p1Threshold) p1Active = true;
    else if (p1Active && state.humidity < (float)cfg.p1Threshold - P1_HYSTERESIS) p1Active = false;
  } else {
    p1Active = false;
  }

  if (cfg.p2Threshold > 0 && !isnan(state.temperature)) {
    if (!p2Active && state.temperature >= cfg.p2Threshold) p2Active = true;
    else if (p2Active && state.temperature < (float)cfg.p2Threshold - P2_HYSTERESIS) p2Active = false;
  } else {
    p2Active = false;
  }

  if (cfg.p3Threshold > 0 && state.voc > 0) {
    if (!p3Active && state.voc >= (int32_t)cfg.p3Threshold) p3Active = true;
    else if (p3Active && state.voc < (int32_t)cfg.p3Threshold - P3_HYSTERESIS) p3Active = false;
  } else {
    p3Active = false;
  }

  uint8_t level = cfg.normalLevel, mode = cfg.normalMode;
  Automation automation = AUTO_NORMAL;
  if (p1Active) { level = cfg.p1Level; mode = cfg.p1Mode; automation = AUTO_P1; }
  else if (p2Active) { level = cfg.p2Level; mode = cfg.p2Mode; automation = AUTO_P2; }
  else if (p3Active) { level = cfg.p3Level; mode = cfg.p3Mode; automation = AUTO_P3; }

  // Neuer Pendelzyklus (beginnt mit der Neutralpause) beim Wechsel in einen
  // Pendelbetrieb und bei jeder Stufenänderung, weil sich damit die Laufzeiten ändern.
  const OperatingMode newMode = (OperatingMode)mode;
  if (isPendelMode(newMode) && (state.effectiveMode != newMode || state.effectiveLevel != level))
    restartPendelClock();

  if (automation != state.automation) Serial.printf("Regelung: %s\n", automationName(automation));
  state.automation = automation;
  state.effectiveLevel = level;
  state.effectiveMode = newMode;
  applyOperatingState();
}

static void endSlaveOverride(const char *reason) {
  if (!slavePendelOverride) return;
  slavePendelOverride = false;
  state.syncOk = false;
  Serial.printf("Sync: Slave folgt wieder eigenen Einstellungen (%s)\n", reason);
  evaluateAutomation();
}

// ---------------- Filter ----------------

static void filterReset() {
  cfg.filterMinutes = 0;
  state.filterDue = false;
  writeConfig(false);
  Serial.println("Filter: Laufzeit zurückgesetzt");
}

// Gezählt wird, solange die 12-V-Versorgung der Lüfter eingeschaltet ist.
static void updateFilterRuntime() {
  const uint32_t now = millis();
  while (now - lastFilterTick >= 60000UL) {
    lastFilterTick += 60000UL;
    if (state.fanSupply && cfg.filterMinutes < UINT32_MAX) {
      cfg.filterMinutes++;
      if (!state.filterDue && cfg.filterMinutes > FILTER_LIMIT_MIN) {
        state.filterDue = true;
        markConfigChanged();
        Serial.println("Filter: Wechsel fällig");
      }
    }
  }
}

// ---------------- MQTT / HA ----------------

static String st(const char *leaf) { return baseTopic + "/status/" + leaf; }
static String cmd(const char *leaf) { return cmdPrefix + leaf; }

static bool pub(const String &topic, const String &value) {
  return mqtt.connected() && mqtt.publish(topic.c_str(), value.c_str(), true);
}

static String devJson() {
  return "\"dev\":{\"ids\":[\"" + deviceId + "\"],\"name\":\"" + String(DEVICE_NAME) +
         "\",\"mf\":\"Eigenbau\",\"mdl\":\"ESP32 Fan Controller v1.2\",\"sw\":\"" + FW_VERSION + "\"}";
}

static String jStat(const char *leaf) { return "\"stat_t\":\"" + st(leaf) + "\""; }
static String jCmd(const char *leaf) { return "\"cmd_t\":\"" + cmd(leaf) + "\""; }

static const char J_LEVELS[] = "\"options\":[\"0\",\"1\",\"2\",\"3\"]";
static const char J_MODES[]  = "\"options\":[\"Pendel\",\"Pendel_Single\",\"Abluft\",\"Zuluft\"]";
static const char J_ONOFF[]  = "\"pl_on\":\"ON\",\"pl_off\":\"OFF\"";
static const char J_CONFIG[] = "\"ent_cat\":\"config\"";
static const char J_DIAG[]   = "\"ent_cat\":\"diagnostic\"";

// enabled = false entfernt die Entität aus Home Assistant (leere retained Nachricht).
static void announce(const char *component, const char *objectId, const char *name,
                     const String &fields, bool enabled) {
  const String topic = "homeassistant/" + String(component) + "/" + deviceId + "/" + objectId + "/config";
  if (!enabled) {
    mqtt.publish(topic.c_str(), "", true);
    return;
  }
  const String payload = "{\"name\":\"" + String(name) + "\",\"uniq_id\":\"" + deviceId + "_" + objectId +
                         "\"," + fields + ",\"avty_t\":\"" + st("availability") + "\"," + devJson() + "}";
  if (!mqtt.publish(topic.c_str(), payload.c_str(), true))
    Serial.printf("Discovery fehlgeschlagen: %s\n", topic.c_str());
}

static String flowNumber(const char *leaf, float minValue) {
  return jStat(leaf) + "," + jCmd(leaf) + ",\"min\":" + String(minValue, 1) + ",\"max\":" +
         String(DEVICE_FLOW_MAX, 0) + ",\"step\":0.5,\"unit_of_meas\":\"m³/h\",\"icon\":\"mdi:weather-windy\"," + J_CONFIG;
}

static void publishDiscovery() {
  const bool slave = deviceRole == ROLE_SLAVE;

  announce("switch", "power", "Lüftung",
           jStat("power") + "," + jCmd("power") + "," + J_ONOFF, true);
  announce("select", "level", "Lüfterstufe",
           jStat("fan_level") + "," + jCmd("fan_level") + "," + J_LEVELS, true);
  announce("select", "mode", "Betriebsart",
           jStat("mode") + "," + jCmd("mode") + "," + J_MODES, true);
  // Pendelverbund nur am Slave: folgt dem Master-Pendel nur, wenn eingeschaltet.
  announce("switch", "verbund", "Pendelverbund",
           jStat("verbund") + "," + jCmd("verbund") + "," + J_ONOFF + ",\"icon\":\"mdi:link-variant\"", slave);

  // exp_aft: Ohne neue Messwerte (Sensor defekt) wird der Sensor in HA nach
  // CLIMATE_EXPIRE_S "nicht verfügbar", statt den letzten Wert ewig zu halten.
  const String expire = ",\"exp_aft\":" + String(CLIMATE_EXPIRE_S);
  const String temp = ",\"dev_cla\":\"temperature\",\"unit_of_meas\":\"°C\",\"stat_cla\":\"measurement\"";
  announce("sensor", "temperature_1", "Temperatur Kanal 1", jStat("temperature_1") + temp + expire, true);
  announce("sensor", "temperature_2", "Temperatur Kanal 2", jStat("temperature_2") + temp + expire, true);
  announce("sensor", "temperature", "Temperatur", jStat("temperature") + temp + expire, shtSeen);
  announce("sensor", "humidity", "Luftfeuchtigkeit",
           jStat("humidity") + ",\"dev_cla\":\"humidity\",\"unit_of_meas\":\"%\",\"stat_cla\":\"measurement\"" + expire,
           shtSeen);
  announce("sensor", "voc", "VOC-Index",
           jStat("voc") + ",\"stat_cla\":\"measurement\",\"icon\":\"mdi:air-filter\"" + expire, sgpSeen);

  announce("binary_sensor", "filter", "Filter wechseln",
           jStat("filter_due") + "," + J_ONOFF + ",\"dev_cla\":\"problem\"", true);
  announce("sensor", "filter_hours", "Filter Laufzeit",
           jStat("filter_hours") + ",\"unit_of_meas\":\"h\",\"dev_cla\":\"duration\","
           "\"stat_cla\":\"total_increasing\",\"icon\":\"mdi:timer-outline\"", true);
  announce("button", "filter_reset", "Filter zurücksetzen",
           jCmd("filter_reset") + ",\"pl_prs\":\"PRESS\",\"icon\":\"mdi:air-filter\"", true);

  // P1 Feuchte und P2 Temperatur brauchen den SHT4x, P3 VOC den SGP40.
  announce("number", "p1_threshold", "P1 Feuchteschwelle",
           jStat("p1_threshold") + "," + jCmd("p1_threshold") +
           ",\"min\":0,\"max\":99,\"step\":1,\"unit_of_meas\":\"%\"", shtSeen);
  announce("select", "p1_level", "P1 Lüfterstufe",
           jStat("p1_level") + "," + jCmd("p1_level") + "," + J_LEVELS, shtSeen);
  announce("select", "p1_mode", "P1 Betriebsart",
           jStat("p1_mode") + "," + jCmd("p1_mode") + "," + J_MODES, shtSeen);

  announce("number", "p2_threshold", "P2 Temperaturschwelle",
           jStat("p2_threshold") + "," + jCmd("p2_threshold") +
           ",\"min\":0,\"max\":50,\"step\":1,\"unit_of_meas\":\"°C\"", shtSeen);
  announce("select", "p2_level", "P2 Lüfterstufe",
           jStat("p2_level") + "," + jCmd("p2_level") + "," + J_LEVELS, shtSeen);
  announce("select", "p2_mode", "P2 Betriebsart",
           jStat("p2_mode") + "," + jCmd("p2_mode") + "," + J_MODES, shtSeen);

  announce("number", "p3_threshold", "P3 VOC-Schwelle",
           jStat("p3_threshold") + "," + jCmd("p3_threshold") +
           ",\"min\":0,\"max\":500,\"step\":10,\"icon\":\"mdi:air-filter\"", sgpSeen);
  announce("select", "p3_level", "P3 Lüfterstufe",
           jStat("p3_level") + "," + jCmd("p3_level") + "," + J_LEVELS, sgpSeen);
  announce("select", "p3_mode", "P3 Betriebsart",
           jStat("p3_mode") + "," + jCmd("p3_mode") + "," + J_MODES, sgpSeen);

  announce("sensor", "automation", "Aktive Regelung",
           jStat("automation") + ",\"icon\":\"mdi:fan-auto\"", true);
  announce("sensor", "effective_level", "Wirksame Lüfterstufe",
           jStat("effective_level") + ",\"icon\":\"mdi:fan\"", true);
  announce("sensor", "effective_mode", "Wirksame Betriebsart",
           jStat("effective_mode") + ",\"icon\":\"mdi:swap-horizontal\"", true);
  // Netto-Volumenstrom des Geräts aus den Steuerspannungen: Zuluft positiv, Abluft negativ.
  announce("sensor", "flow", "Volumenstrom",
           jStat("flow") + ",\"unit_of_meas\":\"m³/h\",\"stat_cla\":\"measurement\",\"icon\":\"mdi:weather-windy\"", true);
  announce("sensor", "role", "Rolle", jStat("role"), true);
  announce("sensor", "phase", "Pendelphase", jStat("phase"), true);
  announce("binary_sensor", "sync", "Pendel Synchronisation",
           jStat("sync") + "," + J_ONOFF + ",\"dev_cla\":\"connectivity\"", true);
  announce("sensor", "wifi_rssi", "WLAN Signal",
           jStat("wifi_rssi") + ",\"dev_cla\":\"signal_strength\",\"unit_of_meas\":\"dBm\","
           "\"stat_cla\":\"measurement\"," + J_DIAG, true);

  // Wärmerückgewinnung (nur im Pendelbetrieb, Außentemperatur aus HA nötig)
  announce("sensor", "heat_recovery", "Wärmerückgewinnung",
           jStat("heat_recovery") + ",\"unit_of_meas\":\"%\",\"stat_cla\":\"measurement\",\"icon\":\"mdi:heat-wave\"", true);
  announce("sensor", "supply_temperature", "Zulufttemperatur", jStat("supply_temperature") + temp, true);
  announce("sensor", "extract_temperature", "Ablufttemperatur", jStat("extract_temperature") + temp, true);

  // Volumenströme und Rampe
  announce("number", "flow_1", "Volumenstrom Stufe 1", flowNumber("flow_1", DEVICE_FLOW_MIN), true);
  announce("number", "flow_2", "Volumenstrom Stufe 2", flowNumber("flow_2", DEVICE_FLOW_MIN), true);
  announce("number", "flow_3", "Volumenstrom Stufe 3", flowNumber("flow_3", DEVICE_FLOW_MIN), true);
  announce("number", "verbund_flow", "Volumenstrom im Pendelverbund", flowNumber("verbund_flow", 0.0f), slave);
  announce("number", "ramp", "Rampe",
           jStat("ramp") + "," + jCmd("ramp") +
           ",\"min\":0.5,\"max\":5,\"step\":0.1,\"unit_of_meas\":\"V/s\",\"icon\":\"mdi:chart-line-variant\"," + J_CONFIG, true);

  // Versorgung, Klappe, Analogausgänge
  announce("binary_sensor", "damper", "Klappe",
           jStat("damper") + "," + J_ONOFF + ",\"dev_cla\":\"opening\"", true);
  announce("binary_sensor", "fan_supply", "Lüfterversorgung",
           jStat("fan_supply") + "," + J_ONOFF + ",\"dev_cla\":\"power\"," + J_DIAG, true);
  const String volt = ",\"dev_cla\":\"voltage\",\"unit_of_meas\":\"V\",\"stat_cla\":\"measurement\"," + String(J_DIAG);
  announce("sensor", "voltage_1", "Steuerspannung Kanal 1", jStat("voltage_1") + volt, true);
  announce("sensor", "voltage_2", "Steuerspannung Kanal 2", jStat("voltage_2") + volt, true);
  announce("number", "damper_lead", "Klappe Vorlaufzeit",
           jStat("damper_lead") + "," + jCmd("damper_lead") +
           ",\"min\":0,\"max\":" + String(DAMPER_LEAD_MAX_S) + ",\"step\":1,\"unit_of_meas\":\"s\","
           "\"icon\":\"mdi:valve\"," + J_CONFIG, true);
  announce("number", "cal_1", "Kalibrierung Kanal 1",
           jStat("cal_1") + "," + jCmd("cal_1") +
           ",\"min\":0.8,\"max\":1.2,\"step\":0.001,\"mode\":\"box\",\"icon\":\"mdi:tune-vertical\"," + J_CONFIG, true);
  announce("number", "cal_2", "Kalibrierung Kanal 2",
           jStat("cal_2") + "," + jCmd("cal_2") +
           ",\"min\":0.8,\"max\":1.2,\"step\":0.001,\"mode\":\"box\",\"icon\":\"mdi:tune-vertical\"," + J_CONFIG, true);
}

// Sendet nur Werte, die sich seit dem letzten Senden geändert haben (force = alle).
static constexpr uint8_t STATE_TOPIC_COUNT = 40;

static void publishState(bool force) {
  if (!mqtt.connected()) return;
  static String cache[STATE_TOPIC_COUNT];
  uint8_t idx = 0;
  auto put = [&](const char *leaf, const String &value) {
    if (idx >= STATE_TOPIC_COUNT) { pub(st(leaf), value); return; }
    String &last = cache[idx++];
    if (!force && last == value) return;
    if (pub(st(leaf), value)) last = value;
  };

  put("availability", "online");
  put("power", state.power ? "ON" : "OFF");
  put("fan_level", String(cfg.normalLevel));
  put("mode", modeName((OperatingMode)cfg.normalMode));
  put("verbund", cfg.verbund ? "ON" : "OFF");
  put("effective_level", String(state.effectiveLevel));
  put("effective_mode", modeName(state.effectiveMode));
  put("flow", String(lroundf(netFlow())));
  put("role", roleName());
  put("phase", phaseName(state.phase));
  put("sync", state.syncOk ? "ON" : "OFF");
  put("filter_due", state.filterDue ? "ON" : "OFF");
  put("filter_hours", String(cfg.filterMinutes / 60.0f, 1));
  put("p1_threshold", String(cfg.p1Threshold));
  put("p1_level", String(cfg.p1Level));
  put("p1_mode", modeName((OperatingMode)cfg.p1Mode));
  put("p2_threshold", String(cfg.p2Threshold));
  put("p2_level", String(cfg.p2Level));
  put("p2_mode", modeName((OperatingMode)cfg.p2Mode));
  put("p3_threshold", String(cfg.p3Threshold));
  put("p3_level", String(cfg.p3Level));
  put("p3_mode", modeName((OperatingMode)cfg.p3Mode));
  put("automation", automationName(state.automation));
  put("flow_1", String(cfg.flowDeci[0] / 10.0f, 1));
  put("flow_2", String(cfg.flowDeci[1] / 10.0f, 1));
  put("flow_3", String(cfg.flowDeci[2] / 10.0f, 1));
  put("verbund_flow", String(cfg.verbundFlowDeci / 10.0f, 1));
  put("ramp", String(cfg.rampDeci / 10.0f, 1));
  put("damper", state.damperOpen ? "ON" : "OFF");
  put("fan_supply", state.fanSupply ? "ON" : "OFF");
  put("voltage_1", String(state.voltage[0], 1));
  put("voltage_2", String(state.voltage[1], 1));
  put("damper_lead", String(cfg.damperLeadS));
  put("cal_1", String(cfg.calPermille[0] / 1000.0f, 3));
  put("cal_2", String(cfg.calPermille[1] / 1000.0f, 3));
}

static void publishRssi() {
  pub(st("wifi_rssi"), String(WiFi.RSSI()));
}

static void handleStatePublishing() {
  static uint32_t lastCheck = 0, lastRefresh = 0, lastRssi = 0;
  if (!mqtt.connected()) return;
  const uint32_t now = millis();
  if (now - lastRefresh >= STATE_REFRESH_MS) {
    lastRefresh = lastCheck = now;
    publishState(true);
  } else if (now - lastCheck >= STATE_CHECK_MS) {
    lastCheck = now;
    publishState(false);
  }
  if (now - lastRssi >= RSSI_PUBLISH_MS) {
    lastRssi = now;
    publishRssi();
  }
}

static void publishClimate() {
  if (!mqtt.connected()) return;
  if (!isnan(state.channelTemp[0])) pub(st("temperature_1"), String(state.channelTemp[0], 1));
  if (!isnan(state.channelTemp[1])) pub(st("temperature_2"), String(state.channelTemp[1], 1));
  if (!isnan(state.temperature)) pub(st("temperature"), String(state.temperature, 1));
  if (!isnan(state.humidity)) pub(st("humidity"), String(state.humidity, 1));
  if (state.voc > 0) pub(st("voc"), String(state.voc));
}

static void handleClimatePublishing() {
  static uint32_t lastPublish = 0;
  static bool first = true;
  const uint32_t now = millis();
  if (!first && now - lastPublish < CLIMATE_PUBLISH_MS) return;
  if (!mqtt.connected()) return;
  first = false;
  lastPublish = now;
  publishClimate();
  Serial.printf("K1 %.1f C, K2 %.1f C, T %.1f C, RH %.1f %%, VOC %ld, Regelung %s, %s\n",
                state.channelTemp[0], state.channelTemp[1], state.temperature, state.humidity,
                (long)state.voc, automationName(state.automation), supplyName(state.supply));
}

// Extract-/Zuluft-Temperatur immer, die WRG nur, wenn sie neu berechnet wurde.
static void publishHeatRecovery(bool withRecovery) {
  if (!mqtt.connected()) return;
  const float extract = meanValid(state.extractTemp);
  const float supply = meanValid(state.supplyTemp);
  const float recovery = meanValid(state.heatRecovery);
  if (!isnan(extract)) pub(st("extract_temperature"), String(extract, 1));
  if (!isnan(supply)) pub(st("supply_temperature"), String(supply, 1));
  if (withRecovery && !isnan(recovery)) pub(st("heat_recovery"), String(recovery, 0));
}

// ---------------- Wärmerückgewinnung ----------------
//
// WRG = (T_Zuluft - T_außen) / (T_Abluft - T_außen), getrennt je Kanal.
// Gemessen wird mit dem DS18B20 des jeweiligen Kanals (J6 = Kanal 1, J7 = Kanal 2).
// Pendel:        Beide Kanäle blasen in Phase A Raumluft hinaus und holen in
//                Phase B Außenluft durch den Wärmespeicher.
// Pendel_Single: Kanal 1 wie oben, Kanal 2 umgekehrt.
// Die ersten HR_SETTLE_MS jeder Phase werden verworfen. Nur vollständige Phasen
// ohne Stufen- oder Betriebsartwechsel zählen. Funktioniert im Winter und im Sommer.

static PendelPhase extractPhase(uint8_t ch) {
  if (state.effectiveMode == MODE_PENDEL) return PHASE_A;
  return ch == 0 ? PHASE_A : PHASE_B;
}

static bool heatRecoveryRunning() { return pendelRunning() && state.supply == SUPPLY_ON; }

static void hrResetAll() {
  for (uint8_t ch = 0; ch < 2; ch++) {
    for (uint8_t p = 0; p < 3; p++) { hrSum[ch][p] = 0; hrCount[ch][p] = 0; }
    hrExtractValid[ch] = false;
  }
}

static void evaluateHeatRecovery(uint8_t ch, float extract, float supply) {
  state.extractTemp[ch] = extract;
  state.supplyTemp[ch] = supply;
  bool updated = false;
  const bool outdoorFresh = !isnan(state.outdoorTemp) && millis() - lastOutdoorRx <= OUTDOOR_MAX_AGE_MS;
  if (outdoorFresh && fabsf(extract - state.outdoorTemp) >= HR_MIN_DELTA_K) {
    const float eta = (supply - state.outdoorTemp) / (extract - state.outdoorTemp);
    if (eta >= -0.2f && eta <= 1.2f) {
      const float pct = constrain(eta, 0.0f, 1.0f) * 100.0f;
      float &hr = state.heatRecovery[ch];
      hr = isnan(hr) ? pct : hr + HR_SMOOTHING * (pct - hr);
      updated = true;
      Serial.printf("WRG Kanal %u: Abluft %.1f C, Zuluft %.1f C, aussen %.1f C -> %.0f %% (geglaettet %.0f %%)\n",
                    ch + 1, extract, supply, state.outdoorTemp, pct, hr);
    } else {
      Serial.printf("WRG Kanal %u: unplausibel (%.2f) - Fühler oder Richtung vertauscht?\n", ch + 1, eta);
    }
  }
  publishHeatRecovery(updated);
}

// Wird alle 20 ms aufgerufen und erkennt Phasenwechsel.
static void trackHeatRecoveryPhase() {
  const uint32_t now = millis();
  if (!heatRecoveryRunning()) {
    if (hrPhase != PHASE_NEUTRAL || hrExtractValid[0] || hrExtractValid[1]) hrResetAll();
    hrPhase = PHASE_NEUTRAL;
    return;
  }
  // Betriebsart gewechselt (Pendel <-> Pendel_Single): Zuordnung der Phasen ändert sich.
  if (state.effectiveMode != hrMode) {
    hrResetAll();
    hrMode = state.effectiveMode;
    hrPhase = PHASE_NEUTRAL;
  }
  const PendelPhase p = state.phase;
  if (p == hrPhase) return;

  if (hrPhase != PHASE_NEUTRAL) {
    // Phase beendet: nur vollständige Phasen mit unveränderter Stufe zählen.
    const bool complete = hrPhaseLevel == state.effectiveLevel &&
                          now - hrPhaseSince + 2000UL >= pendelDirectionMs(hrPhaseLevel);
    for (uint8_t ch = 0; ch < 2; ch++) {
      const uint16_t n = hrCount[ch][hrPhase];
      const bool ok = complete && n >= HR_MIN_SAMPLES;
      const float avg = ok ? hrSum[ch][hrPhase] / n : NAN;
      if (hrPhase == extractPhase(ch)) {
        hrExtractValid[ch] = ok;
        hrExtractAvg[ch] = avg;
      } else {
        if (ok && hrExtractValid[ch]) evaluateHeatRecovery(ch, hrExtractAvg[ch], avg);
        hrExtractValid[ch] = false;
      }
      hrSum[ch][hrPhase] = 0;
      hrCount[ch][hrPhase] = 0;
    }
  }
  hrPhase = p;
  hrPhaseLevel = state.effectiveLevel;
  hrPhaseSince = now;
}

static void sampleHeatRecovery() {
  if (!heatRecoveryRunning() || hrPhase == PHASE_NEUTRAL) return;
  if (millis() - hrPhaseSince < HR_SETTLE_MS) return;
  for (uint8_t ch = 0; ch < 2; ch++) {
    if (isnan(state.channelTemp[ch])) continue;
    hrSum[ch][hrPhase] += state.channelTemp[ch];
    hrCount[ch][hrPhase]++;
  }
}

// ---------------- Master/Slave und Pendelverbund ----------------

// Sync-Format: seq,Pendel,stufe,A|B|Neutral,zyklusMs   oder   seq,FREE,0,Neutral
// Wird nicht retained gesendet, damit ein ausgefallener Master kein veraltetes
// Telegramm auf dem Broker hinterlässt. Pendel_Single sendet FREE.
static void publishSync() {
  if (deviceRole != ROLE_MASTER || !mqtt.connected()) return;
  String payload;
  if (syncPendelRunning()) {
    const uint32_t cycleMs = pendelCycleMs();
    payload = String(++syncSequence) + ",Pendel," + String(state.effectiveLevel) + "," +
              phaseName(pendelPhaseAt(cycleMs, state.effectiveLevel)) + "," + String(cycleMs);
  } else {
    payload = String(++syncSequence) + ",FREE,0,Neutral";
  }
  mqtt.publish(syncTopic.c_str(), payload.c_str(), false);
}

static void handleSyncPublishing() {
  if (deviceRole != ROLE_MASTER) return;
  const uint32_t now = millis();
  if (now - lastSyncTx >= SYNC_PUBLISH_MS) {
    lastSyncTx = now;
    publishSync();
  }
}

// Der Slave meldet jede Sekunde auf airodor/sync/<gruppe>/verbund "ON", solange er
// im Pendelverbund tatsächlich mitläuft, beim Ende einmal "OFF". Nicht retained:
// Bleibt die Meldung aus (Gerät aus, WLAN weg), beenden die AirOdor den Verbund.
static bool verbundContributing() {
  return deviceRole == ROLE_SLAVE && cfg.verbund && slavePendelOverride && state.syncOk &&
         state.power && state.supply == SUPPLY_ON;
}

static void handleVerbundPublishing() {
  static uint32_t lastTx = 0;
  static bool lastOn = false;
  if (deviceRole != ROLE_SLAVE) return;
  if (!mqtt.connected()) { lastOn = false; return; }
  const bool on = verbundContributing();
  const uint32_t now = millis();
  if (on == lastOn && (!on || now - lastTx < SYNC_PUBLISH_MS)) return;
  mqtt.publish(verbundTopic.c_str(), on ? "ON" : "OFF", false);
  if (on != lastOn) Serial.printf("Pendelverbund: %s\n", on ? "Gerät läuft mit" : "beendet");
  lastTx = now;
  lastOn = on;
}

static bool parseSync(const String &s, bool &pendel, uint8_t &level, bool &hasCycle, uint32_t &cycleMs) {
  const int c1 = s.indexOf(',');
  const int c2 = c1 >= 0 ? s.indexOf(',', c1 + 1) : -1;
  const int c3 = c2 >= 0 ? s.indexOf(',', c2 + 1) : -1;
  if (c1 < 0 || c2 < 0 || c3 < 0) return false;
  const int c4 = s.indexOf(',', c3 + 1);

  String mode = s.substring(c1 + 1, c2);
  String lev = s.substring(c2 + 1, c3);
  String ph = c4 >= 0 ? s.substring(c3 + 1, c4) : s.substring(c3 + 1);
  mode.trim(); lev.trim(); ph.trim();

  pendel = mode == "Pendel";
  if (!pendel && mode != "FREE") return false;
  if (ph != "A" && ph != "B" && ph != "Neutral") return false;
  level = constrain(lev.toInt(), 0L, 3L);

  hasCycle = c4 >= 0;
  // Zykluslänge hängt von der Stufe des Masters ab.
  cycleMs = hasCycle ? (uint32_t)s.substring(c4 + 1).toInt() % pendelCycleLength(level) : 0;
  return true;
}

static void handleSyncMessage(const String &payload) {
  bool masterPendel = false, hasCycle = false;
  uint8_t masterLevel = 0;
  uint32_t masterCycleMs = 0;
  if (!parseSync(payload, masterPendel, masterLevel, hasCycle, masterCycleMs)) return;
  lastSyncRx = millis();

  if (!masterPendel || masterLevel == 0) {
    endSlaveOverride("Master nicht im Pendelbetrieb");
    return;
  }
  // Pendelverbund in HA ausgeschaltet: eigene Einstellungen.
  if (!cfg.verbund) return;

  // Lokale Einstellungen bleiben gespeichert; nur der wirksame Betrieb folgt dem
  // Master (Zeitschema nach dessen Stufe, Volumenstrom nach "im Pendelverbund").
  // Jedes Telegramm richtet die Zyklusuhr aus; eine dadurch nötige
  // Richtungsumkehr fängt updateOutputs() mit einer Neutralpause ab.
  if (!slavePendelOverride) Serial.println("Sync: Slave folgt Master-Pendel (Pendelverbund)");
  slavePendelOverride = true;
  if (hasCycle) pendelCycleStart = millis() - masterCycleMs;
  state.syncOk = true;
  state.automation = AUTO_VERBUND;
  state.effectiveMode = MODE_PENDEL;
  state.effectiveLevel = masterLevel;
  applyOperatingState();
}

static void mqttCallback(char *topicRaw, byte *payload, unsigned int length) {
  const String topic(topicRaw);
  String v;
  v.reserve(length);
  for (unsigned int i = 0; i < length; i++) v += (char)payload[i];
  v.trim();

  if (topic == syncTopic) {
    if (deviceRole == ROLE_SLAVE) handleSyncMessage(v);
    return;
  }
  // HA neu gestartet: Discovery wiederholen.
  if (topic == "homeassistant/status") {
    if (v == "online") { discoveryPending = true; discoveryAt = millis() + random(1000, 5000); }
    return;
  }
  // Außentemperatur für die WRG: gemeinsames Topic für alle Geräte oder je Gerät.
  if (topic == OUTDOOR_TOPIC || topic == cmd("outdoor_temperature")) {
    float t;
    if (parseFloatValue(v, t) && t >= -40.0f && t <= 60.0f) {
      state.outdoorTemp = t;
      lastOutdoorRx = millis();
    }
    return;
  }

  if (!topic.startsWith(cmdPrefix)) return;
  const String leaf = topic.substring(cmdPrefix.length());

  bool ok = true, cfgChanged = false;
  OperatingMode m;
  uint8_t level;
  long number;
  bool on;
  float f;
  uint16_t deci;

  // Übernimmt einen Wert und merkt nur echte Änderungen vor. Ein wiederholter
  // gleicher Befehl löst keinen Schreibvorgang aus.
  auto setCfg = [&](uint8_t &field, uint8_t value) {
    if (field != value) { field = value; cfgChanged = true; }
  };
  auto setCfg16 = [&](uint16_t &field, uint16_t value) {
    if (field != value) { field = value; cfgChanged = true; }
  };

  if (leaf == "power") {
    if ((ok = parseOnOff(v, on))) state.power = on;
  } else if (leaf == "fan_level") {
    if ((ok = parseLevel(v, level))) setCfg(cfg.normalLevel, level);
  } else if (leaf == "mode") {
    if ((ok = parseMode(v, m))) setCfg(cfg.normalMode, m);
  } else if (leaf == "verbund") {
    if ((ok = parseOnOff(v, on))) {
      setCfg(cfg.verbund, on ? 1 : 0);
      if (!on) endSlaveOverride("Pendelverbund aus");
    }
  } else if (leaf == "filter_reset") {
    if ((ok = (v == "PRESS" || v == "1"))) filterReset();
  } else if (leaf == "p1_threshold") {
    if ((ok = parseNumber(v, 0, 99, number))) setCfg(cfg.p1Threshold, (uint8_t)number);
  } else if (leaf == "p1_level") {
    if ((ok = parseLevel(v, level))) setCfg(cfg.p1Level, level);
  } else if (leaf == "p1_mode") {
    if ((ok = parseMode(v, m))) setCfg(cfg.p1Mode, m);
  } else if (leaf == "p2_threshold") {
    if ((ok = parseNumber(v, 0, 50, number)) && cfg.p2Threshold != (int8_t)number) {
      cfg.p2Threshold = (int8_t)number;
      cfgChanged = true;
    }
  } else if (leaf == "p2_level") {
    if ((ok = parseLevel(v, level))) setCfg(cfg.p2Level, level);
  } else if (leaf == "p2_mode") {
    if ((ok = parseMode(v, m))) setCfg(cfg.p2Mode, m);
  } else if (leaf == "p3_threshold") {
    if ((ok = parseNumber(v, 0, 500, number))) setCfg16(cfg.p3Threshold, (uint16_t)number);
  } else if (leaf == "p3_level") {
    if ((ok = parseLevel(v, level))) setCfg(cfg.p3Level, level);
  } else if (leaf == "p3_mode") {
    if ((ok = parseMode(v, m))) setCfg(cfg.p3Mode, m);
  } else if (leaf == "flow_1" || leaf == "flow_2" || leaf == "flow_3") {
    if ((ok = parseDeci(v, DEVICE_FLOW_MIN, DEVICE_FLOW_MAX, deci))) setCfg16(cfg.flowDeci[leaf[5] - '1'], deci);
  } else if (leaf == "verbund_flow") {
    if ((ok = parseDeci(v, 0.0f, DEVICE_FLOW_MAX, deci))) {
      if (deci > 0 && deci < (uint16_t)(DEVICE_FLOW_MIN * 10)) deci = (uint16_t)(DEVICE_FLOW_MIN * 10);
      setCfg16(cfg.verbundFlowDeci, deci);
    }
  } else if (leaf == "ramp") {
    if ((ok = parseDeci(v, 0.5f, 5.0f, deci))) setCfg(cfg.rampDeci, (uint8_t)deci);
  } else if (leaf == "damper_lead") {
    if ((ok = parseNumber(v, 0, DAMPER_LEAD_MAX_S, number))) setCfg16(cfg.damperLeadS, (uint16_t)number);
  } else if (leaf == "cal_1" || leaf == "cal_2") {
    if ((ok = parseFloatValue(v, f))) {
      const uint16_t permille = (uint16_t)lroundf(constrain(f, 0.8f, 1.2f) * 1000.0f);
      setCfg16(cfg.calPermille[leaf == "cal_1" ? 0 : 1], permille);
    }
  } else {
    return;  // unbekanntes Kommando
  }

  if (!ok) {
    Serial.printf("MQTT: ungültiger Wert '%s' für %s ignoriert\n", v.c_str(), leaf.c_str());
    publishState(true);  // HA wieder auf den tatsächlichen Stand setzen
    return;
  }

  if (cfgChanged) markConfigChanged();
  evaluateAutomation();
  applyOperatingState();  // Volumenströme gelten auch im Pendelverbund sofort
  publishState(false);
  publishSync();  // Slave sofort informieren (nur am Master wirksam)
}

// ---------------- WLAN / OTA / MQTT ----------------

static void connectWiFi() {
  // Kein blockierendes Warten: Lüftersteuerung läuft bei Funkstörungen weiter.
  WiFi.persistent(false);
  // OTA_HOSTNAME als WLAN-/DHCP-Name: nur Buchstaben, Ziffern und '-'.
  WiFi.setHostname(OTA_HOSTNAME);
  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);  // höchste Stufe des ESP32
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  lastWifiAttempt = millis();
}

static void setupOTA() {
  if (otaStarted || WiFi.status() != WL_CONNECTED) return;
  if (!otaConfigured) {
    ArduinoOTA.setHostname(OTA_HOSTNAME);
    if (strlen(OTA_PASSWORD) > 0) ArduinoOTA.setPassword(OTA_PASSWORD);
    ArduinoOTA.onStart([]() {
      // Während des Updates läuft loop() nicht: erst 12 V aus, dann Klappe zu.
      setFanSupply(false);
      for (uint8_t ch = 0; ch < 2; ch++) writeDac(ch, V_NEUTRAL);
      setDamper(false);
      if (deviceRole == ROLE_SLAVE && mqtt.connected())
        mqtt.publish(verbundTopic.c_str(), "OFF", false);  // AirOdor sofort informieren
      writeConfig(false);  // Filterlaufzeit vor dem Neustart sichern
      Serial.println("OTA Start - Lüfter aus, Klappe zu");
    });
    ArduinoOTA.onProgress([](unsigned int, unsigned int) { esp_task_wdt_reset(); });
    ArduinoOTA.onEnd([]() { Serial.println("\nOTA fertig"); });
    ArduinoOTA.onError([](ota_error_t e) { Serial.printf("OTA Fehler %u\n", (unsigned)e); });
    otaConfigured = true;
  }
  ArduinoOTA.begin();
  otaStarted = true;
  Serial.printf("OTA gestartet: %s (%s), UDP 3232\n", OTA_HOSTNAME, WiFi.localIP().toString().c_str());
}

static void connectMqtt() {
  if (WiFi.status() != WL_CONNECTED || mqtt.connected()) return;
  lastMqttAttempt = millis();
  const String will = st("availability");
  const bool ok = strlen(MQTT_USER)
      ? mqtt.connect(deviceId.c_str(), MQTT_USER, MQTT_PASSWORD, will.c_str(), 0, true, "offline")
      : mqtt.connect(deviceId.c_str(), nullptr, nullptr, will.c_str(), 0, true, "offline");
  lastMqttAttempt = millis();
  if (!ok) {
    Serial.printf("MQTT Fehler rc=%d; neuer Versuch in %u s\n", mqtt.state(), (unsigned)(mqttRetryMs / 1000));
    // Jeder Versuch blockiert loop() kurz; bei länger ausgefallenem Broker
    // seltener versuchen (5 s, 10 s, 20 s ... bis 60 s).
    mqttRetryMs = min(mqttRetryMs * 2, MQTT_RETRY_MAX_MS);
    return;
  }
  mqttRetryMs = MQTT_RETRY_MS;

  mqtt.subscribe((cmdPrefix + "#").c_str());
  mqtt.subscribe(OUTDOOR_TOPIC);
  mqtt.subscribe("homeassistant/status");
  if (deviceRole == ROLE_SLAVE) mqtt.subscribe(syncTopic.c_str());
  else publishSync();  // sofort nach Reconnect resynchronisieren
  publishDiscovery();
  discoveryPending = false;
  publishState(true);
  publishRssi();
  publishClimate();
  publishHeatRecovery(true);
  Serial.println("MQTT verbunden");
}

static void handleNetwork() {
  const uint32_t now = millis();
  if (WiFi.status() == WL_CONNECTED) {
    if (!otaStarted) setupOTA();
    if (otaStarted) ArduinoOTA.handle();
    if (!mqtt.connected() && now - lastMqttAttempt >= mqttRetryMs) connectMqtt();
  } else {
    mqttRetryMs = MQTT_RETRY_MS;  // nach WLAN-Rückkehr zügig neu verbinden
    if (otaStarted) {
      // Nach WLAN-Verlust den OTA-UDP-Socket beim Reconnect neu öffnen.
      ArduinoOTA.end();
      otaStarted = false;
    }
    if (now - lastWifiAttempt >= WIFI_RETRY_MS) {
      lastWifiAttempt = now;
      WiFi.reconnect();
    }
  }
  if (mqtt.connected()) {
    mqtt.loop();
    if (discoveryPending && (int32_t)(now - discoveryAt) >= 0) {
      discoveryPending = false;
      publishDiscovery();
      publishState(true);
      publishClimate();
    }
  }
}

// ---------------- Steuerung / Messung ----------------

static void handleControl() {
  static uint32_t lastControl = 0;
  const uint32_t now = millis();
  if (now - lastControl < CONTROL_INTERVAL_MS) return;
  float dt = (now - lastControl) / 1000.0f;
  if (dt > 0.1f) dt = 0.1f;
  lastControl = now;

  pendelCycleMs();  // Pendeluhr nachführen (millis()-Überlauf)

  if (deviceRole == ROLE_SLAVE) {
    if (slavePendelOverride && now - lastSyncRx >= SLAVE_OVERRIDE_TIMEOUT_MS)
      endSlaveOverride("kein Sync seit 5 min");
    state.syncOk = slavePendelOverride && mqtt.connected() && now - lastSyncRx <= SYNC_TIMEOUT_MS;
  } else {
    state.syncOk = mqtt.connected() && syncPendelRunning();
  }

  // Läuft in allen Betriebsarten: Pendelphasen, Versorgung, Rampe und Umkehrschutz.
  applyOperatingState();
  handleSupply();
  updateOutputs(dt);
  trackHeatRecoveryPhase();
}

// DS18B20 je Kanal: alle 5 s anfordern, 800 ms später lesen (nicht blockierend).
static void handleChannelTemperatures() {
  static uint32_t requestAt = 0;
  static bool waiting = false, first = true;
  const uint32_t now = millis();
  if (!waiting) {
    if (!first && now - requestAt < CHANNEL_TEMP_READ_MS) return;
    first = false;
    for (uint8_t ch = 0; ch < 2; ch++) {
      if (!dsFound[ch]) dsStart(ch);  // Fühler nachträglich angesteckt?
      if (dsFound[ch]) dsBus[ch]->requestTemperaturesByAddress(dsAddr[ch]);
    }
    requestAt = now;
    waiting = true;
    return;
  }
  if (now - requestAt < DS18B20_CONVERSION_MS) return;
  waiting = false;
  for (uint8_t ch = 0; ch < 2; ch++) {
    if (!dsFound[ch]) { state.channelTemp[ch] = NAN; continue; }
    const float t = dsBus[ch]->getTempC(dsAddr[ch]);
    const bool valid = t != DEVICE_DISCONNECTED_C && t > -55.0f && t < 125.0f && t != 85.0f;
    if (valid) {
      state.channelTemp[ch] = t;
      dsErrors[ch] = 0;
    } else if (++dsErrors[ch] >= 3) {
      state.channelTemp[ch] = NAN;
      dsFound[ch] = false;
      Serial.printf("DS18B20 Kanal %u: keine gültigen Werte\n", ch + 1);
    }
  }
  sampleHeatRecovery();
}

// SHT4x und SGP40 jede Sekunde: Messung starten, 40 ms später lesen.
static void handleAirSensors() {
  static uint32_t lastCycle = 0, commandAt = 0, lastScan = 0;
  static bool waiting = false, errorLogged = false;
  const uint32_t now = millis();

  if (!waiting) {
    if (now - lastCycle < AIR_SENSOR_MS) return;
    lastCycle = (now - lastCycle > 2 * AIR_SENSOR_MS) ? now : lastCycle + AIR_SENSOR_MS;
    if ((!sgpPresent || !shtPresent) && now - lastScan >= I2C_SCAN_MS) { lastScan = now; scanI2c(); }

    if (shtPresent) {
      Wire.beginTransmission(SHT4X_ADDR);
      Wire.write(0xFD);  // Messung, hohe Genauigkeit
      Wire.endTransmission();
    }
    if (sgpPresent) {
      // Kompensation mit dem SHT4x, ohne ihn mit 25 °C / 50 %.
      const float t = isnan(state.temperature) ? 25.0f : state.temperature;
      const float rh = isnan(state.humidity) ? 50.0f : state.humidity;
      const uint16_t rhTicks = (uint16_t)(constrain(rh, 0.0f, 100.0f) * 65535.0f / 100.0f + 0.5f);
      const uint16_t tTicks = (uint16_t)((constrain(t, -45.0f, 129.0f) + 45.0f) * 65535.0f / 175.0f + 0.5f);
      uint8_t c[8] = {0x26, 0x0F, (uint8_t)(rhTicks >> 8), (uint8_t)rhTicks, 0,
                      (uint8_t)(tTicks >> 8), (uint8_t)tTicks, 0};
      c[4] = sensirionCrc8(c + 2, 2);
      c[7] = sensirionCrc8(c + 5, 2);
      Wire.beginTransmission(SGP40_ADDR);
      Wire.write(c, 8);
      Wire.endTransmission();
    }
    commandAt = now;
    waiting = true;
    return;
  }

  if (now - commandAt < AIR_SENSOR_WAIT_MS) return;
  waiting = false;

  if (shtPresent) {
    float t, rh;
    if (readSht(t, rh)) {
      state.temperature = t;
      state.humidity = rh;
      lastClimateOk = now;
      shtErrors = 0;
      errorLogged = false;
    } else {
      if (!errorLogged) { Serial.println("SHT4x: Messung fehlgeschlagen"); errorLogged = true; }
      if (++shtErrors >= 5) shtPresent = false;  // in 30 s neu suchen
    }
  }
  if (!isnan(state.temperature) && now - lastClimateOk >= SENSOR_STALE_MS) {
    state.temperature = NAN;
    state.humidity = NAN;
    Serial.println("SHT4x: seit 60 s keine gültigen Werte, P1/P2 pausiert");
  }

  if (sgpPresent) {
    uint16_t raw;
    if (readSgpRaw(raw)) {
      int32_t index = 0;
      VocAlgorithm_process(&vocParams, (int32_t)raw, &index);
      state.voc = index > 0 ? index : -1;  // die ersten 45 s liefert der Algorithmus 0
      sgpErrors = 0;
    } else if (++sgpErrors >= 5) {
      sgpPresent = false;
      state.voc = -1;
      Serial.println("SGP40: keine gültigen Werte, P3 pausiert");
    }
  }

  evaluateAutomation();
}

// ---------------- Arduino ----------------

void setup() {
  // Lüfterversorgung und Klappe so früh wie möglich aus (Pull-downs R24/R26 halten sie bis hier).
  pinMode(PIN_FAN_SUPPLY, OUTPUT);
  digitalWrite(PIN_FAN_SUPPLY, LOW);
  pinMode(PIN_DAMPER, OUTPUT);
  digitalWrite(PIN_DAMPER, LOW);

  Serial.begin(115200);
  delay(100);

  loadConfig();

  const uint64_t mac = ESP.getEfuseMac();
  char id[24];
  snprintf(id, sizeof(id), "lueftung_%02x%02x%02x", (uint8_t)(mac >> 24), (uint8_t)(mac >> 32), (uint8_t)(mac >> 40));
  deviceId = id;
  baseTopic = "lueftung/" + deviceId;
  cmdPrefix = baseTopic + "/set/";
  syncTopic = "airodor/sync/" + String(SYNC_GROUP);  // dasselbe Topic wie die AirOdor
  verbundTopic = syncTopic + "/verbund";
  deviceRole = String(DEVICE_ROLE).equalsIgnoreCase("SLAVE") ? ROLE_SLAVE : ROLE_MASTER;

  Wire.begin(PIN_SDA, PIN_SCL, 100000);
  Wire.setTimeOut(20);
  scanI2c();
  for (uint8_t ch = 0; ch < 2; ch++) dsStart(ch);

  state.filterDue = cfg.filterMinutes > FILTER_LIMIT_MIN;
  state.effectiveLevel = cfg.normalLevel;
  state.effectiveMode = (OperatingMode)cfg.normalMode;
  pendelCycleStart = millis();
  lastFilterTick = millis();
  lastConfigWrite = millis();

  Serial.printf("\nLüftersteuerung v%s | %s | %s | %s\n", FW_VERSION, DEVICE_NAME, roleName(), deviceId.c_str());
  Serial.printf("DS18B20: Kanal 1 %s, Kanal 2 %s | Analog-Vollausschlag %.2f V\n",
                dsFound[0] ? "ok" : "fehlt", dsFound[1] ? "ok" : "fehlt", AOUT_FULL_SCALE_V);

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(mqttCallback);
  mqtt.setBufferSize(1600);
  mqtt.setSocketTimeout(5);
  connectWiFi();  // OTA und MQTT starten in loop(), sobald WLAN verbunden ist

  // Watchdog: Hängt loop() länger als 30 s, startet der ESP32 neu.
  esp_task_wdt_config_t wdt = { .timeout_ms = WATCHDOG_TIMEOUT_MS, .idle_core_mask = 0, .trigger_panic = true };
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK) esp_task_wdt_init(&wdt);
  esp_task_wdt_add(NULL);

  applyOperatingState();
}

void loop() {
  esp_task_wdt_reset();
  handleNetwork();
  handleChannelTemperatures();
  handleAirSensors();
  handleControl();
  handleSyncPublishing();
  handleVerbundPublishing();
  updateFilterRuntime();
  handleConfigPersistence();
  handleStatePublishing();
  handleClimatePublishing();
}
