// HikeDetect - NimBLE modernized + fixes + LD1020 Radar Trigger
// Anpassung für NimBLE-Arduino (NimBLEDevice) und ESP32 Core 3.3.x
// LD1020 Radar/Lichtsensor-Modul als zusätzlicher Alarm-Trigger integriert

// --- includes ---
#include <Arduino.h>
#include <SPI.h>
#include <NimBLEDevice.h>
#include <esp_heap_caps.h>
#include <WiFi.h>
#include <esp_wifi.h>  // Für Promiscuous Mode (DJI Remote-ID Detection)
#include <esp_sleep.h> // Deep Sleep
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <map>
#include <vector>
#include <set>
#include <algorithm>

// Arduino-IDE Preprocessor generiert Funktions-Prototypen am Dateianfang.
// Wenn ein Prototyp einen Struct-Typ verwendet, der erst später definiert wird,
// kommt es zu "was not declared in this scope". Daher: Forward-Declarations hier.
struct DeviceEntry;

#define DEBUG_SERIAL 0 // set 1 to enable serial debug prints (adds a lot of flash usage)

// ================== Versionierung ==================
#define FIRMWARE_VERSION "v1.4.0"
#define FIRMWARE_DATE "2026-12-02"
#define FIRMWARE_AUTHOR "Pille & Peter"

// Version-Anzeige Timer (globale Variablen)
uint32_t gVersionShownAt = 0;
bool gVersionVisible = false;

// ================== LD1020 Konfiguration =================
// HINWEIS: GPIO15 ist hier für das Display-CS belegt (fest verdrahtet) und kann nicht gleichzeitig Radar-Pin sein.
const int      LD1020_PIN                  = 13;  // GPIO für LD1020 OUT (O-Pin vom Radar)
// WICHTIG: Wenn Sensor immer HIGH zeigt, aber Bewegung erkannt werden soll, auf true ändern
const bool     LD1020_TRIGGER_ON_HIGH      = true;  // true = bei HIGH auslösen, false = bei LOW (teste beide Werte)
const uint32_t LD1020_DEBOUNCE_MS          = 120;  // Debounce-Zeit in ms
// Wichtig: Viele LD1020-Module liefern bei Bewegung einen stabilen Pegel (nicht mehrere Flanken).
// Daher reichen 1 "Hit" + Mindestdauer, sonst würde nie ein Alarm kommen.
const uint32_t LD1020_MIN_CONSEC_HITS      = 1;    // Mindestanzahl Hits (Flanken) bevor Alarm möglich ist
const uint32_t LD1020_MIN_MOVEMENT_MS      = 800;  // Mindestdauer für Bewegung in ms
const uint32_t LD1020_MIN_CONTINUOUS_MS    = 600;  // Bewegung muss mindestens X ms kontinuierlich anhalten
const uint32_t LD1020_HIT_WINDOW_MS        = 5000; // Zeitfenster für Hits in ms (5 Sekunden)
const uint32_t LD1020_RESET_AFTER_MS       = 2000; // Reset nach X ms Inaktivität (erhöht)
const uint32_t LD1020_MAX_HITS             = 10;    // Maximale Anzahl Hits bevor Reset
const uint32_t LD1020_MUTE_MS              = 15000;  // Mute-Zeit nach Alarm (15 Sekunden - erhöht)
const uint32_t LD1020_POST_ALARM_COOLDOWN_MS = 8000; // Cooldown nach Alarm bevor neue Bewegung erkannt wird (8 Sekunden - deutlich erhöht)

// ================== Radar Toggle (Long-Press) =================
// DIYMORE ESP32 Dev Board: BOOT-Button ist i.d.R. GPIO0 (active LOW).
// Achtung: GPIO0 ist ein Strapping-Pin – beim Reset gedrückt gehalten startet der ESP in Flash/Download-Mode.
const int      RADAR_TOGGLE_PIN            = 0;     // BOOT Button
const uint32_t RADAR_LONGPRESS_MS          = 1500;  // Long-Press Dauer
// Short-Press auf demselben Button: Deep Sleep ("quasi aus")
const uint32_t BOOT_SHORTPRESS_MIN_MS      = 40;    // Debounce/Min-Press für Short-Press
bool gRadarEnabled = false; // Default: Radar beim Start deaktiviert

// Wichtig: Viele ESP32-Devboards pulsen GPIO0 beim Flashen/Auto-Reset kurz LOW (für Bootloader).
// Da wir Short-Press auf BOOT für Deep Sleep nutzen, ignorieren wir BOOT-Events kurz nach Start.
static const uint32_t BOOT_IGNORE_AFTER_START_MS = 8000;
static uint32_t gBootIgnoreUntilMs = 0;

// ================== Battery Anzeige =================
// Akkuanzeige entfernt: Das DIYMORE-Board liefert ohne Zusatzhardware keinen zuverlässig auslesbaren Akkustand.

// LD1020 State
uint32_t gLd1020LastStateMs = 0;
bool gLd1020LastState = false;
bool gLd1020LastLoggedState = false;  // Letzter Zustand für Zustandsänderungs-Erkennung
uint8_t gLd1020ConsecHits = 0;
uint32_t gLd1020MuteUntilMs = 0;
uint32_t gLd1020FirstHitMs = 0;  // Zeitpunkt des ersten Hits im aktuellen Zeitfenster
uint32_t gLd1020MovementStartMs = 0;  // Zeitpunkt wenn Bewegung beginnt
uint32_t gLd1020LastAlarmMs = 0;  // Zeitpunkt des letzten Alarms (für Cooldown)
uint32_t gLd1020ContinuousStartMs = 0;  // Zeitpunkt seit wann Bewegung kontinuierlich anhält
uint32_t gLd1020LastStateChangeMs = 0;  // Zeitpunkt der letzten Zustandsänderung

// ================== Display Pin Definition =================
#define TFT_CS     15
#define TFT_DC     2
#define TFT_RST    4
#define TFT_BL     32  // Backlight
#define TFT_MOSI   23  // SPI MOSI
#define TFT_SCLK   18  // SPI SCLK
Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);
bool gDisplayOn = true;  // Backlight-Status (Display "aus" = Backlight LOW)

// ================== Alarm/Timings =================
#define LED_PIN 27
const int      BLE_ALARM_RSSI_DBM      = -95;  // Erhöht von -82 auf -95 für sensitiveren Alarm
const int      BLE_DISPLAY_RSSI_DBM    = -110; // Minimale RSSI für Anzeige in Device-Liste (erhöht von -100)
const uint8_t  ALARM_MIN_CONSEC_HITS   = 2;
const uint32_t ALARM_DEVICE_MUTE_MS    = 90000;

uint32_t gStartMs = 0;

// ================== Alarm-State ===================
bool gAlarmActive = false;
uint32_t gAlarmBlinkMs = 0;
uint32_t gAlarmStartedMs = 0;
const uint32_t ALARM_BLINK_PERIOD_MS = 250;
const uint32_t ALARM_AUTO_RESET_MS   = 7000;  // Alarm-Auto-Reset nach 7 Sekunden
bool gLedState = false;

String gLastAlarmInfo;
String gLastAlarmMac;
int    gLastAlarmRssi = -100;

enum Mode { MODE_LEARN, MODE_ARMED };
Mode gMode = MODE_LEARN;

static const uint32_t LEARN_DURATION_MS   = 30ul * 1000ul;  // 30 Sekunden
static const uint32_t WIFI_SCAN_PERIOD_MS = 30000;  // 30 Sekunden (länger wegen BLE-Konflikt)

// ================== DJI Remote-ID Detection =================
// DJI-Drohnen senden Remote-ID alle 2 Sekunden auf WiFi Channel 6 (2437 MHz) als Open Beacon
static const uint8_t DJI_NAN_CLUSTER[6] = {0x50, 0x6F, 0x9A, 0x01, 0x00, 0xFF};  // NAN-Service Identifier
static const uint32_t DJI_PROMISCUOUS_INTERVAL_MS = 10000;  // FIX: Alle 10 Sekunden (war 5s — thermisch reduziert)
static const uint32_t DJI_PROMISCUOUS_DURATION_MS = 2000;  // Für 2 Sekunden aktiv
static const int DJI_CHANNEL = 6;  // Channel 6 (2437 MHz)
static const int DJI_ALARM_RSSI_DBM = -85;  // RSSI-Schwelle für Alarm (kann angepasst werden)

// DJI Remote-ID State
bool gDjiPromiscuousActive = false;
uint32_t gDjiPromiscuousStartMs = 0;
uint32_t gDjiLastActivationMs = 0;

// DJI Detection Queue (für IRAM-Callback -> Loop Kommunikation)
// WICHTIG: Im IRAM/ISR-Kontext dürfen wir KEINE Strings/allokierende Container benutzen,
// sonst droht Heap-Corruption ("CORRUPT HEAP: Bad tail").
// Zusätzlich: keine langen Critical Sections im ISR (WiFi-Stack empfindlich).
// Deshalb: lock-freies Seq-Handshake (ISR erhöht Seq vor/nach Write; Loop liest konsistent).
static const uint16_t SNIFFER_FRAME_MAX = 128;  // nur erster Teil des Frames (reicht für SSID-IEs meist)
static volatile uint32_t gProbeSeq = 0;
static volatile uint32_t gDjiSeq = 0;

struct DjiDetection {
  uint8_t sa[6];          // Source Address (MAC) aus Frame (Offset 10)
  uint8_t aircraftType;   // DJI Aircraft-Type Byte (Offset 60)
  int8_t rssi;
  TickType_t timestampTicks;
  volatile bool valid;
  volatile bool processed;
};
static DjiDetection gDjiDetection = {{0}, 0, 0, 0, false, false};

// WiFi Probe Request Detection (für MAC-Auflösung)
struct ProbeRequestData {
  uint8_t sa[6];          // Source Address (MAC) aus Probe Request
  int8_t rssi;
  TickType_t timestampTicks;
  uint16_t frameLen;
  uint8_t frame[SNIFFER_FRAME_MAX];  // Kopie (gekürzt) des Management Frames zum späteren Parsen
  volatile bool valid;
  volatile bool processed;
};
static ProbeRequestData gProbeRequestData = {{0}, 0, 0, 0, {0}, false, false};

static void macBytesToCstr(const uint8_t mac[6], char out[18]) {
  static const char* hex = "0123456789ABCDEF";
  int k = 0;
  for (int i = 0; i < 6; i++) {
    uint8_t b = mac[i];
    out[k++] = hex[(b >> 4) & 0x0F];
    out[k++] = hex[b & 0x0F];
    if (i < 5) out[k++] = ':';
  }
  out[k] = '\0';
}

// Cache für Probe Request -> Gerätetyp Mapping
static std::map<String, String> gProbeRequestCache;  // Key: MAC, Value: Gerätetyp

// ================== BLE Scan Config =================
// Adaptive Scan-Parameter für optimale Erfassung bei minimalem Stromverbrauch
// Einheit: 0.625ms pro Scan-Parameter-Einheit
// 
// HIGH_ACTIVITY Mode (50% Duty-Cycle): Maximale Erfassung
//   Interval: 20 = 12.5 ms, Window: 10 = 6.25 ms → ~50-60 mA
// LOW_ACTIVITY Mode (20% Duty-Cycle): Stromsparend
//   Interval: 40 = 25 ms, Window: 8 = 5 ms → ~30-40 mA
// 
// Automatischer Wechsel basierend auf Aktivität (neue Geräte, RSSI-Änderungen)
static const uint32_t BLE_SCAN_INTERVAL_HIGH   = 20;   // 12.5 ms (50% Duty-Cycle)
static const uint16_t BLE_SCAN_WINDOW_HIGH     = 10;   // 6.25 ms
static const uint32_t BLE_SCAN_INTERVAL_LOW    = 40;   // 25 ms (20% Duty-Cycle)
static const uint16_t BLE_SCAN_WINDOW_LOW      = 8;    // 5 ms
static const bool     BLE_ACTIVE_SCAN     = true;
static const bool     BLE_WANT_DUPES      = true;  // Duplicate-Filter OFF (wichtig für Random-MAC-Wechsel)

// Adaptive BLE Scanning State
enum BleScanMode { BLE_MODE_LOW, BLE_MODE_HIGH };
static BleScanMode gBleScanMode = BLE_MODE_LOW;  // FIX: Default LOW (thermisch sicher, 20% Duty-Cycle)
static uint32_t gBleLastActivityMs = 0;  // Zeitpunkt der letzten Aktivität
static uint32_t gBleActivityCheckMs = 0;  // Zeitpunkt der letzten Aktivitäts-Prüfung
static uint32_t gBlePacketsLastCheck = 0;  // Anzahl Pakete bei letzter Prüfung
static const uint32_t BLE_ACTIVITY_CHECK_INTERVAL_MS = 10000;  // Alle 10 Sekunden prüfen
static const uint32_t BLE_ACTIVITY_THRESHOLD_MS = 15000;  // Nach 15s Inaktivität → LOW Mode
static const uint32_t BLE_MIN_PACKETS_FOR_HIGH = 5;  // Mindestens 5 Pakete in 10s für HIGH Mode

// ================== Thermal Throttle ==================
// FIX: Thermischer Schutz — verhindert Überhitzung bei Dauerbetrieb
// ESP32 interner Temperatursensor (approximativ, ±5°C)
// Bei >50°C: BLE→LOW, DJI-Promiscuous pausiert, WiFi-Scan pausiert
// Bei >60°C: LED-Warnung, Display zeigt "HOT"
// Bei <45°C: Normalbetrieb wieder aufgenommen
static const float THERMAL_TEMP_WARN    = 50.0f;   // °C — Throttle aktivieren
static const float THERMAL_TEMP_CRITICAL = 60.0f;  // °C — Notfallmodus
static const float THERMAL_TEMP_RESUME  = 45.0f;   // °C — Throttle deaktivieren
static bool gThermalThrottled = false;
static bool gThermalCritical = false;
static uint32_t gThermalLastCheckMs = 0;
static const uint32_t THERMAL_CHECK_INTERVAL_MS = 5000; // Alle 5 Sekunden prüfen

volatile uint32_t gBleSeenTotal = 0;
volatile uint32_t gCountWiFiAll = 0;
volatile uint32_t gCountWiFiHot = 0;

// ================== Device Tracker ================
struct SeenDevice {
  String name;    // Label (Anzeige + Dedupe)
  String kind;    // "BLE" / "WiFi"
  int rssi;
  uint32_t lastSeen;
  bool alarmRelevant;
};
static std::map<String,SeenDevice> gActiveDevices; // key: "BLE:<MAC>" / "WIFI:<BSSID>"

// Struktur für sortierte Geräte-Liste
struct DeviceEntry {
  String name;
  int rssi;
  bool isSmartphone;
  bool alarmRelevant;
  int count;  // Anzahl identischer Geräte
};

// Forward-Deklarationen
#if DEBUG_SERIAL
static void addLogLine(const String& s);
#else
// Logging komplett raus-optimieren (spart Flash), inkl. Argument-Auswertung.
#define addLogLine(...) do { } while (0)
#endif
static String toUpperMac(const String& s);
static String translateMacAddressIfNeeded(const String& label);
static String readDeviceInformationService(const String& macAddress);

static void upsertDevice(const String& key,const String& name,const String& kind,int rssi,bool alarmRelevant){
  // Memory-Schutz: Begrenze gActiveDevices auf max 200 Einträge
  // Wenn zu viele Geräte, entferne die ältesten
  if (gActiveDevices.size() >= 200) {
    // Finde das älteste Gerät (kleinster lastSeen)
    uint32_t oldestTime = UINT32_MAX;
    auto oldestIt = gActiveDevices.end();
    for (auto it = gActiveDevices.begin(); it != gActiveDevices.end(); ++it) {
      if (it->second.lastSeen < oldestTime) {
        oldestTime = it->second.lastSeen;
        oldestIt = it;
      }
    }
    if (oldestIt != gActiveDevices.end()) {
      gActiveDevices.erase(oldestIt);
    }
  }
  
  SeenDevice &d = gActiveDevices[key];
  bool isNew = (d.name.length() == 0);  // Neues Gerät?
  
  // Memory-optimiert: Begrenze String-Längen
  String nameLimited = name;
  if (nameLimited.length() > 50) {
    nameLimited = nameLimited.substring(0, 50);
  }
  String kindLimited = kind;
  if (kindLimited.length() > 10) {
    kindLimited = kindLimited.substring(0, 10);
  }
  
  d.name = nameLimited;
  d.kind = kindLimited;
  d.rssi = rssi;
  d.lastSeen = millis();
  d.alarmRelevant = alarmRelevant;
  
  // Debug: Logge MAC-Adressen (nur bei neuen Geräten oder wenn Label MAC-Adresse ist)
  if(isNew || (nameLimited.length() == 17 && nameLimited.indexOf(':') >= 0)) {
    addLogLine("DEVICE: " + key + " -> Label: '" + nameLimited + "' RSSI: " + String(rssi) + " Alarm: " + String(alarmRelevant));
  }
}
static void expireOldDevices(){
  uint32_t now=millis();
  auto it=gActiveDevices.begin();
  uint32_t expiredCount = 0;
  uint32_t airTagExpiredCount = 0;
  
  // Zuerst: Entferne alte AirTags (kürzere Zeit, da sie ihre ID ändern)
  // AirTags sollten nach 30 Sekunden ablaufen, damit sich ändernde IDs nicht die Liste füllen
  while(it!=gActiveDevices.end()){
    bool isAirTag = (it->first.indexOf("AIRTAG:") == 0);
    if(isAirTag && (int32_t)(now-it->second.lastSeen) > 30000) { // 30s für AirTags
      it=gActiveDevices.erase(it);
      expiredCount++;
      airTagExpiredCount++;
    } else {
      ++it;
    }
  }
  
  // Dann: Entferne andere alte Geräte (60s)
  it=gActiveDevices.begin();
  while(it!=gActiveDevices.end()){
    bool isAirTag = (it->first.indexOf("AIRTAG:") == 0);
    if(!isAirTag && (int32_t)(now-it->second.lastSeen)>60000){ // 60s für normale Geräte
      it=gActiveDevices.erase(it);
      expiredCount++;
    }else ++it;
  }
  
  // Zusätzliche Sicherheit: Wenn zu viele Geräte, entferne auch ältere (45s statt 60s)
  if (gActiveDevices.size() > 150) {
    it = gActiveDevices.begin();
    while(it != gActiveDevices.end() && gActiveDevices.size() > 100) {
      bool isAirTag = (it->first.indexOf("AIRTAG:") == 0);
      uint32_t expireTime = isAirTag ? 20000 : 45000;  // 20s für AirTags, 45s für andere
      if((int32_t)(now-it->second.lastSeen) > expireTime){
        it=gActiveDevices.erase(it);
        expiredCount++;
        if(isAirTag) airTagExpiredCount++;
      }else ++it;
    }
  }
  
  // Debug: Logge nur wenn viele Geräte entfernt wurden
  if (expiredCount > 10 || airTagExpiredCount > 0) {
    static uint32_t lastExpireLog = 0;
    if ((int32_t)(now - lastExpireLog) >= 10000) {  // Alle 10 Sekunden
      addLogLine("EXPIRE: " + String(expiredCount) + " alte Geräte entfernt (" + String(airTagExpiredCount) + " AirTags), verbleibend: " + String(gActiveDevices.size()));
      lastExpireLog = now;
    }
  }
}

// Zähle aktive WiFi-Devices
static uint32_t countActiveWifiDevices(){
  uint32_t count = 0;
  for(auto it = gActiveDevices.begin(); it != gActiveDevices.end(); ++it){
    if(it->second.kind == "WiFi"){
      count++;
    }
  }
  return count;
}

// Prüfe ob ein Gerät ein Smartphone ist
static bool isSmartphone(const String& label){
  String l = label;
  l.toLowerCase();
  if(l.indexOf("phone")>=0) return true;
  if(l.indexOf("smartphone")>=0) return true;
  if(l.indexOf("galaxy")>=0) return true;
  if(l.indexOf("pixel")>=0) return true;
  if(l.indexOf("xiaomi")>=0) return true;
  if(l.indexOf("huawei")>=0) return true;
  if(l.indexOf("oneplus")>=0) return true;
  if(l.indexOf("samsung")>=0 && l.indexOf("galaxy")>=0) return true;
  return false;
}

// Hole die nähesten BLE-Geräte und offene WiFi-Netze sortiert nach RSSI (stärkste zuerst), gruppiert nach Name
static void getNearestBleDevices(DeviceEntry* out, int maxCount, int* foundCount){
  *foundCount = 0;
  std::vector<DeviceEntry> allDevices;
  
  // Debug: Zähle alle BLE-Geräte
  int totalBleDevices = 0;
  int filteredByRssi = 0;
  int macAddressDevices = 0;
  
  // Sammle alle BLE-Geräte und DJI-Drohnen (auch signal-schwächere)
  for(auto it = gActiveDevices.begin(); it != gActiveDevices.end(); ++it){
    if(it->second.kind == "BLE" || it->second.kind == "DJI") {
      totalBleDevices++;
      
      // Prüfe ob Label eine MAC-Adresse ist
      bool isMacAddress = (it->second.name.length() == 17 && it->second.name.indexOf(':') >= 0);
      if(isMacAddress) {
        macAddressDevices++;
      }
      
      // Für DJI-Drohnen: Immer anzeigen (keine RSSI-Filterung)
      // Für BLE: RSSI-Filterung
      bool shouldDisplay = (it->second.kind == "DJI") || (it->second.rssi > BLE_DISPLAY_RSSI_DBM);
      
      if(shouldDisplay){
      DeviceEntry entry;
        // Übersetze MAC-Adressen zu Herstellernamen wenn möglich (nur für BLE)
        String originalName = it->second.name;
        if(it->second.kind == "DJI") {
          entry.name = it->second.name;  // DJI-Modellname direkt verwenden
        } else {
          entry.name = translateMacAddressIfNeeded(it->second.name);
        }
      entry.rssi = it->second.rssi;
        entry.isSmartphone = isSmartphone(entry.name);
      entry.alarmRelevant = it->second.alarmRelevant;
        entry.count = 1;  // Initial auf 1 setzen
        
        // Debug: Logge alle Geräte die hinzugefügt werden (nicht nur MAC-Adressen)
        bool wasTranslated = (originalName != entry.name);
        if(isMacAddress) {
          String note = "";
          if(wasTranslated) {
            note = " [TRANSLATED]";
          } else {
            // Keine Übersetzung: meist fehlt der OUI-Eintrag oder es ist eine private/random Adresse.
            // (RandomMAC wird an anderer Stelle bereits explizit markiert und ist dann keine pure MAC mehr.)
            String oui = lookupMacOui(originalName);
            note = (oui.length() > 0) ? " [OUI?]" : " [UNKNOWN OUI]";
          }
          addLogLine("DISPLAY: MAC " + originalName + " -> '" + entry.name + "' RSSI: " + String(entry.rssi) + note);
        } else {
          // Logge auch nicht-MAC Geräte (z.B. Apple, Samsung, etc.)
          static uint32_t lastNonMacLog = 0;
          uint32_t now = millis();
          if ((int32_t)(now - lastNonMacLog) >= 10000) {  // Alle 10 Sekunden
            addLogLine("DISPLAY: Device '" + entry.name + "' RSSI: " + String(entry.rssi) + 
                       " AlarmRelevant: " + String(entry.alarmRelevant));
            lastNonMacLog = now;
          }
        }
        
        allDevices.push_back(entry);
      } else {
        filteredByRssi++;
        // Debug: Logge herausgefilterte MAC-Adressen
        if(isMacAddress) {
          addLogLine("FILTERED: MAC " + it->second.name + " RSSI: " + String(it->second.rssi) + " < " + String(BLE_DISPLAY_RSSI_DBM));
        }
      }
    }
  }
  
  // Debug: Logge Statistiken alle 10 Sekunden
  static uint32_t lastStatsLog = 0;
  uint32_t statsNow = millis();
  if((int32_t)(statsNow - lastStatsLog) >= 10000) {
    addLogLine("STATS: Total BLE: " + String(totalBleDevices) + " MAC-Addrs: " + String(macAddressDevices) + 
               " Filtered: " + String(filteredByRssi) + " Display: " + String(allDevices.size()));
    lastStatsLog = statsNow;
  }
  
  // Sammle offene WiFi-Netze aus gActiveDevices (nicht direkt aus WiFi.scanComplete())
  // Die WiFi-Scan-Ergebnisse werden bereits in handleWifiScanResults() verarbeitet
  // und in gActiveDevices gespeichert mit Marker \xFFOPEN\xFF oder \xFFWEP\xFF
  int openWifiCount = 0;
  for(auto it = gActiveDevices.begin(); it != gActiveDevices.end(); ++it){
    if(it->second.kind == "WiFi") {
      String wifiName = it->second.name;
      // Prüfe ob es ein offenes WLAN ist (hat Marker)
      if(wifiName.startsWith("\xFFOPEN\xFF") || wifiName.startsWith("\xFFWEP\xFF")) {
        openWifiCount++;
        // Entferne Marker für Anzeige
        if(wifiName.startsWith("\xFFOPEN\xFF")) {
          wifiName = wifiName.substring(6);  // Entferne "\xFFOPEN\xFF"
        } else if(wifiName.startsWith("\xFFWEP\xFF")) {
          wifiName = wifiName.substring(5);  // Entferne "\xFFWEP\xFF"
        }
        
        // Prüfe RSSI
        if(it->second.rssi > BLE_DISPLAY_RSSI_DBM) {
          DeviceEntry entry;
          entry.name = wifiName;  // SSID ohne Marker
          entry.rssi = it->second.rssi;
          entry.isSmartphone = false;
          entry.alarmRelevant = false;
          entry.count = 1;
          // Marker wieder hinzufügen für rote Anzeige
          if(it->second.name.startsWith("\xFFOPEN\xFF")) {
            entry.name = "\xFFOPEN\xFF" + wifiName;
          } else {
            entry.name = "\xFFWEP\xFF" + wifiName;
          }
          allDevices.push_back(entry);
          
          // Debug: Logge offene WLANs aus gActiveDevices
          static uint32_t lastOpenWifiLog = 0;
          uint32_t openWifiNow = millis();
          if((int32_t)(openWifiNow - lastOpenWifiLog) >= 10000) {
            addLogLine("WIFI OPEN from gActiveDevices: " + wifiName + " RSSI: " + String(it->second.rssi));
            lastOpenWifiLog = openWifiNow;
          }
        }
      }
    }
  }
  
  // Debug: Logge Anzahl offener WLANs
  static uint32_t lastOpenWifiSummaryLog = 0;
  uint32_t openWifiSummaryNow = millis();
  if((int32_t)(openWifiSummaryNow - lastOpenWifiSummaryLog) >= 10000) {
    addLogLine("WIFI OPEN SUMMARY: " + String(openWifiCount) + " offene WLANs in gActiveDevices");
    lastOpenWifiSummaryLog = openWifiSummaryNow;
  }
  
  // Sortiere nach RSSI (stärkste zuerst)
  std::sort(allDevices.begin(), allDevices.end(), [](const DeviceEntry& a, const DeviceEntry& b){
    return a.rssi > b.rssi;  // Höherer RSSI = näher
  });
  
  // Gruppiere identische Namen und zähle sie
  std::map<String, DeviceEntry> groupedDevices;  // Key: normLabelKey(name)
  
  int macAddressesBeforeGrouping = 0;
  int macAddressesAfterGrouping = 0;
  
  for(size_t i = 0; i < allDevices.size(); i++){
    bool isMacBefore = (allDevices[i].name.length() == 17 && allDevices[i].name.indexOf(':') >= 0);
    if(isMacBefore) macAddressesBeforeGrouping++;
    
    String nameKey = normLabelKey(allDevices[i].name);
    
    if(groupedDevices.find(nameKey) == groupedDevices.end()){
      // Erster Eintrag mit diesem Namen - übernehme ihn (stärkste RSSI da bereits sortiert)
      groupedDevices[nameKey] = allDevices[i];
      groupedDevices[nameKey].count = 1;
      
      bool isMacAfter = (groupedDevices[nameKey].name.length() == 17 && groupedDevices[nameKey].name.indexOf(':') >= 0);
      if(isMacAfter) macAddressesAfterGrouping++;
    } else {
      // Bereits vorhanden - erhöhe Zähler
      groupedDevices[nameKey].count++;
    }
  }
  
  // Debug: Logge Gruppierungs-Statistik
  static uint32_t lastGroupLog = 0;
  uint32_t groupNow = millis();
  if((int32_t)(groupNow - lastGroupLog) >= 10000) {
    addLogLine("GROUP: Before: " + String(macAddressesBeforeGrouping) + " MACs, After: " + 
               String(macAddressesAfterGrouping) + " MACs, Total groups: " + String(groupedDevices.size()));
    lastGroupLog = groupNow;
  }
  
  // Konvertiere Map zu Vector und sortiere nach RSSI (stärkste zuerst)
  std::vector<DeviceEntry> uniqueDevices;
  for(auto it = groupedDevices.begin(); it != groupedDevices.end(); ++it){
    uniqueDevices.push_back(it->second);
  }
  
  // Sortiere nochmal nach RSSI (da wir nach Gruppierung neu sortieren müssen)
  std::sort(uniqueDevices.begin(), uniqueDevices.end(), [](const DeviceEntry& a, const DeviceEntry& b){
    return a.rssi > b.rssi;  // Höherer RSSI = näher
  });
  
  // Kopiere die ersten maxCount Einträge
  *foundCount = (uniqueDevices.size() < maxCount) ? uniqueDevices.size() : maxCount;
  
  // Debug: Logge finale Liste alle 10 Sekunden
  static uint32_t lastFinalLog = 0;
  uint32_t now = millis();
  if((int32_t)(now - lastFinalLog) >= 10000) {
    // Logge auch Modus für Vergleich
    String modeStr = (gMode == MODE_ARMED) ? "ARMED" : "LEARN";
    addLogLine("FINAL [" + modeStr + "]: " + String(*foundCount) + " devices to display (max: " + String(maxCount) + 
               ", total unique: " + String(uniqueDevices.size()) + ")");
    
    // Suche nach Apple-Geräten in der Liste
    bool foundApple = false;
    for(int i = 0; i < uniqueDevices.size(); i++) {
      String nameLower = uniqueDevices[i].name;
      nameLower.toLowerCase();
      if(nameLower.indexOf("apple") >= 0) {
        addLogLine("  APPLE FOUND at index " + String(i) + ": " + uniqueDevices[i].name + 
                   " RSSI: " + String(uniqueDevices[i].rssi) + 
                   " InDisplay: " + String(i < *foundCount ? "YES" : "NO"));
        foundApple = true;
      }
    }
    if(!foundApple) {
      addLogLine("  APPLE NOT FOUND in final list (total: " + String(uniqueDevices.size()) + " devices)");
    }
    
    for(int i = 0; i < *foundCount && i < 5; i++) {  // Nur erste 5 loggen
      bool isMac = (uniqueDevices[i].name.length() == 17 && uniqueDevices[i].name.indexOf(':') >= 0);
      addLogLine("  [" + String(i) + "] " + uniqueDevices[i].name + " RSSI: " + String(uniqueDevices[i].rssi) + 
                 (isMac ? " [MAC]" : ""));
    }
    lastFinalLog = now;
  }
  
  for(int i = 0; i < *foundCount; i++){
    out[i] = uniqueDevices[i];
    // Füge Anzahl zum Namen hinzu wenn > 1
    if(out[i].count > 1){
      out[i].name = out[i].name + " (" + String(out[i].count) + ")";
    }
  }
}

// ================== Whitelist / Mute ================
static std::set<String> gTempWhitelist;  // MAC-Whitelist
static std::set<String> gLabelWhitelist; // Label-Whitelist
static std::map<String, uint32_t> gAlarmMuteUntil;
static std::map<String, uint8_t> gConsecStrongHits;  // Per-Label consecutive hits
static std::map<String, int> gRssiEma;  // EMA der RSSI-Werte

static String normLabelKey(const String& s){
  String r=s;
  r.toLowerCase();
  return r;
}

static bool inWhitelist(const String& mac){
  return gTempWhitelist.find(mac)!=gTempWhitelist.end();
}
static bool inLabelWhitelist(const String& label){
  return gLabelWhitelist.find(normLabelKey(label))!=gLabelWhitelist.end();
}
static bool isDeviceMuted(const String& label){
  auto it = gAlarmMuteUntil.find(normLabelKey(label));
  return (it != gAlarmMuteUntil.end() && (int32_t)(millis() - it->second) < 0);
}
static void muteDevice(const String& label, uint32_t ms){
  gAlarmMuteUntil[normLabelKey(label)] = millis() + ms;
}

// ================== EMA für RSSI =================
static int emaUpdate(const String& key, int newRssi){
  int &ema = gRssiEma[key];
  if(ema == 0) ema = newRssi;
  else ema = (ema * 7 + newRssi * 3) / 10;  // Alpha ~0.3
  return ema;
}
static int emaGet(const String& key){
  auto it = gRssiEma.find(key);
  return (it != gRssiEma.end()) ? it->second : -100;
}

// ================== Log (Serial) ==================
#if DEBUG_SERIAL
static void addLogLine(const String& s){ Serial.println(s); }
#endif

// ================== BLE ===========================
NimBLEScan* gScan=nullptr;

// ---- Apple type classification ----
static bool isAppleContinuityType(uint8_t t){
  return (t>=0x02 && t<=0x0F) || (t>=0x10 && t<=0x1F) || t==0x01;
}

// ---- Company Identifier → Name / Suppress mapping ----
// Bluetooth SIG Company IDs: https://www.bluetooth.com/specifications/assigned-numbers/company-identifiers/
struct CompanyEntry { uint16_t cid; const char* name; const char* display; bool suppress; };
static const CompanyEntry kCompanyMap[] = {
  {0x004C,"Apple, Inc.","Apple",true},      // Apple
  {0x0075,"Samsung Electronics","Samsung",false},  // Samsung
  {0x02E0,"Fitbit","Fitbit",false},         // Fitbit (alternative Company ID)
  {0x0159,"Xiaomi","Xiaomi",false},         // Xiaomi (alternative Company ID)
  {0x03BB,"Tile","Tile",false},             // Tile (alternative Company ID)
  {0x0006,"Microsoft","Microsoft",false},
  {0x000A,"Ericsson Technology","Ericsson",false},
  {0x000D,"Intel","Intel",false},
  {0x0019,"Qualcomm","Qualcomm",false},
  {0x0073,"LG Electronics","LG",false},
  {0x0087,"Huawei Technologies","Huawei",false},
  {0x0097,"Sony","Sony",false},
  {0x009A,"Google","Google",false},
  {0x009C,"OnePlus","OnePlus",false},
  {0x00A4,"Xiaomi","Xiaomi",false},         // Xiaomi (alternative Company ID)
  {0x00A8,"Jabra","Jabra",false},
  {0x00AB,"Realtek","Realtek",false},
  {0x00B0,"Bose","Bose",false},
  {0x00B4,"Fitbit","Fitbit",false},         // Fitbit (alternative Company ID)
  {0x00BB,"Logitech","Logitech",false},
  {0x00C8,"Anker Innovations","Anker",false},
  {0x0153,"Tesla","Tesla",false},
  {0x0001,"Nokia","Nokia",false},
  {0x000F,"Broadcom","Broadcom",false},
  {0x001B,"Motorola","Motorola",false},
  {0x0059,"Nordic Semiconductor","Nordic",false},
  {0x00E5,"Espressif Systems","Espressif",false},
  {0x0060,"Garmin","Garmin",false},
  {0x006B,"Polar Electro","Polar",false},  // Polar (Wearables, Fitness-Tracker)
  {0x00C5,"Amazon","Amazon",false},
  {0x00D6,"Tile","Tile",false},             // Tile (alternative Company ID)
  {0x0100,"Philips","Philips",false},
  {0x009C,"OnePlus","OnePlus",false},       // OnePlus (Wearables)
  {0x00A0,"Fossil Group","Fossil",false},   // Fossil (Smartwatches)
  // Weitere Wearable-Hersteller werden primär über GAP-Namen erkannt
  // (Suunto, Withings, Oura, Whoop, Coros, Wahoo, TicWatch, etc.)
  // Weitere Einträge hier...
};

static bool lookupCompany(uint16_t cid, String &nameOut, String &displayOut, bool &suppressOut) {
  for (size_t i = 0; i < sizeof(kCompanyMap)/sizeof(kCompanyMap[0]); ++i) {
    if (kCompanyMap[i].cid == cid) {
      nameOut    = String(kCompanyMap[i].name);
      displayOut = String(kCompanyMap[i].display);
      suppressOut = kCompanyMap[i].suppress;
      return true;
    }
  }
  return false;
}

// ---- OUI (MAC-Adresse ersten 3 Bytes) → Hersteller-Name ----
// IEEE OUI Database: Die ersten 3 Bytes einer MAC-Adresse identifizieren den Hersteller
struct OuiEntry { const char* oui; const char* manufacturer; const char* display; };
static const OuiEntry kOuiMap[] = {
  {"DC:A6:32","Raspberry Pi","Raspberry Pi"},
  // Drohnen / Remote-Controller
  {"60:60:1F","DJI","DJI"},
  {"E0:25:5F","DJI","DJI"},
  {"90:03:B7","Parrot","Parrot"},
  {"A4:DA:32","Autel","Autel"},
  {"28:ED:E0","Apple","Apple"},
  {"F0:DB:E2","Apple","Apple"},
  {"A4:C1:38","Apple","Apple"},
  {"AC:DE:48","Apple","Apple"},
  {"00:50:F2","Apple","Apple"},
  {"00:03:93","Apple","Apple"},
  {"00:0A:95","Apple","Apple"},
  {"00:23:DF","Apple","Apple"},
  {"00:25:00","Apple","Apple"},
  {"00:25:4B","Apple","Apple"},
  {"C0:28:8D","Logitech, Inc","Logitech"},
  {"C8:BC:C8","Samsung","Samsung"},
  {"B4:0B:44","Samsung","Samsung"},
  {"5C:0A:5B","Samsung","Samsung"},
  {"50:EA:D6","Samsung","Samsung"},
  {"E0:50:8B","Samsung","Samsung"},
  {"E4:CE:8F","Samsung","Samsung"},
  {"F0:27:2D","Samsung","Samsung"},
  {"FC:25:3F","Samsung","Samsung"},
  {"A0:9D:5B","Samsung","Samsung"},
  {"F0:6E:0B","Samsung","Samsung"},
  {"AC:5D:5C","Samsung","Samsung"},
  {"00:15:99","Samsung","Samsung"},
  {"00:16:6B","Samsung","Samsung"},
  {"00:16:DB","Samsung","Samsung"},
  {"00:23:39","Samsung","Samsung"},
  {"00:24:90","Samsung","Samsung"},
  {"00:25:38","Samsung","Samsung"},
  {"70:48:0F","LG Electronics","LG"},
  {"F4:5E:AB","LG Electronics","LG"},
  {"28:57:BE","LG Electronics","LG"},
  {"F0:25:B7","LG Electronics","LG"},
  {"C8:21:58","Huawei","Huawei"},
  {"00:E0:FC","Huawei","Huawei"},
  {"00:46:4B","Huawei","Huawei"},
  {"F8:A4:5F","Xiaomi","Xiaomi"},
  {"64:09:80","Xiaomi","Xiaomi"},
  {"28:E3:1F","Xiaomi","Xiaomi"},
  {"E0:E5:4F","Xiaomi","Xiaomi"},
  {"A4:CF:12","Xiaomi","Xiaomi"},
  {"E0:B5:2D","Sony","Sony"},
  {"00:13:15","Sony","Sony"},
  {"00:16:FE","Sony","Sony"},
  {"00:19:C5","Sony","Sony"},
  {"00:1A:75","Sony","Sony"},
  {"00:1E:3D","Sony","Sony"},
  {"F0:99:BF","Google","Google"},
  {"00:1A:11","Google","Google"},
  {"D8:EB:97","Google","Google"},
  {"DA:A1:19","Google","Google"},
  {"E6:17:5B","Google","Google"},
  {"00:16:D4","Google","Google"},
  // 52:54:00 wird häufig von Emulatoren/Virtualisierung genutzt (z.B. Android Emulator / QEMU)
  {"52:54:00","Android Emulator","Android"},
  {"00:1E:06","Jabra","Jabra"},
  {"00:15:17","Jabra","Jabra"},
  {"7C:2A:31","Jabra","Jabra"},
  {"00:1F:3A","Microsoft","Microsoft"},
  {"00:15:5D","Microsoft","Microsoft"},
  {"00:50:F2","Microsoft","Microsoft"},
  {"A0:2C:36","Tesla","Tesla"},
  {"00:1C:42","Tesla","Tesla"},
  {"00:21:85","OnePlus","OnePlus"},
  {"AC:A3:1E","OnePlus","OnePlus"},
  {"D0:57:85","Bose","Bose"},
  {"00:17:4A","Bose","Bose"},
  {"00:04:20","Realtek","Realtek"},
  {"00:0E:2E","Realtek","Realtek"},
  {"00:1E:8C","Realtek","Realtek"},
  {"00:11:2F","Qualcomm","Qualcomm"},
  {"00:1E:3A","Qualcomm","Qualcomm"},
  {"00:25:00","Qualcomm","Qualcomm"},
  {"00:0A:F5","Intel","Intel"},
  {"00:16:EA","Intel","Intel"},
  {"00:1B:77","Intel","Intel"},
  {"00:1E:67","Intel","Intel"},
  {"00:25:00","Intel","Intel"},
  {"3C:28:6D","Apple","Apple"},
  {"5C:59:48","Apple","Apple"},
  {"60:33:4B","Apple","Apple"},
  {"78:4F:43","Apple","Apple"},
  {"8C:85:90","Apple","Apple"},
  {"A0:99:9B","Apple","Apple"},
  {"BC:52:B7","Apple","Apple"},
  {"CC:08:E0","Apple","Apple"},
  {"D8:A2:5E","Apple","Apple"},
  {"EC:35:86","Apple","Apple"},
  {"F0:DB:E2","Apple","Apple"},
  {"00:26:BB","Apple","Apple"},
  {"00:26:4A","Apple","Apple"},
  {"4C:8D:79","Apple","Apple"},
  {"00:1E:C2","Apple","Apple"},
  {"24:AB:81","Apple","Apple"},
  {"24:A0:74","Apple","Apple"},
  {"34:15:9E","Apple","Apple"},
  {"40:33:1A","Apple","Apple"},
  {"54:72:4F","Apple","Apple"},
  {"58:55:CA","Apple","Apple"},
  {"5C:95:AE","Apple","Apple"},
  {"60:C5:47","Apple","Apple"},
  {"64:A3:CB","Apple","Apple"},
  {"68:96:7B","Apple","Apple"},
  {"6C:40:08","Apple","Apple"},
  {"70:48:0F","Apple","Apple"},
  {"74:E2:F5","Apple","Apple"},
  {"78:CA:39","Apple","Apple"},
  {"7C:6D:62","Apple","Apple"},
  {"80:BE:05","Apple","Apple"},
  {"84:38:35","Apple","Apple"},
  {"88:63:DF","Apple","Apple"},
  {"8C:7C:92","Apple","Apple"},
  {"90:72:40","Apple","Apple"},
  {"98:01:A7","Apple","Apple"},
  {"9C:20:7B","Apple","Apple"},
  {"A0:99:9B","Apple","Apple"},
  {"A4:5E:60","Apple","Apple"},
  {"AC:1F:74","Apple","Apple"},
  {"B0:65:BD","Apple","Apple"},
  {"B8:53:AC","Apple","Apple"},
  {"BC:3B:AF","Apple","Apple"},
  {"C0:25:E9","Apple","Apple"},
  {"C4:2C:03","Apple","Apple"},
  {"C8:1E:E7","Apple","Apple"},
  {"CC:08:E0","Apple","Apple"},
  {"D0:23:DB","Apple","Apple"},
  {"D4:9A:20","Apple","Apple"},
  {"D8:30:62","Apple","Apple"},
  {"DC:2B:61","Apple","Apple"},
  {"E0:AC:CB","Apple","Apple"},
  {"E4:CE:8F","Apple","Apple"},
  {"E8:80:2E","Apple","Apple"},
  {"EC:35:86","Apple","Apple"},
  {"F0:DB:E2","Apple","Apple"},
  {"F4:F1:5A","Apple","Apple"},
  {"F8:1E:DF","Apple","Apple"},
  {"FC:25:3F","Apple","Apple"},
  {"00:1B:63","Samsung","Samsung"},
  {"00:1E:7D","Samsung","Samsung"},
  {"00:23:39","Samsung","Samsung"},
  {"00:24:90","Samsung","Samsung"},
  {"00:25:38","Samsung","Samsung"},
  {"18:AF:61","Apple","Apple"},
  {"1C:1A:C0","Apple","Apple"},
  {"20:78:F0","Apple","Apple"},
  {"28:CF:DA","Apple","Apple"},
  {"2C:1F:23","Apple","Apple"},
  {"34:15:9E","Apple","Apple"},
  {"3C:07:54","Apple","Apple"},
  {"40:33:1A","Apple","Apple"},
  {"44:FB:42","Apple","Apple"},
  {"50:EA:D6","Apple","Apple"},
  {"54:72:4F","Apple","Apple"},
  {"58:55:CA","Apple","Apple"},
  {"5C:59:48","Apple","Apple"},
  {"60:33:4B","Apple","Apple"},
  {"64:A3:CB","Apple","Apple"},
  {"68:96:7B","Apple","Apple"},
  {"6C:8D:C1","Apple","Apple"},
  {"70:48:0F","Apple","Apple"},
  {"74:E2:F5","Apple","Apple"},
  {"78:CA:39","Apple","Apple"},
  {"7C:6D:62","Apple","Apple"},
  {"80:BE:05","Apple","Apple"},
  {"84:38:35","Apple","Apple"},
  {"88:63:DF","Apple","Apple"},
  {"8C:7C:92","Apple","Apple"},
  {"90:72:40","Apple","Apple"},
  {"94:E9:6A","Apple","Apple"},
  {"98:01:A7","Apple","Apple"},
  {"9C:84:BF","Apple","Apple"},
  {"A0:99:9B","Apple","Apple"},
  {"A4:5E:60","Apple","Apple"},
  {"A8:96:8A","Apple","Apple"},
  {"AC:1F:74","Apple","Apple"},
  {"B0:65:BD","Apple","Apple"},
  {"B4:F0:AB","Apple","Apple"},
  {"B8:53:AC","Apple","Apple"},
  {"BC:52:B7","Apple","Apple"},
  {"C0:25:E9","Apple","Apple"},
  {"C4:2C:03","Apple","Apple"},
  {"C8:1E:E7","Apple","Apple"},
  {"CC:08:E0","Apple","Apple"},
  {"D0:23:DB","Apple","Apple"},
  {"D4:9A:20","Apple","Apple"},
  {"D8:30:62","Apple","Apple"},
  {"DC:2B:61","Apple","Apple"},
  {"E0:AC:CB","Apple","Apple"},
  {"E4:CE:8F","Apple","Apple"},
  {"E8:80:2E","Apple","Apple"},
  {"EC:35:86","Apple","Apple"},
  {"F0:DB:E2","Apple","Apple"},
  {"F4:F1:5A","Apple","Apple"},
  {"F8:1E:DF","Apple","Apple"},
  {"FC:25:3F","Apple","Apple"},
  // Garmin (Smartwatches)
  {"00:60:63","Garmin","Garmin"},
  {"00:60:DC","Garmin","Garmin"},
  {"00:0E:0C","Garmin","Garmin"},
  // Fitbit
  {"DC:56:E7","Fitbit","Fitbit"},
  {"88:C6:26","Fitbit","Fitbit"},
  {"D0:8A:55","Fitbit","Fitbit"},
  // Tile (Tracker)
  {"DE:53:69","Tile","Tile"},
  {"F0:27:2D","Tile","Tile"},
  // Amazon Echo
  {"68:37:E9","Amazon","Amazon Echo"},
  {"74:C2:46","Amazon","Amazon Echo"},
  {"50:F5:20","Amazon","Amazon Echo"},
  // Philips Hue
  {"00:17:88","Philips","Philips Hue"},
  // Xiaomi
  {"64:09:80","Xiaomi","Xiaomi"},
  {"28:E3:1F","Xiaomi","Xiaomi"},
  {"F8:A4:5F","Xiaomi","Xiaomi"},
  // Fossil (Smartwatches)
  {"28:37:37","Fossil Group","Fossil Watch"},
  
  // === Automatisch generierte OUI-Datenbank (IEEE OUI Registry) ===
  // Generiert mit generate_oui_database.py
  // Quelle: https://standards-oui.ieee.org/oui/oui.txt

  // Apple, Inc. (200 OUI)
  {"00:14:51","Apple, Inc.","Apple"},
  {"00:1E:52","Apple, Inc.","Apple"},
  {"00:21:E9","Apple, Inc.","Apple"},
  {"00:26:08","Apple, Inc.","Apple"},
  {"00:26:B0","Apple, Inc.","Apple"},
  {"00:26:BB","Apple, Inc.","Apple"},
  {"00:30:65","Apple, Inc.","Apple"},
  {"00:A0:40","Apple, Inc.","Apple"},
  {"00:DB:70","Apple, Inc.","Apple"},
  {"04:54:53","Apple, Inc.","Apple"},
  {"08:65:18","Apple, Inc.","Apple"},
  {"08:6D:41","Apple, Inc.","Apple"},
  {"08:8E:DC","Apple, Inc.","Apple"},
  {"08:E6:89","Apple, Inc.","Apple"},
  {"0C:19:F8","Apple, Inc.","Apple"},
  {"10:29:59","Apple, Inc.","Apple"},
  {"10:40:F3","Apple, Inc.","Apple"},
  {"10:93:E9","Apple, Inc.","Apple"},
  {"10:94:BB","Apple, Inc.","Apple"},
  {"10:CE:E9","Apple, Inc.","Apple"},
  {"10:E2:C9","Apple, Inc.","Apple"},
  {"14:2D:4D","Apple, Inc.","Apple"},
  {"14:88:E6","Apple, Inc.","Apple"},
  {"18:AF:8F","Apple, Inc.","Apple"},
  {"1C:36:BB","Apple, Inc.","Apple"},
  {"1C:5C:F2","Apple, Inc.","Apple"},
  {"1C:86:82","Apple, Inc.","Apple"},
  {"20:15:82","Apple, Inc.","Apple"},
  {"20:78:F0","Apple, Inc.","Apple"},
  {"20:7D:74","Apple, Inc.","Apple"},
  {"24:1E:EB","Apple, Inc.","Apple"},
  {"24:5B:A7","Apple, Inc.","Apple"},
  {"24:F0:94","Apple, Inc.","Apple"},
  {"24:F6:77","Apple, Inc.","Apple"},
  {"28:CF:DA","Apple, Inc.","Apple"},
  {"28:CF:E9","Apple, Inc.","Apple"},
  {"28:EC:95","Apple, Inc.","Apple"},
  {"28:ED:6A","Apple, Inc.","Apple"},
  {"28:FF:3C","Apple, Inc.","Apple"},
  {"2C:33:61","Apple, Inc.","Apple"},
  {"2C:57:CE","Apple, Inc.","Apple"},
  {"2C:82:17","Apple, Inc.","Apple"},
  {"2C:BC:87","Apple, Inc.","Apple"},
  {"30:35:AD","Apple, Inc.","Apple"},
  {"30:82:16","Apple, Inc.","Apple"},
  {"30:90:AB","Apple, Inc.","Apple"},
  {"30:F7:C5","Apple, Inc.","Apple"},
  {"34:08:BC","Apple, Inc.","Apple"},
  {"34:8C:5E","Apple, Inc.","Apple"},
  {"38:53:9C","Apple, Inc.","Apple"},
  {"38:89:2C","Apple, Inc.","Apple"},
  {"38:B5:4D","Apple, Inc.","Apple"},
  {"3C:07:54","Apple, Inc.","Apple"},
  {"3C:2E:FF","Apple, Inc.","Apple"},
  {"3C:39:C8","Apple, Inc.","Apple"},
  {"3C:A6:F6","Apple, Inc.","Apple"},
  {"3C:D0:F8","Apple, Inc.","Apple"},
  {"40:26:19","Apple, Inc.","Apple"},
  {"40:70:F5","Apple, Inc.","Apple"},
  {"40:92:1A","Apple, Inc.","Apple"},
  {"40:B3:95","Apple, Inc.","Apple"},
  {"40:CB:C0","Apple, Inc.","Apple"},
  {"40:ED:CF","Apple, Inc.","Apple"},
  {"44:2A:60","Apple, Inc.","Apple"},
  {"44:A8:FC","Apple, Inc.","Apple"},
  {"44:D8:84","Apple, Inc.","Apple"},
  {"44:E6:6E","Apple, Inc.","Apple"},
  {"44:FB:42","Apple, Inc.","Apple"},
  {"48:B8:A3","Apple, Inc.","Apple"},
  {"4C:20:B8","Apple, Inc.","Apple"},
  {"4C:56:9D","Apple, Inc.","Apple"},
  {"4C:AB:4F","Apple, Inc.","Apple"},
  {"50:1F:C6","Apple, Inc.","Apple"},
  {"54:09:10","Apple, Inc.","Apple"},
  {"54:26:96","Apple, Inc.","Apple"},
  {"54:33:CB","Apple, Inc.","Apple"},
  {"54:E6:1B","Apple, Inc.","Apple"},
  {"58:0A:D4","Apple, Inc.","Apple"},
  {"58:64:C4","Apple, Inc.","Apple"},
  {"58:6B:14","Apple, Inc.","Apple"},
  {"58:AD:12","Apple, Inc.","Apple"},
  {"5C:52:84","Apple, Inc.","Apple"},
  {"60:8B:0E","Apple, Inc.","Apple"},
  {"60:FD:A6","Apple, Inc.","Apple"},
  {"64:20:0C","Apple, Inc.","Apple"},
  {"64:A3:CB","Apple, Inc.","Apple"},
  {"64:E6:82","Apple, Inc.","Apple"},
  {"68:09:27","Apple, Inc.","Apple"},
  {"6C:19:C0","Apple, Inc.","Apple"},
  {"6C:C2:6B","Apple, Inc.","Apple"},
  {"6C:E8:5C","Apple, Inc.","Apple"},
  {"70:EA:5A","Apple, Inc.","Apple"},
  {"70:F0:87","Apple, Inc.","Apple"},
  {"74:73:B4","Apple, Inc.","Apple"},
  {"74:9E:AF","Apple, Inc.","Apple"},
  {"7C:29:6F","Apple, Inc.","Apple"},
  {"80:0C:67","Apple, Inc.","Apple"},
  {"80:54:E3","Apple, Inc.","Apple"},
  {"80:65:7C","Apple, Inc.","Apple"},
  {"80:A9:97","Apple, Inc.","Apple"},
  {"80:ED:2C","Apple, Inc.","Apple"},
  {"84:41:67","Apple, Inc.","Apple"},
  {"84:85:06","Apple, Inc.","Apple"},
  {"84:AC:16","Apple, Inc.","Apple"},
  {"88:B2:91","Apple, Inc.","Apple"},
  {"88:E9:FE","Apple, Inc.","Apple"},
  {"8C:2D:AA","Apple, Inc.","Apple"},
  {"8C:98:6B","Apple, Inc.","Apple"},
  {"90:81:2A","Apple, Inc.","Apple"},
  {"90:9B:6F","Apple, Inc.","Apple"},
  {"90:B2:1F","Apple, Inc.","Apple"},
  {"94:94:26","Apple, Inc.","Apple"},
  {"94:BF:2D","Apple, Inc.","Apple"},
  {"98:00:C6","Apple, Inc.","Apple"},
  {"98:01:A7","Apple, Inc.","Apple"},
  {"98:50:2E","Apple, Inc.","Apple"},
  {"98:DD:60","Apple, Inc.","Apple"},
  {"98:FE:94","Apple, Inc.","Apple"},
  {"9C:20:7B","Apple, Inc.","Apple"},
  {"9C:58:3C","Apple, Inc.","Apple"},
  {"9C:FC:28","Apple, Inc.","Apple"},
  {"A0:99:9B","Apple, Inc.","Apple"},
  {"A4:77:F3","Apple, Inc.","Apple"},
  {"A4:B1:97","Apple, Inc.","Apple"},
  {"A4:D1:8C","Apple, Inc.","Apple"},
  {"A4:D1:D2","Apple, Inc.","Apple"},
  {"A4:E9:75","Apple, Inc.","Apple"},
  {"A4:FC:14","Apple, Inc.","Apple"},
  {"A8:1A:F1","Apple, Inc.","Apple"},
  {"A8:4A:28","Apple, Inc.","Apple"},
  {"A8:5C:2C","Apple, Inc.","Apple"},
  {"A8:AB:B5","Apple, Inc.","Apple"},
  {"AC:1D:06","Apple, Inc.","Apple"},
  {"AC:1F:74","Apple, Inc.","Apple"},
  {"AC:61:EA","Apple, Inc.","Apple"},
  {"B0:35:B5","Apple, Inc.","Apple"},
  {"B0:3F:64","Apple, Inc.","Apple"},
  {"B0:65:BD","Apple, Inc.","Apple"},
  {"B0:67:B5","Apple, Inc.","Apple"},
  {"B0:70:2D","Apple, Inc.","Apple"},
  {"B0:CA:68","Apple, Inc.","Apple"},
  {"B4:40:A4","Apple, Inc.","Apple"},
  {"B4:56:E3","Apple, Inc.","Apple"},
  {"B4:85:E1","Apple, Inc.","Apple"},
  {"B8:14:4D","Apple, Inc.","Apple"},
  {"B8:21:1C","Apple, Inc.","Apple"},
  {"B8:63:4D","Apple, Inc.","Apple"},
  {"B8:7B:C5","Apple, Inc.","Apple"},
  {"B8:E8:56","Apple, Inc.","Apple"},
  {"BC:B8:63","Apple, Inc.","Apple"},
  {"BC:D0:74","Apple, Inc.","Apple"},
  {"C0:44:42","Apple, Inc.","Apple"},
  {"C0:63:94","Apple, Inc.","Apple"},
  {"C0:95:6D","Apple, Inc.","Apple"},
  {"C0:E8:62","Apple, Inc.","Apple"},
  {"C4:12:34","Apple, Inc.","Apple"},
  {"C4:2A:D0","Apple, Inc.","Apple"},
  {"C4:61:8B","Apple, Inc.","Apple"},
  {"C8:2A:14","Apple, Inc.","Apple"},
  {"C8:33:4B","Apple, Inc.","Apple"},
  {"C8:3C:85","Apple, Inc.","Apple"},
  {"C8:6F:1D","Apple, Inc.","Apple"},
  {"C8:B5:B7","Apple, Inc.","Apple"},
  {"CC:08:E0","Apple, Inc.","Apple"},
  {"CC:08:FA","Apple, Inc.","Apple"},
  {"CC:25:EF","Apple, Inc.","Apple"},
  {"CC:69:FA","Apple, Inc.","Apple"},
  {"CC:D2:81","Apple, Inc.","Apple"},
  {"D4:68:AA","Apple, Inc.","Apple"},
  {"D4:9A:20","Apple, Inc.","Apple"},
  {"D8:00:4D","Apple, Inc.","Apple"},
  {"D8:BE:1F","Apple, Inc.","Apple"},
  {"DC:56:E7","Apple, Inc.","Apple"},
  {"DC:80:84","Apple, Inc.","Apple"},
  {"E0:2B:96","Apple, Inc.","Apple"},
  {"E0:AC:CB","Apple, Inc.","Apple"},
  {"E0:C7:67","Apple, Inc.","Apple"},
  {"E4:76:84","Apple, Inc.","Apple"},
  {"E4:B2:FB","Apple, Inc.","Apple"},
  {"E8:85:4B","Apple, Inc.","Apple"},
  {"E8:8D:28","Apple, Inc.","Apple"},
  {"EC:28:D3","Apple, Inc.","Apple"},
  {"EC:42:CC","Apple, Inc.","Apple"},
  {"EC:AD:B8","Apple, Inc.","Apple"},
  {"F0:5C:D5","Apple, Inc.","Apple"},
  {"F0:99:B6","Apple, Inc.","Apple"},
  {"F0:B4:79","Apple, Inc.","Apple"},
  {"F0:EE:7A","Apple, Inc.","Apple"},
  {"F4:06:16","Apple, Inc.","Apple"},
  {"F4:BE:EC","Apple, Inc.","Apple"},
  {"F4:DB:E3","Apple, Inc.","Apple"},
  {"F4:F1:5A","Apple, Inc.","Apple"},
  {"F4:F9:51","Apple, Inc.","Apple"},
  {"F8:10:93","Apple, Inc.","Apple"},
  {"F8:1E:DF","Apple, Inc.","Apple"},
  {"F8:38:80","Apple, Inc.","Apple"},
  {"F8:6F:C1","Apple, Inc.","Apple"},
  {"F8:C3:CC","Apple, Inc.","Apple"},
  {"FC:4E:A4","Apple, Inc.","Apple"},
  {"FC:66:CF","Apple, Inc.","Apple"},

  // Google, Inc. (98 OUI)
  {"00:1A:11","Google, Inc.","Google"},
  {"00:F6:20","Google, Inc.","Google"},
  {"04:00:6E","Google, Inc.","Google"},
  {"04:C8:B0","Google, Inc.","Google"},
  {"08:8B:C8","Google, Inc.","Google"},
  {"08:9E:08","Google, Inc.","Google"},
  {"08:B4:B1","Google, Inc.","Google"},
  {"0C:C4:13","Google, Inc.","Google"},
  {"10:D9:A2","Google, Inc.","Google"},
  {"14:22:3B","Google, Inc.","Google"},
  {"14:C1:4E","Google, Inc.","Google"},
  {"1C:53:F9","Google, Inc.","Google"},
  {"1C:F2:9A","Google, Inc.","Google"},
  {"20:1F:3B","Google, Inc.","Google"},
  {"20:DF:B9","Google, Inc.","Google"},
  {"20:F0:94","Google, Inc.","Google"},
  {"24:05:88","Google, Inc.","Google"},
  {"24:29:34","Google, Inc.","Google"},
  {"24:95:2F","Google, Inc.","Google"},
  {"24:E5:0F","Google, Inc.","Google"},
  {"28:BD:89","Google, Inc.","Google"},
  {"30:E0:44","Google, Inc.","Google"},
  {"30:FD:38","Google, Inc.","Google"},
  {"34:39:16","Google, Inc.","Google"},
  {"34:C7:E9","Google, Inc.","Google"},
  {"38:86:F7","Google, Inc.","Google"},
  {"38:8B:59","Google, Inc.","Google"},
  {"3C:28:6D","Google, Inc.","Google"},
  {"3C:31:74","Google, Inc.","Google"},
  {"3C:5A:B4","Google, Inc.","Google"},
  {"3C:8D:20","Google, Inc.","Google"},
  {"40:A4:4A","Google, Inc.","Google"},
  {"44:07:0B","Google, Inc.","Google"},
  {"44:BB:3B","Google, Inc.","Google"},
  {"48:D6:D5","Google, Inc.","Google"},
  {"54:60:09","Google, Inc.","Google"},
  {"54:67:49","Google, Inc.","Google"},
  {"58:24:29","Google, Inc.","Google"},
  {"58:CB:52","Google, Inc.","Google"},
  {"5C:33:7B","Google, Inc.","Google"},
  {"60:70:6C","Google, Inc.","Google"},
  {"60:B7:6E","Google, Inc.","Google"},
  {"64:9D:38","Google, Inc.","Google"},
  {"70:3A:CB","Google, Inc.","Google"},
  {"74:74:46","Google, Inc.","Google"},
  {"7C:2E:BD","Google, Inc.","Google"},
  {"7C:D9:5C","Google, Inc.","Google"},
  {"84:A8:24","Google, Inc.","Google"},
  {"88:3D:24","Google, Inc.","Google"},
  {"88:54:1F","Google, Inc.","Google"},
  {"90:0C:C8","Google, Inc.","Google"},
  {"90:CA:FA","Google, Inc.","Google"},
  {"94:45:60","Google, Inc.","Google"},
  {"94:95:A0","Google, Inc.","Google"},
  {"94:EB:2C","Google, Inc.","Google"},
  {"98:3A:1F","Google, Inc.","Google"},
  {"98:98:FB","Google, Inc.","Google"},
  {"98:D2:93","Google, Inc.","Google"},
  {"9C:4F:5F","Google, Inc.","Google"},
  {"A4:77:33","Google, Inc.","Google"},
  {"AC:3E:B1","Google, Inc.","Google"},
  {"AC:67:84","Google, Inc.","Google"},
  {"AC:E6:BB","Google, Inc.","Google"},
  {"B0:2A:43","Google, Inc.","Google"},
  {"B0:6A:41","Google, Inc.","Google"},
  {"B0:D5:FB","Google, Inc.","Google"},
  {"B0:E4:D5","Google, Inc.","Google"},
  {"B4:13:24","Google, Inc.","Google"},
  {"B4:23:A2","Google, Inc.","Google"},
  {"B8:7B:D4","Google, Inc.","Google"},
  {"B8:DB:38","Google, Inc.","Google"},
  {"B8:F4:A4","Google, Inc.","Google"},
  {"BC:DF:58","Google, Inc.","Google"},
  {"C0:1C:6A","Google, Inc.","Google"},
  {"C8:2A:DD","Google, Inc.","Google"},
  {"CC:A7:C1","Google, Inc.","Google"},
  {"CC:F4:11","Google, Inc.","Google"},
  {"D4:3A:2C","Google, Inc.","Google"},
  {"D4:F5:47","Google, Inc.","Google"},
  {"D8:6C:63","Google, Inc.","Google"},
  {"D8:8C:79","Google, Inc.","Google"},
  {"D8:EB:46","Google, Inc.","Google"},
  {"DC:E5:5B","Google, Inc.","Google"},
  {"E0:1A:DF","Google, Inc.","Google"},
  {"E4:5E:1B","Google, Inc.","Google"},
  {"E4:F0:42","Google, Inc.","Google"},
  {"E8:D5:2B","Google, Inc.","Google"},
  {"F0:5C:77","Google, Inc.","Google"},
  {"F0:72:EA","Google, Inc.","Google"},
  {"F0:EF:86","Google, Inc.","Google"},
  {"F4:03:04","Google, Inc.","Google"},
  {"F4:F5:D8","Google, Inc.","Google"},
  {"F4:F5:E8","Google, Inc.","Google"},
  {"F8:0F:F9","Google, Inc.","Google"},
  {"F8:1A:2B","Google, Inc.","Google"},
  {"F8:8F:CA","Google, Inc.","Google"},
  {"FC:41:16","Google, Inc.","Google"},
  {"FC:91:5D","Google, Inc.","Google"},

  // HUAWEI TECHNOLOGIES CO.,LTD (200 OUI)
  {"00:25:68","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"00:25:9E","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"00:34:FE","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"00:61:51","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"00:9A:CD","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"00:BE:3B","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"04:27:58","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"04:B0:E7","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"04:C0:6F","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"04:FE:8D","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"08:9E:84","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"0C:2E:57","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"0C:4F:9B","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"0C:FC:18","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"10:44:00","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"10:A4:DA","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"14:57:9F","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"14:A0:F8","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"14:AB:02","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"18:02:2D","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"18:56:44","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"18:D2:76","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"1C:3C:D4","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"1C:8E:5C","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"20:08:ED","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"20:28:3E","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"20:2B:C1","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"20:AB:48","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"20:DF:73","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"24:16:6D","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"24:2E:02","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"24:44:27","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"24:46:E4","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"24:4B:F1","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"24:4C:07","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"24:EB:ED","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"28:A6:DB","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"2C:1A:01","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"2C:94:52","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"30:FB:B8","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"34:2E:B6","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"38:20:28","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"38:F8:89","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"3C:30:6F","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"3C:67:8C","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"3C:93:F4","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"40:4F:42","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"40:7D:0F","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"40:CB:A8","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"44:6A:2E","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"44:D7:91","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"48:12:8F","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"48:2C:D0","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"48:2F:D7","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"48:4C:29","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"48:7B:6B","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"48:AD:08","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"48:CD:D3","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"48:F8:DB","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"48:FD:8E","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"4C:1F:CC","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"4C:8B:EF","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"4C:FB:45","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"50:01:D9","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"54:44:3B","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"54:51:1B","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"54:A5:1B","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"54:BA:D6","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"54:C4:80","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"58:2A:F7","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"58:BA:D4","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"58:F8:D7","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"58:F9:87","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"5C:70:75","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"5C:A8:6A","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"60:01:B1","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"60:3D:29","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"60:4D:E1","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"68:1B:EF","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"68:CC:6E","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"68:E2:09","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"6C:16:32","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"70:2F:35","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"70:4E:6B","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"70:7B:E8","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"70:C7:F2","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"74:5A:AA","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"74:C1:4F","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"78:17:BE","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"78:1D:BA","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"78:2D:AD","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"78:62:56","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"78:CF:2F","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"7C:A1:77","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"7C:B1:5D","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"80:3C:20","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"80:7D:14","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"80:D0:9B","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"80:D4:A5","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"80:E1:BF","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"84:15:D3","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"84:46:FE","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"88:10:8F","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"88:3F:D3","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"88:53:D4","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"88:CF:98","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"88:F5:6E","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"88:F8:72","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"8C:6D:77","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"90:3F:EA","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"90:4E:2B","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"94:0B:19","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"94:0E:E7","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"94:E7:EA","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"9C:69:D1","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"9C:74:1A","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"9C:74:6F","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"9C:DB:AF","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"9C:E3:74","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"A0:70:B7","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"A4:16:E7","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"A4:93:3F","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"A4:9B:4F","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"A4:DD:58","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"A8:3B:5C","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"A8:B2:71","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"A8:F5:AC","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"AC:07:5F","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"AC:51:AB","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"AC:5E:14","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"AC:61:75","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"AC:90:73","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"AC:92:32","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"B0:55:08","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"B0:A4:F0","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"B0:C7:87","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"B0:E1:7E","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"B0:EB:57","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"B4:09:31","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"B4:30:52","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"B4:43:26","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"B4:FF:98","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"B8:BC:1B","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"BC:76:C5","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"C0:06:0C","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"C0:4E:8A","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"C0:BC:9A","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"C4:D4:38","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"C4:E2:87","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"C8:51:95","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"C8:C2:FA","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"CC:05:77","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"CC:64:A6","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"CC:BC:E3","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"CC:D7:3C","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"D0:61:58","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"D0:7A:B5","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"D4:4F:67","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"D4:61:2E","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"D4:62:EA","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"D4:6A:A8","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"D4:6B:A6","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"D4:6E:5C","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"D4:94:00","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"D4:B1:10","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"D8:29:18","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"D8:C7:71","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"D8:DA:F1","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"DC:D9:16","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"E0:06:30","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"E4:68:A3","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"E4:77:27","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"E4:A7:C5","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"E4:A8:B6","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"E4:BE:FB","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"E4:D3:73","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"E8:D7:75","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"E8:F9:D4","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"EC:1A:02","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"EC:56:23","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"EC:A6:2F","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"F0:0F:EC","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"F0:25:8E","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"F0:3F:95","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"F0:A0:B1","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"F0:F7:E7","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"F4:63:1F","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"F4:B7:8D","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"F4:E4:51","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"F4:FB:B8","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"F8:28:C9","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"F8:4C:DA","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"F8:6E:EE","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"F8:98:EF","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"F8:9A:78","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"F8:DE:73","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"FC:11:93","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"FC:1D:3A","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"FC:48:EF","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},
  {"FC:73:FB","HUAWEI TECHNOLOGIES CO.,LTD","HUAWEI"},

  // Huawei Device Co., Ltd. (200 OUI)
  {"00:56:6D","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"00:8A:55","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"00:AD:D5","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"00:D8:A2","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"04:49:5D","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"04:7A:AE","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"04:BA:1C","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"04:F0:3E","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"08:1A:FD","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"08:2E:36","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"08:51:04","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"08:6E:9C","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"0C:17:73","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"0C:83:9A","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"0C:BE:F1","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"0C:E4:A0","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"10:32:7E","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"10:5D:DC","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"10:71:00","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"10:DA:49","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"10:E9:53","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"14:FB:70","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"18:3C:B7","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"18:C0:07","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"1C:0E:AF","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"1C:47:2F","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"20:5E:64","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"24:01:6F","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"24:15:51","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"24:1A:E6","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"24:3F:AA","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"24:45:6B","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"24:48:85","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"24:64:9F","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"24:A7:99","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"24:E9:CA","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"28:2B:96","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"28:54:71","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"28:D3:EA","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"2C:0D:27","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"2C:3A:91","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"2C:C5:46","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"2C:E2:D9","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"30:35:C5","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"30:4E:1B","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"30:66:D0","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"30:7C:4A","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"30:96:10","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"30:96:3B","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"34:71:46","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"34:D6:93","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"38:22:F4","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"38:4D:D2","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"38:A4:4B","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"38:FC:34","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"3C:24:0A","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"3C:4A:C9","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"3C:77:87","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"3C:9B:C6","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"3C:A9:16","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"3C:B2:33","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"3C:F6:92","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"40:24:D2","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"40:C3:BC","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"44:27:2E","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"44:B3:C5","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"48:38:71","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"48:47:4B","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"48:FC:07","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"4C:F4:75","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"50:3F:50","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"50:4B:9E","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"50:78:B0","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"50:89:D1","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"50:F9:58","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"54:21:1D","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"54:55:D5","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"54:E1:5B","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"54:F6:07","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"58:87:9F","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"58:93:51","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"58:94:AE","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"58:95:7E","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"5C:C7:87","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"5C:D8:9E","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"60:18:3A","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"64:A2:8A","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"64:F7:05","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"68:95:1B","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"68:9E:6A","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"6C:1A:75","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"6C:51:E4","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"6C:76:37","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"70:40:FF","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"70:66:B9","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"74:0A:E1","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"74:22:BB","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"74:70:69","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"78:06:C9","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"78:25:99","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"78:5B:64","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"78:B5:54","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"78:C8:84","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"78:E2:2C","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"7C:3D:2B","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"7C:3E:74","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"7C:73:EB","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"80:2E:DE","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"80:6F:1C","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"84:50:75","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"84:54:DF","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"84:D3:D5","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"88:15:C5","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"88:6D:2D","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"88:8E:68","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"8C:0F:C9","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"8C:6B:DB","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"90:80:8F","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"90:CC:7A","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"90:F6:44","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"94:08:C7","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"94:15:B2","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"94:37:F7","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"94:CF:B0","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"94:E4:BA","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"98:07:09","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"98:0D:51","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"98:7E:B5","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"98:B3:EF","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"9C:56:36","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"9C:82:3F","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"9C:95:67","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"9C:EC:61","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"A0:42:D1","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"A0:A0:DC","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"A0:DE:0F","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"A4:43:43","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"A4:7B:1A","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"A4:AA:FE","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"A4:AC:0F","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"A8:09:B1","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"A8:35:12","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"A8:F2:66","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"AC:31:84","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"AC:47:1B","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"AC:93:6A","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"B0:3A:CE","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"B0:98:BC","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"B0:FA:8B","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"B4:A8:98","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"B8:8E:82","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"B8:DA:E8","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"BC:1A:E4","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"BC:7B:72","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"BC:7F:7B","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"C0:BF:AC","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"C0:D0:26","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"C0:D4:6B","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"C4:27:8C","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"C4:A1:AE","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"C4:DE:7B","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"C4:FF:22","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"C8:BB:81","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"C8:BF:FE","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"C8:CA:63","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"CC:8A:84","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"CC:90:96","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"CC:FA:66","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"CC:FF:90","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"D0:F4:F7","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"D4:9F:DD","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"D8:67:D3","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"D8:8A:DC","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"DC:33:3D","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"DC:6B:1B","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"DC:73:85","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"E0:1F:6A","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"E0:40:07","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"E0:6C:C5","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"E0:E0:FC","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"E4:07:2B","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"E4:8F:1D","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"E8:1E:92","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"E8:28:8D","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"E8:A6:CA","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"E8:FA:23","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"E8:FD:35","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"E8:FF:98","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"EC:3A:52","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"EC:C5:D2","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"F0:FA:C7","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"F0:FE:E7","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"F4:41:9E","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"F4:5C:42","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"F4:62:DC","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"F4:87:C5","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"F8:20:A9","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"F8:2B:7F","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"F8:3B:7E","Huawei Device Co., Ltd.","Huawei Device Co."},
  {"F8:97:53","Huawei Device Co., Ltd.","Huawei Device Co."},

  // Huawei Symantec Technologies Co.,Ltd.
  {"00:22:A1","Huawei Symantec Technologies Co.,Ltd.","Huawei"},

  // Huawei Technologies Co., Ltd.
  {"64:F8:1C","Huawei Technologies Co., Ltd.","Huawei Technologies Co."},

  // SAMSUNG ELECTRO MECHANICS CO., LTD. (18 OUI)
  {"00:02:78","SAMSUNG ELECTRO MECHANICS CO., LTD.","SAMSUNG"},
  {"00:21:19","SAMSUNG ELECTRO MECHANICS CO., LTD.","SAMSUNG"},
  {"00:26:37","SAMSUNG ELECTRO MECHANICS CO., LTD.","SAMSUNG"},
  {"20:64:32","SAMSUNG ELECTRO MECHANICS CO., LTD.","SAMSUNG"},
  {"38:AA:3C","SAMSUNG ELECTRO MECHANICS CO., LTD.","SAMSUNG"},
  {"50:CC:F8","SAMSUNG ELECTRO MECHANICS CO., LTD.","SAMSUNG"},
  {"5C:0A:5B","SAMSUNG ELECTRO MECHANICS CO., LTD.","SAMSUNG"},
  {"5C:A3:9D","SAMSUNG ELECTRO MECHANICS CO., LTD.","SAMSUNG"},
  {"78:D6:F0","SAMSUNG ELECTRO MECHANICS CO., LTD.","SAMSUNG"},
  {"84:0B:2D","SAMSUNG ELECTRO MECHANICS CO., LTD.","SAMSUNG"},
  {"90:18:7C","SAMSUNG ELECTRO MECHANICS CO., LTD.","SAMSUNG"},
  {"98:0C:82","SAMSUNG ELECTRO MECHANICS CO., LTD.","SAMSUNG"},
  {"A0:0B:BA","SAMSUNG ELECTRO MECHANICS CO., LTD.","SAMSUNG"},
  {"A8:CA:B9","SAMSUNG ELECTRO MECHANICS CO., LTD.","SAMSUNG"},
  {"B4:07:F9","SAMSUNG ELECTRO MECHANICS CO., LTD.","SAMSUNG"},
  {"CC:3A:61","SAMSUNG ELECTRO MECHANICS CO., LTD.","SAMSUNG"},
  {"DC:71:44","SAMSUNG ELECTRO MECHANICS CO., LTD.","SAMSUNG"},
  {"FC:1F:19","SAMSUNG ELECTRO MECHANICS CO., LTD.","SAMSUNG"},

  // SAMSUNG ELECTRO-MECHANICS(THAILAND) (34 OUI)
  {"04:D6:AA","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"08:C5:E1","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"14:49:E0","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"24:18:1D","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"28:C2:1F","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"2C:0E:3D","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"30:07:4D","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"30:AB:6A","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"34:23:BA","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"40:0E:85","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"40:E9:9B","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"4C:66:41","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"54:88:0E","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"6C:C7:EC","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"84:38:38","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"88:32:9B","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"8C:B8:4A","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"8C:F5:A3","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"A8:DB:03","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"AC:5F:3E","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"B4:79:A7","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"BC:8C:CD","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"C0:97:27","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"C0:BD:D1","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"C8:BA:94","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"D0:22:BE","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"D0:25:44","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"E8:50:8B","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"EC:1F:72","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"EC:9B:F3","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"F0:25:B7","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"F4:02:28","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"F4:09:D8","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},
  {"F8:04:2E","SAMSUNG ELECTRO-MECHANICS(THAILAND)","SAMSUNG"},

  // SAMSUNG ELECTRONICS
  {"00:E0:64","SAMSUNG ELECTRONICS","SAMSUNG ELECTRONICS"},

  // SAMSUNG Electronics. Co. LTD
  {"00:23:C2","SAMSUNG Electronics. Co. LTD","SAMSUNG"},

  // SAMSUNG HEAVY INDUSTRIES CO., LTD.
  {"00:0D:AE","SAMSUNG HEAVY INDUSTRIES CO., LTD.","SAMSUNG"},

  // SAMSUNG TECHWIN CO.,LTD
  {"00:09:18","SAMSUNG TECHWIN CO.,LTD","SAMSUNG TECHWIN CO.,LTD"},

  // Samsung Electronics
  {"84:25:19","Samsung Electronics","Samsung"},

  // Samsung Electronics Co., Ltd
  {"98:2D:68","Samsung Electronics Co., Ltd","Samsung"},

  // Samsung Electronics Co., Ltd.
  {"20:DB:AB","Samsung Electronics Co., Ltd.","Samsung Electronics Co."},

  // Samsung Electronics Co., Ltd. ARTIK (3 OUI)
  {"00:72:04","Samsung Electronics Co., Ltd. ARTIK","Samsung"},
  {"08:15:2F","Samsung Electronics Co., Ltd. ARTIK","Samsung"},
  {"44:8F:17","Samsung Electronics Co., Ltd. ARTIK","Samsung"},

  // Samsung Electronics Co., Ltd., Memory Division (2 OUI)
  {"00:25:38","Samsung Electronics Co., Ltd., Memory Division","Samsung"},
  {"18:BF:B3","Samsung Electronics Co., Ltd., Memory Division","Samsung"},

  // Samsung Electronics Co.,Ltd (200 OUI)
  {"00:13:77","Samsung Electronics Co.,Ltd","Samsung"},
  {"00:17:D5","Samsung Electronics Co.,Ltd","Samsung"},
  {"00:1D:25","Samsung Electronics Co.,Ltd","Samsung"},
  {"00:1D:F6","Samsung Electronics Co.,Ltd","Samsung"},
  {"00:1E:7D","Samsung Electronics Co.,Ltd","Samsung"},
  {"00:24:54","Samsung Electronics Co.,Ltd","Samsung"},
  {"00:73:E0","Samsung Electronics Co.,Ltd","Samsung"},
  {"00:87:01","Samsung Electronics Co.,Ltd","Samsung"},
  {"00:E3:B2","Samsung Electronics Co.,Ltd","Samsung"},
  {"04:1B:BA","Samsung Electronics Co.,Ltd","Samsung"},
  {"04:29:2E","Samsung Electronics Co.,Ltd","Samsung"},
  {"04:BD:BF","Samsung Electronics Co.,Ltd","Samsung"},
  {"04:E4:B6","Samsung Electronics Co.,Ltd","Samsung"},
  {"08:10:93","Samsung Electronics Co.,Ltd","Samsung"},
  {"08:AE:D6","Samsung Electronics Co.,Ltd","Samsung"},
  {"08:FC:88","Samsung Electronics Co.,Ltd","Samsung"},
  {"08:FD:0E","Samsung Electronics Co.,Ltd","Samsung"},
  {"0C:14:20","Samsung Electronics Co.,Ltd","Samsung"},
  {"0C:2F:B0","Samsung Electronics Co.,Ltd","Samsung"},
  {"0C:DF:A4","Samsung Electronics Co.,Ltd","Samsung"},
  {"10:1D:C0","Samsung Electronics Co.,Ltd","Samsung"},
  {"10:AB:C9","Samsung Electronics Co.,Ltd","Samsung"},
  {"10:D5:42","Samsung Electronics Co.,Ltd","Samsung"},
  {"14:9F:3C","Samsung Electronics Co.,Ltd","Samsung"},
  {"14:A3:64","Samsung Electronics Co.,Ltd","Samsung"},
  {"14:E0:1D","Samsung Electronics Co.,Ltd","Samsung"},
  {"18:4E:16","Samsung Electronics Co.,Ltd","Samsung"},
  {"18:CE:94","Samsung Electronics Co.,Ltd","Samsung"},
  {"1C:5A:3E","Samsung Electronics Co.,Ltd","Samsung"},
  {"1C:AF:4A","Samsung Electronics Co.,Ltd","Samsung"},
  {"1C:E5:7F","Samsung Electronics Co.,Ltd","Samsung"},
  {"20:55:31","Samsung Electronics Co.,Ltd","Samsung"},
  {"24:09:35","Samsung Electronics Co.,Ltd","Samsung"},
  {"24:F5:AA","Samsung Electronics Co.,Ltd","Samsung"},
  {"28:39:5E","Samsung Electronics Co.,Ltd","Samsung"},
  {"28:3D:C2","Samsung Electronics Co.,Ltd","Samsung"},
  {"28:83:35","Samsung Electronics Co.,Ltd","Samsung"},
  {"30:19:66","Samsung Electronics Co.,Ltd","Samsung"},
  {"30:96:FB","Samsung Electronics Co.,Ltd","Samsung"},
  {"30:C9:CC","Samsung Electronics Co.,Ltd","Samsung"},
  {"30:D5:87","Samsung Electronics Co.,Ltd","Samsung"},
  {"34:31:11","Samsung Electronics Co.,Ltd","Samsung"},
  {"38:8A:06","Samsung Electronics Co.,Ltd","Samsung"},
  {"38:8F:30","Samsung Electronics Co.,Ltd","Samsung"},
  {"38:9A:F6","Samsung Electronics Co.,Ltd","Samsung"},
  {"3C:57:6C","Samsung Electronics Co.,Ltd","Samsung"},
  {"3C:62:00","Samsung Electronics Co.,Ltd","Samsung"},
  {"3C:BB:FD","Samsung Electronics Co.,Ltd","Samsung"},
  {"40:11:C3","Samsung Electronics Co.,Ltd","Samsung"},
  {"40:DE:24","Samsung Electronics Co.,Ltd","Samsung"},
  {"44:16:FA","Samsung Electronics Co.,Ltd","Samsung"},
  {"44:4E:1A","Samsung Electronics Co.,Ltd","Samsung"},
  {"44:C6:3C","Samsung Electronics Co.,Ltd","Samsung"},
  {"44:EA:30","Samsung Electronics Co.,Ltd","Samsung"},
  {"48:27:EA","Samsung Electronics Co.,Ltd","Samsung"},
  {"48:44:F7","Samsung Electronics Co.,Ltd","Samsung"},
  {"48:49:C7","Samsung Electronics Co.,Ltd","Samsung"},
  {"48:BC:E1","Samsung Electronics Co.,Ltd","Samsung"},
  {"4C:3C:16","Samsung Electronics Co.,Ltd","Samsung"},
  {"50:32:75","Samsung Electronics Co.,Ltd","Samsung"},
  {"50:77:05","Samsung Electronics Co.,Ltd","Samsung"},
  {"50:85:69","Samsung Electronics Co.,Ltd","Samsung"},
  {"50:B7:C3","Samsung Electronics Co.,Ltd","Samsung"},
  {"54:21:9D","Samsung Electronics Co.,Ltd","Samsung"},
  {"54:40:AD","Samsung Electronics Co.,Ltd","Samsung"},
  {"54:44:A3","Samsung Electronics Co.,Ltd","Samsung"},
  {"58:79:E0","Samsung Electronics Co.,Ltd","Samsung"},
  {"58:C3:8B","Samsung Electronics Co.,Ltd","Samsung"},
  {"5C:99:60","Samsung Electronics Co.,Ltd","Samsung"},
  {"5C:ED:F4","Samsung Electronics Co.,Ltd","Samsung"},
  {"60:68:4E","Samsung Electronics Co.,Ltd","Samsung"},
  {"60:7F:CB","Samsung Electronics Co.,Ltd","Samsung"},
  {"60:A4:D0","Samsung Electronics Co.,Ltd","Samsung"},
  {"60:C5:AD","Samsung Electronics Co.,Ltd","Samsung"},
  {"64:1B:2F","Samsung Electronics Co.,Ltd","Samsung"},
  {"64:B5:F2","Samsung Electronics Co.,Ltd","Samsung"},
  {"68:EB:AE","Samsung Electronics Co.,Ltd","Samsung"},
  {"6C:55:63","Samsung Electronics Co.,Ltd","Samsung"},
  {"70:09:71","Samsung Electronics Co.,Ltd","Samsung"},
  {"70:4E:E0","Samsung Electronics Co.,Ltd","Samsung"},
  {"70:CE:8C","Samsung Electronics Co.,Ltd","Samsung"},
  {"74:6D:FA","Samsung Electronics Co.,Ltd","Samsung"},
  {"78:33:C6","Samsung Electronics Co.,Ltd","Samsung"},
  {"78:37:16","Samsung Electronics Co.,Ltd","Samsung"},
  {"78:47:1D","Samsung Electronics Co.,Ltd","Samsung"},
  {"78:59:5E","Samsung Electronics Co.,Ltd","Samsung"},
  {"7C:0B:C6","Samsung Electronics Co.,Ltd","Samsung"},
  {"7C:1C:68","Samsung Electronics Co.,Ltd","Samsung"},
  {"7C:64:56","Samsung Electronics Co.,Ltd","Samsung"},
  {"7C:75:2D","Samsung Electronics Co.,Ltd","Samsung"},
  {"7C:78:7E","Samsung Electronics Co.,Ltd","Samsung"},
  {"7C:89:56","Samsung Electronics Co.,Ltd","Samsung"},
  {"7C:C2:25","Samsung Electronics Co.,Ltd","Samsung"},
  {"80:19:70","Samsung Electronics Co.,Ltd","Samsung"},
  {"80:20:FD","Samsung Electronics Co.,Ltd","Samsung"},
  {"80:39:8C","Samsung Electronics Co.,Ltd","Samsung"},
  {"80:4E:81","Samsung Electronics Co.,Ltd","Samsung"},
  {"80:8A:BD","Samsung Electronics Co.,Ltd","Samsung"},
  {"84:22:89","Samsung Electronics Co.,Ltd","Samsung"},
  {"84:5F:04","Samsung Electronics Co.,Ltd","Samsung"},
  {"84:98:66","Samsung Electronics Co.,Ltd","Samsung"},
  {"84:A4:66","Samsung Electronics Co.,Ltd","Samsung"},
  {"84:EE:E4","Samsung Electronics Co.,Ltd","Samsung"},
  {"88:29:9C","Samsung Electronics Co.,Ltd","Samsung"},
  {"88:5E:54","Samsung Electronics Co.,Ltd","Samsung"},
  {"88:9B:39","Samsung Electronics Co.,Ltd","Samsung"},
  {"8C:79:F5","Samsung Electronics Co.,Ltd","Samsung"},
  {"8C:A3:EC","Samsung Electronics Co.,Ltd","Samsung"},
  {"90:97:F3","Samsung Electronics Co.,Ltd","Samsung"},
  {"94:35:0A","Samsung Electronics Co.,Ltd","Samsung"},
  {"94:76:B7","Samsung Electronics Co.,Ltd","Samsung"},
  {"94:B1:0A","Samsung Electronics Co.,Ltd","Samsung"},
  {"94:E6:BA","Samsung Electronics Co.,Ltd","Samsung"},
  {"98:0D:6F","Samsung Electronics Co.,Ltd","Samsung"},
  {"98:3F:E8","Samsung Electronics Co.,Ltd","Samsung"},
  {"98:83:89","Samsung Electronics Co.,Ltd","Samsung"},
  {"98:B8:BC","Samsung Electronics Co.,Ltd","Samsung"},
  {"9C:73:B1","Samsung Electronics Co.,Ltd","Samsung"},
  {"9C:D3:5B","Samsung Electronics Co.,Ltd","Samsung"},
  {"9C:E0:63","Samsung Electronics Co.,Ltd","Samsung"},
  {"A0:1B:9E","Samsung Electronics Co.,Ltd","Samsung"},
  {"A0:21:95","Samsung Electronics Co.,Ltd","Samsung"},
  {"A0:75:91","Samsung Electronics Co.,Ltd","Samsung"},
  {"A0:82:1F","Samsung Electronics Co.,Ltd","Samsung"},
  {"A0:B4:A5","Samsung Electronics Co.,Ltd","Samsung"},
  {"A0:D7:F3","Samsung Electronics Co.,Ltd","Samsung"},
  {"A4:6C:F1","Samsung Electronics Co.,Ltd","Samsung"},
  {"A4:84:31","Samsung Electronics Co.,Ltd","Samsung"},
  {"A4:9D:DD","Samsung Electronics Co.,Ltd","Samsung"},
  {"A4:C6:9A","Samsung Electronics Co.,Ltd","Samsung"},
  {"A4:D9:90","Samsung Electronics Co.,Ltd","Samsung"},
  {"A8:06:00","Samsung Electronics Co.,Ltd","Samsung"},
  {"A8:16:D0","Samsung Electronics Co.,Ltd","Samsung"},
  {"A8:79:8D","Samsung Electronics Co.,Ltd","Samsung"},
  {"A8:9F:BA","Samsung Electronics Co.,Ltd","Samsung"},
  {"A8:BA:69","Samsung Electronics Co.,Ltd","Samsung"},
  {"A8:EE:67","Samsung Electronics Co.,Ltd","Samsung"},
  {"AC:36:13","Samsung Electronics Co.,Ltd","Samsung"},
  {"B0:47:BF","Samsung Electronics Co.,Ltd","Samsung"},
  {"B0:4A:6A","Samsung Electronics Co.,Ltd","Samsung"},
  {"B0:E4:5C","Samsung Electronics Co.,Ltd","Samsung"},
  {"B4:1A:1D","Samsung Electronics Co.,Ltd","Samsung"},
  {"B4:CE:40","Samsung Electronics Co.,Ltd","Samsung"},
  {"B4:D5:E5","Samsung Electronics Co.,Ltd","Samsung"},
  {"B8:A0:B8","Samsung Electronics Co.,Ltd","Samsung"},
  {"B8:BB:AF","Samsung Electronics Co.,Ltd","Samsung"},
  {"BC:32:B2","Samsung Electronics Co.,Ltd","Samsung"},
  {"BC:45:5B","Samsung Electronics Co.,Ltd","Samsung"},
  {"BC:79:AD","Samsung Electronics Co.,Ltd","Samsung"},
  {"BC:7A:BF","Samsung Electronics Co.,Ltd","Samsung"},
  {"C0:3D:03","Samsung Electronics Co.,Ltd","Samsung"},
  {"C0:48:E6","Samsung Electronics Co.,Ltd","Samsung"},
  {"C0:65:99","Samsung Electronics Co.,Ltd","Samsung"},
  {"C0:87:EB","Samsung Electronics Co.,Ltd","Samsung"},
  {"C0:D5:E2","Samsung Electronics Co.,Ltd","Samsung"},
  {"C4:18:E9","Samsung Electronics Co.,Ltd","Samsung"},
  {"C4:1C:07","Samsung Electronics Co.,Ltd","Samsung"},
  {"C4:57:6E","Samsung Electronics Co.,Ltd","Samsung"},
  {"C4:77:64","Samsung Electronics Co.,Ltd","Samsung"},
  {"C4:7D:9F","Samsung Electronics Co.,Ltd","Samsung"},
  {"C4:EF:3D","Samsung Electronics Co.,Ltd","Samsung"},
  {"C8:12:0B","Samsung Electronics Co.,Ltd","Samsung"},
  {"C8:D7:B0","Samsung Electronics Co.,Ltd","Samsung"},
  {"CC:6E:A4","Samsung Electronics Co.,Ltd","Samsung"},
  {"CC:B1:1A","Samsung Electronics Co.,Ltd","Samsung"},
  {"D0:03:DF","Samsung Electronics Co.,Ltd","Samsung"},
  {"D0:1B:49","Samsung Electronics Co.,Ltd","Samsung"},
  {"D0:31:69","Samsung Electronics Co.,Ltd","Samsung"},
  {"D0:59:E4","Samsung Electronics Co.,Ltd","Samsung"},
  {"D0:87:E2","Samsung Electronics Co.,Ltd","Samsung"},
  {"D0:D0:03","Samsung Electronics Co.,Ltd","Samsung"},
  {"D4:7A:E2","Samsung Electronics Co.,Ltd","Samsung"},
  {"D8:68:A0","Samsung Electronics Co.,Ltd","Samsung"},
  {"D8:71:54","Samsung Electronics Co.,Ltd","Samsung"},
  {"D8:E0:E1","Samsung Electronics Co.,Ltd","Samsung"},
  {"DC:CC:E6","Samsung Electronics Co.,Ltd","Samsung"},
  {"DC:CF:96","Samsung Electronics Co.,Ltd","Samsung"},
  {"E0:AA:96","Samsung Electronics Co.,Ltd","Samsung"},
  {"E4:32:CB","Samsung Electronics Co.,Ltd","Samsung"},
  {"E4:7C:F9","Samsung Electronics Co.,Ltd","Samsung"},
  {"E4:B0:21","Samsung Electronics Co.,Ltd","Samsung"},
  {"E4:F8:EF","Samsung Electronics Co.,Ltd","Samsung"},
  {"E4:FA:ED","Samsung Electronics Co.,Ltd","Samsung"},
  {"E8:11:32","Samsung Electronics Co.,Ltd","Samsung"},
  {"E8:54:97","Samsung Electronics Co.,Ltd","Samsung"},
  {"E8:B4:C8","Samsung Electronics Co.,Ltd","Samsung"},
  {"F0:08:F1","Samsung Electronics Co.,Ltd","Samsung"},
  {"F0:5A:09","Samsung Electronics Co.,Ltd","Samsung"},
  {"F0:5B:7B","Samsung Electronics Co.,Ltd","Samsung"},
  {"F0:65:AE","Samsung Electronics Co.,Ltd","Samsung"},
  {"F0:6B:CA","Samsung Electronics Co.,Ltd","Samsung"},
  {"F0:E7:7E","Samsung Electronics Co.,Ltd","Samsung"},
  {"F4:2B:8C","Samsung Electronics Co.,Ltd","Samsung"},
  {"F4:D9:FB","Samsung Electronics Co.,Ltd","Samsung"},
  {"F4:FE:FB","Samsung Electronics Co.,Ltd","Samsung"},
  {"F8:3F:51","Samsung Electronics Co.,Ltd","Samsung"},
  {"F8:D0:BD","Samsung Electronics Co.,Ltd","Samsung"},
  {"FC:03:9F","Samsung Electronics Co.,Ltd","Samsung"},
  {"FC:8F:90","Samsung Electronics Co.,Ltd","Samsung"},
  {"FC:93:6B","Samsung Electronics Co.,Ltd","Samsung"},

  // Samsung Electronics.,LTD (2 OUI)
  {"8C:B0:E9","Samsung Electronics.,LTD","Samsung Electronics.,LTD"},
  {"C8:41:8A","Samsung Electronics.,LTD","Samsung Electronics.,LTD"},

  // Samsung Semiconductor Inc.
  {"74:5F:00","Samsung Semiconductor Inc.","Samsung"},

  // Samsung Thales
  {"00:0D:E5","Samsung Thales","Samsung Thales"},

  // Xiaomi Communications Co Ltd (32 OUI)
  {"00:EC:0A","Xiaomi Communications Co Ltd","Xiaomi"},
  {"08:1C:6E","Xiaomi Communaications Co Ltd","Xiaomi"},
  {"20:47:DA","Xiaomi Communications Co Ltd","Xiaomi"},
  {"20:A6:0C","Xiaomi Communications Co Ltd","Xiaomi"},
  {"24:11:45","Xiaomi Communications Co Ltd","Xiaomi"},
  {"28:E3:1F","Xiaomi Communications Co Ltd","Xiaomi"},
  {"38:C6:BD","Xiaomi Communications Co Ltd","Xiaomi"},
  {"38:E6:0A","Xiaomi Communications Co Ltd","Xiaomi"},
  {"4C:49:E3","Xiaomi Communications Co Ltd","Xiaomi"},
  {"4C:63:71","Xiaomi Communications Co Ltd","Xiaomi"},
  {"4C:F2:02","Xiaomi Communications Co Ltd","Xiaomi"},
  {"6C:48:3F","Xiaomi Communications Co Ltd","Xiaomi"},
  {"6C:F7:84","Xiaomi Communications Co Ltd","Xiaomi"},
  {"70:BB:E9","Xiaomi Communications Co Ltd","Xiaomi"},
  {"7C:A4:49","Xiaomi Communications Co Ltd","Xiaomi"},
  {"80:35:C1","Xiaomi Communications Co Ltd","Xiaomi"},
  {"88:46:04","Xiaomi Communications Co Ltd","Xiaomi"},
  {"A4:45:19","Xiaomi Communications Co Ltd","Xiaomi"},
  {"A4:55:90","Xiaomi Communications Co Ltd","Xiaomi"},
  {"B0:9C:63","Xiaomi Communications Co Ltd","Xiaomi"},
  {"B8:EA:98","Xiaomi Communications Co Ltd","Xiaomi"},
  {"BC:6A:D1","Xiaomi Communications Co Ltd","Xiaomi"},
  {"CC:EB:5E","Xiaomi Communications Co Ltd","Xiaomi"},
  {"D0:9C:7A","Xiaomi Communications Co Ltd","Xiaomi"},
  {"D8:B0:53","Xiaomi Communications Co Ltd","Xiaomi"},
  {"DC:6A:E7","Xiaomi Communications Co Ltd","Xiaomi"},
  {"E8:98:47","Xiaomi Communications Co Ltd","Xiaomi"},
  {"EC:30:B3","Xiaomi Communications Co Ltd","Xiaomi"},
  {"F4:1A:9C","Xiaomi Communications Co Ltd","Xiaomi"},
  {"F4:30:8B","Xiaomi Communications Co Ltd","Xiaomi"},
  {"F8:AB:82","Xiaomi Communications Co Ltd","Xiaomi"},
  {"FC:19:99","Xiaomi Communications Co Ltd","Xiaomi"},
};

// Prüfe ob MAC-Adresse randomisiert ist (für Anzeige)
static bool isMacRandomized(const String& mac) {
  if (mac.length() < 2) return false;
  
  // Parse erstes Byte der MAC (erste 2 Zeichen)
  int firstByte = 0;
  if (mac.charAt(0) >= '0' && mac.charAt(0) <= '9') {
    firstByte = (mac.charAt(0) - '0') << 4;
  } else if (mac.charAt(0) >= 'A' && mac.charAt(0) <= 'F') {
    firstByte = (mac.charAt(0) - 'A' + 10) << 4;
  } else if (mac.charAt(0) >= 'a' && mac.charAt(0) <= 'f') {
    firstByte = (mac.charAt(0) - 'a' + 10) << 4;
  }
  
  if (mac.charAt(1) >= '0' && mac.charAt(1) <= '9') {
    firstByte |= (mac.charAt(1) - '0');
  } else if (mac.charAt(1) >= 'A' && mac.charAt(1) <= 'F') {
    firstByte |= (mac.charAt(1) - 'A' + 10);
  } else if (mac.charAt(1) >= 'a' && mac.charAt(1) <= 'f') {
    firstByte |= (mac.charAt(1) - 'a' + 10);
  }
  
  // Zweites Bit (Bit 1) prüfen - wenn gesetzt, ist es randomisiert
  return (firstByte & 0x02) != 0;
}

// Konvertiere MAC-Adresse OUI (erste 3 Bytes) zu Herstellernamen
static String lookupMacOui(const String& mac) {
  if (mac.length() < 8) return "";  // Zu kurz für OUI
  
  // Prüfe ob MAC randomisiert ist - dann kann OUI-Lookup nicht funktionieren
  if (isMacRandomized(mac)) {
    return "";  // Randomisierte MAC - OUI-Lookup nicht möglich
  }
  
  // Extrahiere OUI (erste 3 Bytes: XX:XX:XX)
  String oui = mac.substring(0, 8);  // "XX:XX:XX"
  oui.toUpperCase();
  
  // FIX: Binary Search statt linearer Suche (O(log n) statt O(n))
  // Sortierter Index wird beim ersten Aufruf erstellt
  static const OuiEntry** sortedIndex = nullptr;
  static size_t ouiCount = sizeof(kOuiMap)/sizeof(kOuiMap[0]);
  
  if (sortedIndex == nullptr) {
    // Sortierten Index erstellen (einmalig beim ersten Aufruf)
    sortedIndex = (const OuiEntry**)malloc(ouiCount * sizeof(OuiEntry*));
    if (!sortedIndex) {
      // Fallback: lineare Suche wenn kein Speicher
      for (size_t i = 0; i < ouiCount; ++i) {
        if (oui == String(kOuiMap[i].oui)) return String(kOuiMap[i].display);
      }
      return "";
    }
    for (size_t i = 0; i < ouiCount; ++i) sortedIndex[i] = &kOuiMap[i];
    // Sortiere nach OUI-String (strcmp)
    qsort(sortedIndex, ouiCount, sizeof(OuiEntry*), [](const void* a, const void* b) -> int {
      return strcmp((*(const OuiEntry**)a)->oui, (*(const OuiEntry**)b)->oui);
    });
  }
  
  // Binary Search
  size_t lo = 0, hi = ouiCount;
  while (lo < hi) {
    size_t mid = lo + (hi - lo) / 2;
    int cmp = oui.compareTo(String(sortedIndex[mid]->oui));
    if (cmp == 0) return String(sortedIndex[mid]->display);
    if (cmp < 0) hi = mid;
    else lo = mid + 1;
  }
  
  return "";  // Nicht gefunden
}

// Prüfe ob String eine MAC-Adresse ist und übersetze sie
static String translateMacAddressIfNeeded(const String& label) {
  // Prüfe ob Label eine MAC-Adresse ist (Format: XX:XX:XX:XX:XX:XX, 17 Zeichen)
  // Auch prüfen ob es mit "BLE" beginnt oder andere Formate hat
  String testLabel = label;
  testLabel.trim();
  
  // Entferne "BLE " Präfix falls vorhanden
  if (testLabel.startsWith("BLE ")) {
    testLabel = testLabel.substring(4);
  }
  
  // Prüfe ob es eine MAC-Adresse ist (17 Zeichen mit Doppelpunkten)
  if (testLabel.length() == 17 && testLabel.indexOf(':') >= 0) {
    String mac = toUpperMac(testLabel);
    
    // Prüfe ob MAC randomisiert ist
    bool isRandom = isMacRandomized(mac);
    
    // Versuche Probe Request Match
    String probeRequestType = findProbeRequestMatch(mac);
    if (probeRequestType.length() > 0) {
      // Probe Request Match gefunden
      return probeRequestType;
    }
    
    // Versuche OUI-Lookup (nur wenn nicht randomisiert)
    String manufacturer = lookupMacOui(mac);
    if (manufacturer.length() > 0) {
      // Hersteller gefunden - zeige Hersteller + vollständige MAC-Adresse
      return manufacturer + " " + mac;
    }
    
    // Kein Hersteller gefunden
    if (isRandom) {
      // Randomisierte MAC - markiere als "Random MAC"
      return "RandomMAC " + mac;
    }

    // Normale MAC, aber kein Hersteller gefunden:
    // Für Übersichtlichkeit immer die VOLLSTÄNDIGE MAC anzeigen (nicht nur Suffix).
    // (Diese Zeilen werden im Display zusätzlich in hellgrau dargestellt.)
    if (mac.length() == 17) return mac;
    return "Unknown";
  }
  return label;  // Keine MAC-Adresse oder nicht gefunden - unverändert zurückgeben
}

// Entferne die MAC aus einem Anzeigenamen, wenn wir die MAC separat darstellen.
// Beispiel: "Apple AA:BB:CC:DD:EE:FF" -> "Apple"
static String stripMacFromDisplayName(String name, const String& macStr) {
  if (macStr.length() != 17 || macStr.indexOf(':') < 0) return name;

  String nameUpper = name;
  nameUpper.toUpperCase();
  String macUpper = macStr;
  macUpper.toUpperCase();

  int idx = nameUpper.indexOf(macUpper);
  if (idx < 0) return name;

  name.remove(idx, macStr.length());
  name.trim();

  // Trailing Separatoren entfernen (z.B. "Apple " / "Apple -" / "Apple |")
  while (name.length() > 0) {
    char c = name.charAt(name.length() - 1);
    if (c == ' ' || c == '-' || c == '|' || c == ',' || c == ':') {
      name.remove(name.length() - 1);
      continue;
    }
    break;
  }
  name.trim();

  // Doppelte Spaces reduzieren
  while (name.indexOf("  ") >= 0) name.replace("  ", " ");

  return name;
}

// ---- Brand-Keyword-Mapping ----
struct BrandEntry { const char* keyword; const char* display; bool suppress; };
static const BrandEntry kBrandMap[] = {
  {"sennheiser","Sennheiser",false},
  {"soundcore","Anker Soundcore",true},
  // Weitere Einträge hier...
};

static bool lookupBrand(const String& label, String &displayOut, bool &suppressOut) {
  String lower = label;
  lower.toLowerCase();
  for (size_t i = 0; i < sizeof(kBrandMap)/sizeof(kBrandMap[0]); ++i) {
    if (lower.indexOf(kBrandMap[i].keyword) >= 0) {
      displayOut = String(kBrandMap[i].display);
      suppressOut = kBrandMap[i].suppress;
      return true;
    }
  }
  return false;
}

// ---- Service UUID → Gerätetyp Mapping ----
struct ServiceUuidEntry { const char* uuid; const char* deviceType; };
static const ServiceUuidEntry kServiceUuidMap[] = {
  // Spezielle Beacon-Formate (höchste Priorität)
  {"fe95","Xiaomi"},  // Xiaomi MiBeacon
  {"feaa","Eddystone"},  // Google Eddystone Beacon
  {"fe9f","iBeacon"},  // Apple iBeacon
  
  // Wichtige Geräte-Services
  {"1812","HID"},  // Human Interface Device (Tastatur, Maus)
  {"1816","Fahrrad"},  // Cycling Power/Speed
  {"1814","Fitness"},  // Running Speed
  {"1810","Blutdruck"},  // Blood Pressure
  {"180d","Herzfreq"},  // Heart Rate Monitor
  {"1809","Fiebertherm"},  // Health Thermometer
  {"180f","Batterie"},  // Battery Service
  {"1808","Glukose"},  // Glucose Monitor
  {"1818","Glukose2"},  // Glucose (alternative)
  {"181a","Umweltsensor"},  // Environmental Sensing
  {"181b","Körperfett"},  // Body Composition
  {"181d","Waage"},  // Weight Scale
  {"180a","Geräteinfo"},  // Device Information
  {"1811","Benachrichtigung"},  // Alert Notification
  {"180e","Telefon Alert"},  // Phone Alert Status
  
  // Generische Services (niedrige Priorität)
  {"1800","BLE Access"},  // Generic Access
  {"1801","BLE Attribute"},  // Generic Attribute
  {"1802","Alert"},  // Immediate Alert
  {"1803","Link Loss"},  // Link Loss
  
  {nullptr, nullptr}  // End-Marker
};

// ---- Gerätenamen-Pattern Matching ----
static String enhanceDeviceName(const String& name) {
  String lower = name;
  lower.toLowerCase();
  
  // Erkenne häufige Gerätenamen-Patterns
  // WICHTIG: Modelle/Varianten NICHT wegkürzen (z.B. "Galaxy Buds2", "Galaxy S23", "Pixel 8").
  // Stattdessen nur Hersteller ergänzen, wenn er fehlt.
  if (lower.indexOf("galaxy") >= 0 && lower.indexOf("samsung") < 0) {
    return "Samsung " + name;
  }
  if (lower.indexOf("pixel") >= 0 && lower.indexOf("google") < 0) {
    return "Google " + name;
  }
  // Earbuds/Headphones: Hersteller ergänzen, wenn der Name typisch ist
  if (lower.indexOf("galaxy buds") >= 0 && lower.indexOf("samsung") < 0) {
    return "Samsung " + name;
  }
  if (lower.indexOf("mi true wireless") >= 0 && lower.indexOf("xiaomi") < 0) {
    return "Xiaomi " + name;
  }
  if (lower.indexOf("wh-1000") >= 0 || lower.indexOf("wf-1000") >= 0) {
    // Sony WH/WF Serie (Name ist bereits informativ)
    return name;
  }
  if (lower.indexOf("mi band") >= 0 || lower.indexOf("xiaomi") >= 0) {
    return "Xiaomi " + name;
  }
  if (lower.indexOf("fitbit") >= 0) {
    return "Fitbit";
  }
  if (lower.indexOf("garmin") >= 0) {
    return "Garmin";
  }
  if (lower.indexOf("tile") >= 0) {
    return "Tile Tracker";
  }
  if (lower.indexOf("echo") >= 0 || lower.indexOf("alexa") >= 0) {
    return "Amazon Echo";
  }
  if (lower.indexOf("hue") >= 0) {
    return "Philips Hue";
  }
  
  return name;  // Unverändert zurückgeben
}

// ---- WiFi-Hotspot-Korrelation: Finde WiFi-Namen zu BLE-MAC ----
static String findMatchingWifiName(const String& bleMac) {
  // Korreliere BLE-MAC mit WiFi-Hotspot-Namen
  // Viele Smartphones haben ähnliche/identische MAC-Adressen für BLE und WiFi-Hotspot
  for(auto it = gActiveDevices.begin(); it != gActiveDevices.end(); ++it){
    if(it->second.kind == "WiFi") {
      // WiFi-BSSID hat Format "XX:XX:XX:XX:XX:XX"
      String wifiBssid = it->first;
      if(wifiBssid.startsWith("WIFI:")) {
        wifiBssid = wifiBssid.substring(5);  // Entferne "WIFI:" Präfix
      }
      
      // Prüfe ob erste 3 Bytes (OUI) übereinstimmen oder ähnlich sind
      if(bleMac.length() >= 8 && wifiBssid.length() >= 8) {
        String bleOui = bleMac.substring(0, 8);  // "XX:XX:XX"
        String wifiOui = wifiBssid.substring(0, 8);
        
        // Wenn OUI übereinstimmt, könnte es das gleiche Gerät sein
        if(bleOui == wifiOui) {
          String ssid = it->second.name;
          if(ssid.length() > 0 && ssid != "Unknown") {
            // Hotspot-Name gefunden - kann als Hinweis dienen
            return ssid;
          }
        }
      }
    }
  }
  return "";
}

// ---- Service UUID und Service Data Parsing ----
static String extractServiceInfo(const NimBLEAdvertisedDevice* adv) {
  // Versuche ALLE Service UUIDs zu extrahieren (nicht nur die erste)
  // NimBLE bietet getServiceUUIDCount() und getServiceUUID(index)
  
  if(!adv->haveServiceUUID()) {
    return "";
  }
  
  // Durchlaufe alle Service UUIDs und finde die wichtigste (höchste Priorität)
  uint8_t serviceCount = adv->getServiceUUIDCount();
  if(serviceCount == 0) {
    return "";
  }
  
  String bestServiceType = "";
  int bestPriority = -1;  // Niedrigere Zahl = höhere Priorität im Array
  
  for(uint8_t i = 0; i < serviceCount; i++) {
    NimBLEUUID serviceUuid = adv->getServiceUUID(i);
    std::string uuidStd = serviceUuid.toString();
    String uuidStr = String(uuidStd.c_str());
    uuidStr.toLowerCase();
    
    // Normalisiere UUID-String: Entferne Standard-Präfixe und Trennzeichen
    uuidStr.replace("-", "");
    String shortUuid = uuidStr;
    
    // Entferne Standard-Bluetooth-SIG Präfixe
    if(uuidStr.indexOf("0000") == 0 && uuidStr.length() > 8) {
      // Kurze UUID im Format "0000XXXX-0000-1000-8000-00805f9b34fb"
      // Extrahiere nur die relevanten 4 Zeichen
      shortUuid = uuidStr.substring(4, 8);
    }
    
    // Prüfe bekannte Service UUIDs (durchlaufe in Reihenfolge = Priorität)
    for(size_t j = 0; kServiceUuidMap[j].uuid != nullptr; j++) {
      if(uuidStr.indexOf(kServiceUuidMap[j].uuid) >= 0 || shortUuid.indexOf(kServiceUuidMap[j].uuid) >= 0) {
        // Service gefunden - prüfe ob es wichtiger ist als bisheriger Beste
        // Niedrigere Index = höhere Priorität (Beacon-Formate zuerst, dann wichtige Services)
        if(bestPriority == -1 || j < (size_t)bestPriority) {
          bestServiceType = String(kServiceUuidMap[j].deviceType);
          bestPriority = j;
        }
        break;  // Service gefunden, weiter zum nächsten Service UUID
      }
    }
  }
  
  return bestServiceType;
}

// ---- Service Data Parsing für bekannte Beacon-Formate ----
static String parseServiceData(const NimBLEAdvertisedDevice* adv) {
  // Prüfe ob Service Data vorhanden ist
  if(!adv->haveServiceData()) {
    return "";
  }
  
  String result = "";
  
  // 1. Xiaomi MiBeacon (UUID FE95)
  static const NimBLEUUID xiaomiUUID("FE95");
  std::string xiaomiData = adv->getServiceData(xiaomiUUID);
  if(xiaomiData.length() >= 5) {
    // Xiaomi MiBeacon Format: Frame Control (2 bytes) + Device Type (1 byte) + ...
    uint8_t frameCtrl = (uint8_t)xiaomiData[0] | ((uint8_t)xiaomiData[1] << 8);
    uint8_t deviceType = (uint8_t)xiaomiData[2];
    
    // Prüfe bekannte Xiaomi Device Types
    if(deviceType == 0x01) {
      result = "Xiaomi Sensor";
    } else if(deviceType == 0x06) {
      result = "Xiaomi Motion";
    } else if(deviceType == 0x07) {
      result = "Xiaomi Door";
    } else if(deviceType == 0x08) {
      result = "Xiaomi Temp";
    } else if(deviceType == 0x0A) {
      result = "Xiaomi Button";
    } else {
      result = "Xiaomi Device";
    }
    
    // Zusätzliche Info: Battery Level falls vorhanden
    if(xiaomiData.length() >= 12) {
      uint8_t battery = (uint8_t)xiaomiData[11];
      if(battery <= 100) {
        result += " (" + String(battery) + "%)";
      }
    }
    
    if(result.length() > 0) return result;
  }
  
  // 2. Eddystone Beacon (UUID FEAA)
  static const NimBLEUUID eddystoneUUID("FEAA");
  std::string eddystoneData = adv->getServiceData(eddystoneUUID);
  if(eddystoneData.length() >= 2) {
    uint8_t frameType = (uint8_t)eddystoneData[0];
    
    if(frameType == 0x00) {  // UID Frame
      result = "Eddystone UID";
    } else if(frameType == 0x10) {  // URL Frame
      result = "Eddystone URL";
    } else if(frameType == 0x20) {  // TLM Frame (Telemetry)
      result = "Eddystone TLM";
      // Extrahiere Battery Voltage falls vorhanden
      if(eddystoneData.length() >= 4) {
        uint16_t voltage = ((uint8_t)eddystoneData[2] << 8) | (uint8_t)eddystoneData[3];
        result += " (" + String(voltage) + "mV)";
      }
    } else if(frameType == 0x30) {  // EID Frame
      result = "Eddystone EID";
    } else {
      result = "Eddystone";
    }
    
    if(result.length() > 0) return result;
  }
  
  // 3. iBeacon (kann auch Service Data haben, aber meist Manufacturer Data)
  // iBeacon wird hauptsächlich über Manufacturer Data erkannt, aber prüfen wir trotzdem
  
  // 4. Generische Service Data - versuche UUID zu identifizieren
  // NimBLE kann mehrere Service Data Einträge haben
  // Wir durchsuchen nach bekannten UUIDs
  
  // Prüfe ob es andere bekannte Service Data gibt
  // (kann später erweitert werden für weitere Formate)
  
  return result;
}

// ---- Apple iBeacon detection (Manufacturer Data) ----
// iBeacon Prefix: FF 4C 00 02 15
static bool payloadHasAppleIBeacon(const NimBLEAdvertisedDevice* adv) {
  std::vector<uint8_t> payload = adv->getPayload();
  const uint8_t* data = payload.data();
  size_t len = payload.size();
  if (len < 6) return false;

  for (size_t i = 0; i + 4 < len; ++i) {
    if (data[i] != 0xFF) continue;  // Manufacturer Data marker (raw payload)
    // Apple Company ID (0x004C) + iBeacon type (0x02) + len (0x15)
    if (data[i + 1] == 0x4C && data[i + 2] == 0x00 && data[i + 3] == 0x02 && data[i + 4] == 0x15) {
      return true;
    }
  }
  return false;
}

// ---- Android Detection (Fast Pair / Nearby / Exposure) ----
// Ziel: Android-Geräte auch bei randomisierten BLE-Adressen besser erkennen.
// WICHTIG: 0xFE2C ist ambivalent (Google Fast Pair vs Apple Continuity Service Data).
// Apple Continuity erkennt man an den Folgebytes 0x4C 0x00 (Apple Company ID) direkt nach FE2C.
static bool payloadHas16BitUuidList(const std::vector<uint8_t>& payload, uint16_t uuid) {
  // AD Types: 0x02 / 0x03 = (incomplete/complete) list of 16-bit Service UUIDs
  for (size_t i = 0; i + 2 < payload.size();) {
    uint8_t len = payload[i];
    if (len == 0) break;
    size_t end = i + 1 + len;
    if (end >= payload.size() + 1) break;
    uint8_t type = payload[i + 1];
    if (type == 0x02 || type == 0x03) {
      // UUIDs are little-endian pairs
      for (size_t j = i + 2; j + 1 < end; j += 2) {
        uint16_t u = (uint16_t)payload[j] | ((uint16_t)payload[j + 1] << 8);
        if (u == uuid) return true;
      }
    }
    i = end;
  }
  return false;
}

static bool payloadHasServiceData16(const std::vector<uint8_t>& payload, uint16_t uuid, size_t* dataStartOut = nullptr, size_t* dataLenOut = nullptr) {
  // AD Type 0x16 = Service Data - 16-bit UUID
  for (size_t i = 0; i + 2 < payload.size();) {
    uint8_t len = payload[i];
    if (len == 0) break;
    size_t end = i + 1 + len;
    if (end >= payload.size() + 1) break;
    uint8_t type = payload[i + 1];
    if (type == 0x16 && (i + 4) < payload.size()) {
      // UUID little-endian at i+2 / i+3
      uint16_t u = (uint16_t)payload[i + 2] | ((uint16_t)payload[i + 3] << 8);
      if (u == uuid) {
        size_t dataStart = i + 4;
        size_t dataLen = (end > dataStart) ? (end - dataStart) : 0;
        if (dataStartOut) *dataStartOut = dataStart;
        if (dataLenOut) *dataLenOut = dataLen;
        return true;
      }
    }
    i = end;
  }
  return false;
}

static String detectAndroidLabel(const NimBLEAdvertisedDevice* adv, uint16_t companyId, const String& ouiManufacturer, const String& mac, const String& gapName) {
  // Apple zuerst ausschließen (CompanyID 0x004C und Continuity-Payloads werden sonst fälschlich "Android" wegen FE2C).
  if (companyId == 0x004C || ouiManufacturer == "Apple") {
    return "";
  }

  std::vector<uint8_t> payload = adv->getPayload();
  String gapLower = gapName;
  gapLower.toLowerCase();
  String ouiLower = ouiManufacturer;
  ouiLower.toLowerCase();

  // 1) Google Fast Pair: FE2C Service Data, aber NICHT Apple Continuity (4C 00 direkt nach FE2C)
  size_t sdStart = 0, sdLen = 0;
  if (payloadHasServiceData16(payload, 0xFE2C, &sdStart, &sdLen)) {
    bool isAppleContinuity = false;
    // Apple Continuity: direkt nach FE2C folgen 0x4C 0x00
    if (sdLen >= 2 && (sdStart + 1) < payload.size()) {
      if (payload[sdStart] == 0x4C && payload[sdStart + 1] == 0x00) {
        isAppleContinuity = true;
      }
    }
    if (!isAppleContinuity) {
      // ---- Samsung Galaxy Buds via Fast Pair Model-ID (heuristisch) ----
      // Hinweis: Fast Pair hat i.d.R. eine 3-Byte Model-ID; in der Praxis reichen oft die ersten 2 Bytes
      // (Endianness kann je nach Quelle variieren, daher prüfen wir LE und BE).
      if (sdLen >= 2 && (sdStart + 1) < payload.size()) {
        uint16_t model_le = (uint16_t)payload[sdStart] | ((uint16_t)payload[sdStart + 1] << 8);
        uint16_t model_be = ((uint16_t)payload[sdStart] << 8) | (uint16_t)payload[sdStart + 1];

        bool looksSamsungBuds =
            (ouiLower == "samsung") || (gapLower.indexOf("galaxy buds") >= 0) || (gapLower.indexOf("buds") >= 0);

        if (looksSamsungBuds) {
          // Bekannte Beispiele (aus Feldbeobachtungen):
          // FE2C + 0x0F00 → Galaxy Buds Live
          // FE2C + 0x1200 → Galaxy Buds2
          auto match = [&](uint16_t v) { return (model_le == v) || (model_be == v); };
          if (match(0x0F00) || match(0x000F)) {
            return "Galaxy Buds Live";
          }
          if (match(0x1200) || match(0x0012)) {
            return "Galaxy Buds2";
          }
        }
      }

      // ---- Samsung SmartTag / SmartTag+ Detection ----
      // Samsung SmartTag: Company ID 0x0075 + Service Data oder GAP-Name
      if (companyId == 0x0075 || ouiManufacturer == "Samsung") {
        String gapLower = gapName;
        gapLower.toLowerCase();
        if (gapLower.indexOf("smarttag") >= 0 || gapLower.indexOf("smart tag") >= 0 ||
            gapLower.indexOf("galaxy tag") >= 0 || gapLower.indexOf("smartthings") >= 0) {
          return "Samsung SmartTag";
        }
        // Samsung SmartTag+ (UWB) — Service UUID 0xFD5D oder ähnliches Pattern
        std::vector<uint8_t> sTagPayload = adv->getPayload();
        for (size_t i = 0; i + 3 < sTagPayload.size(); ++i) {
          if (sTagPayload[i] == 0x16 && sTagPayload[i+1] == 0x5D && sTagPayload[i+2] == 0xFD) {
            return "Samsung SmartTag+";
          }
        }
        // Samsung SmartTag über Manufacturer Data Pattern (0x0075 + spezifische Bytes)
        for (size_t i = 0; i + 4 < sTagPayload.size(); ++i) {
          if (sTagPayload[i] == 0xFF && sTagPayload[i+1] == 0x75 && sTagPayload[i+2] == 0x00) {
            // Samsung Manufacturer Data — prüfe auf SmartTag-Charakteristika
            if (sTagPayload.size() > i + 6 && sTagPayload[i+3] == 0x01) {
              return "Samsung SmartTag";
            }
          }
        }
      }

      // ---- Car Key Fob Detection ----
      // BLE Car Keys: Digital Key Service UUIDs + Manufacturer Data
      // BMW Digital Key: Service UUID 0xFE2C oder 0xFFF5
      // Tesla: Company ID 0x0153 + BLE Phone Key
      // Mercedes: Company ID 0x007F + Digital Key
      {
        std::vector<uint8_t> carPayload = adv->getPayload();

        // 1. BMW Digital Key (Service UUID 0xFFF5 oder 0xFE2C)
        for (size_t i = 0; i + 3 < carPayload.size(); ++i) {
          if (carPayload[i] == 0x16 && carPayload[i+1] == 0xF5 && carPayload[i+2] == 0xFF) {
            return "BMW Car Key";
          }
          if (carPayload[i] == 0x16 && carPayload[i+1] == 0x2C && carPayload[i+2] == 0xFE) {
            // FE2C ist auch Google Fast Pair — nur wenn nicht Samsung/Google
            if (companyId != 0x0075 && gapName.indexOf("Galaxy") < 0) {
              // Prüfe auf BMW-spezifische Bytes
              if (carPayload.size() > i + 5 && carPayload[i+3] == 0x01 && carPayload[i+4] == 0x00) {
                return "BMW Car Key";
              }
            }
          }
        }

        // 2. Tesla Phone Key (Company ID 0x0153 + BLE)
        if (companyId == 0x0153 || ouiManufacturer == "Tesla") {
          String gapLower = gapName;
          gapLower.toLowerCase();
          if (gapLower.indexOf("tesla") >= 0 || gapLower.indexOf("model") >= 0) {
            return "Tesla Car Key";
          }
          // Tesla BLE Phone Key hat spezifisches Manufacturer Data Pattern
          for (size_t i = 0; i + 4 < carPayload.size(); ++i) {
            if (carPayload[i] == 0xFF && carPayload[i+1] == 0x53 && carPayload[i+2] == 0x01) {
              return "Tesla Car Key";
            }
          }
        }

        // 3. Mercedes Digital Key (Company ID 0x007F)
        if (companyId == 0x007F) {
          return "Mercedes Car Key";
        }

        // 4. VW/Audi Digital Key (Company ID 0x0087 = Volkswagen Group)
        if (companyId == 0x0087) {
          return "VW/Audi Car Key";
        }

        // 5. Generische Car Key Erkennung über GAP-Name
        String gapLower = gapName;
        gapLower.toLowerCase();
        if (gapLower.indexOf("car key") >= 0 || gapLower.indexOf("digital key") >= 0 ||
            gapLower.indexOf("vehicle key") >= 0 || gapLower.indexOf("carkey") >= 0) {
          return "Car Key Fob";
        }
      }

      String label = "Android Fast Pair";
      if (ouiManufacturer.length() > 0 && label.indexOf(ouiManufacturer) < 0) {
        label = ouiManufacturer + " " + label;
      }
      // Optional: MAC-Suffix als Zusatz, falls Hersteller sehr generisch ist
      if (ouiManufacturer.length() > 0 && mac.length() == 17) {
        // Vollständige MAC für bessere Unterscheidbarkeit (Kürzung passiert später display-seitig,
        // dabei bleibt die MAC komplett sichtbar).
        label += " " + mac;
      }
      return label;
    }
  }

  // 2) Nearby Connections: FE60 (UUID-Liste oder Service Data)
  if (payloadHas16BitUuidList(payload, 0xFE60) || payloadHasServiceData16(payload, 0xFE60)) {
    String label = "Android Nearby";
    if (ouiManufacturer.length() > 0 && label.indexOf(ouiManufacturer) < 0) {
      label = ouiManufacturer + " " + label;
    }
    return label;
  }

  // 3) Exposure Notification: FD6F (UUID-Liste oder Service Data)
  if (payloadHas16BitUuidList(payload, 0xFD6F) || payloadHasServiceData16(payload, 0xFD6F)) {
    String label = "Exposure";
    if (ouiManufacturer.length() > 0 && label.indexOf(ouiManufacturer) < 0) {
      label = ouiManufacturer + " " + label;
    }
    return label;
  }

  return "";
}

// ---- Deep-Packet-Signatur Erkennung für Apple AirTag ----
// Apple AirTag nutzt spezifische LTV-Struktur im Advertisement:
// Byte-Offset: 0x16 (Service-Data) + 0xFE 0x2C (Apple Continuity) + 0x4C 0x00 (Apple Company-ID)
// Extrahiere eindeutige ID für AirTag aus Payload (für Tracking über MAC-Wechsel)
// AirTags wechseln ihre MAC regelmäßig, aber der Payload enthält stabile Identifikationsmerkmale
static String extractAirTagId(const std::vector<uint8_t>& payload) {
  if(payload.size() < 10) return "";
  
  const uint8_t* data = payload.data();
  size_t len = payload.size();
  
  // Suche nach Manufacturer Data (0xFF) - AirTag / Find-My "Offline Finding"
  // WICHTIG: Apple-Manufacturer-Data (0x004C) alleine ist NICHT spezifisch genug.
  // Für AirTags ist das typische Pattern:
  //   0xFF 0x4C 0x00 0x12 0x19 ...
  // (Type=0x12, Length/Flags oft 0x19)
  // Achtung: len-1 kann bei kurzen Payloads unterlaufen (size_t) → Crash.
  for (size_t i = 0; i + 8 < len; ++i) {
    if(data[i] == 0xFF) {
      // Manufacturer Data gefunden - nutze Company ID + nächste 6 Bytes als ID
      uint16_t companyId = data[i+1] | (data[i+2] << 8);
      if(companyId == 0x004C) {
        // Apple Company ID gefunden - prüfe AirTag-typisches Offline-Finding-Pattern
        // (verhindert False Positives bei beliebigen Apple Manufacturer Payloads)
        if(i + 4 >= len) continue;
        const uint8_t appleType = data[i + 3];
        const uint8_t appleLenOrSubtype = data[i + 4];
        const bool looksLikeAirTagOfflineFinding =
            (appleType == 0x12) && (appleLenOrSubtype == 0x19 || appleLenOrSubtype == 0x02);
        if(!looksLikeAirTagOfflineFinding) {
          continue;
        }

        // AirTag gefunden - nutze nächste 6 Bytes als "ID"-Fingerabdruck
        String id = "AT:";
        id += String(companyId, HEX);
        for(int j = 0; j < 6 && (i + 3 + j) < len; j++) {
          if(data[i+3+j] < 0x10) id += "0";
          id += String(data[i+3+j], HEX);
        }
        return id;
      }
    }
  }
  
  // Alternative: Suche nach Service Data (0x16) mit Continuity
  for (size_t i = 0; i + 10 < len; ++i) {
    if(data[i] == 0x16) {
      // Prüfe auf Continuity Pattern
      if((data[i+1] == 0xFE && data[i+2] == 0x2C) || (data[i+1] == 0x2C && data[i+2] == 0xFE)) {
        // Nutze nächste 6 Bytes nach Continuity Header als ID
        String id = "AT:";
        for(int j = 0; j < 6 && (i + 5 + j) < len; j++) {
          if(data[i+5+j] < 0x10) id += "0";
          id += String(data[i+5+j], HEX);
        }
        return id;
      }
    }
  }
  
  // Fallback: Nutze Hash aus ersten 10 Bytes des Payloads
  String id = "AT:";
  size_t hashLen = (len > 10) ? 10 : len;
  for(size_t i = 0; i < hashLen; i++) {
    if(data[i] < 0x10) id += "0";
    id += String(data[i], HEX);
  }
  return id;
}

// ---- Apple Continuity Header Presence ----
// Prüft nur auf das Vorhandensein des Continuity-Headers (ohne Device-Type-Auswertung).
// Header: 0x16 0xFE 0x2C 0x4C 0x00 (oder LE-Variante)
static bool hasAppleContinuityHeader(const NimBLEAdvertisedDevice* adv) {
  std::vector<uint8_t> payload = adv->getPayload();
  if (payload.size() < 6) return false;

  const uint8_t* data = payload.data();
  size_t len = payload.size();

  for (size_t i = 0; i + 5 < len; ++i) {
    bool match1 = (data[i] == 0x16 && data[i + 1] == 0xFE && data[i + 2] == 0x2C &&
                   data[i + 3] == 0x4C && data[i + 4] == 0x00);
    bool match2 = (data[i] == 0x16 && data[i + 1] == 0x2C && data[i + 2] == 0xFE &&
                   data[i + 3] == 0x00 && data[i + 4] == 0x4C);
    if (match1 || match2) return true;
  }
  return false;
}

// ---- AirTag Log Rate-Limiting ----
// Verhindert Serial-Log-Spam durch sehr häufige AirTag-Advertisements.
// Per-MAC Rate-Limit, damit neue/fremde AirTags weiterhin sichtbar werden.
static const uint32_t AIRTAG_LOG_PER_MAC_INTERVAL_MS = 60000;  // 60s pro MAC/Event
static bool shouldLogAirTagPerMac(const String& mac, uint32_t intervalMs = AIRTAG_LOG_PER_MAC_INTERVAL_MS) {
  static std::map<String, uint32_t> lastLogMs;
  uint32_t now = millis();

  auto it = lastLogMs.find(mac);
  if (it == lastLogMs.end() || (int32_t)(now - it->second) >= (int32_t)intervalMs) {
    lastLogMs[mac] = now;

    // Memory-Schutz: Map begrenzen
    if (lastLogMs.size() > 200) {
      uint32_t oldest = UINT32_MAX;
      auto oldestIt = lastLogMs.begin();
      for (auto jt = lastLogMs.begin(); jt != lastLogMs.end(); ++jt) {
        if (jt->second < oldest) {
          oldest = jt->second;
          oldestIt = jt;
        }
      }
      lastLogMs.erase(oldestIt);
    }
    return true;
  }
  return false;
}

static bool isAirTag(const NimBLEAdvertisedDevice* adv) {
  // Hole rohe Payload-Daten (getPayload() gibt std::vector<unsigned char> zurück)
  std::vector<uint8_t> payload = adv->getPayload();
  
  // Prüfe auch sehr kurze Payloads (AirTags können manchmal kurze Advertisements senden)
  if(payload.size() < 4) {
    return false;  // Zu kurz für irgendwelche Signatur
  }
  
  // Für kurze Payloads (4-5 bytes): Prüfe nur auf Apple Company ID
  // WICHTIG: toString() liefert i.d.R. ein temporäres std::string.
  // String(temporary.c_str()) kann Use-after-free/Heap-Corruption erzeugen.
  std::string macStd = adv->getAddress().toString();
  String mac = String(macStd.c_str());
  // Für BLE ist der Adress-Typ (public/random) entscheidend.
  // NimBLE liefert das zuverlässig; nicht aus dem String herleiten.
  // 0 = public, !=0 = random (NimBLE-Arduino)
  const bool isRandomMac = (adv->getAddressType() != 0);
  // OUI/Hersteller-Infos sind nur bei PUBLIC Adressen sinnvoll
  const bool isAppleMac = (!isRandomMac && mac.length() >= 8 && lookupMacOui(mac) == "Apple");
  
  if(payload.size() < 6) {
    // Logge ALLE kurze Payloads für Debugging (besonders wichtig für AirTag-Erkennung)
    // AirTags können kurze Advertisements senden, daher müssen wir alle loggen
    // Verwende pro-MAC Rate-Limiting um Spam zu vermeiden
    static std::map<String, uint32_t> lastShortPayloadLogPerMac;
    uint32_t now = millis();
    auto logIt = lastShortPayloadLogPerMac.find(mac);
    bool shouldLog = false;
    
    if(logIt == lastShortPayloadLogPerMac.end()) {
      // Erste Log-Meldung für diese MAC
      shouldLog = true;
      lastShortPayloadLogPerMac[mac] = now;
    } else if((int32_t)(now - logIt->second) >= 5000) {
      // Mindestens 5 Sekunden seit letztem Log für diese MAC
      shouldLog = true;
      logIt->second = now;
    }
    
    if(shouldLog) {
      String payloadHex = "";
      for(size_t j = 0; j < payload.size() && j < 10; j++) {
        if(payload[j] < 0x10) payloadHex += "0";
        payloadHex += String(payload[j], HEX) + " ";
      }
      
      // Prüfe ob Manufacturer Data mit Apple Company ID vorhanden ist
      bool hasAppleCompanyId = false;
      // Achtung: payload.size()-2 kann bei kurzen Payloads unterlaufen (size_t) → Crash.
      for (size_t i = 0; i + 2 < payload.size(); ++i) {
        if(payload[i] == 0xFF) {
          uint16_t companyId = payload[i+1] | (payload[i+2] << 8);
          if(companyId == 0x004C) {
            hasAppleCompanyId = true;
            break;
          }
        }
      }
      
      // Nur loggen, wenn es überhaupt nach Apple aussieht, und dann mit starkem Rate-Limit
      if (hasAppleCompanyId && shouldLogAirTagPerMac(mac, 60000)) {
        addLogLine("AIRTAG: Kurzes Payload (" + String(payload.size()) + " bytes) MAC=" + mac +
                   " Payload: " + payloadHex +
                   (isAppleMac ? " [Apple MAC]" : "") +
                   (isRandomMac ? " [Random MAC]" : "") +
                   " [Apple CompanyID]");
      }
    }
    
    // Kurze Payloads sind zu unspezifisch → keine AirTag-Erkennung hier
    for (size_t i = 0; i + 2 < payload.size(); ++i) {
      if(payload[i] == 0xFF) {
        // Manufacturer Data gefunden
        uint16_t companyId = payload[i+1] | (payload[i+2] << 8);
        if(companyId == 0x004C) {
          // Apple Company ID gefunden - könnte AirTag sein, aber unsicher
          // Logge für Debugging
          if (shouldLogAirTagPerMac(mac, 60000)) {
            String payloadHex = "";
            for(size_t j = 0; j < payload.size() && j < 10; j++) {
              if(payload[j] < 0x10) payloadHex += "0";
              payloadHex += String(payload[j], HEX) + " ";
            }
            addLogLine("AIRTAG: Kurzes Payload (" + String(payload.size()) + " bytes) mit Apple CompanyID: " + payloadHex);
          }
          // Zu unsicher für definitive Erkennung - return false
        }
      }
    }
    return false;  // Zu kurz für sichere AirTag-Signatur
  }
  
  // Durchsuche Payload nach AirTag-Signatur
  // 1) AirTag / Find-My Offline Finding (Manufacturer Data):
  //    0xFF 0x4C 0x00 0x12 0x19 ...
  // 2) Optional: Apple Continuity Header (weniger spezifisch, nur als Fallback):
  //    0x16 0xFE 0x2C 0x4C 0x00 <deviceType> ...
  const uint8_t* data = payload.data();
  size_t len = payload.size();
  
  // Debug: Logge Payload-Hex für AirTag-Erkennung (nur bei Apple-Geräten oder randomisierten MACs)
  // (mac, isAppleMac, isRandomMac wurden bereits oben definiert)
  
  // Logge auch randomisierte MACs (AirTags verwenden oft randomisierte MACs)
  static uint32_t lastPayloadLog = 0;
  uint32_t now = millis();
  // Stark reduzieren: Debug nur selten (global) und zusätzlich per-MAC
  bool shouldLogPayload = (isAppleMac || isRandomMac) && (int32_t)(now - lastPayloadLog) >= 30000 && shouldLogAirTagPerMac(mac, 60000);
  
  if(shouldLogPayload) {
    String payloadHex = "";
    // Zeige vollständige Payload (oder mindestens 60 Bytes für bessere Analyse)
    size_t maxBytes = (len > 60) ? 60 : len;
    for(size_t i = 0; i < maxBytes; i++) {
      if(data[i] < 0x10) payloadHex += "0";
      payloadHex += String(data[i], HEX);
      payloadHex += " ";
    }
    if(len > maxBytes) payloadHex += "...";
    
    // Prüfe auf Manufacturer Data (0xFF) mit Apple Company ID
    bool hasAppleCompanyId = false;
    for (size_t i = 0; i + 2 < len; ++i) {
      if(data[i] == 0xFF) {
        uint16_t companyId = data[i+1] | (data[i+2] << 8);
        if(companyId == 0x004C) {
          hasAppleCompanyId = true;
          break;
        }
      }
    }
    
    // Nur loggen, wenn Apple CompanyID tatsächlich gefunden wurde (sonst zu viel Noise)
    if (hasAppleCompanyId) {
      addLogLine("AIRTAG DEBUG: MAC=" + mac + " Payload(" + String(len) + "): " + payloadHex +
                 (isAppleMac ? " [Apple MAC]" : "") + (isRandomMac ? " [Random MAC]" : "") +
                 " [Apple CompanyID]");
    }
    lastPayloadLog = now;
  }
  
  // 1) Primär: Offline Finding Manufacturer Data Pattern
  for(size_t i = 0; i + 4 < len; ++i) {
    if(data[i] != 0xFF) continue;
    uint16_t manuCompanyId = data[i+1] | (data[i+2] << 8);
    if(manuCompanyId != 0x004C) continue;

    const uint8_t appleType = data[i + 3];
    const uint8_t appleLenOrSubtype = data[i + 4];
    const bool looksLikeAirTagOfflineFinding =
        (appleType == 0x12) && (appleLenOrSubtype == 0x19 || appleLenOrSubtype == 0x02);
    if(looksLikeAirTagOfflineFinding) {
      if (shouldLogAirTagPerMac(mac)) {
        addLogLine("AIRTAG GEFUNDEN (OfflineFinding)! MAC=" + mac + " Offset=" + String(i));
      }
      return true;
    }
  }

  // 2) Fallback: Apple Continuity Header + "unknown" deviceType (0x00)
  // (weniger spezifisch; nur nutzen, wenn AirTag-typisches Manufacturer Pattern nicht vorhanden ist)
  for(size_t i = 0; i + 5 < len; ++i) {
    if(data[i] != 0x16) continue;
    bool match1 = (data[i+1] == 0xFE && data[i+2] == 0x2C && data[i+3] == 0x4C && data[i+4] == 0x00);
    bool match2 = (data[i+1] == 0x2C && data[i+2] == 0xFE && data[i+3] == 0x00 && data[i+4] == 0x4C);
    if(!(match1 || match2)) continue;

    uint8_t deviceType = data[i + 5];
    if(deviceType == 0x00) {
      if (shouldLogAirTagPerMac(mac)) {
        addLogLine("AIRTAG GEFUNDEN (Continuity deviceType=0x00)! MAC=" + mac + " Offset=" + String(i));
      }
      return true;
    }
  }
  
  return false;
}

// ---- Apple Continuity Device Type Detection ----
// Erkennt Apple-Geräte über Continuity-Header und Device-Typ-Byte
// Continuity-Header: 0x16 0xFE 0x2C 0x4C 0x00
// Device-Typ-Byte folgt nach dem Header
static String detectAppleDeviceType(const NimBLEAdvertisedDevice* adv) {
  std::vector<uint8_t> payload = adv->getPayload();
  if(payload.size() < 6) {
    return "";  // Zu kurz für Continuity-Header
  }
  
  const uint8_t* data = payload.data();
  size_t len = payload.size();
  
  // Suche nach Continuity-Header: 0x16 0xFE 0x2C 0x4C 0x00
  for(size_t i = 0; i < len - 5; ++i) {
    // Pattern 1: Big-endian (0x16 0xFE 0x2C 0x4C 0x00)
    bool match1 = (data[i] == 0x16 && data[i+1] == 0xFE && data[i+2] == 0x2C &&
                   data[i+3] == 0x4C && data[i+4] == 0x00);
    // Pattern 2: Little-endian Variante (0x16 0x2C 0xFE 0x00 0x4C)
    bool match2 = (data[i] == 0x16 && data[i+1] == 0x2C && data[i+2] == 0xFE &&
                   data[i+3] == 0x00 && data[i+4] == 0x4C);
    
    if(match1 || match2) {
      // Continuity-Header gefunden - extrahiere Device-Typ-Byte
      // Device-Typ-Byte ist normalerweise bei Offset +5 (nach Header)
      if(i + 5 < len) {
        uint8_t deviceType = data[i + 5];
        
        // Interpretiere Device-Typ-Byte
        // Basierend auf Apple's Continuity Protocol (Apple Nearby Interaction):
        // AirPods: 0x01-0x05 (verschiedene Generationen)
        // Apple Watch: 0x06-0x0F (verschiedene Modelle/Serien)
        // iPhone/iPad/Mac: 0x10-0x1F (verschiedene Modelle)
        // AirTag: 0x20+ oder spezifisches Pattern (wird von isAirTag() erkannt)
        
        if(deviceType >= 0x01 && deviceType <= 0x05) {
          // AirPods - verschiedene Generationen
          switch(deviceType) {
            case 0x01: return "AirPods (1st gen)";
            case 0x02: return "AirPods (2nd gen)";
            case 0x03: return "AirPods Pro";
            case 0x04: return "AirPods Max";
            case 0x05: return "AirPods (3rd gen)";
            default: return "AirPods";
          }
        } else if(deviceType >= 0x06 && deviceType <= 0x0F) {
          // Apple Watch - verschiedene Modelle
          // Genauere Unterscheidung je nach Byte-Wert möglich
          // 0x06-0x09 = Apple Watch Series 1-4
          // 0x0A-0x0C = Apple Watch Series 5-7
          // 0x0D-0x0F = Apple Watch Series 8+, SE, Ultra
          if(deviceType <= 0x09) {
            return "Apple Watch (Series 1-4)";
          } else if(deviceType <= 0x0C) {
            return "Apple Watch (Series 5-7)";
          } else {
            return "Apple Watch (Series 8+)";
          }
        } else if(deviceType >= 0x10 && deviceType <= 0x1F) {
          // iPhone/iPad/Mac - kann nicht genau unterschieden werden ohne weitere Daten
          // Versuche über GAP-Name zu unterscheiden
          // getName() kann ein temporäres std::string liefern → erst zwischenspeichern
          std::string gapStd = adv->getName();
          String gapName = String(gapStd.c_str());
          String gapLower = gapName;
          gapLower.toLowerCase();
          if(gapLower.indexOf("iphone") >= 0) {
            return "iPhone";
          } else if(gapLower.indexOf("ipad") >= 0) {
            return "iPad";
          } else if(gapLower.indexOf("mac") >= 0 || gapLower.indexOf("imac") >= 0 || 
                    gapLower.indexOf("macbook") >= 0) {
            return "Mac";
          }
          return "Apple Device";
        } else if(deviceType == 0x00) {
          // Möglicherweise AirTag oder anderes Gerät
          // Lass isAirTag() das genauer prüfen
          return "";
        }
        
        // Unbekannter Device-Typ - logge für Debugging und Forschung
        static uint32_t lastUnknownTypeLog = 0;
        uint32_t now = millis();
        if((int32_t)(now - lastUnknownTypeLog) >= 10000) {
          std::string macStd = adv->getAddress().toString();
          String mac = String(macStd.c_str());
          String payloadHex = "";
          size_t logLen = (len < 20) ? len : 20;
          for(size_t j = i; j < i + logLen && j < len; j++) {
            if(data[j] < 0x10) payloadHex += "0";
            payloadHex += String(data[j], HEX) + " ";
          }
          addLogLine("APPLE CONTINUITY: Unbekannter Device-Typ 0x" + String(deviceType, HEX) + 
                     " MAC=" + mac + " Payload: " + payloadHex);
          lastUnknownTypeLog = now;
        }
      }
    }
  }
  
  return "";  // Kein Continuity-Header gefunden
}

// ---- Optimierte Wearable-Erkennung (Pattern-Matching ohne Pairing) ----
// Erkennt Fitness-Armbänder, Garmin-Uhren und Wearables via BLE + Wi-Fi
// Basierend auf spezifischen UUIDs, Company IDs und GAP-Namen
// MEMORY-OPTIMIERT: Minimiert String-Operationen um Heap-Fragmentierung zu vermeiden
static String detectWearable(const NimBLEAdvertisedDevice* adv, uint16_t companyId, const String& gapName) {
  // Frühe Prüfung: Wenn gapName leer ist, sofort zurückkehren
  if (gapName.length() == 0) {
    // Prüfe nur auf Payload-Patterns (keine String-Operationen)
    std::vector<uint8_t> payload = adv->getPayload();
    const uint8_t* data = payload.data();
    size_t len = payload.size();
    
    // Garmin UUID Pattern (0x16 0x0B 0x53)
    for (size_t i = 0; i + 2 < len; i++) {
      if (data[i] == 0x16 && data[i+1] == 0x0B && data[i+2] == 0x53) {
        return "Garmin";
      }
    }
    return "";
  }
  
  // Begrenze gapName-Länge um Memory zu sparen (max 50 Zeichen)
  String gapNameLimited = gapName;
  if (gapNameLimited.length() > 50) {
    gapNameLimited = gapNameLimited.substring(0, 50);
  }
  
  // Erstelle lowercase-Version nur einmal und reserviere Memory
  String gapLower = gapNameLimited;
  gapLower.toLowerCase();
  gapLower.reserve(50);  // Reserviere Memory um Fragmentierung zu reduzieren
  
  std::string manuData = adv->getManufacturerData();
  std::vector<uint8_t> payload = adv->getPayload();
  const uint8_t* data = payload.data();
  size_t len = payload.size();
  
  // 1. Garmin Forerunner / Fenix Erkennung
  // Merkmal: UUID 0x0B53 (Garmin-UUID) oder GAP-Name "Forerunner"/"Fenix"
  // Pattern: 0x16 0x0B 0x53 in Payload (Service-Data mit Garmin UUID)
  if (gapLower.indexOf("forerunner") >= 0 || gapLower.indexOf("fenix") >= 0 || 
      gapLower.indexOf("garmin") >= 0) {
    // Extrahiere Modell-Name falls vorhanden
    if (gapLower.indexOf("forerunner") >= 0) {
      // Versuche Modell-Nummer zu extrahieren (z.B. "Forerunner 965")
      int spacePos = gapNameLimited.indexOf(" ");
      if (spacePos > 0 && spacePos < gapNameLimited.length() - 1 && spacePos < 30) {
        // Begrenze Modell-Länge auf 15 Zeichen
        int modelLen = gapNameLimited.length() - spacePos - 1;
        if (modelLen > 15) modelLen = 15;
        String model = gapNameLimited.substring(spacePos + 1, spacePos + 1 + modelLen);
        model.trim();
        if (model.length() > 0 && model.length() < 15) {
          String result = "Garmin Forerunner ";
          result.reserve(35);  // Reserviere Memory
          return result + model;
        }
      }
      return "Garmin Forerunner";
    } else if (gapLower.indexOf("fenix") >= 0) {
      int spacePos = gapNameLimited.indexOf(" ");
      if (spacePos > 0 && spacePos < gapNameLimited.length() - 1 && spacePos < 30) {
        int modelLen = gapNameLimited.length() - spacePos - 1;
        if (modelLen > 15) modelLen = 15;
        String model = gapNameLimited.substring(spacePos + 1, spacePos + 1 + modelLen);
        model.trim();
        if (model.length() > 0 && model.length() < 15) {
          String result = "Garmin Fenix ";
          result.reserve(30);
          return result + model;
        }
      }
      return "Garmin Fenix";
    }
    return "Garmin";
  }
  
  // Pattern-Matching für Garmin UUID 0x0B53 im Payload
  // IRQ-safe Pattern-Matching (nur 3 Byte checken)
  for (size_t i = 0; i + 2 < len; i++) {
    if (data[i] == 0x16 && data[i+1] == 0x0B && data[i+2] == 0x53) {
      return "Garmin";
    }
  }
  
  // 2. Fitbit Charge / Versa Erkennung
  // Merkmal: 0xFE2C (Apple Continuity) + GAP "Charge"/"Versa" oder "Fitbit" im Namen
  if (gapLower.indexOf("fitbit") >= 0 || gapLower.indexOf("charge") >= 0 || 
      gapLower.indexOf("versa") >= 0) {
    if (gapLower.indexOf("charge") >= 0) {
      // Extrahiere Modell (z.B. "Charge 5") - Memory-optimiert
      int chargePos = gapLower.indexOf("charge");
      if (chargePos >= 0 && chargePos + 6 < gapNameLimited.length() && chargePos < 40) {
        int restLen = gapNameLimited.length() - chargePos - 6;
        if (restLen > 10) restLen = 10;  // Max 10 Zeichen für Modell
        String rest = gapNameLimited.substring(chargePos + 6, chargePos + 6 + restLen);
        rest.trim();
        if (rest.length() > 0 && rest.length() < 10) {
          String result = "Fitbit Charge ";
          result.reserve(25);
          return result + rest;
        }
      }
      return "Fitbit Charge";
    } else if (gapLower.indexOf("versa") >= 0) {
      return "Fitbit Versa";
    }
    return "Fitbit";
  }
  
  // Prüfe auf 0xFE2C (Apple Continuity) + Fitbit-Keywords
  bool hasContinuity = false;
  for (size_t i = 0; i + 1 < len; i++) {
    if (data[i] == 0xFE && data[i+1] == 0x2C) {
      hasContinuity = true;
      break;
    }
  }
  if (hasContinuity && (gapLower.indexOf("fitbit") >= 0 || companyId == 0x02E0 || companyId == 0x00B4)) {
    return "Fitbit";
  }
  
  // 3. Apple Watch Erkennung (wird bereits von detectAppleDeviceType() erkannt)
  // Zusätzliche Prüfung: 0xFE2C + Device-Type 0x06
  if (hasContinuity) {
    // Suche nach Device-Type 0x06 nach Continuity-Header
    for (size_t i = 0; i + 5 < len; i++) {
      if (data[i] == 0x16 && data[i+1] == 0xFE && data[i+2] == 0x2C &&
          data[i+3] == 0x4C && data[i+4] == 0x00 && data[i+5] == 0x06) {
        return "Apple Watch";
      }
    }
  }
  
  // 4. Polar Loop / H10 Erkennung
  // Merkmal: Company-ID 0x006B + GAP "Polar"
  if (companyId == 0x006B || gapLower.indexOf("polar") >= 0) {
    if (gapLower.indexOf("h10") >= 0 || gapLower.indexOf("h 10") >= 0) {
      return "Polar H10";
    } else if (gapLower.indexOf("loop") >= 0) {
      return "Polar Loop";
    } else if (gapLower.indexOf("vantage") >= 0) {
      return "Polar Vantage";
    } else if (gapLower.indexOf("ignite") >= 0) {
      return "Polar Ignite";
    }
    return "Polar";
  }
  
  // 5. Samsung Galaxy Watch Erkennung
  // Merkmal: GAP "Galaxy Watch" oder Service 0xFE9F
  if (gapLower.indexOf("galaxy watch") >= 0) {  // FIX: doppelte Bedingung entfernt
    // Extrahiere Modell falls vorhanden - Memory-optimiert
    int watchPos = gapLower.indexOf("watch");
    if (watchPos >= 0 && watchPos + 5 < gapNameLimited.length() && watchPos < 35) {
      int restLen = gapNameLimited.length() - watchPos - 5;
      if (restLen > 15) restLen = 15;  // Max 15 Zeichen
      String rest = gapNameLimited.substring(watchPos + 5, watchPos + 5 + restLen);
      rest.trim();
      if (rest.length() > 0 && rest.length() < 15) {
        String result = "Samsung Galaxy Watch ";
        result.reserve(40);
        return result + rest;
      }
    }
    return "Samsung Galaxy Watch";
  }
  
  // Prüfe auf Service UUID 0xFE9F - Memory-optimiert
  if (adv->haveServiceUUID()) {
    uint8_t serviceCount = adv->getServiceUUIDCount();
    // Begrenze auf max 5 Services um Memory zu sparen
    if (serviceCount > 5) serviceCount = 5;
    for (uint8_t i = 0; i < serviceCount; i++) {
      NimBLEUUID serviceUuid = adv->getServiceUUID(i);
      // Verwende toString() direkt ohne zusätzliche String-Operationen
      std::string uuidStd = serviceUuid.toString();
      String uuidStr = String(uuidStd.c_str());
      if (uuidStr.length() > 0) {
        uuidStr.toLowerCase();
        uuidStr.replace("-", "");
        // Prüfe auf "fe9f" ohne weitere String-Operationen
        if (uuidStr.indexOf("fe9f") >= 0) {
          if (gapLower.indexOf("galaxy") >= 0 || gapLower.indexOf("samsung") >= 0) {
            return "Samsung Galaxy Watch";
          }
        }
      }
    }
  }
  
  // 6. Mi-Band / Amazfit Erkennung
  // Merkmal: UUID 0xFE95 (Mi-Beacon) + GAP "Mi"/"Xiaomi"/"Amazfit"
  if (gapLower.indexOf("mi band") >= 0 || gapLower.indexOf("xiaomi") >= 0 || 
      gapLower.indexOf("amazfit") >= 0 || gapLower.indexOf("mi ") >= 0) {
    if (gapLower.indexOf("mi band") >= 0) {
      // Extrahiere Modell (z.B. "Mi Band 7")
      int bandPos = gapLower.indexOf("band");
      if (bandPos >= 0 && bandPos + 4 < gapNameLimited.length() && bandPos < 40) {
        int restLen = gapNameLimited.length() - bandPos - 4;
        if (restLen > 10) restLen = 10;
        String rest = gapNameLimited.substring(bandPos + 4, bandPos + 4 + restLen);
        rest.trim();
        if (rest.length() > 0 && rest.length() < 10) {
          String result = "Mi-Band ";
          result.reserve(20);
          return result + rest;
        }
      }
      return "Mi-Band";
    } else if (gapLower.indexOf("amazfit") >= 0) {
      return "Amazfit";
    }
    return "Xiaomi";
  }
  
  // Prüfe auf Service UUID 0xFE95 (Xiaomi MiBeacon) - Memory-optimiert
  if (adv->haveServiceUUID()) {
    uint8_t serviceCount = adv->getServiceUUIDCount();
    if (serviceCount > 5) serviceCount = 5;  // Begrenze auf 5 Services
    for (uint8_t i = 0; i < serviceCount; i++) {
      NimBLEUUID serviceUuid = adv->getServiceUUID(i);
      std::string uuidStd = serviceUuid.toString();
      String uuidStr = String(uuidStd.c_str());
      if (uuidStr.length() > 0) {
        uuidStr.toLowerCase();
        uuidStr.replace("-", "");
        if (uuidStr.indexOf("fe95") >= 0) {
          // Xiaomi MiBeacon erkannt - prüfe ob es ein Mi-Band ist
          if (gapLower.indexOf("mi") >= 0 || gapLower.indexOf("xiaomi") >= 0) {
            return "Mi-Band";
          }
          return "Xiaomi Device";
        }
      }
    }
  }
  
  // Prüfe auf Service Data mit UUID 0xFE95
  static const NimBLEUUID xiaomiUUID("FE95");
  if (adv->haveServiceData()) {
    std::string xiaomiData = adv->getServiceData(xiaomiUUID);
    if (xiaomiData.length() > 0) {
      // Xiaomi MiBeacon erkannt
      if (gapLower.indexOf("mi") >= 0 || gapLower.indexOf("xiaomi") >= 0) {
        return "Mi-Band";
      }
      return "Xiaomi Device";
    }
  }
  
  // 7. Huawei Watch / Band Erkennung
  // Merkmal: Company ID 0x0087 + GAP "Huawei"/"Honor" + "Watch"/"Band"
  if (companyId == 0x0087 || gapLower.indexOf("huawei") >= 0 || gapLower.indexOf("honor") >= 0) {
    if (gapLower.indexOf("watch") >= 0) {
      // Extrahiere Modell (z.B. "Huawei Watch GT") - Memory-optimiert
      int watchPos = gapLower.indexOf("watch");
      if (watchPos >= 0 && watchPos + 5 < gapNameLimited.length() && watchPos < 40) {
        int restLen = gapNameLimited.length() - watchPos - 5;
        if (restLen > 15) restLen = 15;  // Max 15 Zeichen
        String rest = gapNameLimited.substring(watchPos + 5, watchPos + 5 + restLen);
        rest.trim();
        if (rest.length() > 0 && rest.length() < 15) {
          String result = "Huawei Watch ";
          result.reserve(30);
          return result + rest;
        }
      }
      return "Huawei Watch";
    } else if (gapLower.indexOf("band") >= 0) {
      int bandPos = gapLower.indexOf("band");
      if (bandPos >= 0 && bandPos + 4 < gapNameLimited.length() && bandPos < 40) {
        int restLen = gapNameLimited.length() - bandPos - 4;
        if (restLen > 10) restLen = 10;
        String rest = gapNameLimited.substring(bandPos + 4, bandPos + 4 + restLen);
        rest.trim();
        if (rest.length() > 0 && rest.length() < 10) {
          String result = "Huawei Band ";
          result.reserve(25);
          return result + rest;
        }
      }
      return "Huawei Band";
    } else if (gapLower.indexOf("honor") >= 0) {
      if (gapLower.indexOf("band") >= 0) {
        return "Honor Band";
      }
      return "Honor";
    }
    // Nur "Huawei" im Namen ohne spezifisches Modell
    if (gapLower.indexOf("huawei") >= 0) {
      return "Huawei";
    }
  }
  
  // 8. Suunto Erkennung (Sportuhren)
  // Merkmal: GAP "Suunto" + Modell-Namen
  if (gapLower.indexOf("suunto") >= 0) {
    if (gapLower.indexOf("spartan") >= 0) {
      return "Suunto Spartan";
    } else if (gapLower.indexOf("ambit") >= 0) {
      return "Suunto Ambit";
    } else if (gapLower.indexOf("9") >= 0 || gapLower.indexOf("baro") >= 0) {
      return "Suunto 9";
    } else if (gapLower.indexOf("traverse") >= 0) {
      return "Suunto Traverse";
    } else if (gapLower.indexOf("core") >= 0) {
      return "Suunto Core";
    }
    return "Suunto";
  }
  
  // 9. Withings Erkennung (Health-Tracker)
  // Merkmal: GAP "Withings" + Modell-Namen
  if (gapLower.indexOf("withings") >= 0) {
    if (gapLower.indexOf("steel") >= 0) {
      return "Withings Steel";
    } else if (gapLower.indexOf("move") >= 0) {
      return "Withings Move";
    } else if (gapLower.indexOf("scanwatch") >= 0 || gapLower.indexOf("scan watch") >= 0) {
      return "Withings ScanWatch";
    } else if (gapLower.indexOf("pulse") >= 0) {
      return "Withings Pulse";
    } else if (gapLower.indexOf("activite") >= 0) {
      return "Withings Activité";
    }
    return "Withings";
  }
  
  // 10. Oura Ring Erkennung
  // Merkmal: GAP "Oura" + "Ring"
  if (gapLower.indexOf("oura") >= 0) {
    if (gapLower.indexOf("ring") >= 0) {
      // Extrahiere Generation falls vorhanden (z.B. "Oura Ring Gen3") - Memory-optimiert
      int ringPos = gapLower.indexOf("ring");
      if (ringPos >= 0 && ringPos + 4 < gapNameLimited.length() && ringPos < 40) {
        int restLen = gapNameLimited.length() - ringPos - 4;
        if (restLen > 12) restLen = 12;  // Max 12 Zeichen
        String rest = gapNameLimited.substring(ringPos + 4, ringPos + 4 + restLen);
        rest.trim();
        if (rest.length() > 0 && rest.length() < 12) {
          String result = "Oura Ring ";
          result.reserve(25);
          return result + rest;
        }
      }
      return "Oura Ring";
    }
    return "Oura";
  }
  
  // 11. Whoop Strap Erkennung
  // Merkmal: GAP "Whoop"
  if (gapLower.indexOf("whoop") >= 0) {
    if (gapLower.indexOf("strap") >= 0 || gapLower.indexOf("band") >= 0) {
      return "Whoop Strap";
    }
    return "Whoop";
  }
  
  // 12. Coros Erkennung (Laufuhren)
  // Merkmal: GAP "Coros" + Modell-Namen
  if (gapLower.indexOf("coros") >= 0) {
    if (gapLower.indexOf("apex") >= 0) {
      return "Coros Apex";
    } else if (gapLower.indexOf("pace") >= 0) {
      return "Coros Pace";
    } else if (gapLower.indexOf("vertix") >= 0) {
      return "Coros Vertix";
    }
    return "Coros";
  }
  
  // 13. Wahoo Erkennung (Fitness-Tracker)
  // Merkmal: GAP "Wahoo" + "Tickr"/"Rival"
  if (gapLower.indexOf("wahoo") >= 0) {
    if (gapLower.indexOf("tickr") >= 0) {
      return "Wahoo Tickr";
    } else if (gapLower.indexOf("rival") >= 0) {
      return "Wahoo Rival";
    }
    return "Wahoo";
  }
  
  // 14. Fossil / Skagen Smartwatch Erkennung
  // Merkmal: GAP "Fossil"/"Skagen" + "Gen"
  if (gapLower.indexOf("fossil") >= 0) {
    if (gapLower.indexOf("gen") >= 0) {
      // Extrahiere Generation (z.B. "Fossil Gen 6") - Memory-optimiert
      int genPos = gapLower.indexOf("gen");
      if (genPos >= 0 && genPos + 3 < gapNameLimited.length() && genPos < 40) {
        int restLen = gapNameLimited.length() - genPos - 3;
        if (restLen > 10) restLen = 10;
        String rest = gapNameLimited.substring(genPos + 3, genPos + 3 + restLen);
        rest.trim();
        if (rest.length() > 0 && rest.length() < 10) {
          String result = "Fossil Gen ";
          result.reserve(25);
          return result + rest;
        }
      }
      return "Fossil Gen";
    }
    return "Fossil";
  }
  if (gapLower.indexOf("skagen") >= 0) {
    if (gapLower.indexOf("gen") >= 0) {
      return "Skagen Gen";
    }
    return "Skagen";
  }
  
  // 15. TicWatch Erkennung (Mobvoi)
  // Merkmal: GAP "TicWatch"/"Ticwatch"
  if (gapLower.indexOf("ticwatch") >= 0 || gapLower.indexOf("tic watch") >= 0) {
    // Extrahiere Modell (z.B. "TicWatch Pro") - Memory-optimiert
    int ticPos = gapLower.indexOf("tic");
    if (ticPos >= 0 && ticPos < gapNameLimited.length()) {
      int restLen = gapNameLimited.length() - ticPos;
      if (restLen > 25) restLen = 25;  // Max 25 Zeichen
      String rest = gapNameLimited.substring(ticPos, ticPos + restLen);
      rest.trim();
      if (rest.length() > 0 && rest.length() < 25) {
        return rest;  // "TicWatch Pro", "TicWatch E", etc.
      }
    }
    return "TicWatch";
  }
  
  // 16. Realme Watch Erkennung
  // Merkmal: GAP "Realme" + "Watch"
  if (gapLower.indexOf("realme") >= 0) {
    if (gapLower.indexOf("watch") >= 0) {
      return "Realme Watch";
    } else if (gapLower.indexOf("band") >= 0) {
      return "Realme Band";
    }
    return "Realme";
  }
  
  // 17. Garmin Venu / Vivoactive / Instinct (weitere Garmin-Modelle)
  if (gapLower.indexOf("venu") >= 0) {
    int venuPos = gapLower.indexOf("venu");
    if (venuPos >= 0 && venuPos + 4 < gapNameLimited.length() && venuPos < 40) {
      int restLen = gapNameLimited.length() - venuPos - 4;
      if (restLen > 10) restLen = 10;
      String rest = gapNameLimited.substring(venuPos + 4, venuPos + 4 + restLen);
      rest.trim();
      if (rest.length() > 0 && rest.length() < 10) {
        String result = "Garmin Venu ";
        result.reserve(25);
        return result + rest;
      }
    }
    return "Garmin Venu";
  }
  if (gapLower.indexOf("vivoactive") >= 0 || gapLower.indexOf("vivo active") >= 0) {
    int vivoPos = gapLower.indexOf("vivo");
    if (vivoPos >= 0 && vivoPos + 4 < gapNameLimited.length() && vivoPos < 40) {
      int restLen = gapNameLimited.length() - vivoPos - 4;
      if (restLen > 10) restLen = 10;
      String rest = gapNameLimited.substring(vivoPos + 4, vivoPos + 4 + restLen);
      rest.trim();
      if (rest.length() > 0 && rest.length() < 10) {
        String result = "Garmin Vivoactive ";
        result.reserve(30);
        return result + rest;
      }
    }
    return "Garmin Vivoactive";
  }
  if (gapLower.indexOf("instinct") >= 0) {
    return "Garmin Instinct";
  }
  if (gapLower.indexOf("epix") >= 0) {
    return "Garmin Epix";
  }
  if (gapLower.indexOf("tactix") >= 0) {
    return "Garmin Tactix";
  }
  if (gapLower.indexOf("enduro") >= 0) {
    return "Garmin Enduro";
  }
  
  // 18. Amazfit (mehr Modelle)
  if (gapLower.indexOf("amazfit") >= 0) {
    if (gapLower.indexOf("gtr") >= 0) {
      return "Amazfit GTR";
    } else if (gapLower.indexOf("gts") >= 0) {
      return "Amazfit GTS";
    } else if (gapLower.indexOf("trex") >= 0 || gapLower.indexOf("t-rex") >= 0) {
      return "Amazfit T-Rex";
    } else if (gapLower.indexOf("bip") >= 0) {
      return "Amazfit Bip";
    } else if (gapLower.indexOf("pace") >= 0) {
      return "Amazfit Pace";
    } else if (gapLower.indexOf("strat") >= 0) {
      return "Amazfit Stratos";
    }
    // Bereits oben erkannt, aber hier für Vollständigkeit
    return "Amazfit";
  }
  
  // 19. Honor Band (Huawei-Submarke) - Memory-optimiert
  if (gapLower.indexOf("honor") >= 0 && gapLower.indexOf("band") >= 0) {
    int bandPos = gapLower.indexOf("band");
    if (bandPos >= 0 && bandPos + 4 < gapNameLimited.length() && bandPos < 40) {
      int restLen = gapNameLimited.length() - bandPos - 4;
      if (restLen > 10) restLen = 10;
      String rest = gapNameLimited.substring(bandPos + 4, bandPos + 4 + restLen);
      rest.trim();
      if (rest.length() > 0 && rest.length() < 10) {
        String result = "Honor Band ";
        result.reserve(25);
        return result + rest;
      }
    }
    return "Honor Band";
  }
  
  // 20. OnePlus Watch Erkennung
  if (gapLower.indexOf("oneplus") >= 0) {
    if (gapLower.indexOf("watch") >= 0) {
      return "OnePlus Watch";
    } else if (gapLower.indexOf("band") >= 0) {
      return "OnePlus Band";
    }
    return "OnePlus";
  }
  
  // 21. Oppo Watch Erkennung
  if (gapLower.indexOf("oppo") >= 0) {
    if (gapLower.indexOf("watch") >= 0) {
      return "Oppo Watch";
    } else if (gapLower.indexOf("band") >= 0) {
      return "Oppo Band";
    }
    return "Oppo";
  }
  
  // 22. Vivo Watch Erkennung
  if (gapLower.indexOf("vivo") >= 0 && gapLower.indexOf("watch") >= 0) {
    return "Vivo Watch";
  }
  
  // 23. Zepp (früher Amazfit) Erkennung
  if (gapLower.indexOf("zepp") >= 0) {
    if (gapLower.indexOf("e") >= 0) {
      return "Zepp E";
    }
    return "Zepp";
  }
  
  return "";  // Kein Wearable erkannt
}

// ---- Cache für Device Information Service Ergebnisse ----
struct DeviceInfoCache {
  String modelNumber;
  String serialNumber;
  String manufacturerName;
  String firmwareRevision;
  String hardwareRevision;
  uint32_t lastUpdateMs;
  bool valid;
  bool failed;  // true = Verbindung fehlgeschlagen oder kein Service - nicht erneut versuchen
};

static std::map<String, DeviceInfoCache> gDeviceInfoCache;
// FIX: Maximale Cache-Größe (verhindert Heap-Fragmentierung durch unbegrenztes Wachstum)
static const size_t DEVICE_INFO_CACHE_MAX = 50;
static const uint32_t DEVICE_INFO_CACHE_TTL_MS = 3600000; // 1 Stunde Cache für erfolgreiche Auflösungen
static const uint32_t DEVICE_INFO_FAILED_CACHE_TTL_MS = 1800000; // 30 Minuten Cache für fehlgeschlagene Versuche

// FIX: FreeRTOS-Queue für GATT-Auflösung (verhindert Blockierung der Haupt-Loop)
// MAC-Adressen werden in die Queue gelegt und von einer separaten Task aufgelöst
struct GattRequest {
  char mac[18];  // MAC-Adresse als String (17 Zeichen + Null)
};
static QueueHandle_t gGattQueue = NULL;
static const int GATT_QUEUE_SIZE = 5;  // Max. 5 Anfragen in der Queue

// ---- Kombinierte BLE Label Extraction: OUI + UUID + GAP-Name ----
static String bestBleLabel(const NimBLEAdvertisedDevice* adv, bool &isAppleOut, bool &isSuppressedOut){
  // getName()/toString() können temporäre std::string zurückgeben → erst zwischenspeichern
  std::string gapStd = adv->getName();
  String gapName = String(gapStd.c_str());  // GAP-Name (Device Name)
  std::string manuData = adv->getManufacturerData();
  std::string macStd = adv->getAddress().toString();
  String mac = String(macStd.c_str());
  mac = toUpperMac(mac);
  
  isAppleOut = false;
  isSuppressedOut = false;

  // ---- Drohnen (Name-basierte Erkennung) ----
  // Parrot sendet typischerweise BLE-Name "Parrot-XXXX"
  if (gapName.length() > 0) {
    String lower = gapName;
    lower.toLowerCase();
    if (lower.startsWith("parrot-")) {
      String suffix = gapName.substring(7);
      suffix.trim();
      if (suffix.length() > 0) return "Parrot Drone " + suffix;
      return "Parrot Drone";
    }
  }
  
  // 1. Extrahiere OUI (MAC-Hersteller)
  String ouiManufacturer = "";
  const bool isRandomAddr = (adv->getAddressType() != 0);
  if(!isRandomAddr && mac.length() >= 8) {
    ouiManufacturer = lookupMacOui(mac);
  }
  
  // 2. Extrahiere Company ID aus Manufacturer Data
  String companyFromManuData = "";
  uint16_t companyId = 0;
  if (manuData.length() >= 2) {
    companyId = (uint8_t)manuData[0] | ((uint8_t)manuData[1] << 8);
    String companyName, companyDisplay;
    bool companySuppress;
    if (lookupCompany(companyId, companyName, companyDisplay, companySuppress)) {
      companyFromManuData = companyDisplay;
      isSuppressedOut = companySuppress;
    }
  }
  
  // Apple-Erkennung (inkl. Deep-Packet-Signatur für AirTag)
  bool isAirTagDevice = isAirTag(adv);
  
  // ─── TRACKER-ERKENNUNG (Qwendolin Signaturen) ───
  String trackerLabel = "";
  
  // Samsung SmartTag (Company ID 0x0075)
  if (companyId == 0x0075 && manuData.length() >= 3) {
    if ((uint8_t)manuData[2] == 0x01) {
      trackerLabel = "Samsung SmartTag";
    } else {
      trackerLabel = "Samsung SmartTag+";
    }
  }
  // Tile Tracker (Company ID 0x028D = 0x028D → manuData[0]=0x8D, manuData[1]=0x02)
  else if (companyId == 0x028D && manuData.length() >= 3) {
    uint8_t tileType = (uint8_t)manuData[2];
    if (tileType == 0x03) {
      trackerLabel = "Tile Tracker";
    } else {
      trackerLabel = "Tile";
    }
  }
  // Chipolo (Company ID 0x0338)
  else if (companyId == 0x0338) {
    trackerLabel = "Chipolo";
  }
  // Eufy (Company ID 0x02A1)
  else if (companyId == 0x02A1) {
    trackerLabel = "Eufy Tracker";
  }
  // Pebblebee (Company ID 0x02A0)
  else if (companyId == 0x02A0) {
    trackerLabel = "Pebblebee";
  }
  // Apple Find My Drittanbieter (0x004C + 0x12/0x13)
  else if (companyId == 0x004C && manuData.length() >= 3) {
    uint8_t appleType = (uint8_t)manuData[2];
    if (appleType == 0x12 && !isAirTagDevice) {
      // Find My Zubehör (Chipolo, Eufy, Pebblebee mit Apple-Netzwerk)
      trackerLabel = "FindMy Tracker";
    } else if (appleType == 0x13) {
      trackerLabel = "FindMy Zubehoer";
    }
  }
  
  // Tracker erkannt → sofort zurückgeben
  if (trackerLabel.length() > 0) {
    addLogLine("TRACKER ERKANNT: " + trackerLabel + " MAC=" + mac + " CID=0x" + String(companyId, HEX));
    isAppleOut = (companyId == 0x004C);
    isSuppressedOut = true;
    return trackerLabel;
  }
  // ─── POLIZEI / MILITÄR BLE-ERKENNUNG ───
  
  // Motorola APX / MOT (Company ID 0x000F = Motorola)
  if (companyId == 0x000F) {
    trackerLabel = "MOTOROLA BLE";
    addLogLine("MIL/LEO: Motorola BLE erkannt! MAC=" + mac);
  }
  // Motorola Solutions (0x01D3)
  else if (companyId == 0x01D3) {
    trackerLabel = "MOTOROLA Solutions";
    addLogLine("MIL/LEO: Motorola Solutions! MAC=" + mac);
  }
  // L3Harris (Company ID 0x0427)
  else if (companyId == 0x0427) {
    trackerLabel = "L3HARRIS";
    addLogLine("MIL/LEO: L3Harris erkannt! MAC=" + mac);
  }
  // Name-basierte Erkennung (Fallback)
  else {
    String devName = String(adv->getName().c_str());
    if (devName.length() > 0) {
      String nameUpper = devName;
      nameUpper.toUpperCase();
      if (nameUpper.indexOf("APX") >= 0 || nameUpper.indexOf("MOTOROLA") >= 0) {
        trackerLabel = "MOTOROLA APX";
        addLogLine("MIL/LEO: APX per Name erkannt! " + devName + " MAC=" + mac);
      } else if (nameUpper.indexOf("HARRIS") >= 0 || nameUpper.indexOf("L3HARRIS") >= 0) {
        trackerLabel = "L3HARRIS";
        addLogLine("MIL/LEO: L3Harris per Name erkannt! " + devName + " MAC=" + mac);
      } else if (nameUpper.indexOf("STINGRAY") >= 0 || nameUpper.indexOf("HAILSTORM") >= 0 || nameUpper.indexOf("KINGFISH") >= 0) {
        trackerLabel = "IMSI CATCHER";
        addLogLine("WARNING: Möglicher IMSI Catcher! " + devName + " MAC=" + mac);
      }
    }
  }
  
  // Erkannt → sofort zurückgeben
  if (trackerLabel.length() > 0 && trackerLabel != "Samsung SmartTag" && trackerLabel != "Samsung SmartTag+" && trackerLabel != "Tile Tracker" && trackerLabel != "Tile" && trackerLabel != "Chipolo" && trackerLabel != "Eufy Tracker" && trackerLabel != "Pebblebee" && trackerLabel != "FindMy Tracker" && trackerLabel != "FindMy Zubehoer") {
    isSuppressedOut = true;
    return trackerLabel;
  }
  // ─── ENDE POLIZEI / MILITÄR ERKENNUNG ───
  
  // ─── ENDE TRACKER-ERKENNUNG ───
  
  // Versuche spezifischen Apple-Gerätetyp über Continuity-Header zu erkennen
  String appleDeviceType = detectAppleDeviceType(adv);
  const bool hasContinuity = hasAppleContinuityHeader(adv);
  
  // Debug: Logge AirTag-Erkennung
  if(isAirTagDevice) {
    if (shouldLogAirTagPerMac(mac)) {
      addLogLine("AIRTAG ERKANNT in bestBleLabel: MAC=" + mac);
    }
  } else if(companyId == 0x004C || ouiManufacturer == "Apple") {
    // Debug: Apple-Gerät, aber kein AirTag
    static uint32_t lastAppleNotAirTagLog = 0;
    uint32_t now = millis();
    if((int32_t)(now - lastAppleNotAirTagLog) >= 10000) {
      addLogLine("APPLE (nicht AirTag): MAC=" + mac + 
                 " CompanyID=0x" + String(companyId, HEX) + 
                 " CompanyName=" + companyFromManuData + 
                 " OUI=" + ouiManufacturer +
                 " ContinuityType=" + (appleDeviceType.length() > 0 ? appleDeviceType : "NONE") +
                 " RandomMAC=" + String(isRandomAddr ? "YES" : "NO"));
      lastAppleNotAirTagLog = now;
    }
  }
  
  if (companyId == 0x004C || ouiManufacturer == "Apple" || isAirTagDevice) {
      isAppleOut = true;
      isSuppressedOut = true;
      
      // Priorität: Continuity-Device-Type > AirTag > generisch
      if(appleDeviceType.length() > 0) {
        // Spezifischer Apple-Gerätetyp erkannt (Watch, AirPods, etc.)
        addLogLine("APPLE CONTINUITY: " + appleDeviceType + " MAC=" + mac);
        return appleDeviceType;
      } else if(isAirTagDevice) {
        // AirTag erkannt
        if (shouldLogAirTagPerMac(mac)) {
          addLogLine("AIRTAG: Label wird auf 'AirTag' gesetzt");
        }
        return "AirTag";
      }

      // iPhone aus GAP-Name (Policy unverändert: Apple bleibt suppressed)
      if (gapName.length() > 0) {
        String gapLower = gapName;
        gapLower.toLowerCase();
        if (gapLower.indexOf("iphone") >= 0) {
          return "iPhone";
        }
      }

      // Continuity vorhanden aber kein Device-Type → als "Apple (Continuity)" anzeigen
      if (hasContinuity) {
        return "Apple (Continuity)";
      }
      // AirPods über GAP-Name (und optional iBeacon-Prefix) erkennen
      // Hinweis: iBeacon alleine ist nicht exklusiv für AirPods, daher nur als Unterstützung nutzen.
      if (gapName.length() > 0) {
        String gapLower = gapName;
        gapLower.toLowerCase();
        if (gapLower.indexOf("airpod") >= 0 || gapLower.indexOf("airpods") >= 0) {
          return gapName;  // enthält meist schon das Modell (z.B. "AirPods Pro")
        }
      }
      if (payloadHasAppleIBeacon(adv)) {
        return "Apple iBeacon";
      }
      // Fallback: Generisches "Apple" Label (wird später möglicherweise überschrieben)
  }

  // ---- Drohnen (OUI-basiert) ----
  // DJI/Autel/Parrot OUIs als Drohnen markieren (nur wenn nicht Apple-suppressed)
  if (ouiManufacturer == "DJI") {
    return "DJI Drone";
  }
  if (ouiManufacturer == "Parrot") {
    return "Parrot Drone";
  }
  if (ouiManufacturer == "Autel") {
    return "Autel Drone";
  }
  
  // 2.5. Optimierte Wearable-Erkennung (hohe Priorität, vor generischen Fallbacks)
  // Erkennt Fitness-Armbänder, Garmin-Uhren und Wearables via Pattern-Matching
  String wearableLabel = detectWearable(adv, companyId, gapName);
  if (wearableLabel.length() > 0) {
    // Wearable erkannt - nutze spezifisches Label
    // Ergänze mit Modell-Info falls im GAP-Name vorhanden
    if (gapName.length() > 0 && wearableLabel.indexOf(gapName) < 0) {
      // Prüfe ob GAP-Name zusätzliche Info enthält (z.B. Modell-Nummer)
      String gapLower = gapName;
      gapLower.toLowerCase();
      String wearableLower = wearableLabel;
      wearableLower.toLowerCase();
      
      // Nur wenn GAP-Name nicht schon im Wearable-Label enthalten ist
      if (wearableLower.indexOf(gapLower) < 0) {
        // Prüfe ob GAP-Name spezifischer ist (z.B. "Forerunner 965" vs "Garmin Forerunner")
        if (gapName.length() > wearableLabel.length() && 
            gapLower.indexOf(wearableLower) >= 0) {
          // GAP-Name ist spezifischer - nutze ihn
          return gapName;
        }
      }
    }
    return wearableLabel;
  }

  // 3. Extrahiere Service UUID Info
  String serviceType = extractServiceInfo(adv);
  
  // 3.5. Extrahiere Service Data (Beacon-Formate, etc.)
  String serviceDataInfo = parseServiceData(adv);
  
  // 4. Validiere GAP-Name (Device Name)
  bool isValidGapName = false;
  if (gapName.length() > 0) {
    int letterCount = 0;
    bool hasSpecialChars = false;
    
    for (int i = 0; i < gapName.length(); i++) {
      char c = gapName.charAt(i);
      if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || 
          c == '_' || c == '-' || c == ' ') {
        letterCount++;
      } else if (c == '>' || c == '<' || c == '&' || c < 32 || c >= 127) {
        hasSpecialChars = true;
      }
    }
    
    if (gapName.length() >= 4 && !hasSpecialChars) {
      float letterRatio = (float)letterCount / (float)gapName.length();
      if (letterRatio >= 0.7f || (gapName.length() >= 8 && letterRatio >= 0.6f)) {
        isValidGapName = true;
      }
    }
    
    // Apple-Keywords prüfen
    String nameLower = gapName;
    nameLower.toLowerCase();
    if (nameLower.indexOf("airtag") >= 0 || nameLower.indexOf("airpod") >= 0 ||
        nameLower.indexOf("apple") >= 0 || nameLower.indexOf("iphone") >= 0 ||
        nameLower.indexOf("ipad") >= 0 || nameLower.indexOf("beats") >= 0) {
      isAppleOut = true;
      isSuppressedOut = true;
    }
  }
  
  // 5. Intelligente Kombination: Priorität GAP-Name > Service Data > Service UUID > Company ID > OUI
  
  // Service Data hat hohe Priorität (oft sehr spezifische Info wie "Xiaomi Sensor (85%)")
  if (serviceDataInfo.length() > 0) {
    // Service Data gefunden - kombiniere mit OUI falls nicht schon enthalten
    String lowerServiceData = serviceDataInfo;
    lowerServiceData.toLowerCase();
    
    if (ouiManufacturer.length() > 0) {
      String lowerOui = ouiManufacturer;
      lowerOui.toLowerCase();
      // Nur hinzufügen wenn Hersteller nicht schon im Service Data vorkommt
      if (lowerServiceData.indexOf(lowerOui) < 0) {
        return ouiManufacturer + " " + serviceDataInfo;
  }
    }
    // Service Data alleine ist schon sehr informativ
    return serviceDataInfo;
  }
  
  // Best Case: GAP-Name ist vorhanden und valide
  if (isValidGapName) {
    // iPhone explizit labeln (statt evtl. "iPhone von <Name>")
    {
      String gapLower = gapName;
      gapLower.toLowerCase();
      if (gapLower.indexOf("iphone") >= 0) {
        return "iPhone";
      }
    }
    String enhancedName = enhanceDeviceName(gapName);
    
    // Kombiniere mit OUI/Company ID: Ergänze Hersteller wenn nicht im Namen
    String lowerEnhanced = enhancedName;
    lowerEnhanced.toLowerCase();
    
    // Prüfe OUI-Hersteller
    if (ouiManufacturer.length() > 0) {
      String lowerOui = ouiManufacturer;
      lowerOui.toLowerCase();
      // Nur hinzufügen wenn Hersteller nicht schon im Namen vorkommt
      if (lowerEnhanced.indexOf(lowerOui) < 0) {
        // Prüfe häufige Kombinationen, aber behalte Modell-Suffixe (z.B. "Galaxy S23", "Pixel 8")
        if (lowerEnhanced.indexOf("galaxy") >= 0 && lowerOui == "samsung") {
          // Wenn "Samsung" noch nicht enthalten ist, davor setzen, aber Rest behalten
          if (lowerEnhanced.indexOf("samsung") < 0) {
            enhancedName = "Samsung " + enhancedName;
          }
        } else if (lowerEnhanced.indexOf("pixel") >= 0 && lowerOui == "google") {
          if (lowerEnhanced.indexOf("google") < 0) {
            enhancedName = "Google " + enhancedName;
          }
        } else {
          // Generisch: Hersteller voranstellen
          enhancedName = ouiManufacturer + " " + enhancedName;
        }
      }
    } else if (companyFromManuData.length() > 0) {
      // Fallback auf Company ID
      String lowerCompany = companyFromManuData;
      lowerCompany.toLowerCase();
      if (lowerEnhanced.indexOf(lowerCompany) < 0) {
        enhancedName = companyFromManuData + " " + enhancedName;
      }
    }
    
    // Service Type nur hinzufügen wenn es zusätzliche, sinnvolle Info liefert
    if (serviceType.length() > 0) {
      String lowerService = serviceType;
      lowerService.toLowerCase();
      // Nur hinzufügen wenn Service-Type nicht schon im Namen ist
      // Und wenn es wichtige Info ist (nicht generische Services wie "BLE Access")
      if (enhancedName.indexOf(serviceType) < 0 && 
          serviceType != "BLE Access" && serviceType != "BLE Attribute") {
        // Für spezifische Services: nur wenn sie zum Gerät passen
        if (serviceType == "Xiaomi" && enhancedName.indexOf("Xiaomi") < 0) {
          enhancedName = serviceType + " " + enhancedName;
        } else if (serviceType == "HID" && enhancedName.indexOf("Tastatur") < 0 && 
                   enhancedName.indexOf("Maus") < 0) {
          // HID = wahrscheinlich Tastatur/Maus
          enhancedName = enhancedName + " (Tastatur/Maus)";
        }
      }
    }
    
    return enhancedName;
  }

  // 4.8 Android-Erkennung (nur wenn KEIN brauchbarer GAP-Name vorliegt)
  // Beispiel: Kein Name, nur 0xFE60 → Android Nearby aktiv
  {
    String androidLabel = detectAndroidLabel(adv, companyId, ouiManufacturer, mac, gapName);
    if (androidLabel.length() > 0) {
      return androidLabel;
    }
  }
  
  // Fallback 1: Service UUID liefert Info
  if (serviceType.length() > 0) {
    String result = serviceType;
    // Ergänze mit OUI oder Company ID falls vorhanden
    if (ouiManufacturer.length() > 0) {
      result = ouiManufacturer + " " + serviceType;
    } else if (companyFromManuData.length() > 0) {
      result = companyFromManuData + " " + serviceType;
    }
    return result;
  }
  
  // Fallback 2: Company ID aus Manufacturer Data
  if (companyFromManuData.length() > 0) {
    // Debug: Logge wenn Apple über CompanyID erkannt wird
    if (companyId == 0x004C) {
      static uint32_t lastAppleFallbackLog = 0;
      uint32_t now = millis();
      if ((int32_t)(now - lastAppleFallbackLog) >= 10000) {
        addLogLine("APPLE FALLBACK 2: MAC=" + mac + " Label=" + companyFromManuData);
        lastAppleFallbackLog = now;
      }
      // Apple bleibt absichtlich generisch (Alarm wird ohnehin unterdrückt)
      return companyFromManuData;
    }

    // Für Nicht-Apple: Company-ID alleine ist oft zu generisch ("Samsung", "Huawei", "Microsoft").
    // Ergänze mit vollständiger MAC, damit man Geräte sauber unterscheiden kann.
    if (mac.length() == 17) {
      return companyFromManuData + " " + mac;
    }
    return companyFromManuData;
  }
  
  // Fallback 3: OUI aus MAC-Adresse
  if (ouiManufacturer.length() > 0) {
    // Zeige Hersteller + vollständige MAC-Adresse
    return ouiManufacturer + " " + mac;
  }
  
  // Fallback 4: Versuche druckbare Zeichen aus Manufacturer Data
  if (manuData.length() > 2) {
    String printableStr = "";
    int letterCount = 0;
    for (size_t i = 2; i < manuData.length() && i < 22; i++) {
      uint8_t c = (uint8_t)manuData[i];
      if (c >= 32 && c < 127) {
        printableStr += (char)c;
        if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')) {
          letterCount++;
      }
    }
    }
    
    if (printableStr.length() >= 4) {
      float letterRatio = (float)letterCount / (float)printableStr.length();
      if (letterRatio >= 0.6f) {
        return printableStr;
      }
    }
  }
  
  // Fallback 4.5: WiFi Probe Request Korrelation (vor Device Information Service)
  // Prüfe ob wir diese MAC in Probe Requests gesehen haben
  String probeRequestType = findProbeRequestMatch(mac);
  if(probeRequestType.length() > 0) {
    // Probe Request Match gefunden - kombiniere mit MAC
    String result = probeRequestType;
    if(ouiManufacturer.length() > 0 && result.indexOf(ouiManufacturer) < 0) {
      result = ouiManufacturer + " " + result;
    }
    return result;
  }
  
  // Fallback 5: Versuche Device Information Service (nur wenn noch nicht identifiziert)
  // Nur wenn Label noch eine MAC-Adresse ist und OUI-Lookup fehlgeschlagen ist
  if(mac.length() == 17 && ouiManufacturer.length() == 0 && companyFromManuData.length() == 0) {
    // 1. Prüfe zuerst, ob wir bereits einen aufgelösten Namen in gActiveDevices haben
    String deviceKey = "BLE:" + mac;
    auto deviceIt = gActiveDevices.find(deviceKey);
    if(deviceIt != gActiveDevices.end()) {
      // Prüfe ob der Name bereits aufgelöst wurde (nicht nur MAC-Adresse)
      String existingName = deviceIt->second.name;
      if(existingName.length() > 0 && existingName != mac && existingName.indexOf(mac) < 0) {
        // Name bereits aufgelöst - verwende ihn direkt (keine Wartezeit)
        return existingName;
      }
    }
    
    // 2. Prüfe Cache explizit (ohne Verbindungsversuch)
    auto cacheIt = gDeviceInfoCache.find(mac);
    if(cacheIt != gDeviceInfoCache.end()) {
      uint32_t now = millis();
      uint32_t cacheTTL = cacheIt->second.failed ? DEVICE_INFO_FAILED_CACHE_TTL_MS : DEVICE_INFO_CACHE_TTL_MS;
      
      if((int32_t)(now - cacheIt->second.lastUpdateMs) < (int32_t)cacheTTL) {
        // Cache noch gültig
        if(!cacheIt->second.failed && cacheIt->second.valid) {
          // Cache-Hit - erstelle Ergebnis-String
          String cachedInfo = "";
          if(cacheIt->second.manufacturerName.length() > 0) {
            cachedInfo = cacheIt->second.manufacturerName;
            if(cacheIt->second.modelNumber.length() > 0) {
              cachedInfo += " " + cacheIt->second.modelNumber;
            }
          } else if(cacheIt->second.modelNumber.length() > 0) {
            cachedInfo = cacheIt->second.modelNumber;
          }
          
          if(cachedInfo.length() > 0) {
            // Speichere auch in gActiveDevices für Persistenz
            if(deviceIt != gActiveDevices.end()) {
              deviceIt->second.name = cachedInfo;
            }
            return cachedInfo;
          }
        }
        // Cache zeigt fehlgeschlagenen Versuch - nicht erneut versuchen
        // Fallback zur MAC-Adresse (nicht leerer String)
        // return "";  // ENTFERNT - nicht zurückgeben, weiter zu Fallback 6
      }
    }
    
    // 3. Kein Cache oder abgelaufen - Rate-Limiting: Nur alle 60 Sekunden pro MAC-Adresse versuchen
    static std::map<String, uint32_t> lastConnectAttempt;
    // FIX: Unbounded growth verhindern — max 100 Einträge, älteste löschen
    if (lastConnectAttempt.size() >= 100) {
      auto oldest = lastConnectAttempt.begin();
      for (auto lIt = lastConnectAttempt.begin(); lIt != lastConnectAttempt.end(); ++lIt) {
        if (lIt->second < oldest->second) oldest = lIt;
      }
      lastConnectAttempt.erase(oldest);
    }
    uint32_t now = millis();
    auto lastAttemptIt = lastConnectAttempt.find(mac);
    
    bool shouldTry = false;
    if(lastAttemptIt == lastConnectAttempt.end()) {
      // Erster Versuch für diese MAC
      shouldTry = true;
      lastConnectAttempt[mac] = now;
    } else {
      // Prüfe ob genug Zeit vergangen ist (60 Sekunden)
      if((int32_t)(now - lastAttemptIt->second) >= 60000) {
        shouldTry = true;
        lastAttemptIt->second = now;
      }
    }
    
    // 4. Versuche Verbindung nur wenn Rate-Limiting erlaubt
    if(shouldTry) {
      // FIX: In FreeRTOS-Queue legen statt direkt aufzulösen (blockiert nicht die Haupt-Loop)
      enqueueGattRequest(mac);
      // Ergebnis kommt asynchron in den Cache — wir geben MAC als Fallback zurück
    }
  }
  
  // Fallback 6: Vollständige MAC-Adresse
  return mac;
}

// ---- BLE Verbindung + Device Information Service lesen ----
static String readDeviceInformationService(const String& macAddress) {
  // FIX: Cache-Größe begrenzen — älteste Einträge entfernen wenn Limit erreicht
  if (gDeviceInfoCache.size() >= DEVICE_INFO_CACHE_MAX) {
    auto oldest = gDeviceInfoCache.begin();
    for (auto it = gDeviceInfoCache.begin(); it != gDeviceInfoCache.end(); ++it) {
      if (it->second.lastUpdateMs < oldest->second.lastUpdateMs) oldest = it;
    }
    gDeviceInfoCache.erase(oldest);
  }
  
  // Prüfe Cache zuerst
  auto cacheIt = gDeviceInfoCache.find(macAddress);
  if(cacheIt != gDeviceInfoCache.end()) {
    uint32_t now = millis();
    uint32_t cacheTTL = cacheIt->second.failed ? DEVICE_INFO_FAILED_CACHE_TTL_MS : DEVICE_INFO_CACHE_TTL_MS;
    
    if((int32_t)(now - cacheIt->second.lastUpdateMs) < (int32_t)cacheTTL) {
      // Cache noch gültig
      if(cacheIt->second.failed) {
        // Früherer Versuch fehlgeschlagen - nicht erneut versuchen
        return "";
      }
      
      if(cacheIt->second.valid) {
        // Cache noch gültig - verwende gespeicherte Info
        String result = "";
        if(cacheIt->second.manufacturerName.length() > 0) {
          result = cacheIt->second.manufacturerName;
          if(cacheIt->second.modelNumber.length() > 0) {
            result += " " + cacheIt->second.modelNumber;
          }
        } else if(cacheIt->second.modelNumber.length() > 0) {
          result = cacheIt->second.modelNumber;
        }
        if(result.length() > 0) {
          return result;
        }
      }
    }
  }
  
  // Kein Cache oder abgelaufen - versuche Verbindung
  // Nur wenn Signal stark genug ist (RSSI > -80 dBm)
  // Finde das Gerät in gActiveDevices um RSSI zu prüfen
  int deviceRssi = -100;
  for(auto it = gActiveDevices.begin(); it != gActiveDevices.end(); ++it) {
    if(it->first.indexOf(macAddress) >= 0) {
      deviceRssi = it->second.rssi;
      break;
    }
  }
  
  // Nur verbinden wenn Signal SEHR stark genug (FIX: -60 statt -80 — weniger GATT = weniger Hitze)
  if(deviceRssi < -60) {
    // Cache negative Ergebnis (Signal zu schwach)
    DeviceInfoCache failedCache;
    failedCache.valid = false;
    failedCache.failed = true;
    failedCache.lastUpdateMs = millis();
    gDeviceInfoCache[macAddress] = failedCache;
    return "";  // Signal zu schwach
  }
  
  // Erstelle Client
  NimBLEClient* pClient = NimBLEDevice::createClient();
  if(!pClient) {
    // Cache negative Ergebnis
    DeviceInfoCache failedCache;
    failedCache.valid = false;
    failedCache.failed = true;
    failedCache.lastUpdateMs = millis();
    gDeviceInfoCache[macAddress] = failedCache;
    return "";
  }
  
  // Timeout für Verbindung: 2 Sekunden (reduziert für schnelleres Scheitern)
  pClient->setConnectTimeout(2);
  
  // Versuche zu verbinden
  // NimBLEAddress benötigt std::string und Typ (0 = öffentliche Adresse)
  std::string macStr = std::string(macAddress.c_str());
  NimBLEAddress deviceAddr(macStr, 0);  // 0 = BLE_ADDR_PUBLIC (öffentliche Adresse)
  if(!pClient->connect(deviceAddr)) {
    NimBLEDevice::deleteClient(pClient);
    // Cache negative Ergebnis (Verbindung fehlgeschlagen)
    DeviceInfoCache failedCache;
    failedCache.valid = false;
    failedCache.failed = true;
    failedCache.lastUpdateMs = millis();
    gDeviceInfoCache[macAddress] = failedCache;
    return "";
      }
  
  // Device Information Service UUID: 0x180A
  static const NimBLEUUID deviceInfoServiceUUID("180A");
  NimBLERemoteService* pService = pClient->getService(deviceInfoServiceUUID);
  
  DeviceInfoCache cache;
  cache.valid = false;
  cache.failed = false;
  cache.lastUpdateMs = millis();
  
  if(pService) {
    // Characteristic UUIDs für Device Information Service
    static const NimBLEUUID modelNumberUUID("2A24");      // Model Number
    static const NimBLEUUID serialNumberUUID("2A25");      // Serial Number
    static const NimBLEUUID manufacturerNameUUID("2A29"); // Manufacturer Name
    static const NimBLEUUID firmwareRevisionUUID("2A26"); // Firmware Revision
    static const NimBLEUUID hardwareRevisionUUID("2A27"); // Hardware Revision
    
    // Lese Characteristics
    NimBLERemoteCharacteristic* pChar;
    
    pChar = pService->getCharacteristic(manufacturerNameUUID);
    if(pChar && pChar->canRead()) {
      std::string value = pChar->readValue();
      if(value.length() > 0) {
        cache.manufacturerName = String(value.c_str());
      }
    }
    
    pChar = pService->getCharacteristic(modelNumberUUID);
    if(pChar && pChar->canRead()) {
      std::string value = pChar->readValue();
      if(value.length() > 0) {
        cache.modelNumber = String(value.c_str());
      }
    }
    
    pChar = pService->getCharacteristic(serialNumberUUID);
    if(pChar && pChar->canRead()) {
      std::string value = pChar->readValue();
      if(value.length() > 0) {
        cache.serialNumber = String(value.c_str());
  }
    }
    
    pChar = pService->getCharacteristic(firmwareRevisionUUID);
    if(pChar && pChar->canRead()) {
      std::string value = pChar->readValue();
      if(value.length() > 0) {
        cache.firmwareRevision = String(value.c_str());
      }
    }
    
    pChar = pService->getCharacteristic(hardwareRevisionUUID);
    if(pChar && pChar->canRead()) {
      std::string value = pChar->readValue();
      if(value.length() > 0) {
        cache.hardwareRevision = String(value.c_str());
      }
    }
    
    cache.valid = true;
  }
  
  // Trenne Verbindung schnell
  pClient->disconnect();
  NimBLEDevice::deleteClient(pClient);
  
  // Wenn kein Service gefunden oder keine Daten gelesen, markiere als fehlgeschlagen
  if(!pService || (!cache.manufacturerName.length() && !cache.modelNumber.length())) {
    cache.failed = true;
    cache.valid = false;
  }
  
  // Speichere im Cache
  gDeviceInfoCache[macAddress] = cache;
  
  // Erstelle Ergebnis-String
  String result = "";
  if(cache.manufacturerName.length() > 0) {
    result = cache.manufacturerName;
    if(cache.modelNumber.length() > 0) {
      result += " " + cache.modelNumber;
    }
  } else if(cache.modelNumber.length() > 0) {
    result = cache.modelNumber;
  }
  
  if(result.length() > 0) {
    addLogLine("Device Info für " + macAddress + ": " + result);
  } else {
    // Cache negative Ergebnis für 30 Minuten
    cache.failed = true;
    cache.valid = false;
    gDeviceInfoCache[macAddress] = cache;
  }
  
  return result;
}

// ================== GATT FreeRTOS Task ==================
// FIX: GATT-Auflösung läuft in separater Task — blockiert NICHT die Haupt-Loop
// Die Task wartet auf MAC-Adressen in der Queue und löst sie auf
static void gattTask(void* parameter) {
  GattRequest request;
  for (;;) {
    // Warte auf Anfrage aus der Queue (blockiert diese Task, nicht die Haupt-Loop)
    if (xQueueReceive(gGattQueue, &request, portMAX_DELAY) == pdTRUE) {
      String mac = String(request.mac);
      addLogLine("GATT-Task: löse " + mac + " auf...");
      String deviceInfo = readDeviceInformationService(mac);
      if (deviceInfo.length() > 0) {
        addLogLine("GATT-Task: " + mac + " → " + deviceInfo);
      } else {
        addLogLine("GATT-Task: " + mac + " → nicht auflösbar");
      }
    }
    // Kurze Pause um anderen Tasks Rechenzeit zu geben
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// Queue-Helper: MAC in GATT-Queue legen (nicht blockierend)
static void enqueueGattRequest(const String& mac) {
  if (gGattQueue == NULL) return;
  GattRequest req;
  strlcpy(req.mac, mac.c_str(), sizeof(req.mac));
  // Sende nicht-blockierend — wenn Queue voll, wird verworfen (Rate-Limiting greift)
  xQueueSend(gGattQueue, &req, 0);
}

// ---- Labels that never alarm ----
static bool isNonAlarmLabel(const String& lRaw){
  String l = lRaw;
  l.toLowerCase();
  // Apple-Geräte komplett ausschließen
  if(l.indexOf("apple")>=0) return true;
  if(l.indexOf("iphone")>=0) return true;
  if(l.indexOf("ipad")>=0) return true;
  if(l.indexOf("airtag")>=0) return true;
  if(l.indexOf("airpod")>=0) return true;
  if(l.indexOf("airpods")>=0) return true;
  if(l.indexOf("airpods pro")>=0) return true;
  if(l.indexOf("airpods max")>=0) return true;
  if(l.indexOf("beats")>=0) return true;  // Apple Tochterfirma
  if(l.indexOf("watch")>=0 && (l.indexOf("apple")>=0 || l.indexOf("series")>=0)) return true;
  if(l.indexOf("vector")>=0) return true;  // Bekannte Geräte (z.B. Anker Vector)
  // Weitere...
  return false;
}

static String toUpperMac(const String& s){
  // PERFORMANCE: In-Place uppercase
  String r;
  r.reserve(s.length() + 1);  // Pre-allocate
  for (unsigned i = 0; i < s.length(); i++) {
    char c = s[i];
    r += (char)((c >= 'a' && c <= 'z') ? (c - 32) : c);  // FIX: Cast to char!
  }
  return r;
}

// ---- BLE scan callback function ----
static void handleBleDevice(const NimBLEAdvertisedDevice* adv) {
  // NULL-Check für adv
  if (!adv) return;
  
  gBleSeenTotal++;
  gBleLastActivityMs = millis();  // Aktualisiere Aktivitäts-Zeitstempel

  std::string macStd = adv->getAddress().toString();
  String mac = toUpperMac(String(macStd.c_str()));
  int rssi = adv->getRSSI();

  bool isApple=false, isSupp=false;
  String label = bestBleLabel(adv, isApple, isSupp);
  
  // bestBleLabel() sollte bereits alle Informationen enthalten (OUI, Company ID, etc.)
  // Nur noch WiFi-Hotspot-Korrelation als Ergänzung, wenn Label noch nicht identifiziert ist
  // Prüfe ob Label nur eine MAC-Adresse ist (17 Zeichen) oder "Unknown"
  bool isOnlyMacAddress = (label.length() == 17 && label.indexOf(':') >= 0);
  
  if ((label == "Unknown" || label.length() == 0 || isOnlyMacAddress) && mac.length() == 17) {
    // Versuche WiFi-Hotspot-Korrelation
    String wifiName = findMatchingWifiName(mac);
    if(wifiName.length() > 0) {
      // Hotspot-Name gefunden - nutze ihn als Label
      label = wifiName + " (Hotspot)";
    } else if (isOnlyMacAddress) {
      // Label ist nur MAC-Adresse - bestBleLabel() sollte bereits OUI-Lookup gemacht haben
      // Falls nicht, versuche nochmal (sollte eigentlich nicht nötig sein)
      String manufacturer = lookupMacOui(mac);
      if (manufacturer.length() > 0 && label.indexOf(manufacturer) < 0) {
        // Hersteller gefunden, aber nicht im Label - füge hinzu
        label = manufacturer + " " + mac;
      }
      // Wenn kein Hersteller gefunden, bleibt label als MAC-Adresse (wird angezeigt)
    }
  
  // Sicherstellen, dass label nicht leer ist - falls doch, verwende MAC-Adresse
  if (label.length() == 0 || label == "Unknown") {
    label = mac;  // Fallback: Zeige MAC-Adresse
  }
  }

  // Wenn wir am Ende nur eine MAC als Label haben und die BLE-Adresse RANDOM ist,
  // markieren wir das explizit. Das hilft beim Debugging (und verhindert "NOT TRANSLATED"-Verwirrung).
  if (label.length() == 17 && label.indexOf(':') >= 0) {
    const bool isRandomAddr = (adv->getAddressType() != 0);
    if (isRandomAddr) {
      label = "RandomMAC " + mac;
    }
  }
  
  bool supByBrand=false;
  {
    String brandDisp;
    bool brandSupp;
    if(lookupBrand(label, brandDisp, brandSupp)){
      supByBrand = brandSupp;
      if(brandDisp.length()>0) label = brandDisp;
    }
  }

  int rssiE = emaUpdate(label, rssi);

  bool alarmRelevant = !(isApple || isNonAlarmLabel(label) || isSupp || supByBrand);
  
  // Für AirTags: Verwende eindeutige ID aus Payload statt MAC-Adresse
  // AirTags wechseln ihre MAC regelmäßig, daher brauchen wir eine stabile Identifikation
  // Prüfe ob Label bereits "AirTag" ist (wurde von bestBleLabel() gesetzt)
  String deviceKey;
  bool isAirTagDevice = (label == "AirTag" || label.indexOf("AirTag") >= 0);
  
  if(isAirTagDevice) {
    // Versuche eindeutige ID aus Payload zu extrahieren
    std::vector<uint8_t> payload = adv->getPayload();
    // Payload-Grösse prüfen
    if (payload.size() == 0 || payload.size() > 31) {
      // Ungültiger Payload - überspringen
      deviceKey = "AIRTAG:" + mac;
      label = "AirTag";
    } else {
      String airTagId = extractAirTagId(payload);
      if(airTagId.length() > 0) {
        deviceKey = "AIRTAG:" + airTagId;
        label = "AirTag";
        
        // Debug: Logge extrahierte ID (nur gelegentlich)
        static uint32_t lastAirTagIdLog = 0;
        uint32_t now = millis();
        if((int32_t)(now - lastAirTagIdLog) >= 30000) {  // Alle 30 Sekunden
          addLogLine("AIRTAG ID: MAC=" + mac + " Key=" + deviceKey + " FullID=" + airTagId);
          lastAirTagIdLog = now;
        }
      } else {
        // Fallback: Nutze MAC, aber mit AirTag-Marker
        deviceKey = "AIRTAG:" + mac;
        label = "AirTag";
      }
    }
  } else {
    // Normale Geräte: Nutze MAC-Adresse als Key
    deviceKey = "BLE:" + mac;
  }
  
  // Debug: Logge Apple-Geräte die zu gActiveDevices hinzugefügt werden
  if (isApple || label.indexOf("Apple") >= 0 || label.indexOf("apple") >= 0 || isAirTagDevice) {
    static uint32_t lastAppleUpsertLog = 0;
    uint32_t now = millis();
    if ((int32_t)(now - lastAppleUpsertLog) >= 10000) {
      addLogLine("APPLE UPSERT: MAC=" + mac + " Key=" + deviceKey + " Label='" + label + "' RSSI=" + String(rssiE) + 
                 " AlarmRelevant=" + String(alarmRelevant) + " DisplayRSSI=" + String(BLE_DISPLAY_RSSI_DBM));
      lastAppleUpsertLog = now;
    }
  }
  
  upsertDevice(deviceKey, label, "BLE", rssiE, alarmRelevant);
  
  // Während LEARN-Modus: Automatisch alle gefundenen Geräte zur Whitelist hinzufügen
  if (gMode == MODE_LEARN) {
    if (!inWhitelist(mac)) {
      gTempWhitelist.insert(mac);
      addLogLine("LEARN: Whitelist MAC " + mac + " (MAC-Whitelist: " + String(gTempWhitelist.size()) + " Einträge)");
    }
    if (!inLabelWhitelist(label)) {
      gLabelWhitelist.insert(normLabelKey(label));
      addLogLine("LEARN: Whitelist Label " + label + " (Label-Whitelist: " + String(gLabelWhitelist.size()) + " Einträge)");
    }
  }

  {
    String lkey = normLabelKey(label);
    uint8_t &hits = gConsecStrongHits[lkey];
    if (alarmRelevant && rssiE >= BLE_ALARM_RSSI_DBM) {
      if (hits < 250) hits++;
    } else {
      hits = 0;
    }
  }

  // Alarm-Trigger-Logik
  if (gMode == MODE_ARMED
      && alarmRelevant
      && !inWhitelist(mac)
      && !inLabelWhitelist(label)
      && !isDeviceMuted(label)
      && emaGet(label) >= BLE_ALARM_RSSI_DBM
      && gConsecStrongHits[normLabelKey(label)] >= ALARM_MIN_CONSEC_HITS)
  {
    if (!gAlarmActive) {
      gLastAlarmInfo  = label;
      gLastAlarmMac   = mac;
      gLastAlarmRssi  = rssiE;
      gAlarmActive    = true;
      gAlarmStartedMs = millis();
      gAlarmBlinkMs   = 0;
      muteDevice(label, ALARM_DEVICE_MUTE_MS);
      
      // Automatisch zur Whitelist hinzufügen nach Alarm
      if (!inWhitelist(mac)) {
        gTempWhitelist.insert(mac);
        addLogLine("ALARM: MAC " + mac + " zur Whitelist hinzugefügt (MAC-Whitelist: " + String(gTempWhitelist.size()) + " Einträge)");
      }
      if (!inLabelWhitelist(label)) {
        gLabelWhitelist.insert(normLabelKey(label));
        addLogLine("ALARM: Label " + label + " zur Whitelist hinzugefügt (Label-Whitelist: " + String(gLabelWhitelist.size()) + " Einträge)");
      }
      
      addLogLine("== ALARM START (BLE) == Label: " + label);
    }
  }
}

// ================== WiFi ==========================
uint32_t gLastWifiScanMs = 0;
uint32_t gWifiScanStartMs = 0;  // Zeitpunkt des letzten Scan-Starts (für Timeout)

void maybeStartWifiScan(){
  uint32_t now = millis();
  if((int32_t)(now - gLastWifiScanMs) < (int32_t)WIFI_SCAN_PERIOD_MS) return;
  
  int st = WiFi.scanComplete();
  if(st == WIFI_SCAN_RUNNING) {
    // Scan läuft noch - nicht starten
    return;
  }
  
  // Alte Ergebnisse löschen falls vorhanden
  if(st >= 0) {
    WiFi.scanDelete();
  } else if(st == WIFI_SCAN_FAILED) {
    // Vorheriger Scan fehlgeschlagen - löschen
    WiFi.scanDelete();
  }
  
  // Neuen Scan starten (async, blockiert nicht)
  // scanNetworks(true, false) = async, show_hidden=false
  int scanResult = WiFi.scanNetworks(true, false);
  gLastWifiScanMs = now;
  gWifiScanStartMs = now;  // Zeitpunkt merken für Timeout-Check
  
  // Code -1 bedeutet meist WiFi nicht bereit (z.B. wegen BLE-Konflikt)
  // Das ist OK - wir ignorieren es einfach
  if (scanResult == -1) {
    // Leise fehlschlagen - nicht jeden Versuch loggen
    static uint32_t lastFailLog = 0;
    if ((int32_t)(now - lastFailLog) >= 60000) {  // Nur alle 60 Sekunden loggen
      addLogLine("WiFi Scan: nicht verfügbar (BLE aktiv?)");
      lastFailLog = now;
    }
  } else {
    addLogLine("WiFi Scan gestartet");
  }
}
void handleWifiScanResults(){
  int n = WiFi.scanComplete();
  uint32_t now = millis();
  
  // Timeout-Check: Wenn Scan länger als 10 Sekunden läuft, abbrechen
  if (n == WIFI_SCAN_RUNNING && gWifiScanStartMs > 0) {
    uint32_t scanDuration = now - gWifiScanStartMs;
    if (scanDuration > 10000) {  // 10 Sekunden Timeout
      addLogLine("WiFi Scan TIMEOUT nach " + String(scanDuration) + "ms - abbrechen");
      WiFi.scanDelete();
      gWifiScanStartMs = 0;
      return;
    }
  }
  
  // Debug: Logge nur wichtige Status-Änderungen (reduziert Spam)
  static int lastStatusValue = -999;
  static uint32_t lastStatusLog = 0;
  static uint32_t lastFailLog = 0;  // Rate-Limiting für Fehlermeldungen
  
  // Logge nur bei Status-Änderung (nicht bei jedem Durchgang)
  if (n != lastStatusValue) {
    if (n == WIFI_SCAN_RUNNING) {
      // Läuft noch - nicht loggen (zu viel Spam)
    } else if (n == WIFI_SCAN_FAILED) {
      // Fehlermeldung nur alle 60 Sekunden loggen um Log-Spam zu vermeiden
      if ((int32_t)(now - lastFailLog) >= 60000 || lastFailLog == 0) {
        addLogLine("WiFi Scan: FEHLGESCHLAGEN (BLE aktiv?)");
        lastFailLog = now;
      }
    } else if (n < 0 && n != WIFI_SCAN_RUNNING) {
      addLogLine("WiFi Scan: Fehler " + String(n));
    } else if (n >= 0) {
      // Scan abgeschlossen - loggen nur wenn Netze gefunden
      if (n > 0) {
        addLogLine("WiFi Scan: " + String(n) + " Netze gefunden");
      }
    }
    lastStatusValue = n;
    lastStatusLog = now;
  }
  
  if(n == WIFI_SCAN_RUNNING) {
    // Scan läuft noch - nichts tun
    return;
  }
  
  // Scan ist fertig - Startzeit zurücksetzen
  gWifiScanStartMs = 0;
  
  if(n == WIFI_SCAN_FAILED) {
    // Fehler wurde bereits bei Status-Änderung geloggt (Zeile 357)
    // Hier nur aufräumen ohne erneutes Logging
    WiFi.scanDelete();
    return;
  }
  
  if(n < 0 && n != WIFI_SCAN_RUNNING && n != WIFI_SCAN_FAILED) {
    // Unbekannter Fehler (aber nicht die bekannten Konstanten)
    addLogLine("WiFi Scan unbekannter Fehler: " + String(n) + " - lösche Ergebnisse");
    WiFi.scanDelete();
    return;
  }
  
  // Scan abgeschlossen - jetzt verarbeiten
  if(n == 0) { 
    addLogLine("WiFi Scan: 0 Netze gefunden");
    WiFi.scanDelete(); 
    return; 
  }

  // Netze gefunden - zählen und verarbeiten
  if(n > 0) {
    addLogLine("WiFi Scan: " + String(n) + " Netze gefunden");
  }

  // Nur max 20 WiFi-Netze verarbeiten um nicht zu überlasten
  int maxProcess = (n > 20) ? 20 : n;
  int processed = 0;
  int openNetworksProcessed = 0;
  
  for(int i = 0; i < maxProcess; ++i){
    String bssid = toUpperMac(WiFi.BSSIDstr(i));
    int32_t rssi = WiFi.RSSI(i);
    String ssid = WiFi.SSID(i);
    if(!ssid.length()) continue;
    
    // Prüfe Verschlüsselungstyp
    wifi_auth_mode_t encType = WiFi.encryptionType(i);
    bool isOpen = (encType == WIFI_AUTH_OPEN || encType == WIFI_AUTH_WEP);
    
    // Markiere offene WLANs mit unsichtbarem Marker für rote Anzeige
    String deviceName = ssid;

    // ---- Drohnen (WiFi-SSID) ----
    // Autel sendet häufig SSIDs wie "Autel_XXXX"
    {
      String ssidLower = ssid;
      ssidLower.toLowerCase();
      if (ssidLower.startsWith("autel_")) {
        String suffix = ssid.substring(6);
        suffix.trim();
        if (suffix.length() > 0) deviceName = "Autel Drone " + suffix;
        else deviceName = "Autel Drone";
      }
    }
    if(isOpen) {
      if(encType == WIFI_AUTH_OPEN) {
        deviceName = "\xFFOPEN\xFF" + ssid;  // Unsichtbarer Marker
      } else if(encType == WIFI_AUTH_WEP) {
        deviceName = "\xFFWEP\xFF" + ssid;  // Unsichtbarer Marker
      }
      openNetworksProcessed++;
      addLogLine("WIFI OPEN in handleWifiScanResults: " + ssid + " RSSI: " + String(rssi) + 
                 " Type: " + (encType == WIFI_AUTH_OPEN ? "OPEN" : "WEP"));
    }
    
    upsertDevice("WIFI:"+bssid, deviceName, "WiFi", rssi, /*alarmRelevant*/false);
    processed++;
  }
  
  if(processed > 0) {
    addLogLine("WiFi: " + String(processed) + " Netze verarbeitet, " + String(openNetworksProcessed) + " offene");
  }

  WiFi.scanDelete();
}

// ================== DJI Remote-ID Detection (Promiscuous Mode) =================

// Prüfe ob MAC-Adresse randomisiert ist (zweites Bit im ersten Byte = 1)
static bool isRandomizedMac(const uint8_t* mac) {
  // Zweites Bit (Bit 1, 0-indexed) im ersten Byte prüfen
  // Wenn gesetzt (0x02), ist es eine locally administered address (randomisiert)
  return (mac[0] & 0x02) != 0;
}

// Extrahiere SSID-Liste aus Probe Request Frame
// Probe Request Frame Struktur: Frame Control (2) + Duration (2) + DA (6) + SA (6) + BSSID (6) + Sequence (2) + Frame Body
// Android 9+ sendet die letzten 6 verbundenen SSIDs in mehreren SSID IEs
static String extractProbeRequestSsids(const uint8_t* p, uint16_t len) {
  if (len < 24) return "";  // Mindestlänge für Management Frame Header
  
  String ssidList = "";
  uint16_t offset = 24;  // Nach Management Frame Header
  int ssidCount = 0;
  const int MAX_SSIDS = 10;  // Maximale Anzahl SSIDs (Android sendet bis zu 6)
  
  // Parse Information Elements (IEs)
  while (offset < len - 1 && ssidCount < MAX_SSIDS) {
    if (offset + 1 >= len) break;  // Sicherheitsprüfung
    
    uint8_t ieId = p[offset];
    uint8_t ieLen = p[offset + 1];
    
    // Sicherheitsprüfung: IE-Länge darf nicht über Frame-Grenze hinausgehen
    if (offset + 2 + ieLen > len) break;
    
    if (ieId == 0) {  // SSID IE (ID 0)
      if (ieLen > 0 && offset + 2 + ieLen <= len) {
        String ssid = "";
        bool hasValidChars = false;
        
        // Extrahiere SSID (kann auch leer sein für "any SSID")
        for (uint8_t i = 0; i < ieLen && i < 32; i++) {
          char c = (char)p[offset + 2 + i];
          if (c >= 32 && c <= 126) {  // Printable ASCII
            ssid += c;
            hasValidChars = true;
          } else if (c == 0) {
            // Null-Byte bedeutet "any SSID" - überspringen
            break;
          }
        }
        
        // Füge SSID hinzu wenn sie gültig ist und nicht leer
        if (hasValidChars && ssid.length() > 0) {
          // Prüfe ob SSID bereits in Liste ist (Duplikate vermeiden)
          if (ssidList.indexOf(ssid) < 0) {
            if (ssidList.length() > 0) ssidList += ",";
            ssidList += ssid;
            ssidCount++;
          }
        }
      }
    }
    
    // Nächstes IE: ID (1 Byte) + Length (1 Byte) + Data (ieLen Bytes)
    offset += 2 + ieLen;
    if (offset >= len) break;
  }
  
  return ssidList;
}

// Bestimme Gerätetyp aus SSID-Liste (Android 9+ sendet letzte 6 verbundene SSIDs)
static String inferDeviceTypeFromSsids(const String& ssidList) {
  if (ssidList.length() == 0) return "";
  
  // SSID-Liste ist komma-separiert - durchsuche jede SSID einzeln
  // Android sendet oft mehrere SSIDs (letzte 6 verbundene Netzwerke)
  String lower = ssidList;
  lower.toLowerCase();
  
  // Durchsuche alle SSIDs in der Liste (komma-separiert)
  int startPos = 0;
  while (startPos < ssidList.length()) {
    int commaPos = ssidList.indexOf(',', startPos);
    String ssid = "";
    if (commaPos >= 0) {
      ssid = ssidList.substring(startPos, commaPos);
      startPos = commaPos + 1;
    } else {
      ssid = ssidList.substring(startPos);
      startPos = ssidList.length();
    }
    
    ssid.trim();
    if (ssid.length() == 0) continue;
    
    String ssidLower = ssid;
    ssidLower.toLowerCase();
    
    // iPhone/iPad Erkennung (höchste Priorität)
    // Pattern: "iPhone", "iPad", "iPhone von [Name]", etc.
    if (ssidLower.indexOf("iphone") >= 0 || ssidLower.indexOf("ipad") >= 0) {
      return "iPhone/iPad";
    }
    
    // MacBook Erkennung
    // Pattern: "XXXX's MacBook", "MacBook Pro", "MacBook Air", etc.
    if (ssidLower.indexOf("macbook") >= 0 || 
        (ssidLower.indexOf("'s") >= 0 && ssidLower.indexOf("mac") >= 0)) {
      return "MacBook";
    }
    
    // Samsung/Galaxy Erkennung
    // Pattern: "Galaxy", "Samsung", "Galaxy S", etc.
    if (ssidLower.indexOf("galaxy") >= 0 || ssidLower.indexOf("samsung") >= 0) {
      return "Samsung";
    }
    
    // Xiaomi Erkennung
    // Pattern: "Xiaomi", "Redmi", "Mi ", "Mi-", etc.
    if (ssidLower.indexOf("xiaomi") >= 0 || 
        ssidLower.indexOf("redmi") >= 0 || 
        ssidLower.indexOf("mi ") >= 0 ||
        ssidLower.indexOf("mi-") >= 0) {
      return "Xiaomi";
    }
    
    // Huawei Erkennung
    // Pattern: "Huawei", "Honor", etc.
    if (ssidLower.indexOf("huawei") >= 0 || ssidLower.indexOf("honor") >= 0) {
      return "Huawei";
    }
    
    // Google/Pixel Erkennung
    // Pattern: "Pixel", "Google", "Nest", etc.
    if (ssidLower.indexOf("pixel") >= 0 || 
        ssidLower.indexOf("google") >= 0 ||
        ssidLower.indexOf("nest") >= 0) {
      return "Google Pixel";
    }
    
    // OnePlus Erkennung
    // Pattern: "OnePlus", "OnePlus-", etc.
    if (ssidLower.indexOf("oneplus") >= 0) {
      return "OnePlus";
    }

    // Autel Drohne (Hotspot/Remote)
    if (ssidLower.startsWith("autel_") || ssidLower.indexOf("autel") >= 0) {
      return "Autel Drone";
    }
    
    // LG Erkennung
    // Pattern: "LG-", "LG ", "LG[Model]", etc.
    if (ssidLower.indexOf("lg-") >= 0 || 
        ssidLower.indexOf("lg ") >= 0 ||
        (ssidLower.startsWith("lg") && ssidLower.length() > 2)) {
      return "LG";
    }
    
    // Sony Erkennung
    // Pattern: "Sony", "Xperia", etc.
    if (ssidLower.indexOf("sony") >= 0 || ssidLower.indexOf("xperia") >= 0) {
      return "Sony";
    }
    
    // Motorola Erkennung
    // Pattern: "Moto", "Motorola", etc.
    if (ssidLower.indexOf("moto") >= 0 || ssidLower.indexOf("motorola") >= 0) {
      return "Motorola";
    }
    
    // Lenovo Erkennung
    // Pattern: "Lenovo", "ThinkPad", etc.
    if (ssidLower.indexOf("lenovo") >= 0 || ssidLower.indexOf("thinkpad") >= 0) {
      return "Lenovo";
    }
    
    // Dell Erkennung
    // Pattern: "Dell", "Dell-", etc.
    if (ssidLower.indexOf("dell") >= 0) {
      return "Dell";
    }
    
    // HP Erkennung
    // Pattern: "HP-", "HP ", "HP[Model]", etc.
    if (ssidLower.indexOf("hp-") >= 0 || 
        ssidLower.indexOf("hp ") >= 0 ||
        (ssidLower.startsWith("hp") && ssidLower.length() > 2)) {
      return "HP";
    }
    
    // Asus Erkennung
    // Pattern: "ASUS", "Asus", "ASUS-", etc.
    if (ssidLower.indexOf("asus") >= 0) {
      return "ASUS";
    }
    
    // Acer Erkennung
    // Pattern: "Acer", "Acer-", etc.
    if (ssidLower.indexOf("acer") >= 0) {
      return "Acer";
    }
    
    // Microsoft Surface Erkennung
    // Pattern: "Surface", "Surface-", etc.
    if (ssidLower.indexOf("surface") >= 0) {
      return "Surface";
    }
    
    // iPad spezifisch (falls nicht schon als iPhone/iPad erkannt)
    if (ssidLower.indexOf("ipad") >= 0) {
      return "iPad";
    }
    
    // Apple Watch (Hotspot)
    if (ssidLower.indexOf("apple watch") >= 0 || ssidLower.indexOf("watch") >= 0) {
      return "Apple Watch";
    }
  }
  
  return "";  // Kein spezifischer Typ erkannt
}

// Promiscuous Mode Callback für DJI Remote-ID Detection + WiFi Probe Request Analysis
// Wird im IRAM ausgeführt (Performance-kritisch)
void IRAM_ATTR djiWifiSniffer(void *buff, wifi_promiscuous_pkt_type_t type) {
  // Nur Management Frames verarbeiten
  if (type != WIFI_PKT_MGMT) return;
  
  const wifi_promiscuous_pkt_t *pkt = (wifi_promiscuous_pkt_t *)buff;
  const uint8_t *p = pkt->payload;
  const uint16_t len = pkt->rx_ctrl.sig_len;
  
  if (len < 24) return;  // Mindestlänge für Management Frame Header
  
  // Frame Control analysieren (erste 2 Bytes)
  uint16_t frameControl = p[0] | (p[1] << 8);
  uint8_t frameType = (frameControl >> 2) & 0x03;      // Bits 2-3: Type
  uint8_t frameSubtype = (frameControl >> 4) & 0x0F;   // Bits 4-7: Subtype
  
  // Probe Request Frame: Type=0 (Management), Subtype=4 (Probe Request)
  if (frameType == 0 && frameSubtype == 4) {
    // Probe Request erkannt
    if (len >= 24) {
      // SA (Source Address) ist bei Offset 10 im Management Frame
      // Management Frame: Frame Control (2) + Duration (2) + DA (6) + SA (6) + ...
      const uint8_t* sa = (const uint8_t*)(p + 10);

      // Im ISR: nur Bytes kopieren (keine String-Operationen, kein Heap).
      TickType_t nowTicks = xTaskGetTickCountFromISR();
      if (!gProbeRequestData.valid || (nowTicks - gProbeRequestData.timestampTicks) > pdMS_TO_TICKS(2000)) {
        gProbeSeq++;  // begin write (odd)
        memcpy((void*)gProbeRequestData.sa, sa, 6);
        gProbeRequestData.rssi = pkt->rx_ctrl.rssi;
        gProbeRequestData.timestampTicks = nowTicks;
        gProbeRequestData.frameLen = (len > SNIFFER_FRAME_MAX) ? SNIFFER_FRAME_MAX : len;
        memcpy((void*)gProbeRequestData.frame, p, gProbeRequestData.frameLen);
        gProbeRequestData.valid = true;
        gProbeRequestData.processed = false;
        gProbeSeq++;  // end write (even)
      }
    }
    return;  // Probe Request verarbeitet, weiter mit DJI-Check
  }
  
  // DJI Remote-ID Detection (nur wenn nicht Probe Request)
  // Mindestlänge prüfen (Management Frame Header + NAN-Cluster + Payload)
  if (len < 60) return;
  
  // Prüfe auf NAN-Cluster im A3-Feld (Offset 16 im Management Frame)
  // Management Frame Struktur: Frame Control (2) + Duration (2) + DA (6) + SA (6) + BSSID (6) + ...
  if (memcmp(p + 16, DJI_NAN_CLUSTER, 6) == 0) {
    // NAN-Cluster gefunden - prüfe auf Open-Drone-ID Payload
    // Aircraft-Type Byte ist bei Offset 60 (ASTM F3411 Standard)
    if (len > 60) {
      uint8_t aircraftType = p[60];
      int8_t rssi = pkt->rx_ctrl.rssi;
      
      // Im ISR: nur Bytes kopieren (keine String-Operationen, kein Heap).
      TickType_t nowTicks = xTaskGetTickCountFromISR();
      if (!gDjiDetection.valid || (nowTicks - gDjiDetection.timestampTicks) > pdMS_TO_TICKS(2000)) {
        gDjiSeq++;  // begin write (odd)
        memcpy((void*)gDjiDetection.sa, p + 10, 6);
        gDjiDetection.aircraftType = aircraftType;
        gDjiDetection.rssi = rssi;
        gDjiDetection.timestampTicks = nowTicks;
        gDjiDetection.valid = true;
        gDjiDetection.processed = false;
        gDjiSeq++;  // end write (even)
      }
    }
  }
}

// Verarbeite Probe Request Detection (wird im Loop aufgerufen)
void processProbeRequestDetection() {
  if (gProbeRequestData.valid && !gProbeRequestData.processed) {
    // Lock-freies Snapshot-Lesen via Seq-Handshake
    ProbeRequestData snap;
    uint32_t s1 = gProbeSeq;
    if (s1 & 1) return;  // ISR schreibt gerade
    snap = gProbeRequestData;
    uint32_t s2 = gProbeSeq;
    if (s1 != s2 || (s2 & 1)) return;  // inkonsistent, nächster Loop-Tick

    // Markiere als verarbeitet (wenn ISR parallel schreibt, ist das ok; schlimmstenfalls wird 2x geparst)
    gProbeRequestData.processed = true;

    uint32_t now = millis();
    TickType_t nowTicks = xTaskGetTickCount();
    if ((nowTicks - snap.timestampTicks) < pdMS_TO_TICKS(5000)) {
      // MAC string (nur im Loop, nicht im ISR)
      char macC[18];
      macBytesToCstr(snap.sa, macC);
      String mac = String(macC);

      // Extrahiere SSID-Liste jetzt im Loop (String-OK)
      String ssidList = extractProbeRequestSsids(snap.frame, snap.frameLen);

      // Bestimme Gerätetyp aus SSID-Liste (Android 9+ sendet letzte 6 verbundene SSIDs)
      String deviceType = inferDeviceTypeFromSsids(ssidList);
      
      // Speichere in Cache (für Korrelation mit BLE-MACs)
      if (deviceType.length() > 0) {
        gProbeRequestCache[mac] = deviceType;
        
        // Debug-Logging (nur bei erfolgreicher Erkennung)
        static uint32_t lastProbeLog = 0;
        if ((int32_t)(now - lastProbeLog) >= 10000) {  // Alle 10 Sekunden
          addLogLine("PROBE REQUEST: MAC=" + mac + 
                     " Type=" + deviceType + 
                     " SSIDs=[" + ssidList + "]" +
                     " RSSI=" + String(snap.rssi));
          lastProbeLog = now;
        }
      } else if (ssidList.length() > 0) {
        // SSIDs gefunden, aber kein spezifischer Typ erkannt
        // Reduziertes Logging (nur alle 60 Sekunden) um Spam zu vermeiden
        static uint32_t lastProbeLog = 0;
        if ((int32_t)(now - lastProbeLog) >= 60000) {  // Alle 60 Sekunden
          addLogLine("PROBE REQUEST: MAC=" + mac + 
                     " SSIDs=[" + ssidList + "]" +
                     " (Typ nicht erkannt)");
          lastProbeLog = now;
        }
      }
      
      // Prüfe ob MAC randomisiert ist (zweites Bit im ersten Byte)
      bool isRandom = isRandomizedMac(snap.sa);
      if (isRandom && deviceType.length() == 0) {
        // Randomisierte MAC, aber kein Typ erkannt - markiere als "Random MAC"
        gProbeRequestCache[mac] = "Random MAC";
        
        static uint32_t lastRandomLog = 0;
        if ((int32_t)(now - lastRandomLog) >= 30000) {  // Alle 30 Sekunden
          addLogLine("PROBE REQUEST: Random MAC=" + mac);
          lastRandomLog = now;
        }
      }
    }

    // Wenn Snapshot alt ist: Reset
    if ((nowTicks - snap.timestampTicks) >= pdMS_TO_TICKS(5000)) {
      gProbeRequestData.valid = false;
    }
  }
}

// Korreliere BLE-MAC mit WiFi Probe Request Daten
static String findProbeRequestMatch(const String& bleMac) {
  // Direkte MAC-Übereinstimmung
  auto it = gProbeRequestCache.find(bleMac);
  if (it != gProbeRequestCache.end()) {
    return it->second;
  }
  
  // Prüfe auch OUI-Übereinstimmung (erste 3 Bytes)
  if (bleMac.length() >= 8) {
    String bleOui = bleMac.substring(0, 8);  // "XX:XX:XX"
    
    for (auto cacheIt = gProbeRequestCache.begin(); cacheIt != gProbeRequestCache.end(); ++cacheIt) {
      if (cacheIt->first.length() >= 8) {
        String probeOui = cacheIt->first.substring(0, 8);
        if (bleOui == probeOui) {
          // OUI stimmt überein - könnte das gleiche Gerät sein
          return cacheIt->second;
        }
      }
    }
  }
  
  return "";
}

// Verarbeite DJI-Detection (wird im Loop aufgerufen)
void processDjiDetection() {
  // Prüfe ob neue Detection vorhanden ist
  if (gDjiDetection.valid && !gDjiDetection.processed) {
    // Lock-freies Snapshot-Lesen via Seq-Handshake
    DjiDetection snap;
    uint32_t s1 = gDjiSeq;
    if (s1 & 1) return;  // ISR schreibt gerade
    snap = gDjiDetection;
    uint32_t s2 = gDjiSeq;
    if (s1 != s2 || (s2 & 1)) return;  // inkonsistent, nächster Loop-Tick

    // Markiere als verarbeitet (wenn ISR parallel schreibt, ist das ok)
    gDjiDetection.processed = true;

    // Prüfe ob Detection noch aktuell ist (max 5 Sekunden alt)
    uint32_t now = millis();
    TickType_t nowTicks = xTaskGetTickCount();
    if ((nowTicks - snap.timestampTicks) < pdMS_TO_TICKS(5000)) {
      // DJI Modell aus Aircraft-Type bestimmen (nur im Loop, nicht ISR)
      String model = "DJI Unknown";
      switch (snap.aircraftType) {
        case 0x01: model = "DJI Mini"; break;
        case 0x02: model = "DJI Mini 2"; break;
        case 0x03: model = "DJI Mini 3"; break;
        case 0x04: model = "DJI Air 2"; break;
        case 0x05: model = "DJI Air 2S"; break;
        case 0x06: model = "DJI Mavic 3"; break;
        case 0x07: model = "DJI Mavic Pro"; break;
        case 0x08: model = "DJI Phantom"; break;
        case 0x09: model = "DJI Inspire"; break;
        case 0x0A: model = "DJI FPV"; break;
        default:
          if (snap.aircraftType >= 0x0B && snap.aircraftType <= 0xFF) {
            model = "DJI Other (0x" + String(snap.aircraftType, HEX) + ")";
          }
          break;
      }

      // Key = "DJI:<MAC>"
      char macC[18];
      macBytesToCstr(snap.sa, macC);
      String key = "DJI:" + String(macC);

      // Füge DJI-Drohne zu gActiveDevices hinzu
      bool alarmRelevant = (snap.rssi >= DJI_ALARM_RSSI_DBM);
      upsertDevice(key, model, "DJI", snap.rssi, alarmRelevant);
      
      // Debug-Logging
      static uint32_t lastDjiLog = 0;
      if ((int32_t)(now - lastDjiLog) >= 10000) {  // Alle 10 Sekunden
        addLogLine("DJI DETECTED: " + model + " RSSI: " + String(snap.rssi) + 
                   " Alarm: " + String(alarmRelevant));
        lastDjiLog = now;
      }
      
      // Trigger Alarm falls RSSI über Schwelle
      if (alarmRelevant && !gAlarmActive && gMode == MODE_ARMED) {
        gAlarmActive = true;
        gAlarmStartedMs = now;
        gLastAlarmInfo = model;
        gLastAlarmMac = String(macC);
        gLastAlarmRssi = snap.rssi;
        addLogLine("== ALARM: DJI Drohne erkannt == " + model);
      }
    }

    // Wenn Snapshot alt ist: Reset
    if ((nowTicks - snap.timestampTicks) >= pdMS_TO_TICKS(5000)) {
      gDjiDetection.valid = false;  // Reset für nächste Detection
    }
  }
}

// Aktiviere/Deaktiviere Promiscuous Mode periodisch
void manageDjiPromiscuousMode() {
  uint32_t now = millis();
  
  if (!gDjiPromiscuousActive) {
    // Prüfe ob es Zeit ist, Promiscuous Mode zu aktivieren
    if ((int32_t)(now - gDjiLastActivationMs) >= (int32_t)DJI_PROMISCUOUS_INTERVAL_MS) {
      // Aktiviere Promiscuous Mode
      // WICHTIG: Normale WiFi-Scans müssen pausiert werden
      int scanStatus = WiFi.scanComplete();
      if (scanStatus != WIFI_SCAN_RUNNING) {
        // WiFi-Scan läuft nicht - kann Promiscuous Mode aktivieren
        esp_wifi_set_channel(DJI_CHANNEL, WIFI_SECOND_CHAN_NONE);
        esp_wifi_set_promiscuous(true);
        esp_wifi_set_promiscuous_rx_cb(djiWifiSniffer);
        gDjiPromiscuousActive = true;
        gDjiPromiscuousStartMs = now;
        gDjiLastActivationMs = now;
        addLogLine("DJI Promiscuous Mode: AKTIVIERT (Channel " + String(DJI_CHANNEL) + ")");
      }
    }
  } else {
    // Prüfe ob Promiscuous Mode deaktiviert werden soll
    if ((int32_t)(now - gDjiPromiscuousStartMs) >= (int32_t)DJI_PROMISCUOUS_DURATION_MS) {
      // Deaktiviere Promiscuous Mode
      esp_wifi_set_promiscuous_rx_cb(nullptr);
      esp_wifi_set_promiscuous(false);
      gDjiPromiscuousActive = false;
      addLogLine("DJI Promiscuous Mode: DEAKTIVIERT");
    }
  }
}

// ================== Adaptive BLE Scanning =================

// Passe BLE-Scan-Parameter basierend auf Aktivität an
void adjustBleScanParams() {
  if (!gScan) return;  // BLE noch nicht initialisiert
  
  uint32_t now = millis();
  
  // Prüfe regelmäßig (alle 10 Sekunden) die Aktivität
  if ((int32_t)(now - gBleActivityCheckMs) >= (int32_t)BLE_ACTIVITY_CHECK_INTERVAL_MS) {
    gBleActivityCheckMs = now;
    
    // Berechne Paket-Rate seit letzter Prüfung
    uint32_t packetsSinceLastCheck = gBleSeenTotal - gBlePacketsLastCheck;
    gBlePacketsLastCheck = gBleSeenTotal;
    
    // Berechne Zeit seit letzter Aktivität
    uint32_t timeSinceActivity = now - gBleLastActivityMs;
    
    // Entscheide ob HIGH oder LOW Mode
    bool shouldBeHigh = false;
    
    if (timeSinceActivity < BLE_ACTIVITY_THRESHOLD_MS) {
      // Kürzlich Aktivität → HIGH Mode
      shouldBeHigh = true;
    } else if (packetsSinceLastCheck >= BLE_MIN_PACKETS_FOR_HIGH) {
      // Genug Pakete in letzter Zeit → HIGH Mode
      shouldBeHigh = true;
    }
    // Ansonsten: LOW Mode (spart Strom)
    
    // Wechsle Mode nur wenn nötig
    if (shouldBeHigh && gBleScanMode != BLE_MODE_HIGH) {
      // Wechsel zu HIGH Mode
      if (!gScan) return;  // NULL-Check
      gScan->stop();
      delay(50);  // Kurz warten
      gScan->setInterval(BLE_SCAN_INTERVAL_HIGH);
      gScan->setWindow(BLE_SCAN_WINDOW_HIGH);
      gScan->start(0, false);
      gBleScanMode = BLE_MODE_HIGH;
      addLogLine("BLE: Wechsel zu HIGH Mode (50% Duty-Cycle, ~50-60 mA)");
    } else if (!shouldBeHigh && gBleScanMode != BLE_MODE_LOW) {
      // Wechsel zu LOW Mode
      if (!gScan) return;  // NULL-Check
      gScan->stop();
      delay(50);  // Kurz warten
      gScan->setInterval(BLE_SCAN_INTERVAL_LOW);
      gScan->setWindow(BLE_SCAN_WINDOW_LOW);
      gScan->start(0, false);
      gBleScanMode = BLE_MODE_LOW;
      addLogLine("BLE: Wechsel zu LOW Mode (20% Duty-Cycle, ~30-40 mA) - Stromsparend");
    }
  }
}

// ================== LD1020 Sensor-Auswertung =================

bool isLd1020Muted() {
  return (int32_t)(millis() - gLd1020MuteUntilMs) < 0;
}

void checkLd1020Sensor() {
  static uint32_t lastStatusLog = 0;
  static bool lastLoggedState = false;
  
  if (!gRadarEnabled) {
    return;
  }

  if (isLd1020Muted()) {
    return;  // Sensor ist gemutet
  }

  // Stabilitätsprüfung: Pin mehrfach lesen um Störungen zu filtern
  // Verhindert Fehltriggers durch statische Elektrizität oder kurze Berührungen
  bool readings[3];
  readings[0] = digitalRead(LD1020_PIN);
  delayMicroseconds(100);  // Kurze Pause zwischen Lesungen
  readings[1] = digitalRead(LD1020_PIN);
  delayMicroseconds(100);
  readings[2] = digitalRead(LD1020_PIN);
  
  // Pin muss mindestens 2x den gleichen Wert haben (Mehrheitsentscheidung)
  bool currentState = (readings[0] && readings[1]) || (readings[1] && readings[2]) || (readings[0] && readings[2]);
  bool triggerState = LD1020_TRIGGER_ON_HIGH ? currentState : !currentState;
  uint32_t now = millis();
  
  // Logging: Status-Updates alle 10 Sekunden oder bei Zustandsänderungen
  bool stateChangedForLogging = (triggerState != lastLoggedState);
  if (stateChangedForLogging && (int32_t)(now - lastStatusLog) >= 3000) {
    addLogLine("LD1020: Status=" + String(triggerState ? "BEWEGUNG" : "KEINE_BEWEGUNG") + 
               " GPIO=" + String(currentState ? "HIGH" : "LOW") + 
               " Hits=" + String(gLd1020ConsecHits) + "/" + String(LD1020_MIN_CONSEC_HITS));
    lastLoggedState = triggerState;
    lastStatusLog = now;
  } else if ((int32_t)(now - lastStatusLog) >= 10000) {
    addLogLine("LD1020: Status=" + String(triggerState ? "BEWEGUNG" : "KEINE_BEWEGUNG") + 
               " GPIO=" + String(currentState ? "HIGH" : "LOW") + 
               " Hits=" + String(gLd1020ConsecHits) + "/" + String(LD1020_MIN_CONSEC_HITS));
    lastStatusLog = now;
  }
  
  // Debounce: Zustandsänderungen ignorieren, die zu schnell aufeinander folgen
  bool stateChanged = false;
  if (gLd1020LastState != triggerState) {
    if ((int32_t)(now - gLd1020LastStateMs) < (int32_t)LD1020_DEBOUNCE_MS) {
      return;  // Zu schnell - ignoriere
    }
    
    stateChanged = true;
    gLd1020LastState = triggerState;
    gLd1020LastStateMs = now;
    gLd1020LastStateChangeMs = now;
  }
    
  // Verbesserte Alarm-Trigger-Logik
    if (triggerState) {
    // Bewegung erkannt
    
    // Cooldown-Check: Ignoriere Bewegung wenn noch in Cooldown-Phase nach Alarm
    uint32_t timeSinceLastAlarm = (gLd1020LastAlarmMs > 0) ? (now - gLd1020LastAlarmMs) : 999999;
    if (timeSinceLastAlarm < LD1020_POST_ALARM_COOLDOWN_MS) {
      // Noch in Cooldown - ignoriere Bewegung
      return;
    }
    
    // Wenn Bewegung gerade beginnt (LOW->HIGH Zustandsänderung), starte Zeitfenster
    if (stateChanged && gLd1020MovementStartMs == 0) {
      gLd1020MovementStartMs = now;
      gLd1020FirstHitMs = now;
      gLd1020ContinuousStartMs = now;  // Start der kontinuierlichen Bewegung
      gLd1020ConsecHits = 1;  // Erste Zustandsänderung = 1 Hit
      addLogLine("LD1020: BEWEGUNG erkannt! (Zustandsänderung - Hit 1/" + String(LD1020_MIN_CONSEC_HITS) + ")");
    } else if (gLd1020MovementStartMs > 0) {
      // Bewegung läuft bereits
      uint32_t movementDuration = now - gLd1020MovementStartMs;
      uint32_t continuousDuration = now - gLd1020ContinuousStartMs;
      
      // WICHTIG: Zähle Hit nur bei Zustandsänderungen (LOW->HIGH), nicht zeitbasiert!
      if (stateChanged) {
        // Zustandsänderung erkannt - zähle als Hit
        uint32_t timeSinceFirstHit = now - gLd1020FirstHitMs;
        
        // Prüfe ob Zeitfenster noch aktiv ist
        if (timeSinceFirstHit > LD1020_HIT_WINDOW_MS) {
          // Zeitfenster abgelaufen - neues Zeitfenster starten
          gLd1020FirstHitMs = now;
          gLd1020ConsecHits = 1;
          addLogLine("LD1020: Zeitfenster abgelaufen - neues Zeitfenster gestartet (Hit 1/" + String(LD1020_MIN_CONSEC_HITS) + ")");
    } else {
          // Innerhalb des Zeitfensters - zähle Hit bei Zustandsänderung
          if (gLd1020ConsecHits < LD1020_MAX_HITS) {
            gLd1020ConsecHits++;
            addLogLine("LD1020: Zustandsänderung erkannt - Hit " + String(gLd1020ConsecHits) + "/" + String(LD1020_MIN_CONSEC_HITS) + 
                       " (Dauer: " + String(movementDuration) + "ms, Kontinuierlich: " + String(continuousDuration) + "ms)");
          }
    }
  }
  
      // Prüfe Alarm-Bedingungen (verschärft):
      // 1. Mindestanzahl Zustandsänderungen (Hits) erreicht
      // 2. Bewegung hält mindestens MIN_MOVEMENT_MS an
      // 3. Bewegung ist kontinuierlich (keine Unterbrechung) für mindestens MIN_CONTINUOUS_MS
      // 4. Kein Alarm bereits aktiv
      if (gLd1020ConsecHits >= LD1020_MIN_CONSEC_HITS && 
          movementDuration >= LD1020_MIN_MOVEMENT_MS &&
          continuousDuration >= LD1020_MIN_CONTINUOUS_MS &&
          !gAlarmActive) {
        if (gMode == MODE_ARMED) {
          // Alarm auslösen
          gLastAlarmInfo = "LD1020 (Radar/Licht)";
          gLastAlarmMac = "";
          gLastAlarmRssi = -100;
          gAlarmActive = true;
          gAlarmStartedMs = now;
          gAlarmBlinkMs = 0;
          gLd1020MuteUntilMs = now + LD1020_MUTE_MS;
          gLd1020LastAlarmMs = now;  // Cooldown starten
          addLogLine("== ALARM START (LD1020) == Zustandsänderungen:" + String(gLd1020ConsecHits) + 
                     " Dauer:" + String(movementDuration) + "ms Kontinuierlich:" + String(continuousDuration) + "ms");
          
          // Reset für nächsten Zyklus
          gLd1020ConsecHits = 0;
          gLd1020MovementStartMs = 0;
          gLd1020FirstHitMs = 0;
          gLd1020ContinuousStartMs = 0;
        } else {
          // LEARN-Modus: Zeige dass Trigger erkannt wurde
          addLogLine("LD1020: BEWEGUNG erkannt! (LEARN-Modus - würde Alarm auslösen) Hits:" + 
                     String(gLd1020ConsecHits) + " Dauer:" + String(movementDuration) + "ms");
        }
      }
    }
  } else {
    // Keine Bewegung erkannt - Bewegung wurde unterbrochen
    
    // Wenn Bewegung vorher aktiv war, prüfe Reset-Bedingung
    if (gLd1020MovementStartMs > 0) {
      uint32_t inactiveDuration = now - gLd1020LastStateMs;
      
      // Wenn Bewegung unterbrochen wird, resetten kontinuierliche Zeit
      gLd1020ContinuousStartMs = 0;
      
      if (inactiveDuration >= LD1020_RESET_AFTER_MS) {
        // Lange genug inaktiv - komplett resetten
    if (gLd1020ConsecHits > 0) {
          addLogLine("LD1020: Hits zurückgesetzt (keine Bewegung mehr seit " + String(inactiveDuration) + "ms)");
        }
        gLd1020ConsecHits = 0;
        gLd1020MovementStartMs = 0;
        gLd1020FirstHitMs = 0;
        gLd1020ContinuousStartMs = 0;
      }
    } else {
      // Keine vorherige Bewegung - alles auf 0
      gLd1020ConsecHits = 0;
      gLd1020MovementStartMs = 0;
      gLd1020FirstHitMs = 0;
      gLd1020ContinuousStartMs = 0;
    }
  }
}

// ================== Display =======================

// Helles Grau für Text (RGB565: RGB(200, 200, 200) ≈ 0xC618)
#define TEXT_GRAY 0xC618
// Dunkles Grau für Text im Alarm-Modus (RGB565: RGB(64, 64, 64) ≈ 0x2104) - besserer Kontrast auf Orange
#define DARK_TEXT_GRAY 0x2104
// Sehr dunkles Grau (RGB565: RGB(16, 16, 16) ≈ 0x1082) - aktuell nicht als Screen-Background genutzt
#define VERY_DARK_GRAY 0x1082
// Extrem dunkles Grau für LEARN-Modus (RGB565: RGB(4, 4, 4) ≈ 0x0020) - fast schwarz
// Berechnung: R=4>>3=0, G=4>>2=1, B=4>>3=0 → (0<<11)|(1<<5)|0 = 0x0020
#define EXTREME_DARK_GRAY 0x0020
// Reines Schwarz (RGB565: 0x0000) für DontPanik/LEARN Hintergrund
#define PURE_BLACK 0x0000
// Türkis für AirTags (RGB565: R=0, G=255, B=255 = 0x07FF)
#define TURQUOISE 0x07FF
// Orange für DJI-Drohnen (RGB565: R=255, G=165, B=0 = 0xFD20)
#define DJI_ORANGE 0xFD20
// Violett für Apple-Geräte (RGB565: R=160, G=0, B=160 = 0x8010)
#define APPLE_VIOLET 0x8010
// Helles Grau für LEARN-Modus Start (RGB565: RGB(128, 128, 128))
// Berechnung: R=128>>3=16, G=128>>2=32, B=128>>3=16
// RGB565 = (16<<11) | (32<<5) | 16 = 0x8000 | 0x0400 | 0x10 = 0x8410
#define LEARN_START_GRAY 0x8410
// Leuchtendes Orange für Alarm-Hintergrund (RGB565 Format: 5 Bits Rot, 6 Bits Grün, 5 Bits Blau)
// Bekannter RGB565 Orange-Wert: 0xFC00 (entspricht RGB(248, 128, 0))
// Falls das nicht funktioniert, könnte die Bibliothek BGR565 statt RGB565 verwenden
#define DARK_ORANGE 0xFC00
// Hellgrau für offene WLANs (RGB565: RGB(165, 165, 165) = 0xAD55)
#define LIGHT_GRAY 0xAD55
// Dunkleres Grau für MAC-Adressen als Kontrast zu normalem Text (RGB565: RGB(128,128,128) = 0x8410)
#define MAC_GRAY 0x8410

uint16_t getBgColor(){
  if (gAlarmActive)       return DARK_ORANGE;              // Alarm (dunkles Orange)

  // DontPanik (ARMED ohne Alarm): schwarzer Hintergrund
  if (gMode == MODE_ARMED) return PURE_BLACK;

  // LEARN / "Searchin": reines Schwarz
  return PURE_BLACK;
}

// Kürze Gerätenamen für Display
static String truncateDeviceName(const String& name, int maxLen = 27) {
  String result = name;
  
  // Schnelle Prüfe ob es eine MAC-Adresse enthält (Format: XX:XX:XX:XX:XX:XX = 17 Zeichen)
  // Einfache Prüfung: Länge 17 und enthält Doppelpunkte
  bool containsMacAddress = false;
  int macIndex = -1;
  if (result.length() >= 17) {
    // Prüfe ob irgendwo im String eine MAC-Adresse steht (17 Zeichen mit Doppelpunkten)
    // Suche nach einem Pattern das wie "XX:XX:XX:XX:XX:XX" aussieht
    for (int i = 0; i <= result.length() - 17; i++) {
      // Schnelle Prüfung: Wenn bei Position i ein Hex-Zeichen steht und nach 2 Zeichen ein ':'
      char c0 = result.charAt(i);
      char c2 = (i + 2 < result.length()) ? result.charAt(i + 2) : '\0';
      if (((c0 >= '0' && c0 <= '9') || (c0 >= 'A' && c0 <= 'F') || (c0 >= 'a' && c0 <= 'f')) && 
          c2 == ':') {
        // Potenzielle MAC-Adresse gefunden - prüfe ob das Muster passt
        bool isMac = true;
        for (int j = 0; j < 17 && (i + j) < result.length(); j++) {
          char c = result.charAt(i + j);
          if (j % 3 == 2) {
            if (c != ':') {
              isMac = false;
              break;
            }
          } else {
            if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f'))) {
              isMac = false;
              break;
            }
          }
        }
        if (isMac && (i + 17) <= result.length()) {
          containsMacAddress = true;
          macIndex = i;
          break;  // Gefunden, keine weitere Suche nötig
        }
      }
    }
  }
  
  // "Manufacturer:" Präfix komplett entfernen, nur den Namen dahinter zeigen
  if (result.indexOf("Manufacturer:") >= 0) {
    result = result.substring(13);  // "Manufacturer:" ist 13 Zeichen lang
  }
  
  // Wenn leer, zeige "Unknown", ansonsten maximale Länge verwenden
  if (result.length() == 0) {
    result = "Unknown";
  } else if (result.length() > maxLen && containsMacAddress) {
    // Enthält eine vollständige MAC-Adresse, aber der Gesamtstring ist zu lang für das Display.
    // Wichtig: MAC soll IMMER vollständig sichtbar bleiben; deshalb kürzen wir nur den Prefix.
    if (macIndex >= 0 && (macIndex + 17) <= result.length() && maxLen >= 17) {
      String mac = result.substring(macIndex, macIndex + 17);
      String prefix = result.substring(0, macIndex);
      prefix.trim();

      // Wenn Prefix leer oder zu lang: nur MAC anzeigen
      if (prefix.length() == 0) {
        result = mac;
      } else {
        int prefixMax = maxLen - 1 - mac.length(); // 1 für Leerzeichen
        if (prefixMax <= 0) {
          result = mac;
        } else if (prefix.length() <= prefixMax) {
          result = prefix + " " + mac;
        } else {
          // Prefix mit Punkt abkürzen, MAC bleibt komplett
          int cut = prefixMax;
          if (cut < 2) {
            result = mac;
          } else {
            result = prefix.substring(0, cut - 1) + ". " + mac;
          }
        }
      }
    }
  } else if (result.length() > maxLen && !containsMacAddress) {
    // Kürze nur wenn wirklich zu lang UND keine vollständige MAC-Adresse enthalten ist.
    // Spezialfall: Labels wie "Huawei DD:EE:FF" (nur MAC-Suffix) sollen das Suffix behalten,
    // weil es das nützlichste Unterscheidungsmerkmal ist.
    bool endsWithMacSuffix = false;
    if (result.length() >= 8) {
      int start = result.length() - 8;  // "DD:EE:FF"
      char c0 = result.charAt(start + 0);
      char c1 = result.charAt(start + 1);
      char c2 = result.charAt(start + 2);
      char c3 = result.charAt(start + 3);
      char c4 = result.charAt(start + 4);
      char c5 = result.charAt(start + 5);
      char c6 = result.charAt(start + 6);
      char c7 = result.charAt(start + 7);
      auto isHex = [](char c) {
        return (c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f');
      };
      endsWithMacSuffix = isHex(c0) && isHex(c1) && c2 == ':' && isHex(c3) && isHex(c4) && c5 == ':' && isHex(c6) && isHex(c7);
    }

    if (endsWithMacSuffix && maxLen > 10) {
      String suffix = result.substring(result.length() - 8);  // "DD:EE:FF"
      int prefixLen = maxLen - 1 - suffix.length();           // 1 Zeichen für "."
      if (prefixLen < 1) prefixLen = 1;
      result = result.substring(0, prefixLen) + "." + suffix;
    } else {
      result = result.substring(0, maxLen - 1) + ".";
    }
  }
  // Wenn MAC-Adresse enthalten ist, nicht kürzen (auch wenn länger als maxLen)
  
  // Rückgabe: sollte jetzt bis zu maxLen Zeichen enthalten (oder vollständig wenn MAC-Adresse)
  return result;
}

// Grobe Distanz-Schätzung aus RSSI (cm), ohne Floating-Point.
// Werte sind grob kalibriert und reichen für "Nähe/ferne" Anzeige.
static String estimateDistanceStringFromRssi(int rssi) {
  if (rssi >= 0 || rssi < -120) return "-";

  struct Pt { int rssi; int cm; };
  static const Pt pts[] = {
    {-40, 30},
    {-50, 80},
    {-60, 150},
    {-70, 300},
    {-80, 500},
    {-90, 800},
    {-100, 1200},
  };

  // Clamp
  if (rssi >= pts[0].rssi) {
    int cm = pts[0].cm;
    return String(cm / 100) + "." + String((cm % 100) / 10) + " m";
  }
  const int last = (int)(sizeof(pts) / sizeof(pts[0])) - 1;
  if (rssi <= pts[last].rssi) {
    int cm = pts[last].cm;
    return String(cm / 100) + "." + String((cm % 100) / 10) + " m";
  }

  // Linear interpolate between surrounding points
  for (int i = 0; i < last; i++) {
    if (rssi <= pts[i].rssi && rssi >= pts[i + 1].rssi) {
      int r1 = pts[i].rssi, r2 = pts[i + 1].rssi;
      int c1 = pts[i].cm,   c2 = pts[i + 1].cm;
      int num = (rssi - r1) * (c2 - c1);
      int den = (r2 - r1);  // negative
      int cm = c1 + (den != 0 ? (num / den) : 0);
      if (cm < 0) cm = 0;
      return String(cm / 100) + "." + String((cm % 100) / 10) + " m";
    }
  }

  return "-";
}

// ================== Akku-Messung =================
// Ungefähre Spannungsmessung über ADC (GPIO 34).
// Falls kein Spannungsteiler angeschlossen: zeigt raw-Wert als Näherung.
#define BATTERY_ADC_PIN   34
#define BATTERY_V_MIN     3.30f  // LiPo leer
#define BATTERY_V_MAX     4.20f  // LiPo voll
#define BATTERY_SAMPLES   16

float readBatteryVoltage() {
  uint32_t raw = 0;
  for (int i = 0; i < BATTERY_SAMPLES; i++) {
    raw += analogReadMilliVolts(BATTERY_ADC_PIN);
  }
  raw /= BATTERY_SAMPLES;
  // Annahme: Spannungsteiler 2:1 (üblich bei ESP32-Boards mit Akku-Anschluss)
  // Falls kein Teiler vorhanden: zeigt ~1.65V bei 3.3V Versorgung → als "N/A" erkennbar
  return (raw * 2.0f) / 1000.0f;
}

int batteryPercent() {
  float v = readBatteryVoltage();
  if (v < 2.0f || v > 5.0f) return -1;  // unplausibel → N/A
  int pct = (int)((v - BATTERY_V_MIN) / (BATTERY_V_MAX - BATTERY_V_MIN) * 100.0f);
  return constrain(pct, 0, 100);
}

// Display-Update mit Geräte-Liste
void updateDisplay(){
  uint32_t now = millis();  // Zeitstempel für Logging
  uint16_t bgColor = getBgColor();
  
  // Static-Variablen für partielle Updates
  static uint16_t lastBgColor = PURE_BLACK;  // Initialisiere mit Standard-Hintergrundfarbe
  static bool lastAlarmState = false;
  static Mode lastMode = MODE_LEARN;  // Track Modus-Änderungen
  static String lastModeStr = "";
  static String lastAlarmCause = "";
  static String lastAlarmHeader = "";
  static String lastLdStr = "";
  static uint32_t lastMuteCheck = 0;
  static DeviceEntry lastDevices[27] = {};
  static int lastDeviceCount = -1;
  
  // Bestimme aktuellen Modus-String für Vergleich
  String currentModeStr;
  if (gMode == MODE_LEARN) {
    currentModeStr = "Searchin";
  } else if (gAlarmActive) {
    currentModeStr = "";  // Bei Alarm kein Mode-Text
  } else {
    currentModeStr = "DontPanik";
  }
  
  // Full redraw wenn sich Hintergrundfarbe, Alarm-Status, Modus ODER Modus-String ändert
  bool needsFullRedraw = (bgColor != lastBgColor) || (gAlarmActive != lastAlarmState) || 
                         (gMode != lastMode) || (currentModeStr != lastModeStr);
  
  // Update lastMode
  if (gMode != lastMode) {
    addLogLine("Display: Modus-Änderung erkannt - " + String(lastMode == MODE_LEARN ? "LEARN" : "ARMED") + 
               " -> " + String(gMode == MODE_LEARN ? "LEARN" : "ARMED"));
    lastMode = gMode;
  }
  
  if (needsFullRedraw) {
    // Kompletter Bildschirm-Clear bei jedem Moduswechsel um Ghosting zu verhindern
    // Debug: Logge die verwendete Hintergrundfarbe
    if (gAlarmActive) {
      addLogLine("Display: Alarm-Hintergrundfarbe = 0x" + String(bgColor, HEX) + " (DARK_ORANGE sollte 0xFC00 sein)");
    }
    tft.fillScreen(bgColor);
    lastBgColor = bgColor;
    lastAlarmState = gAlarmActive;
    // Reset alle Cached-Werte bei Full-Redraw
    lastModeStr = "";
    lastAlarmCause = "";
    lastAlarmHeader = "";
    lastLdStr = "";
    lastDeviceCount = -1;
  }
  
  // Im Alarm-Modus dunkles Grau für besseren Kontrast, sonst helles Grau
  uint16_t defaultTextColor = gAlarmActive ? DARK_TEXT_GRAY : TEXT_GRAY;
  tft.setTextColor(defaultTextColor, bgColor);

  // WICHTIG: Wenn wir aus dem Alarm zurückkommen, darf das Löschen des Alarm-Headers
  // nicht den gerade gezeichneten Mode-Text übermalen. Deshalb: vor dem Mode-Rendering löschen.
  static const int ALARM_HEADER_H = 100;
  if (!gAlarmActive && lastAlarmHeader.length() > 0) {
    tft.fillRect(0, 0, 170, ALARM_HEADER_H, bgColor);
    lastAlarmHeader = "";
    // Erzwinge Mode-Redraw im selben Update
    lastModeStr = "";
  }
  
  // Mode - oben größer (TextSize 3)
  // Zwei Modi: LEARN = "Searching", ARMED ohne Alarm = "DontPanik"
  // Bei Alarm wird kein Mode-Text angezeigt, stattdessen der Alarmgrund groß
  String modeStr;
  uint16_t modeTextColor = defaultTextColor;  // Standard-Textfarbe
  if (gMode == MODE_LEARN) {
    modeStr = "Searchin";
  } else if (!gAlarmActive) {
    modeStr = "DontPanik";  // ARMED ohne Alarm
    modeTextColor = DARK_ORANGE;  // DontPanik in Alarm-Hintergrundfarbe (Orange)
  } else {
    modeStr = "";  // Bei Alarm kein Mode-Text
  }
  
  if (modeStr != lastModeStr || needsFullRedraw) {
    if (lastModeStr.length() > 0 && !needsFullRedraw) {
      // Sehr großer Bereich zum Löschen - TextSize 3 braucht viel Platz, extra Padding gegen Ghosting
      tft.fillRect(0, 0, 170, 50, bgColor);
    }
    if (modeStr.length() > 0) {
      tft.setTextSize(3);
      tft.setTextColor(modeTextColor, bgColor);  // Verwende spezielle Farbe für Mode-Text
      int16_t x1, y1;
      uint16_t w, h;
      tft.getTextBounds(modeStr, 0, 0, &x1, &y1, &w, &h);
      tft.setCursor((170 - w) / 2, 5);
      tft.print(modeStr);
    }
    // Version einblenden (klein, horizontal zentriert im unteren Drittel, nur 5 Sekunden)
    // Globale Variablen für Version-Ausblendung am Ende von updateDisplay
    extern uint32_t gVersionShownAt;
    extern bool gVersionVisible;
    
    // Version anzeigen bei Mode-Wechsel
    if (modeStr != lastModeStr) {
      gVersionShownAt = millis();
      gVersionVisible = true;
    }
    
    // Version NUR zeichnen wenn innerhalb der 5 Sekunden
    if (gVersionVisible && (int32_t)(millis() - gVersionShownAt) < 5000) {
      tft.setTextSize(1);
      tft.setTextColor(defaultTextColor, bgColor);
      {
        int16_t vx1, vy1;
        uint16_t vw, vh;
        tft.getTextBounds(FIRMWARE_VERSION, 0, 0, &vx1, &vy1, &vw, &vh);
        // Unteres Drittel: y = 250 (von 320), horizontal zentriert
        tft.setCursor((170 - vw) / 2, 250);
        tft.print(FIRMWARE_VERSION);
      }
    }
    // Version-Ausblendung wird am Ende von updateDisplay erledigt
    lastModeStr = modeStr;
  }

  // (Debug overlay moved to end of updateDisplay, otherwise it can be overwritten by later draws.)
  
  // Alarm-Screen (nur wenn Alarm aktiv ist)
  // Layout:
  // Leerzeile
  // Devicename der alarm erzeugt
  // Leerzeile
  // MAC Adresse
  // Leerzeile
  // geschätzte Distanz
  // Leerzeile
  // devicelist
  if (gAlarmActive) {
    String deviceName = translateMacAddressIfNeeded(gLastAlarmInfo);
    if (deviceName.indexOf("Radar") >= 0 || deviceName.indexOf("LD1020") >= 0) deviceName = "Radar";
    if (deviceName.length() == 0 || deviceName == "Unknown") deviceName = "Unknown Device";

    String macStr = (gLastAlarmMac.length() > 0) ? gLastAlarmMac : "-";
    String distStr = (gLastAlarmMac.length() > 0) ? estimateDistanceStringFromRssi(gLastAlarmRssi) : "-";

    // Falls translateMacAddressIfNeeded() bereits die MAC im "deviceName" mitliefert,
    // entfernen wir sie dort, damit sie nicht doppelt angezeigt wird.
    if (macStr != "-") {
      String stripped = stripMacFromDisplayName(deviceName, macStr);
      if (stripped.length() > 0) deviceName = stripped;
    }

    String headerSig = deviceName + "|" + macStr + "|" + distStr;
    if (headerSig != lastAlarmHeader || needsFullRedraw) {
      // Großer Bereich für Alarm-Header (mehrere Zeilen)
      tft.fillRect(0, 0, 170, ALARM_HEADER_H, bgColor);

      int y = 5;
      const uint16_t alarmTextColor = DARK_TEXT_GRAY;

      // Devicename
      tft.setTextColor(alarmTextColor, bgColor);
      tft.setTextSize(2);
      int16_t x1, y1;
      uint16_t w, h;
      tft.getTextBounds(deviceName, 0, 0, &x1, &y1, &w, &h);
      bool useSize1 = (w > 168);
      if (useSize1) {
        tft.setTextSize(1);
        tft.getTextBounds(deviceName, 0, 0, &x1, &y1, &w, &h);
      }
      tft.setCursor((w <= 170) ? ((170 - w) / 2) : 0, y);
      tft.print(deviceName);

      // Leerzeile
      y += useSize1 ? 14 : 22;
      y += 10;

      // MAC Adresse
      tft.setTextSize(1);
      tft.getTextBounds(macStr, 0, 0, &x1, &y1, &w, &h);
      tft.setCursor((w <= 170) ? ((170 - w) / 2) : 0, y);
      tft.print(macStr);

      // Leerzeile
      y += 11;
      y += 10;

      // Distanz (in Metern) – ohne Label "Distanz:"
      tft.setTextSize(2);
      String distBig = distStr;
      tft.getTextBounds(distBig, 0, 0, &x1, &y1, &w, &h);
      bool distUseSize1 = (w > 168);
      if (distUseSize1) {
        tft.setTextSize(1);
        tft.getTextBounds(distBig, 0, 0, &x1, &y1, &w, &h);
      }
      tft.setCursor((w <= 170) ? ((170 - w) / 2) : 0, y);
      tft.print(distBig);

      lastAlarmHeader = headerSig;
    }
  } else {
    // Alarm nicht aktiv - nichts tun (Header wird oben vor Mode-Text bereinigt)
  }

  // Geräte-Liste - abhängig vom verfügbaren Platz
  int lineHeight = 11;  // Kompakt aber lesbar, direkt nacheinander ohne Abstand
  int startY = gAlarmActive ? ALARM_HEADER_H : 30;
  // Extra Leerzeile (kleine Schrift) im Normal-Screen zwischen Überschrift und Device-Liste:
  // gilt für Search (LEARN) und DontPanik (ARMED ohne Alarm). Alarm-Screen bleibt unverändert.
  if (!gAlarmActive) startY += lineHeight;
  int maxRows = (295 - startY) / lineHeight;  // unten bleibt Radar-Status reserviert
  if (maxRows < 1) maxRows = 1;
  if (maxRows > 27) maxRows = 27;

  DeviceEntry devices[27];
  int deviceCount = 0;
  getNearestBleDevices(devices, maxRows, &deviceCount);
  
  // Debug: Logge Geräte-Anzahl je nach Modus (für Vergleich)
  static uint32_t lastModeCountLog = 0;
  static int lastLoggedCount = -1;
  static Mode lastLoggedMode = MODE_LEARN;
  if ((int32_t)(now - lastModeCountLog) >= 5000) {  // Alle 5 Sekunden
    if (deviceCount != lastLoggedCount || gMode != lastLoggedMode) {
      String modeStr = (gMode == MODE_ARMED) ? "ARMED" : "LEARN";
      addLogLine("DISPLAY [" + modeStr + "]: deviceCount=" + String(deviceCount) + 
                 " (vorher: " + String(lastLoggedCount) + " im " + 
                 String(lastLoggedMode == MODE_ARMED ? "ARMED" : "LEARN") + " Modus)");
      lastLoggedCount = deviceCount;
      lastLoggedMode = gMode;
      lastModeCountLog = now;
    }
  }
  
  // Prüfe ob sich Geräte geändert haben (nur bei größeren Änderungen, nicht bei kleinen RSSI-Schwankungen)
  bool devicesChanged = (deviceCount != lastDeviceCount);
  if (!devicesChanged) {
    for (int i = 0; i < deviceCount; i++) {
      // Name geändert = immer updaten
      if (devices[i].name != lastDevices[i].name) {
        devicesChanged = true;
        break;
      }
      // RSSI nur bei größeren Änderungen (mehr als 3 dB Unterschied)
      if (abs(devices[i].rssi - lastDevices[i].rssi) > 3) {
        devicesChanged = true;
        break;
      }
    }
  }
  
  // Zeige Geräte-Liste (ohne RSSI, kompakt ohne Leerzeilen)
  
  // Optimiertes Update: Nur geänderte Zeilen neu zeichnen (reduziert Flackern)
  if (needsFullRedraw) {
    // Bei Full-Redraw: Ganzen Bereich löschen - korrigiert für 27 Geräte
    if (lastDeviceCount > 0 || deviceCount > 0) {
      int maxCount = (deviceCount > lastDeviceCount) ? deviceCount : lastDeviceCount;
      int maxHeight = maxCount * lineHeight + 10;  // Padding
      tft.fillRect(0, startY - 5, 170, maxHeight, bgColor);
    }
  }
  
  // Zeige/Update Geräte
  if (needsFullRedraw) {
    // Full-Redraw: Alles neu zeichnen
    if (deviceCount == 0 && gMode == MODE_ARMED) {
      // Keine Geräte - zeige "Keine Geräte"
      tft.setTextSize(1);
      uint16_t emptyTextColor = gAlarmActive ? DARK_TEXT_GRAY : TEXT_GRAY;
      tft.setTextColor(emptyTextColor, bgColor);
      tft.setCursor(5, startY + 10);
      tft.print("Keine Gerate");
    } else {
      // Zeige alle Geräte neu
      for (int i = 0; i < deviceCount && i < maxRows; i++) {
        int yPos = startY + (i * lineHeight);
        String originalName = devices[i].name;
        String deviceName = translateMacAddressIfNeeded(devices[i].name);
        String displayName = truncateDeviceName(deviceName, 27);
        
        // AirTags gruppieren: zeige Anzahl als "AirTag xN"
        if ((displayName == "AirTag" || deviceName == "AirTag") && devices[i].count > 1) {
          displayName = "AirTag x" + String(devices[i].count);
        }
        
        // Debug: Logge Apple-Geräte
        String nameLower = displayName;
        nameLower.toLowerCase();
        if (nameLower.indexOf("apple") >= 0 || originalName.indexOf("Apple") >= 0) {
          addLogLine("DISPLAY APPLE: Index=" + String(i) + 
                     " Original='" + originalName + 
                     "' DeviceName='" + deviceName + 
                     "' DisplayName='" + displayName + 
                     "' YPos=" + String(yPos) + 
                     " RSSI=" + String(devices[i].rssi));
        }
        
        // Farbe bestimmen
        tft.setTextSize(1);
        uint16_t deviceTextColor = gAlarmActive ? DARK_TEXT_GRAY : TEXT_GRAY;
        // MAC-Adressen (oder Labels die eine MAC enthalten) in hellgrau darstellen
        // (aber Special-Colors wie OPEN/AirTag/DJI/Apple behalten Vorrang)
        bool looksLikeMacLine = (displayName.length() == 17 && displayName.indexOf(':') >= 0) ||
                                (deviceName.length() == 17 && deviceName.indexOf(':') >= 0) ||
                                (displayName.indexOf(':') >= 0 && displayName.length() >= 8);
        if (displayName.startsWith("\xFFOPEN\xFF")) {
          displayName = displayName.substring(6);
          deviceTextColor = ST77XX_RED;
        } else if (displayName.startsWith("\xFFWEP\xFF")) {
          displayName = displayName.substring(5);
          deviceTextColor = ST77XX_RED;
        } else if (displayName.startsWith("AirTag") || deviceName == "AirTag") {
          // AirTags sollen türkis sein (auch bei Gruppierung "AirTag xN")
          deviceTextColor = TURQUOISE;
        } else if (displayName.startsWith("DJI ") || deviceName.startsWith("DJI ")) {
          deviceTextColor = DJI_ORANGE;
        } else if (displayName.indexOf("Apple") >= 0 || deviceName.indexOf("Apple") >= 0 || originalName.indexOf("Apple") >= 0) {
          deviceTextColor = APPLE_VIOLET;
        } else if (looksLikeMacLine) {
          deviceTextColor = gAlarmActive ? DARK_TEXT_GRAY : MAC_GRAY;
        }
        tft.setTextColor(deviceTextColor, bgColor);
        tft.setCursor(5, yPos);
        tft.print(displayName);
      }
    }
    
    // Update Cache
    lastDeviceCount = deviceCount;
    for (int i = 0; i < deviceCount && i < maxRows; i++) {
      lastDevices[i] = devices[i];
    }
  } else {
    // Partielles Update: Nur geänderte Zeilen neu zeichnen
    if (deviceCount == 0 && gMode == MODE_ARMED) {
      // Keine Geräte - prüfe ob "Keine Gerate" bereits angezeigt wird
      if (lastDeviceCount > 0) {
        // Lösche alte Geräte-Liste
        int maxHeight = lastDeviceCount * lineHeight + 10;
        tft.fillRect(0, startY - 5, 170, maxHeight, bgColor);
        // Zeige "Keine Gerate"
        tft.setTextSize(1);
        uint16_t emptyTextColor = gAlarmActive ? DARK_TEXT_GRAY : TEXT_GRAY;
        tft.setTextColor(emptyTextColor, bgColor);
        tft.setCursor(5, startY + 10);
        tft.print("Keine Gerate");
        lastDeviceCount = 0;
      }
    } else {
      // Zeige/Update nur geänderte Zeilen
      int maxCount = (deviceCount > lastDeviceCount) ? deviceCount : lastDeviceCount;
      
      for (int i = 0; i < maxCount && i < maxRows; i++) {
        int yPos = startY + (i * lineHeight);
        bool needsUpdate = false;
        
        // Prüfe ob sich diese Zeile geändert hat
        if (i >= deviceCount) {
          // Gerät wurde entfernt - lösche Zeile
          tft.fillRect(0, yPos, 170, lineHeight, bgColor);
          needsUpdate = true;
        } else if (i >= lastDeviceCount) {
          // Neues Gerät hinzugekommen - zeichne Zeile
          needsUpdate = true;
        } else {
          // Bestehendes Gerät - prüfe ob Name oder RSSI sich geändert hat
          String currentName = devices[i].name;
          String lastName = lastDevices[i].name;
          int currentRssi = devices[i].rssi;
          int lastRssi = lastDevices[i].rssi;
          
          if (currentName != lastName || abs(currentRssi - lastRssi) > 3) {
            // Zeile hat sich geändert - lösche und neu zeichnen
            tft.fillRect(0, yPos, 170, lineHeight, bgColor);
            needsUpdate = true;
          }
        }
        
        // Zeichne Zeile neu wenn nötig
        if (needsUpdate && i < deviceCount && i < maxRows) {
          String originalName = devices[i].name;
          String deviceName = translateMacAddressIfNeeded(devices[i].name);
          String displayName = truncateDeviceName(deviceName, 27);
          
          // AirTags gruppieren: zeige Anzahl als "AirTag xN"
          if ((displayName == "AirTag" || deviceName == "AirTag") && devices[i].count > 1) {
            displayName = "AirTag x" + String(devices[i].count);
          }
          
          // Farbe bestimmen
          tft.setTextSize(1);
          uint16_t deviceTextColor = gAlarmActive ? DARK_TEXT_GRAY : TEXT_GRAY;
          bool looksLikeMacLine = (displayName.length() == 17 && displayName.indexOf(':') >= 0) ||
                                  (deviceName.length() == 17 && deviceName.indexOf(':') >= 0) ||
                                  (displayName.indexOf(':') >= 0 && displayName.length() >= 8);
          if (displayName.startsWith("\xFFOPEN\xFF")) {
            displayName = displayName.substring(6);
            deviceTextColor = ST77XX_RED;
          } else if (displayName.startsWith("\xFFWEP\xFF")) {
            displayName = displayName.substring(5);
            deviceTextColor = ST77XX_RED;
          } else if (displayName.startsWith("AirTag") || deviceName == "AirTag") {
            // AirTags sollen türkis sein (auch bei Gruppierung "AirTag xN")
            deviceTextColor = TURQUOISE;
          } else if (displayName.startsWith("DJI ") || deviceName.startsWith("DJI ")) {
            deviceTextColor = DJI_ORANGE;
          } else if (displayName.indexOf("Apple") >= 0 || deviceName.indexOf("Apple") >= 0 || originalName.indexOf("Apple") >= 0) {
            deviceTextColor = APPLE_VIOLET;
          } else if (looksLikeMacLine) {
            deviceTextColor = gAlarmActive ? DARK_TEXT_GRAY : MAC_GRAY;
          }
          tft.setTextColor(deviceTextColor, bgColor);
          tft.setCursor(5, yPos);
          tft.print(displayName);
        }
      }
      
      // Update Cache
      lastDeviceCount = deviceCount;
      for (int i = 0; i < deviceCount && i < maxRows; i++) {
        lastDevices[i] = devices[i];
      }
    }
  }
  
  // Radar-Status unten (TextSize 1, kompakt)
  // Vereinfacht: Zeige einfach den GPIO-Status direkt
  String ldStr;
  uint16_t ldColor;
  
  if (gMode == MODE_LEARN) {
    if (!gRadarEnabled) {
      ldStr = "Radar: AUS";
      ldColor = TEXT_GRAY;
    } else {
      ldStr = "Radar: scanning";
      ldColor = TEXT_GRAY;
    }
  } else {
    if (!gRadarEnabled) {
      ldStr = "Radar: AUS";
      ldColor = TEXT_GRAY;
    } else {
    // Direkt GPIO-Status lesen und RAW-Wert anzeigen
    bool currentState = digitalRead(LD1020_PIN);
    bool triggerState = LD1020_TRIGGER_ON_HIGH ? currentState : !currentState;
    
    // Zeige GPIO-Wert RAW und interpretierten Status
    String gpioStr = currentState ? "HIGH" : "LOW";
    if (triggerState) {
      ldStr = "Radar: BEWEGUNG (" + gpioStr + ")";
      ldColor = ST77XX_RED;
    } else {
      ldStr = "Radar: scanning (" + gpioStr + ")";
      // Im Alarm-Modus dunkles Grau für besseren Kontrast
      ldColor = gAlarmActive ? DARK_TEXT_GRAY : TEXT_GRAY;
    }
    }
  }
  
  // Radar-Status häufiger updaten um GPIO-Änderungen sofort zu sehen
  if (ldStr != lastLdStr || needsFullRedraw) {
    if (!needsFullRedraw && lastLdStr.length() > 0) {
      // Sehr großer Bereich um sicherzustellen, dass alles gelöscht wird (inkl. Überlappung)
      tft.fillRect(0, 295, 170, 25, bgColor);
    }
    tft.setTextSize(1);
    tft.setTextColor(ldColor, bgColor);
    tft.setCursor(5, 305);
    tft.print(ldStr);
    
    // Temperatur rechts daneben anzeigen
    {
      float tempC = temperatureRead();
      String tempStr = "Temp " + String(tempC, 1) + "C";
      tft.setTextColor(TEXT_GRAY, bgColor);
      tft.setCursor(110, 305);
      tft.print(tempStr);
    }

    lastLdStr = ldStr;
  }
  
  // Version-Ausblendung: Nach 5 Sekunden Bereich löschen (am Ende von updateDisplay)
  {
    static bool versionWasVisible = false;
    // Prüfen ob Version gerade sichtbar ist (aus dem Mode-Block)
    // Wir verwenden einen eigenen Timer hier
    static uint32_t versionHideAt = 0;
    static bool versionHidePending = false;
    
    // Wenn Version gerade gezeichnet wurde (versionVisible aus dem Mode-Block)
    // Hier vereinfacht: alle 500ms prüfen ob 5 Sekunden seit letztem Mode-Wechsel
    extern uint32_t gVersionShownAt;  // wird im Mode-Block gesetzt
    extern bool gVersionVisible;
    
    if (gVersionVisible && (int32_t)(millis() - gVersionShownAt) >= 5000) {
      tft.fillRect(0, 245, 170, 15, bgColor);
      gVersionVisible = false;
    }
  }
}

bool getLd1020State() {
  if (!gRadarEnabled) return false;
  bool currentState = digitalRead(LD1020_PIN);
  return LD1020_TRIGGER_ON_HIGH ? currentState : !currentState;
}

static void setDisplayBacklight(bool on) {
  gDisplayOn = on;
  // TFT_BL ist in setup() als OUTPUT gesetzt; hier nur schalten.
  digitalWrite(TFT_BL, on ? HIGH : LOW);
  addLogLine(String("DISPLAY: ") + (gDisplayOn ? "EIN" : "AUS"));
  if (gDisplayOn) {
    // Beim Einschalten sofort redrawen, damit der Screen "frisch" wirkt.
    updateDisplay();
  }
}

static void enterDeepSleep() {
  addLogLine("== DEEP SLEEP ==");

  // Display aus (Backlight)
  setDisplayBacklight(false);
  delay(30);

  // Funk sauber runterfahren (Strom sparen + weniger Seiteneffekte)
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  delay(50);

  // BLE deinit (NimBLE)
  NimBLEDevice::deinit(true);
  delay(30);

  // Keine Wakeup-Quelle konfigurieren: Wake nur über EN/Reset bzw. Power-Cycle.
  // (GPIO0 als Wake-Quelle ist wegen Strapping/Download-Mode riskant.)

  // Falls BOOT noch gedrückt ist: erst loslassen, sonst "hängt" das Gefühl beim Ausschalten.
  while (digitalRead(RADAR_TOGGLE_PIN) == LOW) {
    delay(10);
  }

  delay(50);
  esp_deep_sleep_start();
}

static void handleRadarToggleButton() {
  // Active LOW (BOOT)
  static bool lastRaw = true;
  static bool longPressFired = false;
  static uint32_t pressedSince = 0;
  static uint32_t lastEdgeMs = 0;

  bool raw = (digitalRead(RADAR_TOGGLE_PIN) != 0); // true = released
  uint32_t now = millis();

  // Ignore window direkt nach Reset/Flash, um Auto-IO0-Pulse nicht als "Short-Press" zu werten.
  if ((int32_t)(now - gBootIgnoreUntilMs) < 0) {
    lastRaw = raw;
    longPressFired = false;
    pressedSince = 0;
    lastEdgeMs = now;
    return;
  }

  if (raw != lastRaw) {
    // Simple debounce gegen Prellen
    if ((uint32_t)(now - lastEdgeMs) < 25) {
      return;
    }
    lastEdgeMs = now;
    lastRaw = raw;
    if (!raw) {
      // pressed
      pressedSince = now;
      longPressFired = false;
    } else {
      // released
      uint32_t pressDuration = (pressedSince > 0) ? (uint32_t)(now - pressedSince) : 0;
      bool wasLongPress = longPressFired;
      pressedSince = 0;
      longPressFired = false;

      // Short-Press (nur wenn kein Long-Press gefeuert hat)
      if (!wasLongPress &&
          pressDuration >= BOOT_SHORTPRESS_MIN_MS &&
          pressDuration < RADAR_LONGPRESS_MS) {
        enterDeepSleep();
      }
    }
  }

  if (!raw && !longPressFired && pressedSince > 0 && (uint32_t)(now - pressedSince) >= RADAR_LONGPRESS_MS) {
    longPressFired = true;
    gRadarEnabled = !gRadarEnabled;

    // Reset Radar-State, damit beim Re-Enable nicht sofort ein "alter" Zustand Alarm triggert
    gLd1020ConsecHits = 0;
    gLd1020MovementStartMs = 0;
    gLd1020FirstHitMs = 0;
    gLd1020ContinuousStartMs = 0;
    gLd1020LastStateChangeMs = 0;
    gLd1020LastState = false;
    gLd1020LastStateMs = now;
    gLd1020MuteUntilMs = now + 300;  // kurzer Guard

    addLogLine(String("RADAR: ") + (gRadarEnabled ? "EIN" : "AUS") + " (Long-Press BOOT)");
    // Force Display refresh soon
    updateDisplay();
  }
}

void resetLd1020Mute() {
  gLd1020MuteUntilMs = 0;
  gLd1020ConsecHits = 0;
  gLd1020MovementStartMs = 0;
  gLd1020FirstHitMs = 0;
  gLd1020ContinuousStartMs = 0;
  gLd1020LastAlarmMs = 0;  // Cooldown zurücksetzen
  gLd1020LastStateChangeMs = 0;
  addLogLine("LD1020 Mute zurückgesetzt");
}

// ================== Setup =================

void setup() {
  Serial.begin(115200);
  delay(100);

  // BOOT-Ignore-Fenster initialisieren (siehe Kommentar oben)
  gBootIgnoreUntilMs = millis() + BOOT_IGNORE_AFTER_START_MS;
  
  addLogLine("=== HikeDetect " FIRMWARE_VERSION " ===");
  addLogLine("Build: " FIRMWARE_DATE " by " FIRMWARE_AUTHOR);
  addLogLine("Boot-Zeit: " + String(millis()) + "ms");

  // Reboot-Grund prüfen (für Debugging)
  esp_reset_reason_t reason = esp_reset_reason();
  if (reason == ESP_RST_POWERON) {
    addLogLine("Reset-Grund: Power-On");
    Serial.println("[RESET] Power-On");
  } else if (reason == ESP_RST_WDT) {
    addLogLine("WARNUNG: Reset durch Watchdog!");
    Serial.println("[RESET] WATCHDOG!");
  } else if (reason == ESP_RST_BROWNOUT) {
    addLogLine("WARNUNG: Reset durch Brownout (Spannung zu niedrig)!");
    Serial.println("[RESET] BROWNOUT! (Strom)");
  } else if (reason == ESP_RST_SW) {
    addLogLine("WARNUNG: Reset durch Software (SW_CPU_RESET)!");
    Serial.println("[RESET] SW_CPU_RESET (Software)");
  } else if (reason == ESP_RST_PANIC) {
    addLogLine("WARNUNG: Reset durch Panic/Crash!");
    Serial.println("[RESET] PANIC/CRASH!");
  } else {
    addLogLine("WARNUNG: Reset-Grund unbekannt: " + String((int)reason));
    Serial.println("[RESET] Unknown: " + String((int)reason));
  }
  Serial.printf("Free heap: %u bytes\n", ESP.getFreeHeap());
  Serial.printf("Min free heap: %u bytes\n", ESP.getMinFreeHeap());
  Serial.printf("Max alloc: %u bytes\n", ESP.getMaxAllocHeap());
  
  // SPI für Display initialisieren
  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);  // SCLK, MISO (-1 = nicht verwendet), MOSI, CS
  delay(50);
  
  // Backlight Pin sofort auf HIGH setzen (verhindert langsame Anstiegszeit die wie Fading aussieht)
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);  // Backlight sofort EIN - verhindert Helligkeits-Fading
  
  // Display initialisieren
  addLogLine("Initialisiere Display...");
  tft.init(170, 320);  // ST7789 170x320 Pixel
  addLogLine("Display initialisiert");
  // Display um 180° drehen, damit es lesbar ist wenn USB-C unten ist.
  // ST7789: Rotation 0=0°, 1=90°, 2=180°, 3=270°
  tft.setRotation(2);  // 180 Grad (USB-C unten)
  
  // Screen sofort auf die richtige Hintergrundfarbe setzen (basierend auf Modus)
  // Backlight ist bereits an, daher kein sichtbarer Übergang
  uint16_t initialBgColor = getBgColor();
  tft.fillScreen(initialBgColor);
  delay(50);
  
  // Keine Verzögerung - Display ist bereits auf richtiger Farbe
  // lastBgColor ist auf PURE_BLACK initialisiert, passt zu initialBgColor
  
  // Sofort ersten Display-Update durchführen (für Text-Inhalte)
  // updateDisplay() wird danach automatisch im loop() alle 3000ms aufgerufen
  updateDisplay();
  
  // LD1020 Pin initialisieren
  // VCC ist an 3V3 angeschlossen (direkte Stromversorgung, kein GPIO nötig)
  // Signal-Pin D13 konfigurieren (O-Pin vom Radar)
  // MIT Pull-down: Pin wird auf LOW gezogen wenn Sensor nicht aktiv ist (verhindert Störungen)
  pinMode(LD1020_PIN, INPUT_PULLDOWN);  // Pull-down aktivieren - verhindert schwebenden Pin
  delay(100);  // Kurz warten für Pin-Stabilisierung
  bool initState = digitalRead(LD1020_PIN);
  bool initTrigger = LD1020_TRIGGER_ON_HIGH ? initState : !initState;
  addLogLine("LD1020 initialisiert:");
  addLogLine("  VCC: 3V3 (direkt)");
  addLogLine("  Signal Pin: D" + String(LD1020_PIN) + " (INPUT_PULLDOWN, O-Pin vom Radar)");
  addLogLine("  Trigger: " + String(LD1020_TRIGGER_ON_HIGH ? "HIGH" : "LOW"));
  addLogLine("  Start-Status: GPIO=" + String(initState ? "HIGH" : "LOW") + 
             " Trigger=" + String(initTrigger ? "AKTIV" : "INAKTIV"));
  addLogLine("  DIAGNOSE: GPIO sollte sich bei Bewegung aendern!");
  addLogLine("  Pull-down aktiviert: Verhindert Störungen durch Berührung/statische Elektrizität");

  // BOOT Button (GPIO0) für Radar Toggle
  pinMode(RADAR_TOGGLE_PIN, INPUT_PULLUP);
  
  // LED Pin
  pinMode(LED_PIN, OUTPUT);
  
  // WiFi initialisieren (für Scanning) - VOR BLE!
  // WiFi und BLE teilen sich das Radio, WiFi muss zuerst initialisiert werden
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(500);  // Länger warten damit WiFi richtig initialisiert ist
  WiFi.setAutoReconnect(false);
  WiFi.setSleep(false);  // WiFi-Sleep deaktivieren für bessere Scan-Performance
  addLogLine("WiFi initialisiert (STA Mode, AutoReconnect=false)");
  
  // Test-WiFi-Scan um zu prüfen ob es funktioniert
  delay(500);
  addLogLine("Teste WiFi-Scan...");
  int testResult = WiFi.scanNetworks(true, false);
  addLogLine("WiFi Test-Scan Start: " + String(testResult));
  
  // BLE initialisieren (nach WiFi)
  NimBLEDevice::init("");
  gScan = NimBLEDevice::getScan();
  if (!gScan) {
    addLogLine("FEHLER: gScan ist NULL!");
    // Weitermachen — andere Funktionen prüfen NULL
  }
  // Start mit HIGH Mode für initiale Erfassung
  gScan->setInterval(BLE_SCAN_INTERVAL_HIGH);
  gScan->setWindow(BLE_SCAN_WINDOW_HIGH);
  gScan->setActiveScan(BLE_ACTIVE_SCAN);
  gScan->setDuplicateFilter(!BLE_WANT_DUPES);
  gScan->start(0, false);  // 0 = unbegrenzt, false = nicht fortsetzen
  delay(200);  // Kurz warten damit BLE startet
  gBleLastActivityMs = millis();  // Initialisiere Aktivitäts-Tracking
  gBlePacketsLastCheck = gBleSeenTotal;
  addLogLine("BLE initialisiert: LOW Mode (20% Duty-Cycle, thermisch sicher)");
  
  // FIX: GATT-Queue erstellen und FreeRTOS-Task starten
  // Die Task löst MAC-Adressen asynchron auf, ohne die Haupt-Loop zu blockieren
  gGattQueue = xQueueCreate(GATT_QUEUE_SIZE, sizeof(GattRequest));
  if (gGattQueue != NULL) {
    xTaskCreatePinnedToCore(
      gattTask,        // Task-Funktion
      "GattResolve",   // Name
      4096,            // Stack-Größe (4KB für NimBLE-Verbindung)
      NULL,            // Parameter
      1,               // Priorität (1 = niedrig, überlässt Haupt-Loop den Vorrang)
      NULL,            // Task-Handle
      0                // Core 0 (Haupt-Loop läuft auf Core 1)
    );
    addLogLine("GATT-Task gestartet (FreeRTOS, Core 0)");
  } else {
    addLogLine("FEHLER: GATT-Queue konnte nicht erstellt werden!");
  }
  
  gStartMs = millis();
  addLogLine("Setup abgeschlossen");
  addLogLine("gStartMs gesetzt: " + String(gStartMs) + "ms");
  addLogLine("LEARN_DURATION_MS: " + String(LEARN_DURATION_MS) + "ms (" + String(LEARN_DURATION_MS/1000) + "s)");
  addLogLine("Start-Modus: " + String(gMode == MODE_LEARN ? "LEARN" : "ARMED"));
}

// ================== Main Loop =================

// ================== Thermal Throttle Check ==================
// FIX: Prüft interne ESP32-Temperatur und reduziert Radios bei Hitze
void checkThermal() {
  uint32_t now = millis();
  if ((int32_t)(now - gThermalLastCheckMs) < (int32_t)THERMAL_CHECK_INTERVAL_MS) return;
  gThermalLastCheckMs = now;
  
  // ESP32 interner Temperatursensor lesen
  float temp = temperatureRead();
  
  if (!gThermalThrottled && temp >= THERMAL_TEMP_WARN) {
    // Throttle aktivieren
    gThermalThrottled = true;
    gBleScanMode = BLE_MODE_LOW;  // BLE auf LOW zwingen
    addLogLine("THERMAL: Throttle AKTIV (" + String(temp, 1) + "°C) — BLE LOW, DJI/WiFi pausiert");
    
    if (temp >= THERMAL_TEMP_CRITICAL) {
      gThermalCritical = true;
      addLogLine("THERMAL: KRITISCH (" + String(temp, 1) + "°C) — Notfallmodus!");
    }
  }
  else if (gThermalThrottled && temp <= THERMAL_TEMP_RESUME) {
    // Throttle deaktivieren
    gThermalThrottled = false;
    gThermalCritical = false;
    addLogLine("THERMAL: Normalbetrieb (" + String(temp, 1) + "°C)");
  }
  else if (gThermalThrottled && temp >= THERMAL_TEMP_CRITICAL && !gThermalCritical) {
    gThermalCritical = true;
    addLogLine("THERMAL: KRITISCH (" + String(temp, 1) + "°C) — Notfallmodus!");
  }
}

void loop() {
  uint32_t now = millis();
  
  // FIX: Thermal-Throttle prüfen (vor allem anderen!)
  checkThermal();
  
  // Heartbeat-Log alle 5 Sekunden um zu sehen ob loop() läuft
  static uint32_t lastHeartbeat = 0;
  if ((int32_t)(now - lastHeartbeat) >= 5000) {
    uint32_t freeHeap = ESP.getFreeHeap();
    uint32_t minHeap = ESP.getMinFreeHeap();
     
    // Temperatur auslesen (ESP32 interner Sensor)
    float tempC = temperatureRead();
     
    Serial.printf("[HEAP] free=%u min=%u max_alloc=%u temp=%.1f°C\n", freeHeap, minHeap, ESP.getMaxAllocHeap(), tempC);
    addLogLine("Heartbeat: loop() läuft, heap=" + String(freeHeap) + " temp=" + String(tempC, 1) + "°C");
     
    // Überhitzungs-Warnung
    if (tempC > 80.0) {
      Serial.printf("[TEMP] WARNUNG: Überhitzung! %.1f°C\n", tempC);
      addLogLine("[TEMP] WARNUNG: Überhitzung! " + String(tempC, 1) + "°C");
    }
    lastHeartbeat = now;
  }
  
  // Modus-Wechsel: LEARN -> ARMED nach LEARN_DURATION_MS
  static uint32_t lastModeCheck = 0;
  static bool modeSwitchLogged = false;
  
  if ((int32_t)(now - lastModeCheck) >= 1000) {  // Nur alle Sekunde prüfen
    if (gMode == MODE_LEARN) {
      // Prüfe ob gStartMs initialisiert ist (sollte in setup() gesetzt werden)
      if (gStartMs == 0) {
        // Nicht initialisiert - jetzt setzen
        gStartMs = now;
        addLogLine("WARNUNG: gStartMs war 0, neu gesetzt auf " + String(now));
      }
      
      uint32_t elapsed = now - gStartMs;
      
      // Debug-Log alle 5 Sekunden
      static uint32_t lastDebugLog = 0;
      if ((int32_t)(now - lastDebugLog) >= 5000) {
        addLogLine("LEARN-Modus: elapsed=" + String(elapsed) + "ms (" + String(elapsed/1000) + "s) / " + String(LEARN_DURATION_MS/1000) + "s");
        lastDebugLog = now;
      }
      
      // Debug: Logge immer wenn close to LEARN_DURATION_MS
      if (elapsed >= LEARN_DURATION_MS - 5000 && elapsed < LEARN_DURATION_MS) {
        static uint32_t lastCloseLog = 0;
        if ((int32_t)(now - lastCloseLog) >= 1000) {
          addLogLine("LEARN fast fertig: noch " + String((LEARN_DURATION_MS - elapsed) / 1000) + "s");
          lastCloseLog = now;
        }
      }
      
      if (elapsed >= LEARN_DURATION_MS) {
        addLogLine("=== MODUS-WECHSEL: LEARN -> ARMED ===");
        addLogLine("Elapsed: " + String(elapsed) + "ms (" + String(elapsed/1000) + "s)");
        
        // Alle während LEARN-Phase gefundenen Geräte zur Whitelist hinzufügen
        uint32_t learnedMacCount = 0;
        uint32_t learnedLabelCount = 0;
        uint32_t macWhitelistSizeBefore = gTempWhitelist.size();
        uint32_t labelWhitelistSizeBefore = gLabelWhitelist.size();
        
        for(auto it = gActiveDevices.begin(); it != gActiveDevices.end(); ++it){
          if(it->second.kind == "BLE"){
            // Extrahiere MAC aus Key "BLE:XX:XX:XX:XX:XX:XX"
            String key = it->first;
            if(key.indexOf("BLE:") == 0){
              String mac = key.substring(4);  // Nach "BLE:" kommt die MAC
              if(!inWhitelist(mac)){
                gTempWhitelist.insert(mac);
                learnedMacCount++;
              }
            }
            // Label auch zur Whitelist hinzufügen
            String label = it->second.name;
            if(!inLabelWhitelist(label)){
              gLabelWhitelist.insert(normLabelKey(label));
              learnedLabelCount++;
            }
          }
        }
        
        // Modus wechseln zu ARMED
        gMode = MODE_ARMED;
        addLogLine("=== MODUS: SCHARF ===");
        addLogLine("gMode ist jetzt: " + String(gMode == MODE_ARMED ? "ARMED" : "LEARN"));
        addLogLine("Lernzeit: " + String(elapsed / 1000) + "s");
        addLogLine("Whitelist-Status:");
        addLogLine("  MAC-Whitelist: " + String(macWhitelistSizeBefore) + " -> " + String(gTempWhitelist.size()) + " Einträge (" + String(learnedMacCount) + " neue hinzugefügt)");
        addLogLine("  Label-Whitelist: " + String(labelWhitelistSizeBefore) + " -> " + String(gLabelWhitelist.size()) + " Einträge (" + String(learnedLabelCount) + " neue hinzugefügt)");
        addLogLine("  Gesamt: " + String(gTempWhitelist.size() + gLabelWhitelist.size()) + " Einträge in beiden Whitelists");
        // Radar-Status beim Umschalten zu ARMED loggen
        bool radarState = getLd1020State();
        addLogLine("LD1020 Radar: AKTIV - Status=" + String(radarState ? "BEWEGUNG" : "KEINE_BEWEGUNG"));
        modeSwitchLogged = true;
        
        // Force Display-Update sofort
        updateDisplay();
      } else {
        // Debug: Zeige warum noch nicht gewechselt
        static uint32_t lastReasonLog = 0;
        if ((int32_t)(now - lastReasonLog) >= 10000) {  // Alle 10 Sekunden
          addLogLine("Noch im LEARN: elapsed=" + String(elapsed) + "ms, benötigt: " + String(LEARN_DURATION_MS) + "ms");
          lastReasonLog = now;
        }
      }
    } else {
      // Nicht mehr im LEARN-Modus - Reset für nächsten LEARN-Zyklus
      modeSwitchLogged = false;
    }
    lastModeCheck = now;
  }
  
  // Long-Press Radar toggle (BOOT)
  handleRadarToggleButton();

  // LD1020 Sensor immer prüfen (auch in LEARN, dort aber ohne Alarm-Trigger).
  // So sieht man sofort, ob der Pin/Trigger korrekt reagiert.
  checkLd1020Sensor();
  
  // BLE Scan Ergebnisse verarbeiten
  if (gScan) {
    static uint32_t lastBleProcess = 0;
    // PERFORMANCE (v1.3.0): Alle 200ms statt 1000ms — schnellere Erkennung
    if ((int32_t)(now - lastBleProcess) >= 200) {
      // NULL-Check für gScan
      if (!gScan) {
        lastBleProcess = now;
        return;
      }
      
      // Heap-Integrität prüfen VOR BLE-Verarbeitung
      if (!heap_caps_check_integrity_all(true)) {
        Serial.println("[HEAP] CORRUPT VOR BLE-Verarbeitung!");
        // Nicht weiter verarbeiten — Heap ist bereits korrupt
        gScan->clearResults();
        lastBleProcess = now;
        return;
      }
      
      NimBLEScanResults foundDevices = gScan->getResults();
      
      // Heap-Integrität prüfen NACH getResults()
      if (!heap_caps_check_integrity_all(true)) {
        Serial.println("[HEAP] CORRUPT NACH getResults()!");
        gScan->clearResults();
        lastBleProcess = now;
        return;
      }
      
      int count = foundDevices.getCount();
      
      // Debug: Logge BLE-Status gelegentlich
      static uint32_t lastBleStatusLog = 0;
      if ((int32_t)(now - lastBleStatusLog) >= 10000) {  // Alle 10 Sekunden
        addLogLine("BLE Status: " + String(count) + " Ergebnisse im Buffer");
        lastBleStatusLog = now;
      }
      
      if (count > 0 && count < 200) {  // Nur wenn nicht zu viele (verhindert Überlauf)
        // Nur max 30 pro Durchgang verarbeiten
        int maxProcess = (count > 30) ? 30 : count;
        for (int i = 0; i < maxProcess; i++) {
          const NimBLEAdvertisedDevice* device = foundDevices.getDevice(i);
          if (device) {
            handleBleDevice(device);
            
            // Heap-Check nach jedem Gerät
            if (!heap_caps_check_integrity_all(true)) {
              Serial.printf("[HEAP] CORRUPT NACH Gerät %d/%d!\n", i, count);
              break;
            }
          }
        }
        // Ergebnisse löschen nach Verarbeitung
        if (count <= maxProcess) {
          gScan->clearResults();  // Alle verarbeitet
        }
        // Bei zu vielen: nur einen Teil löschen ist schwierig, wir lassen sie stehen
      } else if (count >= 200) {
        // Zu viele Ergebnisse - alle löschen um Memory zu sparen
        addLogLine("WARNUNG: Zu viele BLE Ergebnisse (" + String(count) + "), lösche alle");
        gScan->clearResults();
      }
      
      // Heap-Integrität prüfen NACH BLE-Verarbeitung
      if (!heap_caps_check_integrity_all(true)) {
        Serial.println("[HEAP] CORRUPT NACH BLE-Verarbeitung!");
      }
      
      lastBleProcess = now;
    }
  }
  
  // Adaptive BLE Scanning: Passe Scan-Parameter basierend auf Aktivität an
  adjustBleScanParams();
  
  // WiFi Scan handling — FIX: pausiert bei Thermal-Throttle
  if (!gThermalThrottled) {
    maybeStartWifiScan();
    handleWifiScanResults();
  }
  
  // DJI Remote-ID Detection (Promiscuous Mode) — FIX: pausiert bei Thermal-Throttle
  if (!gThermalThrottled) {
    manageDjiPromiscuousMode();
    processDjiDetection();
  }
  
  // WiFi Probe Request Detection (für MAC-Auflösung)
  processProbeRequestDetection();
  
  // Alte Devices entfernen
  expireOldDevices();
  
  // Alte Probe Request Cache Einträge entfernen (nach 5 Minuten)
  static uint32_t lastProbeCacheCleanup = 0;
  if ((int32_t)(now - lastProbeCacheCleanup) >= 300000) {  // Alle 5 Minuten
    // FIX: Tatsächlich alte Einträge löschen (Bug: vorher nur ++it ohne erase)
    size_t probeCacheCount = gProbeRequestCache.size();  // Zählen VOR dem Löschen
    for (auto it = gProbeRequestCache.begin(); it != gProbeRequestCache.end();) {
      it = gProbeRequestCache.erase(it);
    }
    lastProbeCacheCleanup = now;
    addLogLine("ProbeCache: geleert (" + String(probeCacheCount) + " Einträge entfernt)");
  }
  
  // Alarm-Auto-Reset
  if (gAlarmActive && (int32_t)(now - gAlarmStartedMs) >= (int32_t)ALARM_AUTO_RESET_MS) {
    gAlarmActive = false;
    gLastAlarmInfo = "";
    gLastAlarmMac = "";
    gLastAlarmRssi = -100;
    addLogLine("== ALARM AUTO-RESET ==");
  }
  
  // Alarm-Blink-Logik (LED)
  if (gAlarmActive) {
    uint32_t blinkPhase = (now - gAlarmStartedMs) % ALARM_BLINK_PERIOD_MS;
    bool ledOn = (blinkPhase < ALARM_BLINK_PERIOD_MS / 2);
    digitalWrite(LED_PIN, ledOn ? HIGH : LOW);
  } else {
    digitalWrite(LED_PIN, LOW);
  }
  
  // Display-Update (alle 500ms für schnellere Erkennung — v1.3.0)
  static uint32_t lastDisplayUpdate = 0;
  if ((int32_t)(now - lastDisplayUpdate) >= 500) {
    updateDisplay();
    lastDisplayUpdate = now;
  }
  
  delay(50);  // Kurze Verzögerung
}

