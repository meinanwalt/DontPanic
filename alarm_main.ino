// HikeDetect - NimBLE modernized + fixes + LD1020 Radar Trigger
// Anpassung für NimBLE-Arduino (NimBLEDevice) und ESP32 Core 3.3.x
// LD1020 Radar/Lichtsensor-Modul als zusätzlicher Alarm-Trigger integriert

// --- includes ---
#include <Arduino.h>
#include <SPI.h>
#include <NimBLEDevice.h>
#include <esp_heap_caps.h>
#include <esp_now.h>   // v1.7 Sniffy-Verbund — MUSS vor WiFi.h (Shim-Kollision)
#include <WiFi.h>
#include <esp_wifi.h>  // Für Promiscuous Mode (DJI Remote-ID Detection)
#include <esp_sleep.h> // Deep Sleep
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <map>
#include <vector>
#include <set>
#include <algorithm>
#include "fastpair_models.h"  // Google Fast Pair Modell-IDs (generiert)

// Arduino-IDE Preprocessor generiert Funktions-Prototypen am Dateianfang.
// Wenn ein Prototyp einen Struct-Typ verwendet, der erst später definiert wird,
// kommt es zu "was not declared in this scope". Daher: Forward-Declarations hier.
struct DeviceEntry;

#define DEBUG_SERIAL 1 // set 1 to enable serial debug prints (adds a lot of flash usage)

// ================== Versionierung ==================
#define FIRMWARE_VERSION "v1.7.0"
#define FIRMWARE_DATE "2026-12-12"
#define FIRMWARE_AUTHOR "Pille & Peter"

// Reset-Grund merken (aus Sniffy v0.4 uebernommen): nach einem Selbst-Reset
// draussen zeigt die Searchin-Fusszeile den Grund an (WDT/PANIC/BROWNOUT/...).
static const char* resetReasonName() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "POWERON";
    case ESP_RST_EXT:     return "EXT";
    case ESP_RST_SW:      return "SW";
    case ESP_RST_PANIC:   return "PANIC";
    case ESP_RST_INT_WDT: return "INT_WDT";
    case ESP_RST_TASK_WDT:return "TASK_WDT";
    case ESP_RST_WDT:     return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:return "BROWNOUT";
    case ESP_RST_SDIO:    return "SDIO";
    default: return "?";
  }
}
static bool resetWasUnclean() {
  return esp_reset_reason() != ESP_RST_POWERON;
}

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

// Capture-Modus (Peters Feld-Idee): Long-Press snifft 2 Min ALLE Beacons
// (BLE/WiFi/DJI) mit Zeitstempel — Bodenwahrheit wenn Beamte vorbeikommen.
// Long-Press ersetzt voruebergehend den Radar-Toggle.
// Capture-Records LIEGEN im statischen Speicher (36KB) — kein Heap-Churn,
// denn String-Konkatenation pro Paket brachte PANIC-Resets.
// ── Crash-Diagnostik (PANIC-Jagd 15.12.26) ──────────────────────────
// Globaler operator new: wenn eine Allokation scheitert, protokollieren wir
// GROESSE + Heap-Zustand BEVOR die Exception fliegt. Beim naechsten PANIC
// steht dann im Log, WAS gescheitert ist: winzig + kaputter Heap = Korruption,
// gross = Riesen-Anfrage, winzig + fast leer = Erschopfung.
#include <new>
void* operator new(size_t n) {
  void* p = malloc(n);
  if (!p) {
    Serial.printf("[NEWFAIL] size=%u free=%u maxblock=%u intact=%d task=%s core=%d stack=%u\n",
                  (unsigned)n, (unsigned)ESP.getFreeHeap(),
                  (unsigned)ESP.getMaxAllocHeap(),
                  (int)heap_caps_check_integrity_all(false),
                  pcTaskGetName(nullptr), (int)xPortGetCoreID(),
                  (unsigned)uxTaskGetStackHighWaterMark(nullptr));
    throw std::bad_alloc();
  }
  return p;
}
void* operator new[](size_t n) { return operator new(n); }

static bool gGridForceZombie = false;  // USB 'zombie' = Walker-Test ohne WLAN-Abschaltung

#include "sos_payloads.h"  // NOTFALL-MODUS: Apple Pop-up Payloads
#include "zombie_bitmap.h"  // NO GRID: PvZ-Walker (Peters Idee 16.12.26)
#include <esp_task_wdt.h>   // Lebensversicherung gegen Einfrierer (16.12.26)

struct CapRec {
  uint32_t t;
  int16_t  rssi;
  char     kind[4];
  char     key[20];
  char     name[24];
};
static const uint16_t  CAP_MAX      = 250;  // ~15KB (vorher 43KB — plaettete den Heap)
static const uint32_t  CAPTURE_MS   = 120000UL;  // 2 Minuten
static uint32_t        gCaptureUntilMs = 0;
static CapRec          gCaptureBuf[CAP_MAX];
static uint16_t        gCaptureCount = 0;
static uint16_t        gCaptureDropped = 0;
// Per-Paket-Debug-Logs: STANDARD AUS (Peters Weg 13.12.26 — der Hot-Path
// soll still sein). USB-Kommando 'debug' schaltet sie fuer Label-Jagd ein.
static bool            gDebugLogs = false;

static void piezoStart(int count);  // Forward-Declaration (Def unten)

static void captureStart() {
  gCaptureCount = 0;
  gCaptureDropped = 0;
  gCaptureUntilMs = millis() + CAPTURE_MS;
  Serial.println("CAPSTART|" + String(millis()) + "|heap=" + String(ESP.getFreeHeap()));
  piezoStart(1);  // 1x piep = Aufzeichnung laeuft
}

// Long-Press toggled: startet/stoppt die 2-Min-Aufzeichnung
static void captureToggle() {
  if ((int32_t)(millis() - gCaptureUntilMs) < 0) {
    gCaptureUntilMs = millis();  // fruehzeitig beenden
  } else {
    captureStart();
  }
}

// Ende der Aufzeichnung: CAPEND + 2x piep
static void handleCapture() {
  static bool wasActive = false;
  bool active = ((int32_t)(millis() - gCaptureUntilMs) < 0);
  if (wasActive && !active) {
    Serial.println("CAPEND|" + String(millis()) + "|n=" + String(gCaptureCount) + "|drop=" + String(gCaptureDropped) + "|heap=" + String(ESP.getFreeHeap()));
    piezoStart(2);  // 2x piep = Aufzeichnung beendet
  }
  wasActive = active;
}

// ================== NOTFALL-MODUS (SOS) ==================
// Ein Druck (oder USB 'sos') und das Geraet schreit: Apple Kopplungs-Pop-ups
// mit 'HILFE' als Namen auf jedes iPhone in der Naehe (sos_payloads.h).
// Defensive Waffe (Peters Regel: Schild, keine Waffe). Timeout 60s.
static bool gSosActive = false;
static uint32_t gSosUntilMs = 0;
static uint32_t gSosLastRotateMs = 0;
static uint8_t gSosIdx = 0;
#define SOS_DURATION_MS 60000
#define SOS_ROTATE_MS 2500

static void sosBroadcast(uint8_t idx) {
  NimBLEAdvertising* pAdv = NimBLEDevice::getAdvertising();
  if (!pAdv) return;
  pAdv->stop();
  NimBLEAdvertisementData adv;
  adv.addData(kSosApple[idx % 3], SOS_PAYLOAD_LEN);
  NimBLEAdvertisementData scan;
  scan.setName(SOS_NAMES[idx % 3]);  // OTA-Name -> Pop-up-Karte (Apple Spec 2.8)
  pAdv->setAdvertisementData(adv);
  pAdv->setScanResponseData(scan);
  pAdv->start();
}

static void sosStop() {
  gSosActive = false;
  NimBLEAdvertising* pAdv = NimBLEDevice::getAdvertising();
  if (pAdv) pAdv->stop();
  Serial.println("SOS|off");
}

static void sosStart() {
  gSosActive = true;
  gSosUntilMs = millis() + SOS_DURATION_MS;
  gSosLastRotateMs = millis();
  gSosIdx = 0;
  sosBroadcast(gSosIdx);
  Serial.println("SOS|on|60s");
}

static void sosTick() {
  if (!gSosActive) return;
  uint32_t now = millis();
  if ((int32_t)(now - gSosUntilMs) >= 0) { sosStop(); return; }
  if ((int32_t)(now - gSosLastRotateMs) >= SOS_ROTATE_MS) {
    gSosLastRotateMs = now;
    gSosIdx = (uint8_t)((gSosIdx + 1) % 3);
    sosBroadcast(gSosIdx);
    Serial.printf("SOS|rot|%s|left=%us\n", SOS_NAMES[gSosIdx],
                  (unsigned)((gSosUntilMs - now) / 1000));
  }
}

// USB-Kommando 'dump': gibt den Capture-Puffer aus (non-blocking)
static void handleCaptureDump() {
  static String line;
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (line == "dump") {
        Serial.println("CAPDUMP|n=" + String(gCaptureCount) + "|drop=" + String(gCaptureDropped));
        for (uint16_t i = 0; i < gCaptureCount; i++) {
          const CapRec &cr = gCaptureBuf[i];
          Serial.printf("CAPD|%u|%s|%s|%d|%s\n", cr.t, cr.kind, cr.key, (int)cr.rssi, cr.name);
        }
        Serial.println("CAPDUMPEND");
      } else if (line == "cap") {
        captureToggle();  // Capture auch per USB-Kommando startbar (Feldtest ohne Knopf)
        Serial.println("CAPTOGGLE|" + String(millis()));
      } else if (line == "sos") {
        if (gSosActive) sosStop(); else sosStart();  // Notfall-Schrei an/aus
      } else if (line == "debug") {
        gDebugLogs = !gDebugLogs;  // Per-Paket-Logs an/aus (Label-Diagnose)
        Serial.println(String("DEBUG|") + (gDebugLogs ? "on" : "off"));
      } else if (line == "zombie") {
        gGridForceZombie = !gGridForceZombie;  // Walker-Test (Peter 16.12.26)
        Serial.println(String("ZOMBIE|") + (gGridForceZombie ? "on" : "off"));
      }
      line = "";
    } else if (line.length() < 16) {
      line += c;
    }
  }
}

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
bool gCriticalAlarm = false;  // Rot-Alarm: kritisches Gerät (Stingray/Hytera/APX...) -> roter Screen, 2x Laufzeit

// ---- Piezo-Piepser (Peters Bauteil aus der Schublade) ----
// GPIO 25 ist frei und sicher (kein Strapping-Pin). Verdrahtung:
// Piezo + -> GPIO25, Piezo - -> GND. Passive Piezos piepen ueber tone(),
// aktive Brummer ignorieren die Frequenz und machen trotzdem Geraeusch.
// DESIGN-REGEL (Jogging): NUR kurze Toene. 3x = roter Alarm, 1x = orange.
// Nie Dauerton, keine Serien ohne Ende — sonst nervt es beim Laufen.
const int PIEZO_PIN = 25;
static int      gBeepCount   = 0;
static bool     gBeepOn      = false;
static uint32_t gBeepEndAt   = 0;
static uint32_t gBeepNextAt  = 0;

static void piezoStart(int count) {
  gBeepCount  = count;
  gBeepNextAt = millis();
}

// ---- Personen-Zwei-Zahlen (Peters Idee: 'sicher' + 'vermutlich') ----
// Ohne Clustering-Ballast: jede Listenzeile ist ein Indiz.
// SICHER    = Aktivitaet die einen Koerper BEWEIST (getragen, entsperrt,
//             Telefonat, Audio).
// VERMUTLICH = personengetragenes Geraet ohne Beweis (iPhone, Pods, Tags,
//             FindMy, Fast Pair, Handoff).
// Orte (WLAN, Soundbar, AirPlay-Ziel) und unbekannte MACs zaehlen NICHT.
static bool isPersonCertainLabel(const String& s) {
  // Aktivitaet die einen Koerper BEWEIST: getragen, in Benutzung,
  // Telefonat, Audio — plus Handoff (arbeitet gerade zwischen Geraeten)
  // und Kopplung (jemand koppelt gerade = hat eben gedrueckt).
  return s.indexOf("getragen") >= 0 || s.indexOf("entsperrt") >= 0 ||
         s.indexOf("Telefonat") >= 0 || s.indexOf("(Audio)") >= 0 ||
         s.indexOf("Handoff") >= 0 || s.indexOf("Kopplung") >= 0;
}
static bool isPersonLikelyLabel(const String& s) {
  if (isPersonCertainLabel(s)) return false;
  // Personengefuehrte Geraete ohne Koerper-Beweis: Handys (Apple + Android),
  // Kopfhhoerer, Tracker.
  return s.indexOf("iPhone") >= 0 || s.indexOf("Pixel") >= 0 ||
         s.indexOf("Galaxy") >= 0 || s.indexOf("OnePlus") >= 0 ||
         s.indexOf("Redmi") >= 0 || s.indexOf("Xiaomi") >= 0 ||
         s.indexOf("Huawei") >= 0 || s.indexOf("Phone") >= 0 ||
         s.indexOf("AirPods") >= 0 || s.indexOf("Fake") >= 0 ||
         s.indexOf("Beats") >= 0 || s.indexOf("Watch") >= 0 ||
         s.indexOf("FindMy") >= 0 || s.indexOf("SmartTag") >= 0 ||
         s.indexOf("AirTag") >= 0 || s.indexOf("Fast Pair") >= 0 ||
         s.indexOf("Tracker") >= 0 || s.indexOf("Jabra") >= 0 ||
         s.indexOf("Buds") >= 0 || s.indexOf("Elite") >= 0 ||
         s.indexOf("LinkBuds") >= 0 || s.indexOf("Soundcore") >= 0 ||
         s.indexOf("Liberty") >= 0 || s.indexOf("WF-") >= 0 ||
         s.indexOf("WH-") >= 0 || s.indexOf("LE_") >= 0;
}

static void piezoUpdate() {
  uint32_t now = millis();
  if (gBeepOn && (int32_t)(now - gBeepEndAt) >= 0) {
    noTone(PIEZO_PIN);
    gBeepOn = false;
  }
  if (!gBeepOn && gBeepCount > 0 && (int32_t)(now - gBeepNextAt) >= 0) {
    tone(PIEZO_PIN, 880, 90);   // 90 ms Piep bei 880 Hz
    gBeepOn     = true;
    gBeepEndAt  = now + 90;
    gBeepCount--;
    gBeepNextAt = now + 260;    // Pause zwischen Piepsern
  }
}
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
static const uint32_t WIFI_SCAN_PERIOD_MS = 120000;  // 2 Min (15.12.26: sys_evt-Druck halbieren)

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

// ---- ESP-NOW Zustand (v1.7) — hier OBEN weil alarmDrawBoth den Ohr-Status
// fuer den violetten Titel braucht (Variablen muessen vor ihrer Nutzung stehen).
#define ESPNOW_RING 4
static char gEspNowRing[ESPNOW_RING][240];
static volatile uint8_t gEspNowHead = 0;
static volatile uint8_t gEspNowCount = 0;
static uint32_t gEspNowLastRxMs = 0;
static uint8_t gEspNowChannel = 1;
static uint32_t gEspNowLastHopMs = 0;
static bool gEspNowChannelLocked = false;  // Sniffys Kanal aendert sich nie
static inline bool espNowEarActive() {
  return gEspNowLastRxMs != 0 && (millis() - gEspNowLastRxMs) < 60000;
}
// Titel-Hintergrund (Peter 15.12.26): schwarz allein, DUNKEL violett wenn
// ein Ohr funk (0x2004 = dunkles Violett, zweite Absenkung nach 0x4828/0x3006).
// EINE Quelle fuer alle Zeichenpfade — sonst wischt ein Pfad den anderen.
static inline uint16_t titleBgColor() {
  return (gMode != MODE_LEARN && !gAlarmActive && espNowEarActive())
           ? (uint16_t)0x2004 : (uint16_t)0x0000;
}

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
static const uint16_t BLE_SCAN_WINDOW_HIGH     = 16;   // 10 ms (80% — aggressiver!)
static const uint32_t BLE_SCAN_INTERVAL_LOW    = 40;   // 25 ms (20% Duty-Cycle)
static const uint16_t BLE_SCAN_WINDOW_LOW      = 12;   // 7.5 ms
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
// Bei >60°C (Die-Temp!): BLE→LOW, DJI-Promiscuous pausiert, WiFi-Scan pausiert
// Bei >70°C: LED-Warnung, Display zeigt "HOT"
// Bei <55°C: Normalbetrieb wieder aufgenommen (Hysterese 5°)
static const float THERMAL_TEMP_WARN    = 60.0f;   // °C — Throttle aktivieren (Die-Temp! Gehäuse ist kühler)
static const float THERMAL_TEMP_CRITICAL = 70.0f;  // °C — Notfallmodus
static const float THERMAL_TEMP_RESUME  = 55.0f;   // °C — Throttle deaktivieren (muss über Normal-Die-Temp liegen!)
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
static bool isCriticalLabel(const String& s);

static void upsertDevice(const String& key,const String& name,const String& kind,int rssi,bool alarmRelevant){
  // Capture-Modus: jedes gesehene Geraet mit Zeitstempel festhalten
  if ((int32_t)(millis() - gCaptureUntilMs) < 0) {
    // Feste Felder, KEINE Heap-Allokation pro Paket (PANIC-Reset-Fix).
    if (gCaptureCount < CAP_MAX) {
      // Dedupe: dasselbe Key innerhalb 2s nicht erneut (2 Min Fenster statt 10 s)
      uint32_t t = millis();
      bool dup = false;
      uint16_t lookback = (gCaptureCount < 64) ? gCaptureCount : 64;
      for (uint16_t k = 1; k <= lookback && !dup; k++) {
        const CapRec &pr = gCaptureBuf[gCaptureCount - k];
        if ((uint32_t)(t - pr.t) > 2000) break;
        if (strncmp(pr.key, key.c_str(), sizeof(pr.key)) == 0) dup = true;
      }
      if (!dup) {
        CapRec &cr = gCaptureBuf[gCaptureCount++];
        cr.t = t;
        cr.rssi = (int16_t)rssi;
        strncpy(cr.kind, kind.c_str(), sizeof(cr.kind) - 1); cr.kind[sizeof(cr.kind) - 1] = 0;
        strncpy(cr.key,  key.c_str(),  sizeof(cr.key)  - 1); cr.key[sizeof(cr.key)  - 1] = 0;
        strncpy(cr.name, name.c_str(), sizeof(cr.name) - 1); cr.name[sizeof(cr.name) - 1] = 0;
      }
    } else gCaptureDropped++;
  }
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
      if (gDebugLogs) addLogLine("DEVICE: " + key + " -> Label: '" + nameLimited + "' RSSI: " + String(rssi) + " Alarm: " + String(alarmRelevant));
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
  
  // Dann: Entferne andere alte Geräte
  // Smart Expire: Benannte Geräte (z.B. "Jabra Elite 45h") länger behalten (300s)
  // MAC-only Einträge schneller entfernen (120s)
  it=gActiveDevices.begin();
  while(it!=gActiveDevices.end()){
    bool isAirTag = (it->first.indexOf("AIRTAG:") == 0);
    if(!isAirTag) {
      // Prüfe ob Gerät einen echten Namen hat (nicht nur MAC)
      String name = it->second.name;
      // FIX 16.12.26: auch "WechselMAC"/"Unbekannt" zaehlen NICHT als benannt
      // (mein Label-Patch hatte sie in die 300s-Klasse gehievt = Kartei wuchs).
      bool isNamedDevice = (name.length() > 0 && !(name.length() == 17 && name.indexOf(':') >= 0) &&
                            name.indexOf("RandomMAC") < 0 && name.indexOf("WechselMAC") < 0 &&
                            name.indexOf("Unbekannt") < 0);
      uint32_t expireTime = isNamedDevice ? 300000 : 120000;  // 300s für benannte, 120s für MAC-only
      if((int32_t)(now-it->second.lastSeen) > (int32_t)expireTime){
        it=gActiveDevices.erase(it);
        expiredCount++;
      }else ++it;
    } else ++it;
  }
  
  // HARTES DACH (16.12.26): die Kartei darf nicht wachsen bis die Listen-
  // Pflege kriecht. Bei >120 Eintraegen die aeltesten raus, benannt oder
  // nicht (Kasernen-Prinzip: begrenzte Ressourcen).
  while (gActiveDevices.size() > 120) {
    auto oldest = gActiveDevices.begin();
    for (auto it2 = gActiveDevices.begin(); it2 != gActiveDevices.end(); ++it2) {
      if ((int32_t)(it2->second.lastSeen - oldest->second.lastSeen) < 0) oldest = it2;
    }
    gActiveDevices.erase(oldest);
    expiredCount++;
  }

  // DEAKTIVIERT: Aggressives Cleanup bei >150 Geräten
  // Grund: Dieses Cleanup hat den 5-Minuten-Schutz für benannte Geräte überschrieben
  // Wenn zu viele Geräte: lieber Liste begrenzen statt Geräte löschen
  // if (gActiveDevices.size() > 150) {
  //   it = gActiveDevices.begin();
  //   while(it != gActiveDevices.end() && gActiveDevices.size() > 100) {
  //     bool isAirTag = (it->first.indexOf("AIRTAG:") == 0);
  //     uint32_t expireTime = isAirTag ? 20000 : 45000;  // 20s für AirTags, 45s für andere
  //     if((int32_t)(now-it->second.lastSeen) > expireTime){
  //       it=gActiveDevices.erase(it);
  //       expiredCount++;
  //       if(isAirTag) airTagExpiredCount++;
  //     }else ++it;
  //   }
  // }
  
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
  // HEAP-FIX (PANIC-Reset 13.12.26): alle Behaelter statisch + clear(),
  // damit pro Display-Refresh kein Realloc/Node-Churn mehr entsteht.
  // Ursache war: vector push_back -> operator new -> bad_alloc -> abort.
  static std::vector<DeviceEntry> allDevices;
  allDevices.clear();  // Kapazitaet bleibt — kein Realloc im Betrieb
  
  // Debug: Zähle alle BLE-Geräte
  int totalBleDevices = 0;
  int filteredByRssi = 0;
  int macAddressDevices = 0;
  
  // Sammle alle BLE-Geräte und DJI-Drohnen (auch signal-schwächere)
  for(auto it = gActiveDevices.begin(); it != gActiveDevices.end(); ++it){
    if(it->second.kind == "BLE" || it->second.kind == "DJI") {
      totalBleDevices++;
      
      // DEBUG: Logge Jabra explizit
      if(it->second.name.indexOf("Jabra") >= 0 || it->second.name.indexOf("jabra") >= 0) {
        if (gDebugLogs) addLogLine("JABRA FOUND in gActiveDevices: Key=" + it->first + " Name=" + it->second.name +
                   " RSSI=" + String(it->second.rssi) + " Kind=" + it->second.kind + 
                   " AlarmRelevant=" + String(it->second.alarmRelevant));
      }
      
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
        if (originalName.c_str() == nullptr) originalName = String("");  // nie ohne Puffer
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
  static std::map<String, DeviceEntry> groupedDevices;  // statisch (HEAP-FIX), Key: normLabelKey(name)
  groupedDevices.clear();
  
  int macAddressesBeforeGrouping = 0;
  int macAddressesAfterGrouping = 0;
  
  for(size_t i = 0; i < allDevices.size(); i++){
    bool isMacBefore = (allDevices[i].name.length() == 17 && allDevices[i].name.indexOf(':') >= 0);
    if(isMacBefore) macAddressesBeforeGrouping++;
    
    String nameKey = normLabelKey(allDevices[i].name);

    // ORDNUNG (Peters Regel 16.12.26): anonyme Mengen bekommen Namen ohne
    // Einzelidentitaet, damit sie sich zu EINER Zeile gruppieren. Eine
    // nackte MAC = 'Unbekannt' (Wald-Regel: Zufalls-MACs verdienen keine
    // Identitaet, aber die Menge bleibt sichtbar).
    String groupName = allDevices[i].name;
    if (groupName.length() == 17 && groupName.indexOf(':') >= 0) {
      nameKey = "unbekannt";
      groupName = "Unbekannt";
    }

    if(groupedDevices.find(nameKey) == groupedDevices.end()){
      // Erster Eintrag mit diesem Namen - übernehme ihn (stärkste RSSI da bereits sortiert)
      groupedDevices[nameKey] = allDevices[i];
      groupedDevices[nameKey].name = groupName;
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
  static std::vector<DeviceEntry> uniqueDevices;  // statisch (HEAP-FIX)
  uniqueDevices.clear();  // Kapazitaet bleibt
  for(auto it = groupedDevices.begin(); it != groupedDevices.end(); ++it){
    uniqueDevices.push_back(it->second);
  }
  
  // Sortiere nochmal nach RSSI (da wir nach Gruppierung neu sortieren müssen)
  // ORDNUNG (Peters Regel 16.12.26): Namentliche Zeilen zuerst (nach RSSI),
  // die anonymen Mengen ganz unten in fester Reihenfolge.
  std::sort(uniqueDevices.begin(), uniqueDevices.end(), [](const DeviceEntry& a, const DeviceEntry& b){
    int ra = (a.name == "WechselMAC") ? 1 : (a.name == "RandomMAC") ? 2 : (a.name == "Unbekannt") ? 3 : 0;
    int rb = (b.name == "WechselMAC") ? 1 : (b.name == "RandomMAC") ? 2 : (b.name == "Unbekannt") ? 3 : 0;
    if (ra != rb) return ra < rb;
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
static std::map<String, uint32_t> gTempWhitelist;  // MAC -> letzte Sichtung (ms)
static std::set<String> gLabelWhitelist; // Label-Whitelist (nur LEARN/Diagnose)
static std::map<String, uint32_t> gAlarmMuteUntil;
static std::map<String, uint8_t> gConsecStrongHits;  // Per-MAC consecutive hits (Fix 1: keine geräteübergreifenden Zaehler)
static std::map<String, int> gRssiEma;  // EMA der RSSI-Werte

static String normLabelKey(const String& s){
  String r=s;
  r.toLowerCase();
  return r;
}

// Whitelist = 'gemeldet und noch da'. Eintraege verfallen nach
// WHITELIST_TTL_MS ohne Sichtung — wiederkommen = neue Person = neuer Alarm
// (Peters Camp-Regel). Jede Sichtung erneuert das Datum, also bleiben
// Dauerpraesente still (kein Daueralarm).
static const uint32_t WHITELIST_TTL_MS = 20UL * 60UL * 1000UL;
static bool inWhitelist(const String& mac){
  if (gTempWhitelist.size() > 512) gTempWhitelist.clear();  // Speicherbremse
  auto it = gTempWhitelist.find(mac);
  if (it == gTempWhitelist.end()) return false;
  if ((uint32_t)(millis() - it->second) > WHITELIST_TTL_MS) {
    gTempWhitelist.erase(it);  // vergessen — Rueckkehr = neuer Alarm
    return false;
  }
  it->second = millis();  // Kontakt erneuert das Datum
  return true;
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
static volatile uint32_t gLastBleSeenMs = 0;  // BLE-Scan-Waechter (16.12.26)

// ---- Race-freie BLE-Snapshot-Kette ----
// getResults() liefert flache Pointer in NimBLE-internen Speicher, den der BLE-Task
// parallel umschreibt -> halb geschriebene Strings -> Heap-Overflow -> Resets.
// LÖSUNG: IM Callback kopieren (dort ist das Objekt stabil), der Loop verarbeitet
// NUR noch unsere eigenen Kopien. getResults() wird nie wieder angefasst.
static SemaphoreHandle_t gBleSnapMutex = nullptr;
static std::vector<NimBLEAdvertisedDevice> gBleSnapshot;  // 32 feste Plätze (resize in setup)
static uint8_t gBleSnapCount = 0;  // belegte Plätze (size() ist immer 32!)

class BleSnapCallbacks : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* dev) override {
    if (!dev || !gBleSnapMutex) return;
    gLastBleSeenMs = millis();  // Scan lebt (Waechter 16.12.26)
    if (xSemaphoreTake(gBleSnapMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
      // Cap 32 + reserve: kein Realloc-Doubling mehr (PANIC 13.12.26) und der
      // Copy-Burst halbiert (PANIC 15.12.26: [NEWFAIL] size=39 free=19KB —
      // die push_back-Kopie starb am Burst-Gipfel, waehrend der Drain daneben
      // lief. Der Heap war nicht kaputt, nur FUER EINEN MOMENT leer).
      // Fang-Code: keine Kopie darf den BLE-Task toeten — Eintrag auslassen.
      // KASERNEN-PRINZIP (PANIC 15.12.26, [NEWFAIL] size=3584): die 32 Plätze
      // werden EINMAL gebaut (resize in setup) und danach nur noch BESetzt —
      // die internen Puffer der alten Einträge werden wiederverwendet statt bei
      // jeder Kopie frisch allociert. push_back kreierte neue Objekte (= frische
      // Vektor-Allokationen im Burst) — ZUWEISUNG tut das nicht.
      if (gBleSnapCount < 32) {
        try {
          gBleSnapshot[gBleSnapCount] = *dev;  // ZUWEISUNG — nutzt alte Puffer
          gBleSnapCount++;
        } catch (...) {
          // Kein Platz in diesem Moment: diese Zeile fehlt, das Geraet lebt.
        }
      }
      xSemaphoreGive(gBleSnapMutex);
    }
  }
};
static BleSnapCallbacks gBleSnapCb;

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
  {0x8802,"Govee","Govee",false},                  // Govee LED-Lampen/-Strips (H6076 etc.)
  {0x00C4,"LG Electronics","LG",false},      // LG (aufgeloest 2026-12-11: DS80QY)
  {0x0969,"Woan Technology","Woan",false},  // Smart-Home, MAC im Payload!
  {0x06D0,"Etekcity","Etekcity",false},      // Etekcity (CAF-Bremslicht, Core200s)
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

#include "company_db.h"  // automatisch generierte BT-SIG-Firmendatenbank (3407 Eintraege)
#include "apple_models.h"  // Apple Modell-Identifiers (ipsw.me, 296 Geraete)

// "iPhone14,2" -> "iPhone 13 Pro" (falls bekannt; sonst leer)
static String lookupAppleModel(const String& ident) {
  if (ident.length() < 4) return "";
  const char* key = ident.c_str();
  int lo = 0, hi = (int)kAppleModelCount - 1;
  while (lo <= hi) {
    int mid = (lo + hi) / 2;
    int cmp = strcmp(kAppleModels[mid].ident, key);
    if (cmp == 0) return String(kAppleModels[mid].name);
    else if (cmp < 0) lo = mid + 1;
    else hi = mid - 1;
  }
  return "";
}

static bool lookupCompany(uint16_t cid, String &nameOut, String &displayOut, bool &suppressOut) {
  for (size_t i = 0; i < sizeof(kCompanyMap)/sizeof(kCompanyMap[0]); ++i) {
    if (kCompanyMap[i].cid == cid) {
      nameOut    = String(kCompanyMap[i].name);
      displayOut = String(kCompanyMap[i].display);
      suppressOut = kCompanyMap[i].suppress;
      return true;
    }
  }
  // Fallback: komplette BT-SIG-Liste per Binärsuche (Peters Quellen-Wunsch)
  int lo = 0, hi = (int)kCompanyDbCount - 1;
  while (lo <= hi) {
    int mid = (lo + hi) / 2;
    if (kCompanyDb[mid].cid == cid) {
      nameOut    = String(kCompanyDb[mid].name);
      displayOut = nameOut;
      suppressOut = false;
      return true;
    } else if (kCompanyDb[mid].cid < cid) {
      lo = mid + 1;
    } else {
      hi = mid - 1;
    }
  }
  return false;
}

// ---- BLE-Random-Adressen unterteilen (Klarblick-Prinzip) ----
// Im ersten Oktett einer Random-Adresse ist der Typ kodiert (Bits 7-6):
// 0b01 = Resolvable Private Address ("WechselMAC", rotierend ~15 min)
// 0b11 = Static Random (bleibt stabil), 0b00 = Non-Resolvable (bleibt)
// Eine WechselMAC verrät: Consumer-Gerät mit Privatsphäre-Modus.
static String randomMacLabel(const String& mac) {
  // 16.12.26 (Peters Wunsch: 'eine Klammer dahinter'): die MAC FLIEGT aus
  // dem Label, damit sich WechselMACs gruppieren wie alle anderen Zeilen
  // ('WechselMAC (12)'). Vorher steckte die MAC im Namen = jede Drehung
  // ein eigener Name = keine Gruppierung. Sniffys Strassen-Verkehr
  // (rotierende Handys) machte das sichtbar.
  if (mac.length() >= 2) {
    uint8_t b = (uint8_t)strtol(mac.substring(0, 2).c_str(), nullptr, 16);
    if (((b >> 6) & 0x03) == 0x01) return "WechselMAC";
  }
  return "RandomMAC";
}

// ---- Starke Indiz-Hersteller (Base-Rate-Logik, Peters Einsicht) ----
// Diese Profi-Hersteller kaufen Zivilisten praktisch nie:
// ihr BLE-Signal ist ein STARKES Indiz auf Behörden-/Einsatz-Ausrüstung.
static bool isProfiVendor(const String& s) {
  return s.indexOf("Hytera") >= 0 || s.indexOf("Sepura") >= 0 ||
         s.indexOf("Harris") >= 0  || s.indexOf("Getac") >= 0 ||
         s.indexOf("Axon") >= 0    || s.indexOf("Tait") >= 0 ||
         s.indexOf("WatchGuard") >= 0 || s.indexOf("Rohde") >= 0;
}

// ---- Kritische Labels (Peters Design-Update): ROT, bleiben länger sichtbar ----
// Abhör-/Behörden-Ausrüstung. Bewusst grosszügig: lieber einmal rot zu viel.
static bool isCriticalLabel(const String& s) {
  return s.indexOf("ABHÖR") >= 0   || s.indexOf("IMSI") >= 0 ||
         s.indexOf("STINGRAY") >= 0 || s.indexOf("POL-RADIO") >= 0 ||
         s.indexOf("MOTOROLA") >= 0 || s.indexOf("Motorola") >= 0 ||
         s.indexOf("APX") >= 0      || s.indexOf("L3HARRIS") >= 0 ||
         s.indexOf("HARRIS") >= 0   || s.indexOf("Harris") >= 0 ||
         s.indexOf("BOS-Indiz") >= 0 || isProfiVendor(s);
}

// ---- Apple-Labels fuer die LILA-Darstellung (Peters Design) ----
// Lila = die ganze Apfelwelt. Türkis bleibt den Trackern vorbehalten.
static bool isAppleDisplayLabel(const String& s) {
  // Schutzwall (PANIC 15.12.26): ein String ohne Puffer (default/moved-from)
  // laesst indexOf -> strstr(nullptr) abstuerzen (LoadProhibited, Kern 1).
  if (s.length() == 0) return false;
  return s.indexOf("Apple") >= 0 || s.indexOf("iPhone") >= 0 || s.indexOf("iPad") >= 0 ||
         s.indexOf("iPod") >= 0 || s.indexOf("AirPods") >= 0 || s.indexOf("Beats") >= 0 ||
         s.indexOf("Watch getragen") >= 0 || s.indexOf("Uhr am Arm") >= 0 ||
         s.indexOf("FindMy") >= 0 || s.indexOf("iBeacon") >= 0 || s.indexOf("AirPlay") >= 0 ||
         s.indexOf("HomePod") >= 0 || s.indexOf("Pencil") >= 0 || s.indexOf("AirPrint") >= 0 ||
         s.indexOf("AirDrop") >= 0;
}

// ---- Eindeutige Apple-Labels duerfen warnen (Peters neue Policy) ----
// Frueher: Apple nie alarmrelevant, weil 'Apple' zu nebelig war.
// Jetzt: Continuity-Katalog liefert KLASSE + AKTIVITAET -> wenn wir das
// Geraet eindeutig erkennen, darf es wie jedes andere Geraet warnen.
static bool isSpecificAppleLabel(const String& s) {
  // Generisch/unspezifisch bleibt ruhig:
  if (s.length() == 0) return false;
  if (s == "Apple" || s == "Apple (Continuity)" || s == "Apple iBeacon" ||
      s == "Apple Device" || s.indexOf("Apple Nearby") >= 0 ||
      s.indexOf("AirDrop Hash") >= 0) return false;
  // Alles andere ist eine konkrete Klasse, Aktivitaet oder ein Modell:
  return s.indexOf("iPhone") >= 0 || s.indexOf("iPad") >= 0 || s.indexOf("iPod") >= 0 ||
         s.indexOf("AirPods") >= 0 || s.indexOf("Beats") >= 0 || s.indexOf("Watch") >= 0 ||
         s.indexOf("Uhr am Arm") >= 0 || s.indexOf("Apple TV") >= 0 ||
         s.indexOf("HomePod") >= 0 || s.indexOf("Mac") >= 0 || s.indexOf("Handoff") >= 0 ||
         s.indexOf("AirPlay") >= 0 || s.indexOf("FindMy") >= 0 ||
         s.indexOf("Telefonat") >= 0 || s.indexOf("faehrt") >= 0 ||
         s.indexOf("Pencil") >= 0;
}

// ---- OUI (MAC-Adresse ersten 3 Bytes) → Hersteller-Name ----
// IEEE OUI Database: Die ersten 3 Bytes einer MAC-Adresse identifizieren den Hersteller
struct OuiEntry { const char* oui; const char* display; };
static const OuiEntry kOuiMap[] = {
  // === KRITISCH: Behörden-/Einsatz-Ausrüstung (Peters Base-Rate-Logik) ===
  // IEEE OUI Registry, gegriffen 2026-12-11. Wer benutzt das sonst?
  {"64:69:BC","Hytera"},   {"9C:06:6E","Hytera"},
  {"00:1E:96","Sepura"},   {"00:0D:CA","Tait"},
  {"00:17:F3","Harris"},   {"00:06:EC","Harris"},   {"00:00:C3","Harris"},
  {"00:25:DF","Axon"},     {"00:1D:96","WatchGuard Video"},
  {"00:A0:57","Rohde & Schwarz"},
  {"00:04:7D","Motorola Solutions"}, {"00:1F:92","Motorola Solutions"},
  {"00:18:85","Motorola Solutions"}, {"4C:CC:34","Motorola Solutions"},
  {"10:74:6F","Motorola Solutions"}, {"B8:E2:8C","Motorola Solutions"},
  {"9C:86:2B","Motorola Solutions"}, {"48:2C:EA","Motorola Business Radios"},
  {"E8:0A:B9","Cisco Systems Inc"},
  {"F0:1B:24","zte corporation"},
  {"B8:4C:87","IEEE Registration Au"},
  {"E0:06:30","HUAWEI TECHNOLOGIES "},
  {"E4:C7:67","Intel Corporate"},
  {"D4:8A:FC","Espressif Inc."},
  {"E4:65:B8","Espressif Inc."},
  {"98:EE:8C","zte corporation"},
  {"90:C7:10","zte corporation"},
  {"48:DA:35","IEEE Registration Au"},
  {"DC:51:93","zte corporation"},
  {"F4:2E:48","zte corporation"},
  {"48:1B:A4","Cisco Systems Inc"},
  {"F0:EE:7A","Apple Inc."},
  {"20:3A:EB","zte corporation"},
  {"D8:DA:F1","HUAWEI TECHNOLOGIES "},
  {"54:44:3B","HUAWEI TECHNOLOGIES "},
  {"5C:70:75","HUAWEI TECHNOLOGIES "},
  {"40:F3:B0","Texas Instruments"},
  {"14:9C:EF","Texas Instruments"},
  {"80:C4:1B","Texas Instruments"},
  {"34:68:B5","Texas Instruments"},
  {"58:AD:12","Apple Inc."},
  {"60:FD:A6","Apple Inc."},
  {"80:A9:97","Apple Inc."},
  {"34:8C:5E","Apple Inc."},
  {"6C:03:B5","Cisco Systems Inc"},
  {"58:C4:1E","IEEE Registration Au"},
  {"F4:3A:7B","zte corporation"},
  {"68:9E:29","zte corporation"},
  {"A0:02:A5","Intel Corporate"},
  {"88:7B:2C","zte corporation"},
  {"64:1B:2F","Samsung Electronics "},
  {"9C:73:B1","Samsung Electronics "},
  {"38:8A:06","Samsung Electronics "},
  {"78:2D:AD","HUAWEI TECHNOLOGIES "},
  {"D0:61:58","HUAWEI TECHNOLOGIES "},
  {"24:4B:F1","HUAWEI TECHNOLOGIES "},
  {"90:88:55","Cisco Systems Inc"},
  {"68:71:61","Cisco Systems Inc"},
  {"C4:EB:FF","zte corporation"},
  {"4C:EC:0F","Cisco Systems Inc"},
  {"20:15:82","Apple Inc."},
  {"40:92:1A","Apple Inc."},
  {"10:E2:C9","Apple Inc."},
  {"F0:A0:B1","HUAWEI TECHNOLOGIES "},
  {"40:4F:42","HUAWEI TECHNOLOGIES "},
  {"E0:3C:1C","IEEE Registration Au"},
  {"70:66:B9","Huawei Device Co. L"},
  {"C4:A1:AE","Huawei Device Co. L"},
  {"AC:90:73","HUAWEI TECHNOLOGIES "},
  {"FC:1D:3A","HUAWEI TECHNOLOGIES "},
  {"E4:BE:FB","HUAWEI TECHNOLOGIES "},
  {"58:F8:D7","HUAWEI TECHNOLOGIES "},
  {"3C:F9:F0","zte corporation"},
  {"68:77:DA","zte corporation"},
  {"5C:64:F1","Cisco Systems Inc"},
  {"9C:DB:AF","HUAWEI TECHNOLOGIES "},
  {"0C:2E:57","HUAWEI TECHNOLOGIES "},
  {"E8:D7:75","HUAWEI TECHNOLOGIES "},
  {"48:BC:E1","Samsung Electronics "},
  {"D0:D0:03","Samsung Electronics "},
  {"A4:FC:14","Apple Inc."},
  {"A8:1A:F1","Apple Inc."},
  {"CC:08:FA","Apple Inc."},
  {"90:9B:6F","Apple Inc."},
  {"74:73:B4","Apple Inc."},
  {"30:1F:48","zte corporation"},
  {"38:FC:34","Huawei Device Co. L"},
  {"3C:F6:92","Huawei Device Co. L"},
  {"94:0E:E7","HUAWEI TECHNOLOGIES "},
  {"A8:B2:71","HUAWEI TECHNOLOGIES "},
  {"2C:AB:33","Texas Instruments"},
  {"28:B5:E8","Texas Instruments"},
  {"C4:A5:59","IEEE Registration Au"},
  {"30:82:16","Apple Inc."},
  {"0C:CC:47","IEEE Registration Au"},
  {"5C:3E:06","Cisco Systems Inc"},
  {"C8:28:E5","Cisco Systems Inc"},
  {"0C:FC:18","HUAWEI TECHNOLOGIES "},
  {"AC:AD:4B","zte corporation"},
  {"F0:22:1D","IEEE Registration Au"},
  {"44:49:88","Intel Corporate"},
  {"7C:29:6F","Apple Inc."},
  {"40:ED:CF","Apple Inc."},
  {"8C:98:6B","Apple Inc."},
  {"1C:86:82","Apple Inc."},
  {"80:54:E3","Apple Inc."},
  {"10:2E:00","Intel Corporate"},
  {"20:3A:43","Intel Corporate"},
  {"F8:DE:73","HUAWEI TECHNOLOGIES "},
  {"EC:1A:02","HUAWEI TECHNOLOGIES "},
  {"D0:09:C8","Cisco Systems Inc"},
  {"44:64:3C","Cisco Systems Inc"},
  {"24:16:1B","Cisco Systems Inc"},
  {"C0:4E:8A","HUAWEI TECHNOLOGIES "},
  {"08:1A:FD","Huawei Device Co. L"},
  {"C0:BF:AC","Huawei Device Co. L"},
  {"44:27:2E","Huawei Device Co. L"},
  {"24:09:35","Samsung Electronics "},
  {"C4:83:72","IEEE Registration Au"},
  {"C0:A5:E8","Intel Corporate"},
  {"90:65:84","Intel Corporate"},
  {"28:C5:D2","Intel Corporate"},
  {"84:22:89","Samsung Electronics "},
  {"E8:FF:98","Huawei Device Co. L"},
  {"24:15:51","Huawei Device Co. L"},
  {"58:95:7E","Huawei Device Co. L"},
  {"2C:94:52","HUAWEI TECHNOLOGIES "},
  {"60:01:B1","HUAWEI TECHNOLOGIES "},
  {"B8:14:4D","Apple Inc."},
  {"EC:28:D3","Apple Inc."},
  {"5C:BB:EE","zte corporation"},
  {"08:65:18","Apple Inc."},
  {"2C:57:CE","Apple Inc."},
  {"80:39:8C","Samsung Electronics "},
  {"98:0D:6F","Samsung Electronics "},
  {"D8:A0:E8","zte corporation"},
  {"88:3C:C5","IEEE Registration Au"},
  {"B0:67:B5","Apple Inc."},
  {"5C:52:84","Apple Inc."},
  {"C0:95:6D","Apple Inc."},
  {"3C:39:C8","Apple Inc."},
  {"A8:AB:B5","Apple Inc."},
  {"58:64:C4","Apple Inc."},
  {"BC:F8:8B","zte corporation"},
  {"3C:A7:AE","zte corporation"},
  {"AC:31:84","Huawei Device Co. L"},
  {"50:3F:50","Huawei Device Co. L"},
  {"2C:69:1D","IEEE Registration Au"},
  {"CC:29:BD","zte corporation"},
  {"C4:3D:1A","Intel Corporate"},
  {"04:E8:B9","Intel Corporate"},
  {"E0:2E:0B","Intel Corporate"},
  {"3C:E0:64","Texas Instruments"},
  {"E0:92:8F","Texas Instruments"},
  {"CC:03:7B","Texas Instruments"},
  {"58:1C:F8","Intel Corporate"},
  {"AC:19:8E","Intel Corporate"},
  {"C8:5E:A9","Intel Corporate"},
  {"54:9A:11","IEEE Registration Au"},
  {"EC:A6:2F","HUAWEI TECHNOLOGIES "},
  {"0C:BE:F1","Huawei Device Co. L"},
  {"AC:93:6A","Huawei Device Co. L"},
  {"38:A4:4B","Huawei Device Co. L"},
  {"80:19:70","Samsung Electronics "},
  {"B4:8A:0A","Espressif Inc."},
  {"38:22:F4","Huawei Device Co. L"},
  {"80:02:F4","IEEE Registration Au"},
  {"30:D5:87","Samsung Electronics "},
  {"A0:42:D1","Huawei Device Co. L"},
  {"58:87:9F","Huawei Device Co. L"},
  {"80:3C:20","HUAWEI TECHNOLOGIES "},
  {"A4:DD:58","HUAWEI TECHNOLOGIES "},
  {"08:E6:3B","zte corporation"},
  {"88:C1:74","zte corporation"},
  {"1C:AF:4A","Samsung Electronics "},
  {"C8:12:0B","Samsung Electronics "},
  {"6C:15:24","IEEE Registration Au"},
  {"E8:DC:6C","Cisco Systems Inc"},
  {"B0:3F:64","Apple Inc."},
  {"2C:82:17","Apple Inc."},
  {"14:2D:4D","Apple Inc."},
  {"EC:42:CC","Apple Inc."},
  {"B8:21:1C","Apple Inc."},
  {"AC:51:AB","HUAWEI TECHNOLOGIES "},
  {"48:CD:D3","HUAWEI TECHNOLOGIES "},
  {"24:EB:ED","HUAWEI TECHNOLOGIES "},
  {"38:8F:30","Samsung Electronics "},
  {"50:42:89","zte corporation"},
  {"84:C6:92","Texas Instruments"},
  {"6C:B2:FD","Texas Instruments"},
  {"6C:93:08","IEEE Registration Au"},
  {"B0:A4:F0","HUAWEI TECHNOLOGIES "},
  {"C0:06:0C","HUAWEI TECHNOLOGIES "},
  {"74:26:FF","zte corporation"},
  {"C4:27:28","zte corporation"},
  {"E8:D3:22","Cisco Systems Inc"},
  {"98:8F:E0","IEEE Registration Au"},
  {"DC:80:84","Apple Inc."},
  {"34:B8:83","Cisco Systems Inc"},
  {"80:65:7C","Apple Inc."},
  {"18:D7:93","IEEE Registration Au"},
  {"D8:B6:73","Texas Instruments"},
  {"94:E6:86","Espressif Inc."},
  {"F8:28:C9","HUAWEI TECHNOLOGIES "},
  {"FC:11:93","HUAWEI TECHNOLOGIES "},
  {"DC:36:43","IEEE Registration Au"},
  {"04:EE:E8","IEEE Registration Au"},
  {"DC:CC:E6","Samsung Electronics "},
  {"F0:65:AE","Samsung Electronics "},
  {"50:89:D1","Huawei Device Co. L"},
  {"BC:D0:74","Apple Inc."},
  {"8C:F8:C5","Intel Corporate"},
  {"A0:59:50","Intel Corporate"},
  {"08:F8:0D","IEEE Registration Au"},
  {"BC:45:5B","Samsung Electronics "},
  {"B0:3C:DC","Intel Corporate"},
  {"84:15:D3","HUAWEI TECHNOLOGIES "},
  {"D4:94:00","HUAWEI TECHNOLOGIES "},
  {"3C:A9:16","Huawei Device Co. L"},
  {"80:6A:00","Cisco Systems Inc"},
  {"A0:6C:65","Texas Instruments"},
  {"F4:A4:54","IEEE Registration Au"},
  {"C4:1C:07","Samsung Electronics "},
  {"40:11:C3","Samsung Electronics "},
  {"C4:7D:9F","Samsung Electronics "},
  {"60:4D:E1","HUAWEI TECHNOLOGIES "},
  {"70:4E:6B","HUAWEI TECHNOLOGIES "},
  {"60:3D:29","HUAWEI TECHNOLOGIES "},
  {"10:A5:1D","Intel Corporate"},
  {"50:7C:6F","Intel Corporate"},
  {"98:DD:60","Apple Inc."},
  {"C0:44:42","Apple Inc."},
  {"D4:68:AA","Apple Inc."},
  {"F8:C3:CC","Apple Inc."},
  {"54:C4:80","HUAWEI TECHNOLOGIES "},
  {"08:8E:90","Intel Corporate"},
  {"E8:F9:D4","HUAWEI TECHNOLOGIES "},
  {"B0:C7:87","HUAWEI TECHNOLOGIES "},
  {"0C:4F:9B","HUAWEI TECHNOLOGIES "},
  {"48:2F:D7","HUAWEI TECHNOLOGIES "},
  {"7C:21:4A","Intel Corporate"},
  {"50:84:92","Intel Corporate"},
  {"98:80:BB","IEEE Registration Au"},
  {"A0:D7:F3","Samsung Electronics "},
  {"78:90:A2","zte corporation"},
  {"AC:BC:D9","Cisco Systems Inc"},
  {"54:6C:EB","Intel Corporate"},
  {"00:93:37","Intel Corporate"},
  {"58:CE:2A","Intel Corporate"},
  {"84:7B:57","Intel Corporate"},
  {"40:06:D5","Cisco Systems Inc"},
  {"AC:5E:14","HUAWEI TECHNOLOGIES "},
  {"20:DF:73","HUAWEI TECHNOLOGIES "},
  {"48:12:8F","HUAWEI TECHNOLOGIES "},
  {"10:3C:59","zte corporation"},
  {"9C:56:36","Huawei Device Co. L"},
  {"A4:C6:9A","Samsung Electronics "},
  {"8C:B8:7E","Intel Corporate"},
  {"70:1A:B8","Intel Corporate"},
  {"54:44:A3","Samsung Electronics "},
  {"08:9E:84","HUAWEI TECHNOLOGIES "},
  {"78:5E:E8","IEEE Registration Au"},
  {"D8:BE:1F","Apple Inc."},
  {"98:50:2E","Apple Inc."},
  {"58:0A:D4","Apple Inc."},
  {"A4:77:F3","Apple Inc."},
  {"CC:BC:E3","HUAWEI TECHNOLOGIES "},
  {"08:8E:DC","Apple Inc."},
  {"A8:4A:28","Apple Inc."},
  {"08:45:D1","Cisco Systems Inc"},
  {"3C:93:F4","HUAWEI TECHNOLOGIES "},
  {"64:33:B5","IEEE Registration Au"},
  {"50:4B:9E","Huawei Device Co. L"},
  {"04:7A:AE","Huawei Device Co. L"},
  {"68:87:C6","Cisco Systems Inc"},
  {"80:24:8F","Cisco Systems Inc"},
  {"44:A9:2C","IEEE Registration Au"},
  {"84:AC:16","Apple Inc."},
  {"2C:BC:87","Apple Inc."},
  {"50:78:B0","Huawei Device Co. L"},
  {"E4:07:2B","Huawei Device Co. L"},
  {"24:46:E4","HUAWEI TECHNOLOGIES "},
  {"FC:A8:9B","Texas Instruments"},
  {"98:F0:7B","Texas Instruments"},
  {"34:B4:72","Espressif Inc."},
  {"F4:26:79","Intel Corporate"},
  {"78:13:05","IEEE Registration Au"},
  {"34:24:3E","zte corporation"},
  {"F4:46:37","Intel Corporate"},
  {"50:5D:7A","zte corporation"},
  {"C4:12:34","Apple Inc."},
  {"3C:A6:F6","Apple Inc."},
  {"68:1B:EF","HUAWEI TECHNOLOGIES "},
  {"4C:AB:4F","Apple Inc."},
  {"9C:58:3C","Apple Inc."},
  {"78:06:C9","Huawei Device Co. L"},
  {"E8:A6:CA","Huawei Device Co. L"},
  {"CC:FA:66","Huawei Device Co. L"},
  {"A0:E7:0B","Intel Corporate"},
  {"1C:3C:D4","HUAWEI TECHNOLOGIES "},
  {"F4:E4:51","HUAWEI TECHNOLOGIES "},
  {"AC:74:B1","Intel Corporate"},
  {"F4:60:77","Texas Instruments"},
  {"24:A7:99","Huawei Device Co. L"},
  {"7C:3E:74","Huawei Device Co. L"},
  {"B8:A3:77","Cisco Systems Inc"},
  {"E4:4E:2D","Cisco Systems Inc"},
  {"DC:21:5C","Intel Corporate"},
  {"C4:23:60","Intel Corporate"},
  {"10:3D:1C","Intel Corporate"},
  {"38:87:D5","Intel Corporate"},
  {"34:AB:95","Espressif Inc."},
  {"F8:97:53","Huawei Device Co. L"},
  {"58:94:AE","Huawei Device Co. L"},
  {"B0:3A:CE","Huawei Device Co. L"},
  {"F8:4C:DA","HUAWEI TECHNOLOGIES "},
  {"FC:4E:A4","Apple Inc."},
  {"F4:BE:EC","Apple Inc."},
  {"54:E6:1B","Apple Inc."},
  {"F4:FB:B8","HUAWEI TECHNOLOGIES "},
  {"A0:70:B7","HUAWEI TECHNOLOGIES "},
  {"78:B5:54","Huawei Device Co. L"},
  {"68:9E:6A","Huawei Device Co. L"},
  {"28:2B:96","Huawei Device Co. L"},
  {"CC:33:31","Texas Instruments"},
  {"08:F6:06","zte corporation"},
  {"1C:D1:E0","Cisco Systems Inc"},
  {"E8:FD:35","Huawei Device Co. L"},
  {"EC:C5:D2","Huawei Device Co. L"},
  {"64:6E:E0","Intel Corporate"},
  {"04:56:E5","Intel Corporate"},
  {"24:45:6B","Huawei Device Co. L"},
  {"48:38:71","Huawei Device Co. L"},
  {"64:79:F0","Intel Corporate"},
  {"10:A4:DA","HUAWEI TECHNOLOGIES "},
  {"28:D3:EA","Huawei Device Co. L"},
  {"A8:F2:66","Huawei Device Co. L"},
  {"3C:9B:C6","Huawei Device Co. L"},
  {"7C:50:79","Intel Corporate"},
  {"80:38:FB","Intel Corporate"},
  {"50:1F:C6","Apple Inc."},
  {"CC:69:FA","Apple Inc."},
  {"10:CE:E9","Apple Inc."},
  {"AC:82:47","Intel Corporate"},
  {"F0:25:8E","HUAWEI TECHNOLOGIES "},
  {"9C:74:6F","HUAWEI TECHNOLOGIES "},
  {"54:09:10","Apple Inc."},
  {"9C:FC:28","Apple Inc."},
  {"B4:85:E1","Apple Inc."},
  {"0C:19:F8","Apple Inc."},
  {"38:20:28","HUAWEI TECHNOLOGIES "},
  {"E4:77:27","HUAWEI TECHNOLOGIES "},
  {"10:51:07","Intel Corporate"},
  {"C4:E2:87","HUAWEI TECHNOLOGIES "},
  {"54:F6:07","Huawei Device Co. L"},
  {"9C:82:3F","Huawei Device Co. L"},
  {"F4:B3:01","Intel Corporate"},
  {"18:CE:94","Samsung Electronics "},
  {"78:37:16","Samsung Electronics "},
  {"78:CF:2F","HUAWEI TECHNOLOGIES "},
  {"A8:3B:5C","HUAWEI TECHNOLOGIES "},
  {"04:5F:B9","Cisco Systems Inc"},
  {"04:49:5D","Huawei Device Co. L"},
  {"F0:FE:E7","Huawei Device Co. L"},
  {"E8:F4:08","Intel Corporate"},
  {"48:4C:29","HUAWEI TECHNOLOGIES "},
  {"C4:D4:38","HUAWEI TECHNOLOGIES "},
  {"54:21:1D","Huawei Device Co. L"},
  {"8C:AE:49","IEEE Registration Au"},
  {"24:64:9F","Huawei Device Co. L"},
  {"0C:17:73","Huawei Device Co. L"},
  {"E8:1E:92","Huawei Device Co. L"},
  {"88:8E:68","Huawei Device Co. L"},
  {"6C:B8:81","zte corporation"},
  {"98:9A:B9","zte corporation"},
  {"00:8A:55","Huawei Device Co. L"},
  {"64:A2:8A","Huawei Device Co. L"},
  {"AC:47:1B","Huawei Device Co. L"},
  {"14:AB:02","HUAWEI TECHNOLOGIES "},
  {"B4:56:E3","Apple Inc."},
  {"3C:61:05","Espressif Inc."},
  {"4C:20:B8","Apple Inc."},
  {"14:88:E6","Apple Inc."},
  {"B0:C5:3C","Cisco Systems Inc"},
  {"EC:CE:13","Cisco Systems Inc"},
  {"C4:18:E9","Samsung Electronics "},
  {"1C:E5:7F","Samsung Electronics "},
  {"D4:4F:67","HUAWEI TECHNOLOGIES "},
  {"10:71:00","Huawei Device Co. L"},
  {"B4:FF:98","HUAWEI TECHNOLOGIES "},
  {"90:80:8F","Huawei Device Co. L"},
  {"18:45:16","Texas Instruments"},
  {"D0:2E:AB","Texas Instruments"},
  {"F0:F7:E7","HUAWEI TECHNOLOGIES "},
  {"58:95:D8","IEEE Registration Au"},
  {"40:B5:C1","Cisco Systems Inc"},
  {"84:54:DF","Huawei Device Co. L"},
  {"E8:84:A5","Intel Corporate"},
  {"FC:66:CF","Apple Inc."},
  {"AC:1D:06","Apple Inc."},
  {"44:A8:FC","Apple Inc."},
  {"F8:10:93","Apple Inc."},
  {"5C:D8:9E","Huawei Device Co. L"},
  {"D8:F8:83","Intel Corporate"},
  {"DC:77:4C","Cisco Systems Inc"},
  {"FC:44:82","Intel Corporate"},
  {"00:61:51","HUAWEI TECHNOLOGIES "},
  {"BC:76:C5","HUAWEI TECHNOLOGIES "},
  {"E4:D3:73","HUAWEI TECHNOLOGIES "},
  {"C0:BC:9A","HUAWEI TECHNOLOGIES "},
  {"B8:DD:71","zte corporation"},
  {"3C:9C:0F","Intel Corporate"},
  {"A8:02:DB","zte corporation"},
  {"24:1A:E6","Huawei Device Co. L"},
  {"FC:73:FB","HUAWEI TECHNOLOGIES "},
  {"94:AE:F0","Cisco Systems Inc"},
  {"14:00:7D","zte corporation"},
  {"24:E9:CA","Huawei Device Co. L"},
  {"98:B8:BC","Samsung Electronics "},
  {"94:08:C7","Huawei Device Co. L"},
  {"C8:CA:63","Huawei Device Co. L"},
  {"94:37:F7","Huawei Device Co. L"},
  {"18:4E:16","Samsung Electronics "},
  {"C0:3D:03","Samsung Electronics "},
  {"D0:C6:37","Intel Corporate"},
  {"38:68:93","Intel Corporate"},
  {"90:3F:EA","HUAWEI TECHNOLOGIES "},
  {"20:AB:48","HUAWEI TECHNOLOGIES "},
  {"CC:D7:3C","HUAWEI TECHNOLOGIES "},
  {"94:E7:0B","Intel Corporate"},
  {"04:6C:59","Intel Corporate"},
  {"E8:85:4B","Apple Inc."},
  {"28:EC:95","Apple Inc."},
  {"E0:2B:96","Apple Inc."},
  {"10:5D:DC","Huawei Device Co. L"},
  {"DC:73:85","Huawei Device Co. L"},
  {"54:55:D5","Huawei Device Co. L"},
  {"54:21:9D","Samsung Electronics "},
  {"3C:30:6F","HUAWEI TECHNOLOGIES "},
  {"80:E1:BF","HUAWEI TECHNOLOGIES "},
  {"48:2C:D0","HUAWEI TECHNOLOGIES "},
  {"D8:71:4D","Texas Instruments"},
  {"0C:EC:80","Texas Instruments"},
  {"70:9F:2D","zte corporation"},
  {"A0:DE:0F","Huawei Device Co. L"},
  {"F4:87:C5","Huawei Device Co. L"},
  {"3C:F6:52","zte corporation"},
  {"C0:9B:F4","IEEE Registration Au"},
  {"68:E2:09","HUAWEI TECHNOLOGIES "},
  {"AC:4A:56","Cisco Systems Inc"},
  {"D0:AB:D5","Intel Corporate"},
  {"D4:C1:C8","zte corporation"},
  {"88:D2:74","zte corporation"},
  {"BC:5A:56","Cisco Systems Inc"},
  {"F4:B7:8D","HUAWEI TECHNOLOGIES "},
  {"A4:16:E7","HUAWEI TECHNOLOGIES "},
  {"B4:09:31","HUAWEI TECHNOLOGIES "},
  {"94:E7:EA","HUAWEI TECHNOLOGIES "},
  {"94:E4:BA","Huawei Device Co. L"},
  {"34:71:46","Huawei Device Co. L"},
  {"2C:C5:46","Huawei Device Co. L"},
  {"0C:83:9A","Huawei Device Co. L"},
  {"E0:E0:FC","Huawei Device Co. L"},
  {"E0:D4:E8","Intel Corporate"},
  {"B4:40:A4","Apple Inc."},
  {"48:B8:A3","Apple Inc."},
  {"F4:DB:E3","Apple Inc."},
  {"04:BD:BF","Samsung Electronics "},
  {"BC:7A:BF","Samsung Electronics "},
  {"60:68:4E","Samsung Electronics "},
  {"80:20:FD","Samsung Electronics "},
  {"B4:CE:40","Samsung Electronics "},
  {"94:CC:04","IEEE Registration Au"},
  {"34:78:39","zte corporation"},
  {"2C:1A:01","HUAWEI TECHNOLOGIES "},
  {"24:16:9D","Cisco Systems Inc"},
  {"6C:16:32","HUAWEI TECHNOLOGIES "},
  {"74:22:BB","Huawei Device Co. L"},
  {"F8:0D:F0","zte corporation"},
  {"9C:E9:1C","zte corporation"},
  {"3C:FA:D3","IEEE Registration Au"},
  {"10:29:59","Apple Inc."},
  {"14:F6:D8","Intel Corporate"},
  {"9C:E1:76","Cisco Systems Inc"},
  {"B4:1A:1D","Samsung Electronics "},
  {"E4:76:84","Apple Inc."},
  {"F0:5C:D5","Apple Inc."},
  {"70:EA:5A","Apple Inc."},
  {"4C:E1:76","Cisco Systems Inc"},
  {"70:2F:35","HUAWEI TECHNOLOGIES "},
  {"D8:3B:BF","Intel Corporate"},
  {"F4:FE:FB","Samsung Electronics "},
  {"3C:41:0E","Cisco Systems Inc"},
  {"00:69:67","IEEE Registration Au"},
  {"0C:E4:A0","Huawei Device Co. L"},
  {"BC:1A:E4","Huawei Device Co. L"},
  {"74:0A:E1","Huawei Device Co. L"},
  {"B4:A8:98","Huawei Device Co. L"},
  {"00:27:E3","Cisco Systems Inc"},
  {"78:17:BE","HUAWEI TECHNOLOGIES "},
  {"E0:40:07","Huawei Device Co. L"},
  {"90:FD:73","zte corporation"},
  {"90:81:2A","Apple Inc."},
  {"B8:7B:C5","Apple Inc."},
  {"40:70:F5","Apple Inc."},
  {"B0:35:B5","Apple Inc."},
  {"80:0C:67","Apple Inc."},
  {"6C:D2:BA","zte corporation"},
  {"70:CE:8C","Samsung Electronics "},
  {"04:D1:6E","IEEE Registration Au"},
  {"D8:8A:DC","Huawei Device Co. L"},
  {"10:E9:53","Huawei Device Co. L"},
  {"0C:2F:B0","Samsung Electronics "},
  {"F0:3F:95","HUAWEI TECHNOLOGIES "},
  {"18:56:44","HUAWEI TECHNOLOGIES "},
  {"9C:69:D1","HUAWEI TECHNOLOGIES "},
  {"B4:02:16","Cisco Systems Inc"},
  {"54:A4:93","IEEE Registration Au"},
  {"30:FB:B8","HUAWEI TECHNOLOGIES "},
  {"F4:BD:9E","Cisco Systems Inc"},
  {"84:46:FE","HUAWEI TECHNOLOGIES "},
  {"D8:29:18","HUAWEI TECHNOLOGIES "},
  {"4C:1D:96","Intel Corporate"},
  {"94:E6:F7","Intel Corporate"},
  {"08:60:83","zte corporation"},
  {"E0:19:54","zte corporation"},
  {"10:32:7E","Huawei Device Co. L"},
  {"08:4F:A9","Cisco Systems Inc"},
  {"08:4F:F9","Cisco Systems Inc"},
  {"98:06:37","IEEE Registration Au"},
  {"44:D7:91","HUAWEI TECHNOLOGIES "},
  {"D4:6B:A6","HUAWEI TECHNOLOGIES "},
  {"CC:05:77","HUAWEI TECHNOLOGIES "},
  {"30:8B:B2","Cisco Systems Inc"},
  {"60:8B:0E","Apple Inc."},
  {"14:42:FC","Texas Instruments"},
  {"50:E0:85","Intel Corporate"},
  {"6C:5E:3B","Cisco Systems Inc"},
  {"D4:62:EA","HUAWEI TECHNOLOGIES "},
  {"54:BA:D6","HUAWEI TECHNOLOGIES "},
  {"24:16:6D","HUAWEI TECHNOLOGIES "},
  {"94:0B:19","HUAWEI TECHNOLOGIES "},
  {"70:C7:F2","HUAWEI TECHNOLOGIES "},
  {"88:F5:6E","HUAWEI TECHNOLOGIES "},
  {"C8:C2:FA","HUAWEI TECHNOLOGIES "},
  {"CC:64:A6","HUAWEI TECHNOLOGIES "},
  {"50:AF:4D","zte corporation"},
  {"C8:EA:F8","zte corporation"},
  {"84:8B:CD","IEEE Registration Au"},
  {"88:29:9C","Samsung Electronics "},
  {"7C:89:56","Samsung Electronics "},
  {"DC:71:96","Intel Corporate"},
  {"D4:6A:35","Cisco Systems Inc"},
  {"C8:2C:2B","IEEE Registration Au"},
  {"F8:9A:78","HUAWEI TECHNOLOGIES "},
  {"88:F8:72","HUAWEI TECHNOLOGIES "},
  {"EC:56:23","HUAWEI TECHNOLOGIES "},
  {"54:86:BC","Cisco Systems Inc"},
  {"B8:08:CF","Intel Corporate"},
  {"00:30:85","Cisco Systems Inc"},
  {"C4:B3:6A","Cisco Systems Inc"},
  {"6C:8B:D3","Cisco Systems Inc"},
  {"34:E1:D1","IEEE Registration Au"},
  {"18:02:2D","HUAWEI TECHNOLOGIES "},
  {"8C:79:F5","Samsung Electronics "},
  {"48:F8:DB","HUAWEI TECHNOLOGIES "},
  {"68:17:29","Intel Corporate"},
  {"88:B2:91","Apple Inc."},
  {"C4:2A:D0","Apple Inc."},
  {"CC:D2:81","Apple Inc."},
  {"04:EE:03","Texas Instruments"},
  {"4C:24:98","Texas Instruments"},
  {"A8:E2:C1","Texas Instruments"},
  {"90:9A:77","Texas Instruments"},
  {"00:EE:AB","Cisco Systems Inc"},
  {"D4:3B:04","Intel Corporate"},
  {"84:13:9F","zte corporation"},
  {"9C:69:B4","IEEE Registration Au"},
  {"24:7D:4D","Texas Instruments"},
  {"6C:DF:FB","IEEE Registration Au"},
  {"04:EA:56","Intel Corporate"},
  {"70:35:09","Cisco Systems Inc"},
  {"A8:B4:56","Cisco Systems Inc"},
  {"68:99:CD","Cisco Systems Inc"},
  {"10:40:F3","Apple Inc."},
  {"7C:BC:84","IEEE Registration Au"},
  {"44:E6:6E","Apple Inc."},
  {"C0:E8:62","Apple Inc."},
  {"F4:06:16","Apple Inc."},
  {"58:6B:14","Apple Inc."},
  {"BC:B8:63","Apple Inc."},
  {"0C:FE:5D","IEEE Registration Au"},
  {"B0:7E:11","Texas Instruments"},
  {"00:B1:E3","Cisco Systems Inc"},
  {"E4:B2:FB","Apple Inc."},
  {"00:B7:71","Cisco Systems Inc"},
  {"80:7D:14","HUAWEI TECHNOLOGIES "},
  {"20:28:3E","HUAWEI TECHNOLOGIES "},
  {"F8:38:80","Apple Inc."},
  {"4C:56:9D","Apple Inc."},
  {"38:53:9C","Apple Inc."},
  {"40:26:19","Apple Inc."},
  {"6C:E8:5C","Apple Inc."},
  {"98:3B:8F","Intel Corporate"},
  {"D0:03:DF","Samsung Electronics "},
  {"6C:C3:74","Texas Instruments"},
  {"68:47:49","Texas Instruments"},
  {"FC:03:9F","Samsung Electronics "},
  {"88:10:8F","HUAWEI TECHNOLOGIES "},
  {"F4:63:1F","HUAWEI TECHNOLOGIES "},
  {"A4:9B:4F","HUAWEI TECHNOLOGIES "},
  {"84:89:EC","IEEE Registration Au"},
  {"1C:1B:B5","Intel Corporate"},
  {"A4:D9:90","Samsung Electronics "},
  {"DC:F7:19","Cisco Systems Inc"},
  {"34:2E:B6","HUAWEI TECHNOLOGIES "},
  {"AC:92:32","HUAWEI TECHNOLOGIES "},
  {"DC:8B:28","Intel Corporate"},
  {"04:79:B7","Texas Instruments"},
  {"24:D3:F2","zte corporation"},
  {"A0:CF:5B","Cisco Systems Inc"},
  {"8C:6D:77","HUAWEI TECHNOLOGIES "},
  {"D4:7C:44","IEEE Registration Au"},
  {"30:24:32","Intel Corporate"},
  {"78:0C:F0","Cisco Systems Inc"},
  {"14:57:9F","HUAWEI TECHNOLOGIES "},
  {"B4:43:26","HUAWEI TECHNOLOGIES "},
  {"3C:57:6C","Samsung Electronics "},
  {"2C:48:35","IEEE Registration Au"},
  {"B0:EB:57","HUAWEI TECHNOLOGIES "},
  {"74:C1:4F","HUAWEI TECHNOLOGIES "},
  {"70:79:B3","Cisco Systems Inc"},
  {"00:FC:BA","Cisco Systems Inc"},
  {"80:7D:3A","Espressif Inc."},
  {"68:CA:E4","Cisco Systems Inc"},
  {"78:1D:4A","zte corporation"},
  {"E4:B0:21","Samsung Electronics "},
  {"F8:98:EF","HUAWEI TECHNOLOGIES "},
  {"58:F9:87","HUAWEI TECHNOLOGIES "},
  {"A8:F5:AC","HUAWEI TECHNOLOGIES "},
  {"58:BA:D4","HUAWEI TECHNOLOGIES "},
  {"00:BE:3B","HUAWEI TECHNOLOGIES "},
  {"7C:A1:77","HUAWEI TECHNOLOGIES "},
  {"24:2E:02","HUAWEI TECHNOLOGIES "},
  {"10:94:BB","Apple Inc."},
  {"A4:93:3F","HUAWEI TECHNOLOGIES "},
  {"28:AC:9E","Cisco Systems Inc"},
  {"F8:6F:C1","Apple Inc."},
  {"28:FF:3C","Apple Inc."},
  {"F0:99:B6","Apple Inc."},
  {"88:E9:FE","Apple Inc."},
  {"38:89:2C","Apple Inc."},
  {"74:9E:AF","Apple Inc."},
  {"94:BF:2D","Apple Inc."},
  {"B0:AC:D2","zte corporation"},
  {"00:BE:75","Cisco Systems Inc"},
  {"C0:48:E6","Samsung Electronics "},
  {"F0:0F:EC","HUAWEI TECHNOLOGIES "},
  {"AC:07:5F","HUAWEI TECHNOLOGIES "},
  {"24:7E:12","Cisco Systems Inc"},
  {"50:1C:B0","Cisco Systems Inc"},
  {"0C:54:15","Intel Corporate"},
  {"B4:A8:B9","Cisco Systems Inc"},
  {"40:CB:C0","Apple Inc."},
  {"08:AE:D6","Samsung Electronics "},
  {"00:5D:73","Cisco Systems Inc"},
  {"00:27:90","Cisco Systems Inc"},
  {"5C:5F:67","Intel Corporate"},
  {"CC:6E:A4","Samsung Electronics "},
  {"A8:16:D0","Samsung Electronics "},
  {"A4:6C:F1","Samsung Electronics "},
  {"C4:61:8B","Apple Inc."},
  {"08:E6:89","Apple Inc."},
  {"DC:56:E7","Apple Inc."},
  {"F8:B5:68","IEEE Registration Au"},
  {"2C:6B:7D","Texas Instruments"},
  {"6C:B2:AE","Cisco Systems Inc"},
  {"EC:9F:0D","IEEE Registration Au"},
  {"0C:B2:B7","Texas Instruments"},
  {"58:7A:62","Texas Instruments"},
  {"34:08:BC","Apple Inc."},
  {"1C:36:BB","Apple Inc."},
  {"3C:2E:FF","Apple Inc."},
  {"24:F6:77","Apple Inc."},
  {"B0:CA:68","Apple Inc."},
  {"C8:3C:85","Apple Inc."},
  {"54:33:CB","Apple Inc."},
  {"9C:E0:63","Samsung Electronics "},
  {"D0:31:69","Samsung Electronics "},
  {"14:9F:3C","Samsung Electronics "},
  {"10:44:00","HUAWEI TECHNOLOGIES "},
  {"B0:E1:7E","HUAWEI TECHNOLOGIES "},
  {"E4:A7:C5","HUAWEI TECHNOLOGIES "},
  {"2C:27:9E","IEEE Registration Au"},
  {"7C:64:56","Samsung Electronics "},
  {"CC:5A:53","Cisco Systems Inc"},
  {"70:6B:B9","Cisco Systems Inc"},
  {"9C:63:ED","zte corporation"},
  {"AC:1F:74","Apple Inc."},
  {"A8:5C:2C","Apple Inc."},
  {"00:DB:70","Apple Inc."},
  {"B8:63:4D","Apple Inc."},
  {"A4:E9:75","Apple Inc."},
  {"30:35:AD","Apple Inc."},
  {"84:41:67","Apple Inc."},
  {"98:00:C6","Apple Inc."},
  {"E4:70:B8","Intel Corporate"},
  {"F8:6E:EE","HUAWEI TECHNOLOGIES "},
  {"84:80:2D","Cisco Systems Inc"},
  {"78:D8:00","IEEE Registration Au"},
  {"28:F5:37","IEEE Registration Au"},
  {"78:02:B1","Cisco Systems Inc"},
  {"F8:34:41","Intel Corporate"},
  {"38:9A:F6","Samsung Electronics "},
  {"E0:AA:96","Samsung Electronics "},
  {"50:77:05","Samsung Electronics "},
  {"18:80:90","Cisco Systems Inc"},
  {"78:62:56","HUAWEI TECHNOLOGIES "},
  {"B0:55:08","HUAWEI TECHNOLOGIES "},
  {"70:DF:2F","Cisco Systems Inc"},
  {"AC:ED:5C","Intel Corporate"},
  {"90:61:AE","Intel Corporate"},
  {"34:F6:4B","Intel Corporate"},
  {"90:97:F3","Samsung Electronics "},
  {"7C:1C:68","Samsung Electronics "},
  {"C0:87:EB","Samsung Electronics "},
  {"C8:D7:B0","Samsung Electronics "},
  {"1C:45:93","Texas Instruments"},
  {"3C:A3:08","Texas Instruments"},
  {"00:E1:8C","Intel Corporate"},
  {"04:71:4B","IEEE Registration Au"},
  {"E4:42:A6","Intel Corporate"},
  {"3C:67:8C","HUAWEI TECHNOLOGIES "},
  {"28:A6:DB","HUAWEI TECHNOLOGIES "},
  {"14:A0:F8","HUAWEI TECHNOLOGIES "},
  {"98:AA:FC","IEEE Registration Au"},
  {"14:4F:D7","IEEE Registration Au"},
  {"70:F0:87","Apple Inc."},
  {"24:5B:A7","Apple Inc."},
  {"28:39:5E","Samsung Electronics "},
  {"04:95:73","zte corporation"},
  {"30:96:FB","Samsung Electronics "},
  {"48:27:EA","Samsung Electronics "},
  {"7C:78:7E","Samsung Electronics "},
  {"D4:7A:E2","Samsung Electronics "},
  {"40:7D:0F","HUAWEI TECHNOLOGIES "},
  {"68:CC:6E","HUAWEI TECHNOLOGIES "},
  {"50:F1:4A","Texas Instruments"},
  {"78:C1:A7","zte corporation"},
  {"D8:E0:E1","Samsung Electronics "},
  {"D8:C7:71","HUAWEI TECHNOLOGIES "},
  {"8C:C8:F4","IEEE Registration Au"},
  {"34:04:9E","IEEE Registration Au"},
  {"6C:19:C0","Apple Inc."},
  {"B0:70:2D","Apple Inc."},
  {"8C:E1:17","zte corporation"},
  {"68:8A:F0","zte corporation"},
  {"00:DB:DF","Intel Corporate"},
  {"80:D4:A5","HUAWEI TECHNOLOGIES "},
  {"04:B0:E7","HUAWEI TECHNOLOGIES "},
  {"44:6A:2E","HUAWEI TECHNOLOGIES "},
  {"D0:58:A8","zte corporation"},
  {"D0:71:C4","zte corporation"},
  {"F8:3F:51","Samsung Electronics "},
  {"50:01:D9","HUAWEI TECHNOLOGIES "},
  {"60:A4:D0","Samsung Electronics "},
  {"4C:E1:73","IEEE Registration Au"},
  {"24:C4:4A","zte corporation"},
  {"98:54:1B","Intel Corporate"},
  {"00:87:01","Samsung Electronics "},
  {"5C:99:60","Samsung Electronics "},
  {"2C:33:61","Apple Inc."},
  {"10:1D:C0","Samsung Electronics "},
  {"48:7B:6B","HUAWEI TECHNOLOGIES "},
  {"88:3F:D3","HUAWEI TECHNOLOGIES "},
  {"78:47:1D","Samsung Electronics "},
  {"A0:75:91","Samsung Electronics "},
  {"0C:DF:A4","Samsung Electronics "},
  {"68:EB:AE","Samsung Electronics "},
  {"44:4E:1A","Samsung Electronics "},
  {"E4:7C:F9","Samsung Electronics "},
  {"48:44:F7","Samsung Electronics "},
  {"00:13:77","Samsung Electronics "},
  {"00:24:54","Samsung Electronics "},
  {"E8:11:32","Samsung Electronics "},
  {"50:B7:C3","Samsung Electronics "},
  {"1C:5A:3E","Samsung Electronics "},
  {"A0:21:95","Samsung Electronics "},
  {"F4:D9:FB","Samsung Electronics "},
  {"3C:62:00","Samsung Electronics "},
  {"00:17:D5","Samsung Electronics "},
  {"00:1E:7D","Samsung Electronics "},
  {"00:1D:F6","Samsung Electronics "},
  {"00:1D:25","Samsung Electronics "},
  {"F0:6B:CA","Samsung Electronics "},
  {"AC:36:13","Samsung Electronics "},
  {"34:31:11","Samsung Electronics "},
  {"08:FD:0E","Samsung Electronics "},
  {"04:1B:BA","Samsung Electronics "},
  {"88:9B:39","Samsung Electronics "},
  {"E4:32:CB","Samsung Electronics "},
  {"10:D5:42","Samsung Electronics "},
  {"A0:82:1F","Samsung Electronics "},
  {"18:D2:76","HUAWEI TECHNOLOGIES "},
  {"C0:65:99","Samsung Electronics "},
  {"BC:79:AD","Samsung Electronics "},
  {"4C:3C:16","Samsung Electronics "},
  {"00:73:E0","Samsung Electronics "},
  {"F0:E7:7E","Samsung Electronics "},
  {"F0:08:F1","Samsung Electronics "},
  {"58:C3:8B","Samsung Electronics "},
  {"00:E3:B2","Samsung Electronics "},
  {"30:19:66","Samsung Electronics "},
  {"94:35:0A","Samsung Electronics "},
  {"A8:1B:6A","Texas Instruments"},
  {"98:5D:AD","Texas Instruments"},
  {"D4:36:39","Texas Instruments"},
  {"84:EF:18","Intel Corporate"},
  {"AC:61:75","HUAWEI TECHNOLOGIES "},
  {"24:44:27","HUAWEI TECHNOLOGIES "},
  {"48:FD:8E","HUAWEI TECHNOLOGIES "},
  {"48:49:C7","Samsung Electronics "},
  {"84:98:66","Samsung Electronics "},
  {"94:76:B7","Samsung Electronics "},
  {"B8:D8:12","IEEE Registration Au"},
  {"1C:21:D1","IEEE Registration Au"},
  {"7C:70:BC","IEEE Registration Au"},
  {"E8:18:63","IEEE Registration Au"},
  {"2C:D1:41","IEEE Registration Au"},
  {"3C:39:E7","IEEE Registration Au"},
  {"BC:66:41","IEEE Registration Au"},
  {"80:E4:DA","IEEE Registration Au"},
  {"88:5D:90","IEEE Registration Au"},
  {"C8:8E:D1","IEEE Registration Au"},
  {"B0:1F:81","IEEE Registration Au"},
  {"F0:42:1C","Intel Corporate"},
  {"28:36:38","IEEE Registration Au"},
  {"E0:AC:F1","Cisco Systems Inc"},
  {"5C:A8:6A","HUAWEI TECHNOLOGIES "},
  {"FC:2D:5E","zte corporation"},
  {"B8:BB:AF","Samsung Electronics "},
  {"60:C5:AD","Samsung Electronics "},
  {"04:27:58","HUAWEI TECHNOLOGIES "},
  {"9C:E3:74","HUAWEI TECHNOLOGIES "},
  {"24:F0:94","Apple Inc."},
  {"08:6D:41","Apple Inc."},
  {"EC:AD:B8","Apple Inc."},
  {"98:01:A7","Apple Inc."},
  {"B4:D5:BD","Intel Corporate"},
  {"DC:D9:16","HUAWEI TECHNOLOGIES "},
  {"08:3F:BC","zte corporation"},
  {"30:E3:7A","Intel Corporate"},
  {"9C:74:1A","HUAWEI TECHNOLOGIES "},
  {"E4:A8:B6","HUAWEI TECHNOLOGIES "},
  {"24:4C:07","HUAWEI TECHNOLOGIES "},
  {"00:C1:64","Cisco Systems Inc"},
  {"CC:B1:1A","Samsung Electronics "},
  {"E4:FA:ED","Samsung Electronics "},
  {"28:83:35","Samsung Electronics "},
  {"DC:CF:96","Samsung Electronics "},
  {"D4:61:2E","HUAWEI TECHNOLOGIES "},
  {"54:51:1B","HUAWEI TECHNOLOGIES "},
  {"84:68:3E","Intel Corporate"},
  {"E0:C7:67","Apple Inc."},
  {"80:ED:2C","Apple Inc."},
  {"E4:B3:18","Intel Corporate"},
  {"60:01:94","Espressif Inc."},
  {"AC:61:EA","Apple Inc."},
  {"38:B5:4D","Apple Inc."},
  {"1C:5C:F2","Apple Inc."},
  {"A8:06:00","Samsung Electronics "},
  {"C4:57:6E","Samsung Electronics "},
  {"50:85:69","Samsung Electronics "},
  {"A0:B4:A5","Samsung Electronics "},
  {"E4:F8:EF","Samsung Electronics "},
  {"24:F5:AA","Samsung Electronics "},
  {"98:83:89","Samsung Electronics "},
  {"84:A4:66","Samsung Electronics "},
  {"F0:5A:09","Samsung Electronics "},
  {"50:32:75","Samsung Electronics "},
  {"08:FC:88","Samsung Electronics "},
  {"F8:D0:BD","Samsung Electronics "},
  {"78:59:5E","Samsung Electronics "},
  {"0C:14:20","Samsung Electronics "},
  {"94:B1:0A","Samsung Electronics "},
  {"3C:BB:FD","Samsung Electronics "},
  {"A4:84:31","Samsung Electronics "},
  {"74:5A:AA","HUAWEI TECHNOLOGIES "},
  {"04:FE:8D","HUAWEI TECHNOLOGIES "},
  {"90:97:D5","Espressif Inc."},
  {"00:1F:3B","Intel Corporate"},
  {"00:21:5D","Intel Corporate"},
  {"00:21:6A","Intel Corporate"},
  {"00:16:76","Intel Corporate"},
  {"00:16:EA","Intel Corporate"},
  {"90:E2:BA","Intel Corporate"},
  {"00:26:C7","Intel Corporate"},
  {"00:26:C6","Intel Corporate"},
  {"88:53:2E","Intel Corporate"},
  {"E0:94:67","Intel Corporate"},
  {"08:D4:0C","Intel Corporate"},
  {"6C:88:14","Intel Corporate"},
  {"7C:CC:B8","Intel Corporate"},
  {"F4:06:69","Intel Corporate"},
  {"00:1D:E1","Intel Corporate"},
  {"E0:9D:31","Intel Corporate"},
  {"80:86:F2","Intel Corporate"},
  {"30:3A:64","Intel Corporate"},
  {"AC:FD:CE","Intel Corporate"},
  {"88:4A:EA","Texas Instruments"},
  {"00:1B:77","Intel Corporate"},
  {"00:1C:C0","Intel Corporate"},
  {"10:4A:7D","Intel Corporate"},
  {"74:E1:4A","IEEE Registration Au"},
  {"0C:EF:AF","IEEE Registration Au"},
  {"F8:02:78","IEEE Registration Au"},
  {"A0:BB:3E","IEEE Registration Au"},
  {"BC:0D:A5","Texas Instruments"},
  {"CC:8C:E3","Texas Instruments"},
  {"E0:D7:BA","Texas Instruments"},
  {"D0:8C:B5","Texas Instruments"},
  {"00:18:2F","Texas Instruments"},
  {"00:17:EA","Texas Instruments"},
  {"00:21:BA","Texas Instruments"},
  {"1C:E2:CC","Texas Instruments"},
  {"98:59:45","Texas Instruments"},
  {"D4:94:A1","Texas Instruments"},
  {"B0:B4:48","Texas Instruments"},
  {"48:AD:08","HUAWEI TECHNOLOGIES "},
  {"4C:FB:45","HUAWEI TECHNOLOGIES "},
  {"00:9A:CD","HUAWEI TECHNOLOGIES "},
  {"70:B3:D5","IEEE Registration Au"},
  {"28:ED:6A","Apple Inc."},
  {"E4:F8:9C","Intel Corporate"},
  {"6C:A1:00","Intel Corporate"},
  {"A4:02:B9","Intel Corporate"},
  {"DC:53:60","Intel Corporate"},
  {"00:12:F0","Intel Corporate"},
  {"7C:B1:5D","HUAWEI TECHNOLOGIES "},
  {"88:CF:98","HUAWEI TECHNOLOGIES "},
  {"80:30:DC","Texas Instruments"},
  {"A4:D1:8C","Apple Inc."},
  {"24:1E:EB","Apple Inc."},
  {"CC:25:EF","Apple Inc."},
  {"A4:D5:78","Texas Instruments"},
  {"9C:D2:4B","zte corporation"},
  {"C8:7B:5B","zte corporation"},
  {"00:19:C6","zte corporation"},
  {"84:74:2A","zte corporation"},
  {"38:F8:89","HUAWEI TECHNOLOGIES "},
  {"D0:7A:B5","HUAWEI TECHNOLOGIES "},
  {"90:4E:2B","HUAWEI TECHNOLOGIES "},
  {"20:08:ED","HUAWEI TECHNOLOGIES "},
  {"B4:30:52","HUAWEI TECHNOLOGIES "},
  {"80:D0:9B","HUAWEI TECHNOLOGIES "},
  {"1C:8E:5C","HUAWEI TECHNOLOGIES "},
  {"00:25:68","HUAWEI TECHNOLOGIES "},
  {"78:1D:BA","HUAWEI TECHNOLOGIES "},
  {"00:25:9E","HUAWEI TECHNOLOGIES "},
  {"FC:48:EF","HUAWEI TECHNOLOGIES "},
  {"70:7B:E8","HUAWEI TECHNOLOGIES "},
  {"4C:1F:CC","HUAWEI TECHNOLOGIES "},
  {"D4:B1:10","HUAWEI TECHNOLOGIES "},
  {"E4:68:A3","HUAWEI TECHNOLOGIES "},
  {"88:53:D4","HUAWEI TECHNOLOGIES "},
  {"04:C0:6F","HUAWEI TECHNOLOGIES "},
  {"20:2B:C1","HUAWEI TECHNOLOGIES "},
  {"54:A5:1B","HUAWEI TECHNOLOGIES "},
  {"D4:6A:A8","HUAWEI TECHNOLOGIES "},
  {"B8:BC:1B","HUAWEI TECHNOLOGIES "},
  {"58:2A:F7","HUAWEI TECHNOLOGIES "},
  {"00:34:FE","HUAWEI TECHNOLOGIES "},
  {"C8:51:95","HUAWEI TECHNOLOGIES "},
  {"40:CB:A8","HUAWEI TECHNOLOGIES "},
  {"D4:6E:5C","HUAWEI TECHNOLOGIES "},
  {"4C:8B:EF","HUAWEI TECHNOLOGIES "},
  {"34:00:A3","HUAWEI TECHNOLOGIES "},
  {"00:E0:8F","Cisco Systems Inc"},
  {"88:75:56","Cisco Systems Inc"},
  {"FC:99:47","Cisco Systems Inc"},
  {"6C:20:56","Cisco Systems Inc"},
  {"AC:F2:C5","Cisco Systems Inc"},
  {"00:50:53","Cisco Systems Inc"},
  {"00:50:50","Cisco Systems Inc"},
  {"00:90:6D","Cisco Systems Inc"},
  {"00:90:AB","Cisco Systems Inc"},
  {"00:50:54","Cisco Systems Inc"},
  {"00:50:0B","Cisco Systems Inc"},
  {"24:01:C7","Cisco Systems Inc"},
  {"68:86:A7","Cisco Systems Inc"},
  {"08:CC:68","Cisco Systems Inc"},
  {"24:71:89","Texas Instruments"},
  {"98:7B:F3","Texas Instruments"},
  {"A0:F6:FD","Texas Instruments"},
  {"D0:B5:C2","Texas Instruments"},
  {"78:A5:04","Texas Instruments"},
  {"6C:EC:EB","Texas Instruments"},
  {"50:06:AB","Cisco Systems Inc"},
  {"00:E0:A3","Cisco Systems Inc"},
  {"00:90:2B","Cisco Systems Inc"},
  {"3C:0E:23","Cisco Systems Inc"},
  {"0C:27:24","Cisco Systems Inc"},
  {"6C:41:6A","Cisco Systems Inc"},
  {"EC:E1:A9","Cisco Systems Inc"},
  {"1C:E8:5D","Cisco Systems Inc"},
  {"A8:9D:21","Cisco Systems Inc"},
  {"68:9C:E2","Cisco Systems Inc"},
  {"C0:67:AF","Cisco Systems Inc"},
  {"C0:25:5C","Cisco Systems Inc"},
  {"F4:4E:05","Cisco Systems Inc"},
  {"88:1D:FC","Cisco Systems Inc"},
  {"A0:F8:49","Cisco Systems Inc"},
  {"6C:FA:89","Cisco Systems Inc"},
  {"00:10:11","Cisco Systems Inc"},
  {"00:00:0C","Cisco Systems Inc"},
  {"04:62:73","Cisco Systems Inc"},
  {"28:CF:E9","Apple Inc."},
  {"00:26:08","Apple Inc."},
  {"00:26:B0","Apple Inc."},
  {"00:26:BB","Apple Inc."},
  {"D4:9A:20","Apple Inc."},
  {"F8:1E:DF","Apple Inc."},
  {"D8:B1:90","Cisco Systems Inc"},
  {"80:E8:6F","Cisco Systems Inc"},
  {"AC:7E:8A","Cisco Systems Inc"},
  {"00:14:51","Apple Inc."},
  {"00:1E:52","Apple Inc."},
  {"00:21:E9","Apple Inc."},
  {"CC:08:E0","Apple Inc."},
  {"F0:B4:79","Apple Inc."},
  {"00:A0:40","Apple Inc."},
  {"00:30:65","Apple Inc."},
  {"3C:D0:F8","Apple Inc."},
  {"68:09:27","Apple Inc."},
  {"6C:C2:6B","Apple Inc."},
  {"44:D8:84","Apple Inc."},
  {"64:20:0C","Apple Inc."},
  {"40:B3:95","Apple Inc."},
  {"44:FB:42","Apple Inc."},
  {"E8:8D:28","Apple Inc."},
  {"94:94:26","Apple Inc."},
  {"20:7D:74","Apple Inc."},
  {"F4:F1:5A","Apple Inc."},
  {"C8:6F:1D","Apple Inc."},
  {"B0:65:BD","Apple Inc."},
  {"8C:2D:AA","Apple Inc."},
  {"84:85:06","Apple Inc."},
  {"98:FE:94","Apple Inc."},
  {"D8:00:4D","Apple Inc."},
  {"10:93:E9","Apple Inc."},
  {"44:2A:60","Apple Inc."},
  {"C8:2A:14","Apple Inc."},
  {"3C:07:54","Apple Inc."},
  {"C8:33:4B","Apple Inc."},
  {"64:E6:82","Apple Inc."},
  {"9C:20:7B","Apple Inc."},
  {"A4:B1:97","Apple Inc."},
  {"A4:D1:D2","Apple Inc."},
  {"28:CF:DA","Apple Inc."},
  {"54:26:96","Apple Inc."},
  {"64:A3:CB","Apple Inc."},
  {"30:F7:C5","Apple Inc."},
  {"30:90:AB","Apple Inc."},
  {"04:54:53","Apple Inc."},
  {"F4:F9:51","Apple Inc."},
  {"C0:63:94","Apple Inc."},
  {"18:AF:8F","Apple Inc."},
  {"C8:B5:B7","Apple Inc."},
  {"90:B2:1F","Apple Inc."},
  {"B8:E8:56","Apple Inc."},
  {"20:78:F0","Apple Inc."},
  {"E0:AC:CB","Apple Inc."},
  {"A0:99:9B","Apple Inc."},
  {"24:24:0E","Apple Inc."},
  {"90:3C:92","Apple Inc."},
  {"AC:87:A3","Apple Inc."},
  {"D8:BB:2C","Apple Inc."},
  {"D0:4F:7E","Apple Inc."},
  {"9C:F3:87","Apple Inc."},
  {"B4:18:D1","Apple Inc."},
  {"F0:DB:F8","Apple Inc."},
  {"48:74:6E","Apple Inc."},
  {"34:36:3B","Apple Inc."},
  {"D0:A6:37","Apple Inc."},
  {"78:9F:70","Apple Inc."},
  {"A8:5B:78","Apple Inc."},
  {"FC:E9:98","Apple Inc."},
  {"0C:BC:9F","Apple Inc."},
  {"D8:96:95","Apple Inc."},
  {"14:99:E2","Apple Inc."},
  {"A8:8E:24","Apple Inc."},
  {"68:AE:20","Apple Inc."},
  {"54:AE:27","Apple Inc."},
  {"C8:F6:50","Apple Inc."},
  {"D8:1D:72","Apple Inc."},
  {"34:12:98","Apple Inc."},
  {"70:E7:2C","Apple Inc."},
  {"70:EC:E4","Apple Inc."},
  {"68:A8:28","HUAWEI TECHNOLOGIES "},
  {"CC:20:E8","Apple Inc."},
  {"BC:9C:31","HUAWEI TECHNOLOGIES "},
  {"70:48:0F","Apple Inc."},
  {"F0:B0:E7","Apple Inc."},
  {"E4:C2:D1","HUAWEI TECHNOLOGIES "},
  {"04:69:F8","Apple Inc."},
  {"84:5B:12","HUAWEI TECHNOLOGIES "},
  {"20:55:31","Samsung Electronics "},
  {"E8:B4:C8","Samsung Electronics "},
  {"D0:87:E2","Samsung Electronics "},
  {"F0:5B:7B","Samsung Electronics "},
  {"B0:47:BF","Samsung Electronics "},
  {"7C:0B:C6","Samsung Electronics "},
  {"54:40:AD","Samsung Electronics "},
  {"D4:F9:A1","HUAWEI TECHNOLOGIES "},
  {"FC:8F:90","Samsung Electronics "},
  {"80:4E:81","Samsung Electronics "},
  {"9C:D3:5B","Samsung Electronics "},
  {"A8:9F:BA","Samsung Electronics "},
  {"D0:5B:A8","zte corporation"},
  {"D4:37:D7","zte corporation"},
  {"D0:59:E4","Samsung Electronics "},
  {"14:A3:64","Samsung Electronics "},
  {"54:22:F8","zte corporation"},
  {"CC:7B:35","zte corporation"},
  {"90:1D:27","zte corporation"},
  {"8C:E0:81","zte corporation"},
  {"48:28:2F","zte corporation"},
  {"A4:93:4C","Cisco Systems Inc"},
  {"50:57:A8","Cisco Systems Inc"},
  {"00:DE:FB","Cisco Systems Inc"},
  {"44:2B:03","Cisco Systems Inc"},
  {"C4:0A:CB","Cisco Systems Inc"},
  {"D4:A0:2A","Cisco Systems Inc"},
  {"64:9E:F3","Cisco Systems Inc"},
  {"64:A0:E7","Cisco Systems Inc"},
  {"CC:EF:48","Cisco Systems Inc"},
  {"64:AE:0C","Cisco Systems Inc"},
  {"B8:62:1F","Cisco Systems Inc"},
  {"D0:C2:82","Cisco Systems Inc"},
  {"58:35:D9","Cisco Systems Inc"},
  {"88:F0:77","Cisco Systems Inc"},
  {"40:F4:EC","Cisco Systems Inc"},
  {"E0:5F:B9","Cisco Systems Inc"},
  {"F0:25:72","Cisco Systems Inc"},
  {"58:8D:09","Cisco Systems Inc"},
  {"58:BC:27","Cisco Systems Inc"},
  {"18:EF:63","Cisco Systems Inc"},
  {"A8:B1:D4","Cisco Systems Inc"},
  {"C8:4C:75","Cisco Systems Inc"},
  {"1C:17:D3","Cisco Systems Inc"},
  {"A4:0C:C3","Cisco Systems Inc"},
  {"EC:C8:82","Cisco Systems Inc"},
  {"00:3A:99","Cisco Systems Inc"},
  {"00:3A:9A","Cisco Systems Inc"},
  {"00:3A:98","Cisco Systems Inc"},
  {"00:64:40","Cisco Systems Inc"},
  {"88:43:E1","Cisco Systems Inc"},
  {"C4:7D:4F","Cisco Systems Inc"},
  {"3C:DF:1E","Cisco Systems Inc"},
  {"9C:AF:CA","Cisco Systems Inc"},
  {"EC:30:91","Cisco Systems Inc"},
  {"F4:AC:C1","Cisco Systems Inc"},
  {"00:27:0C","Cisco Systems Inc"},
  {"00:26:0B","Cisco Systems Inc"},
  {"00:26:51","Cisco Systems Inc"},
  {"00:25:38","Samsung Electronics "},
  {"00:25:83","Cisco Systems Inc"},
  {"00:24:F9","Cisco Systems Inc"},
  {"00:24:C3","Cisco Systems Inc"},
  {"00:24:C4","Cisco Systems Inc"},
  {"00:24:13","Cisco Systems Inc"},
  {"00:23:AC","Cisco Systems Inc"},
  {"00:23:34","Cisco Systems Inc"},
  {"00:21:55","Cisco Systems Inc"},
  {"00:1F:9D","Cisco Systems Inc"},
  {"00:1F:6C","Cisco Systems Inc"},
  {"00:1D:70","Cisco Systems Inc"},
  {"00:1B:0C","Cisco Systems Inc"},
  {"00:1A:E2","Cisco Systems Inc"},
  {"00:1A:2F","Cisco Systems Inc"},
  {"00:19:A9","Cisco Systems Inc"},
  {"00:19:06","Cisco Systems Inc"},
  {"00:19:56","Cisco Systems Inc"},
  {"00:17:E0","Cisco Systems Inc"},
  {"00:17:0E","Cisco Systems Inc"},
  {"00:16:46","Cisco Systems Inc"},
  {"00:16:C7","Cisco Systems Inc"},
  {"00:15:C7","Cisco Systems Inc"},
  {"00:14:F1","Cisco Systems Inc"},
  {"00:13:19","Cisco Systems Inc"},
  {"00:12:80","Cisco Systems Inc"},
  {"00:12:7F","Cisco Systems Inc"},
  {"00:12:4B","Texas Instruments"},
  {"00:12:43","Cisco Systems Inc"},
  {"00:11:BB","Cisco Systems Inc"},
  {"00:0F:F8","Cisco Systems Inc"},
  {"00:0E:84","Cisco Systems Inc"},
  {"00:0D:EC","Cisco Systems Inc"},
  {"00:0A:B8","Cisco Systems Inc"},
  {"00:09:7C","Cisco Systems Inc"},
  {"00:09:7B","Cisco Systems Inc"},
  {"00:08:E3","Cisco Systems Inc"},
  {"00:08:21","Cisco Systems Inc"},
  {"00:08:20","Cisco Systems Inc"},
  {"00:06:D7","Cisco Systems Inc"},
  {"00:05:5E","Cisco Systems Inc"},
  {"00:05:73","Cisco Systems Inc"},
  {"00:04:C1","Cisco Systems Inc"},
  {"00:03:E4","Cisco Systems Inc"},
  {"00:03:A0","Cisco Systems Inc"},
  {"00:02:7D","Cisco Systems Inc"},
  {"00:02:17","Cisco Systems Inc"},
  {"00:01:C7","Cisco Systems Inc"},
  {"00:01:64","Cisco Systems Inc"},
  {"00:B0:4A","Cisco Systems Inc"},
  {"00:01:42","Cisco Systems Inc"},
  {"00:30:A3","Cisco Systems Inc"},
  {"00:30:71","Cisco Systems Inc"},
  {"00:30:96","Cisco Systems Inc"},
  {"00:30:7B","Cisco Systems Inc"},
  {"00:D0:97","Cisco Systems Inc"},
  {"00:D0:63","Cisco Systems Inc"},
  {"00:30:F2","Cisco Systems Inc"},
  {"00:D0:BA","Cisco Systems Inc"},
  {"00:D0:E4","Cisco Systems Inc"},
  {"00:D0:79","Cisco Systems Inc"},
  {"CC:45:A5","Texas Instruments"},
  {"60:26:02","Texas Instruments"},
  {"EC:BF:D0","Texas Instruments"},
  {"54:DE:D3","zte corporation"},
  {"74:9B:89","HUAWEI TECHNOLOGIES "},
  {"50:A6:D8","Apple Inc."},
  {"68:CA:C4","Apple Inc."},
  {"94:15:B2","Huawei Device Co. L"},
  {"4C:EA:41","IEEE Registration Au"},
  {"5C:C7:87","Huawei Device Co. L"},
  {"84:50:75","Huawei Device Co. L"},
  {"5C:F8:38","IEEE Registration Au"},
  {"90:A9:F7","IEEE Registration Au"},
  {"F0:F7:FC","HUAWEI TECHNOLOGIES "},
  {"30:FF:FD","HUAWEI TECHNOLOGIES "},
  {"B0:99:5A","HUAWEI TECHNOLOGIES "},
  {"00:F7:AD","HUAWEI TECHNOLOGIES "},
  {"3C:84:27","Espressif Inc."},
  {"A0:D1:B3","Apple Inc."},
  {"7C:4B:26","Apple Inc."},
  {"24:D5:E4","Cisco Systems Inc"},
  {"CC:11:5A","Apple Inc."},
  {"90:D4:32","zte corporation"},
  {"EC:9A:0C","IEEE Registration Au"},
  {"00:8D:F4","IEEE Registration Au"},
  {"5C:B2:6D","Intel Corporate"},
  {"CC:A0:8F","zte corporation"},
  {"E8:B0:C5","Intel Corporate"},
  {"6C:51:E4","Huawei Device Co. L"},
  {"B0:FA:8B","Huawei Device Co. L"},
  {"E8:28:8D","Huawei Device Co. L"},
  {"F4:62:DC","Huawei Device Co. L"},
  {"44:30:3F","HUAWEI TECHNOLOGIES "},
  {"5C:07:A6","HUAWEI TECHNOLOGIES "},
  {"CC:1E:56","HUAWEI TECHNOLOGIES "},
  {"A8:BA:69","Samsung Electronics "},
  {"0C:6A:C4","Apple Inc."},
  {"BC:37:D3","Apple Inc."},
  {"20:CC:27","Cisco Systems Inc"},
  {"0C:51:7E","Apple Inc."},
  {"04:E4:B6","Samsung Electronics "},
  {"50:98:93","Texas Instruments"},
  {"E4:A7:D0","HUAWEI TECHNOLOGIES "},
  {"B4:2B:B9","HUAWEI TECHNOLOGIES "},
  {"E8:FF:1E","IEEE Registration Au"},
  {"64:53:E0","HUAWEI TECHNOLOGIES "},
  {"48:00:B3","Cisco Systems Inc"},
  {"2C:B6:8F","HUAWEI TECHNOLOGIES "},
  {"C8:D1:A9","HUAWEI TECHNOLOGIES "},
  {"DC:71:D0","Apple Inc."},
  {"9C:FA:76","Apple Inc."},
  {"20:FA:85","Apple Inc."},
  {"9C:1A:25","Apple Inc."},
  {"A0:78:2D","Apple Inc."},
  {"D0:11:E5","Apple Inc."},
  {"40:DA:5C","Apple Inc."},
  {"5C:91:75","Apple Inc."},
  {"D8:6B:FC","zte corporation"},
  {"A8:59:5F","Intel Corporate"},
  {"E8:BF:B8","Intel Corporate"},
  {"E8:54:97","Samsung Electronics "},
  {"14:E0:1D","Samsung Electronics "},
  {"40:DE:24","Samsung Electronics "},
  {"F0:D8:05","Cisco Systems Inc"},
  {"08:63:32","IEEE Registration Au"},
  {"78:7E:42","zte corporation"},
  {"A0:FA:C8","HUAWEI TECHNOLOGIES "},
  {"64:29:FF","HUAWEI TECHNOLOGIES "},
  {"C0:9B:63","HUAWEI TECHNOLOGIES "},
  {"94:E6:BA","Samsung Electronics "},
  {"74:6D:FA","Samsung Electronics "},
  {"98:07:09","Huawei Device Co. L"},
  {"04:41:A5","Apple Inc."},
  {"1C:0E:C2","Apple Inc."},
  {"C4:CC:37","IEEE Registration Au"},
  {"AC:EA:EA","HUAWEI TECHNOLOGIES "},
  {"38:F1:95","HUAWEI TECHNOLOGIES "},
  {"68:C6:AC","Intel Corporate"},
  {"BC:38:98","Intel Corporate"},
  {"A0:4F:52","Intel Corporate"},
  {"84:F2:C1","zte corporation"},
  {"D0:6D:C8","HUAWEI TECHNOLOGIES "},
  {"28:6B:5C","Cisco Systems Inc"},
  {"58:79:E0","Samsung Electronics "},
  {"C4:77:64","Samsung Electronics "},
  {"60:7F:CB","Samsung Electronics "},
  {"5C:5A:4C","IEEE Registration Au"},
  {"1C:F6:4C","Apple Inc."},
  {"AC:5C:2C","Apple Inc."},
  {"50:F2:65","Apple Inc."},
  {"C0:6C:0C","Apple Inc."},
  {"EC:09:C9","Texas Instruments"},
  {"58:D1:5A","Texas Instruments"},
  {"9C:DA:A8","Apple Inc."},
  {"6C:D0:08","zte corporation"},
  {"50:8C:C9","zte corporation"},
  {"34:6E:68","HUAWEI TECHNOLOGIES "},
  {"CC:90:96","Huawei Device Co. L"},
  {"2C:E2:D9","Huawei Device Co. L"},
  {"84:92:E5","HUAWEI TECHNOLOGIES "},
  {"5C:EB:52","zte corporation"},
  {"FC:AB:F5","zte corporation"},
  {"0C:C5:6C","Apple Inc."},
  {"98:3F:E8","Samsung Electronics "},
  {"10:AB:C9","Samsung Electronics "},
  {"CC:4B:04","Apple Inc."},
  {"44:09:DA","Apple Inc."},
  {"80:96:98","Apple Inc."},
  {"C4:84:FC","Apple Inc."},
  {"88:F4:DA","Intel Corporate"},
  {"EC:8E:77","Intel Corporate"},
  {"30:E3:A4","Intel Corporate"},
  {"A0:85:E3","Espressif Inc."},
  {"74:F9:0F","HUAWEI TECHNOLOGIES "},
  {"20:14:C4","HUAWEI TECHNOLOGIES "},
  {"48:5E:0E","IEEE Registration Au"},
  {"4C:F4:75","Huawei Device Co. L"},
  {"3C:4A:C9","Huawei Device Co. L"},
  {"2C:0D:27","Huawei Device Co. L"},
  {"94:CF:B0","Huawei Device Co. L"},
  {"EC:A7:B1","IEEE Registration Au"},
  {"A4:A5:84","Cisco Systems Inc"},
  {"58:ED:99","zte corporation"},
  {"98:1C:A2","Apple Inc."},
  {"E8:FF:F4","Apple Inc."},
  {"0C:15:63","Apple Inc."},
  {"3C:DD:57","Apple Inc."},
  {"7C:3B:2D","Apple Inc."},
  {"EC:53:6F","HUAWEI TECHNOLOGIES "},
  {"D8:01:D0","HUAWEI TECHNOLOGIES "},
  {"84:EE:7F","HUAWEI TECHNOLOGIES "},
  {"78:83:71","HUAWEI TECHNOLOGIES "},
  {"F4:3A:FA","IEEE Registration Au"},
  {"28:4D:7D","zte corporation"},
  {"C4:57:46","Texas Instruments"},
  {"B8:A0:B8","Samsung Electronics "},
  {"DC:7E:1D","HUAWEI TECHNOLOGIES "},
  {"2C:A7:97","HUAWEI TECHNOLOGIES "},
  {"90:56:71","Cisco Systems Inc"},
  {"70:BD:96","Cisco Systems Inc"},
  {"A8:09:B1","Huawei Device Co. L"},
  {"D8:20:A2","HUAWEI TECHNOLOGIES "},
  {"68:44:65","Apple Inc."},
  {"C0:B2:2F","Apple Inc."},
  {"60:81:10","Apple Inc."},
  {"DC:90:09","Intel Corporate"},
  {"54:E4:ED","Intel Corporate"},
  {"48:96:D9","zte corporation"},
  {"AC:C5:B4","HUAWEI TECHNOLOGIES "},
  {"B4:D5:E5","Samsung Electronics "},
  {"C4:EF:3D","Samsung Electronics "},
  {"C0:D5:E2","Samsung Electronics "},
  {"24:48:85","Huawei Device Co. L"},
  {"CC:8A:84","Huawei Device Co. L"},
  {"80:2E:DE","Huawei Device Co. L"},
  {"38:4D:D2","Huawei Device Co. L"},
  {"90:88:A9","IEEE Registration Au"},
  {"F4:33:92","Cisco Systems Inc"},
  {"44:3E:8A","Texas Instruments"},
  {"88:9E:96","zte corporation"},
  {"9C:79:E3","Apple Inc."},
  {"88:51:F2","Apple Inc."},
  {"5C:AD:BA","Apple Inc."},
  {"1C:F9:D5","Apple Inc."},
  {"78:3F:4D","Apple Inc."},
  {"58:23:BC","IEEE Registration Au"},
  {"20:F1:20","Cisco Systems Inc"},
  {"EC:DD:24","Cisco Systems Inc"},
  {"A4:43:43","Huawei Device Co. L"},
  {"44:B3:C5","Huawei Device Co. L"},
  {"78:25:99","Huawei Device Co. L"},
  {"C4:FF:99","Intel Corporate"},
  {"28:95:29","Intel Corporate"},
  {"64:31:35","Apple Inc."},
  {"E0:BF:B2","Apple Inc."},
  {"08:62:02","Apple Inc."},
  {"A0:9D:22","Apple Inc."},
  {"68:EF:DC","Apple Inc."},
  {"64:08:64","Cisco Systems Inc"},
  {"98:52:07","HUAWEI TECHNOLOGIES "},
  {"A8:0D:E1","HUAWEI TECHNOLOGIES "},
  {"9C:65:EB","Intel Corporate"},
  {"94:3E:FD","IEEE Registration Au"},
  {"90:E5:B1","Espressif Inc."},
  {"24:29:B0","HUAWEI TECHNOLOGIES "},
  {"6C:27:C8","IEEE Registration Au"},
  {"48:FC:07","Huawei Device Co. L"},
  {"A8:EE:67","Samsung Electronics "},
  {"04:C9:8B","IEEE Registration Au"},
  {"38:05:25","IEEE Registration Au"},
  {"04:BE:58","HUAWEI TECHNOLOGIES "},
  {"40:44:CE","HUAWEI TECHNOLOGIES "},
  {"00:F5:FD","HUAWEI TECHNOLOGIES "},
  {"18:0B:D0","HUAWEI TECHNOLOGIES "},
  {"DC:76:C3","IEEE Registration Au"},
  {"08:10:93","Samsung Electronics "},
  {"44:C6:3C","Samsung Electronics "},
  {"B0:D7:7E","HUAWEI TECHNOLOGIES "},
  {"74:00:E8","HUAWEI TECHNOLOGIES "},
  {"14:7A:E4","Apple Inc."},
  {"A0:C1:C5","Apple Inc."},
  {"5C:99:77","Apple Inc."},
  {"B0:72:19","Apple Inc."},
  {"30:FE:6C","Apple Inc."},
  {"1C:77:54","Apple Inc."},
  {"78:24:BE","Cisco Systems Inc"},
  {"08:97:07","Cisco Systems Inc"},
  {"88:C7:8F","zte corporation"},
  {"40:24:D2","Huawei Device Co. L"},
  {"1C:0E:AF","Huawei Device Co. L"},
  {"3C:77:87","Huawei Device Co. L"},
  {"38:70:F2","HUAWEI TECHNOLOGIES "},
  {"C4:BB:03","HUAWEI TECHNOLOGIES "},
  {"24:60:78","HUAWEI TECHNOLOGIES "},
  {"94:51:DC","Espressif Inc."},
  {"14:8F:79","Apple Inc."},
  {"10:42:10","Apple Inc."},
  {"B8:05:33","Apple Inc."},
  {"68:5E:DD","Apple Inc."},
  {"F8:D3:F0","Apple Inc."},
  {"44:09:C6","HUAWEI TECHNOLOGIES "},
  {"3C:C5:C7","HUAWEI TECHNOLOGIES "},
  {"30:C9:CC","Samsung Electronics "},
  {"A0:1B:9E","Samsung Electronics "},
  {"D8:71:54","Samsung Electronics "},
  {"78:33:C6","Samsung Electronics "},
  {"34:FD:70","Intel Corporate"},
  {"F0:7A:55","zte corporation"},
  {"D4:61:95","zte corporation"},
  {"E0:D5:5D","Intel Corporate"},
  {"E4:4A:E0","Intel Corporate"},
  {"A0:85:27","Intel Corporate"},
  {"FC:E4:98","IEEE Registration Au"},
  {"EC:BB:78","Cisco Systems Inc"},
  {"68:D9:72","Cisco Systems Inc"},
  {"98:7E:B5","Huawei Device Co. L"},
  {"68:95:1B","Huawei Device Co. L"},
  {"78:C8:84","Huawei Device Co. L"},
  {"9C:57:66","HUAWEI TECHNOLOGIES "},
  {"5C:0B:3B","HUAWEI TECHNOLOGIES "},
  {"4C:82:0C","Apple Inc."},
  {"10:A1:DA","Apple Inc."},
  {"54:B8:DB","Apple Inc."},
  {"E0:DE:F2","Texas Instruments"},
  {"44:8D:D5","Cisco Systems Inc"},
  {"F4:06:3C","Texas Instruments"},
  {"8C:91:A4","Apple Inc."},
  {"30:7A:05","HUAWEI TECHNOLOGIES "},
  {"74:FC:77","HUAWEI TECHNOLOGIES "},
  {"28:96:B0","HUAWEI TECHNOLOGIES "},
  {"DC:D8:3B","Cisco Systems Inc"},
  {"B0:A6:04","Espressif Inc."},
  {"F4:5C:42","Huawei Device Co. L"},
  {"3C:24:0A","Huawei Device Co. L"},
  {"04:72:EF","Apple Inc."},
  {"D4:FF:1A","Apple Inc."},
  {"10:7D:C8","Apple Inc."},
  {"C4:5B:AC","Apple Inc."},
  {"F4:B5:99","Apple Inc."},
  {"50:93:CE","HUAWEI TECHNOLOGIES "},
  {"68:30:45","HUAWEI TECHNOLOGIES "},
  {"24:6D:10","Apple Inc."},
  {"20:46:3A","Apple Inc."},
  {"2C:65:8D","Cisco Systems Inc"},
  {"FC:9E:53","Intel Corporate"},
  {"D4:94:A9","Intel Corporate"},
  {"84:08:3A","Intel Corporate"},
  {"EC:79:C0","zte corporation"},
  {"6C:11:BA","zte corporation"},
  {"74:33:36","IEEE Registration Au"},
  {"20:2B:DA","IEEE Registration Au"},
  {"AC:8A:C7","HUAWEI TECHNOLOGIES "},
  {"18:B6:57","HUAWEI TECHNOLOGIES "},
  {"A0:55:2E","zte corporation"},
  {"EC:E9:D2","Apple Inc."},
  {"48:E1:CA","Apple Inc."},
  {"C8:80:6D","Apple Inc."},
  {"98:CF:7D","Apple Inc."},
  {"74:29:59","Apple Inc."},
  {"64:BC:43","HUAWEI TECHNOLOGIES "},
  {"70:4E:E0","Samsung Electronics "},
  {"88:5E:54","Samsung Electronics "},
  {"8C:A3:EC","Samsung Electronics "},
  {"14:C1:9F","Espressif Inc."},
  {"B4:AB:F3","IEEE Registration Au"},
  {"D0:2C:39","Cisco Systems Inc"},
  {"64:2F:1C","HUAWEI TECHNOLOGIES "},
  {"5C:FF:A9","zte corporation"},
  {"D0:B3:24","Apple Inc."},
  {"0C:C9:8A","Intel Corporate"},
  {"EC:F3:3C","Intel Corporate"},
  {"40:EC:BD","Intel Corporate"},
  {"98:04:5F","Huawei Device Co. L"},
  {"8C:8C:29","Espressif Inc."},
  {"E4:06:E0","HUAWEI TECHNOLOGIES "},
  {"9C:97:74","HUAWEI TECHNOLOGIES "},
  {"C0:5B:BD","HUAWEI TECHNOLOGIES "},
  {"44:0C:4B","HUAWEI TECHNOLOGIES "},
  {"44:83:46","Texas Instruments"},
  {"78:78:71","Texas Instruments"},
  {"DC:DE:E3","Texas Instruments"},
  {"24:C0:13","zte corporation"},
  {"E0:9D:1E","zte corporation"},
  {"0C:6F:8B","Apple Inc."},
  {"3C:B9:22","HUAWEI TECHNOLOGIES "},
  {"70:70:D5","HUAWEI TECHNOLOGIES "},
  {"60:53:55","HUAWEI TECHNOLOGIES "},
  {"B0:2B:64","Cisco Systems Inc"},
  {"10:E6:76","Cisco Systems Inc"},
  {"60:95:78","Samsung Electronics "},
  {"90:06:DB","HUAWEI TECHNOLOGIES "},
  {"78:78:26","HUAWEI TECHNOLOGIES "},
  {"5C:61:17","HUAWEI TECHNOLOGIES "},
  {"34:8A:3B","Huawei Device Co. L"},
  {"20:E5:25","Huawei Device Co. L"},
  {"AC:53:22","Samsung Electronics "},
  {"D8:BF:42","Intel Corporate"},
  {"8C:18:01","zte corporation"},
  {"AC:A8:99","Texas Instruments"},
  {"38:4E:56","Texas Instruments"},
  {"B8:DA:5E","Texas Instruments"},
  {"F0:B1:63","Texas Instruments"},
  {"74:A9:81","HUAWEI TECHNOLOGIES "},
  {"40:A6:54","HUAWEI TECHNOLOGIES "},
  {"90:BA:09","HUAWEI TECHNOLOGIES "},
  {"E8:EA:34","HUAWEI TECHNOLOGIES "},
  {"78:34:B4","HUAWEI TECHNOLOGIES "},
  {"7C:0C:5F","Espressif Inc."},
  {"7C:E8:B1","Espressif Inc."},
  {"F4:00:A2","Samsung Electronics "},
  {"3C:29:83","Samsung Electronics "},
  {"1C:42:C2","Huawei Device Co. L"},
  {"34:F0:84","Samsung Electronics "},
  {"FC:6E:83","Samsung Electronics "},
  {"F8:C9:D6","IEEE Registration Au"},
  {"F8:75:28","IEEE Registration Au"},
  {"C4:AA:43","Cisco Systems Inc"},
  {"8C:94:DF","Espressif Inc."},
  {"28:84:85","Espressif Inc."},
  {"F8:5B:1B","Espressif Inc."},
  {"44:1B:F6","Espressif Inc."},
  {"70:4B:CA","Espressif Inc."},
  {"58:2A:BD","Espressif Inc."},
  {"1C:8F:57","Espressif Inc."},
  {"10:BD:A3","Espressif Inc."},
  {"80:45:6B","Espressif Inc."},
  {"A8:48:FA","Espressif Inc."},
  {"C8:C9:A3","Espressif Inc."},
  {"8C:4B:14","Espressif Inc."},
  {"90:38:0C","Espressif Inc."},
  {"AC:D0:74","Espressif Inc."},
  {"24:0A:C4","Espressif Inc."},
  {"68:C6:3A","Espressif Inc."},
  {"8C:CE:4E","Espressif Inc."},
  {"C4:5B:BE","Espressif Inc."},
  {"BC:FF:4D","Espressif Inc."},
  {"88:56:A6","Espressif Inc."},
  {"E0:8C:FE","Espressif Inc."},
  {"58:E6:C5","Espressif Inc."},
  {"34:85:18","Espressif Inc."},
  {"80:64:6F","Espressif Inc."},
  {"48:E7:29","Espressif Inc."},
  {"FC:F5:C4","Espressif Inc."},
  {"70:03:9F","Espressif Inc."},
  {"10:91:A8","Espressif Inc."},
  {"58:CF:79","Espressif Inc."},
  {"8C:FD:49","Espressif Inc."},
  {"24:6F:28","Espressif Inc."},
  {"80:F3:DA","Espressif Inc."},
  {"80:B5:4E","Espressif Inc."},
  {"14:08:08","Espressif Inc."},
  {"AC:15:18","Espressif Inc."},
  {"F0:9E:9E","Espressif Inc."},
  {"58:8C:81","Espressif Inc."},
  {"FC:01:2C","Espressif Inc."},
  {"DC:06:75","Espressif Inc."},
  {"10:06:1C","Espressif Inc."},
  {"B0:EC:69","Apple Inc."},
  {"20:84:5F","Apple Inc."},
  {"B0:BB:A9","Apple Inc."},
  {"CC:38:E1","HUAWEI TECHNOLOGIES "},
  {"50:95:46","HUAWEI TECHNOLOGIES "},
  {"0C:E6:23","Huawei Device Co. L"},
  {"A0:C9:26","Huawei Device Co. L"},
  {"94:AD:05","Huawei Device Co. L"},
  {"50:19:11","IEEE Registration Au"},
  {"94:0E:5F","Apple Inc."},
  {"C8:8A:7B","Espressif Inc."},
  {"38:04:84","Apple Inc."},
  {"40:89:C2","Apple Inc."},
  {"0C:2D:71","Apple Inc."},
  {"78:74:62","Intel Corporate"},
  {"A4:26:CA","Intel Corporate"},
  {"90:B3:39","Espressif Inc."},
  {"CC:C2:53","zte corporation"},
  {"60:1F:56","HUAWEI TECHNOLOGIES "},
  {"90:C9:7E","HUAWEI TECHNOLOGIES "},
  {"FC:26:40","Huawei Device Co. L"},
  {"14:D1:D4","Huawei Device Co. L"},
  {"B8:00:5B","Huawei Device Co. L"},
  {"8C:21:14","Huawei Device Co. L"},
  {"18:B8:3D","Samsung Electronics "},
  {"D4:2C:A6","Samsung Electronics "},
  {"80:89:43","Samsung Electronics "},
  {"64:56:B5","Samsung Electronics "},
  {"B0:1B:FC","Cisco Systems Inc"},
  {"30:BB:28","IEEE Registration Au"},
  {"C4:4B:31","Cisco Systems Inc"},
  {"DC:30:52","zte corporation"},
  {"5C:A2:A2","Texas Instruments"},
  {"78:1A:32","Huawei Device Co. L"},
  {"64:A9:63","Huawei Device Co. L"},
  {"98:51:FC","Huawei Device Co. L"},
  {"6C:02:8C","HUAWEI TECHNOLOGIES "},
  {"40:EE:6D","HUAWEI TECHNOLOGIES "},
  {"1C:35:76","Samsung Electronics "},
  {"20:26:80","Samsung Electronics "},
  {"C4:61:9A","Texas Instruments"},
  {"A8:40:21","zte corporation"},
  {"2C:A2:E5","Cisco Systems Inc"},
  {"BC:36:F7","HUAWEI TECHNOLOGIES "},
  {"E0:15:0B","HUAWEI TECHNOLOGIES "},
  {"C4:55:0D","HUAWEI TECHNOLOGIES "},
  {"14:B6:53","Apple Inc."},
  {"98:07:6A","Apple Inc."},
  {"98:CA:B5","Apple Inc."},
  {"34:82:96","Apple Inc."},
  {"18:32:DE","Apple Inc."},
  {"AC:D4:00","Cisco Systems Inc"},
  {"8C:A2:29","Huawei Device Co. L"},
  {"E0:C0:B4","Huawei Device Co. L"},
  {"0C:2F:D1","Huawei Device Co. L"},
  {"68:15:E4","Cisco Systems Inc"},
  {"EC:E6:0E","Apple Inc."},
  {"40:4E:9E","Apple Inc."},
  {"44:1E:B0","Apple Inc."},
  {"0C:FB:CF","Apple Inc."},
  {"34:E8:CB","Apple Inc."},
  {"0C:CE:6B","Apple Inc."},
  {"54:43:87","Huawei Device Co. L"},
  {"2C:EB:66","Huawei Device Co. L"},
  {"4C:48:D4","HUAWEI TECHNOLOGIES "},
  {"80:25:D2","HUAWEI TECHNOLOGIES "},
  {"98:C0:63","HUAWEI TECHNOLOGIES "},
  {"3C:EF:11","HUAWEI TECHNOLOGIES "},
  {"10:AC:64","HUAWEI TECHNOLOGIES "},
  {"AC:8B:32","HUAWEI TECHNOLOGIES "},
  {"40:09:0C","Huawei Device Co. L"},
  {"D4:9B:0C","Huawei Device Co. L"},
  {"B4:47:35","Espressif Inc."},
  {"AC:0E:AB","Espressif Inc."},
  {"A8:03:CC","Samsung Electronics "},
  {"98:C4:00","Cisco Systems Inc"},
  {"60:45:2E","Intel Corporate"},
  {"CC:D3:42","Cisco Systems Inc"},
  {"8C:E9:EE","Intel Corporate"},
  {"28:31:F8","HUAWEI TECHNOLOGIES "},
  {"C4:AA:99","HUAWEI TECHNOLOGIES "},
  {"BC:18:96","HUAWEI TECHNOLOGIES "},
  {"FC:93:6B","Samsung Electronics "},
  {"7C:75:2D","Samsung Electronics "},
  {"84:EE:E4","Samsung Electronics "},
  {"D0:15:BB","IEEE Registration Au"},
  {"50:48:2C","IEEE Registration Au"},
  {"D4:0F:9E","Apple Inc."},
  {"88:0C:E0","Texas Instruments"},
  {"B8:3D:F6","Texas Instruments"},
  {"90:64:AD","HUAWEI TECHNOLOGIES "},
  {"D4:D8:92","HUAWEI TECHNOLOGIES "},
  {"98:D3:D7","HUAWEI TECHNOLOGIES "},
  {"88:6E:EB","HUAWEI TECHNOLOGIES "},
  {"98:0D:AF","Apple Inc."},
  {"DC:6D:BC","Apple Inc."},
  {"A4:D2:3E","Apple Inc."},
  {"30:E0:4F","Apple Inc."},
  {"BC:31:98","IEEE Registration Au"},
  {"4C:49:6C","Intel Corporate"},
  {"18:F9:35","Cisco Systems Inc"},
  {"58:8B:1C","Cisco Systems Inc"},
  {"C8:15:4E","Intel Corporate"},
  {"5C:10:1E","zte corporation"},
  {"E4:B2:24","HUAWEI TECHNOLOGIES "},
  {"A8:3E:D3","HUAWEI TECHNOLOGIES "},
  {"64:67:CD","HUAWEI TECHNOLOGIES "},
  {"F4:2B:8C","Samsung Electronics "},
  {"C8:98:28","zte corporation"},
  {"DC:36:42","zte corporation"},
  {"60:82:46","Apple Inc."},
  {"98:B3:79","Apple Inc."},
  {"6C:2A:DF","IEEE Registration Au"},
  {"84:72:93","Texas Instruments"},
  {"F8:2E:0C","Texas Instruments"},
  {"90:06:F2","Texas Instruments"},
  {"04:9D:05","Apple Inc."},
  {"54:08:3B","IEEE Registration Au"},
  {"54:EF:43","HUAWEI TECHNOLOGIES "},
  {"D8:1B:B5","HUAWEI TECHNOLOGIES "},
  {"84:64:DD","HUAWEI TECHNOLOGIES "},
  {"68:A4:6A","HUAWEI TECHNOLOGIES "},
  {"90:7E:43","zte corporation"},
  {"E0:1F:6A","Huawei Device Co. L"},
  {"00:56:6D","Huawei Device Co. L"},
  {"90:CC:7A","Huawei Device Co. L"},
  {"2C:70:4F","zte corporation"},
  {"6C:29:D2","Cisco Systems Inc"},
  {"D8:0A:E6","zte corporation"},
  {"9C:54:16","Cisco Systems Inc"},
  {"A0:AF:12","HUAWEI TECHNOLOGIES "},
  {"60:96:A4","HUAWEI TECHNOLOGIES "},
  {"5C:6A:EC","IEEE Registration Au"},
  {"A0:A3:B3","Espressif Inc."},
  {"34:98:7A","Espressif Inc."},
  {"F4:EE:31","Cisco Systems Inc"},
  {"40:45:C4","HUAWEI TECHNOLOGIES "},
  {"74:87:2E","HUAWEI TECHNOLOGIES "},
  {"3C:1E:B5","Apple Inc."},
  {"AC:86:A3","Apple Inc."},
  {"BC:32:B2","Samsung Electronics "},
  {"14:1A:97","Apple Inc."},
  {"8C:5D:B2","IEEE Registration Au"},
  {"88:CE:3F","HUAWEI TECHNOLOGIES "},
  {"EC:F8:D0","HUAWEI TECHNOLOGIES "},
  {"B8:3C:28","Apple Inc."},
  {"3C:6D:89","Apple Inc."},
  {"AC:45:00","Apple Inc."},
  {"24:2A:04","Cisco Systems Inc"},
  {"88:6D:2D","Huawei Device Co. L"},
  {"B8:94:D9","Texas Instruments"},
  {"7C:E2:69","Texas Instruments"},
  {"08:04:B4","Texas Instruments"},
  {"30:AF:7E","Texas Instruments"},
  {"84:B1:E4","Apple Inc."},
  {"54:EB:E9","Apple Inc."},
  {"AC:16:15","Apple Inc."},
  {"EC:73:79","Apple Inc."},
  {"EC:C3:B0","zte corporation"},
  {"BC:BD:84","zte corporation"},
  {"5C:B1:2E","Cisco Systems Inc"},
  {"80:F1:A4","HUAWEI TECHNOLOGIES "},
  {"A4:6C:24","HUAWEI TECHNOLOGIES "},
  {"D4:61:37","IEEE Registration Au"},
  {"30:19:84","HUAWEI TECHNOLOGIES "},
  {"64:8C:BB","Texas Instruments"},
  {"74:B8:39","Texas Instruments"},
  {"C4:D3:6A","Texas Instruments"},
  {"98:89:24","Texas Instruments"},
  {"74:4D:6D","HUAWEI TECHNOLOGIES "},
  {"C4:35:D9","Apple Inc."},
  {"AC:C9:06","Apple Inc."},
  {"04:BC:6D","Apple Inc."},
  {"C4:98:94","IEEE Registration Au"},
  {"8C:FA:DD","HUAWEI TECHNOLOGIES "},
  {"F8:9A:25","HUAWEI TECHNOLOGIES "},
  {"C0:84:E0","HUAWEI TECHNOLOGIES "},
  {"90:01:17","HUAWEI TECHNOLOGIES "},
  {"E0:B6:68","zte corporation"},
  {"A4:9D:DD","Samsung Electronics "},
  {"6C:55:63","Samsung Electronics "},
  {"38:9E:80","zte corporation"},
  {"58:93:51","Huawei Device Co. L"},
  {"D0:F4:F7","Huawei Device Co. L"},
  {"D4:E9:8A","Intel Corporate"},
  {"D4:20:00","IEEE Registration Au"},
  {"40:B1:5C","HUAWEI TECHNOLOGIES "},
  {"28:80:8A","HUAWEI TECHNOLOGIES "},
  {"34:66:79","HUAWEI TECHNOLOGIES "},
  {"D0:DA:D7","Apple Inc."},
  {"C4:AC:AA","Apple Inc."},
  {"2C:32:6A","Apple Inc."},
  {"6C:B1:33","Apple Inc."},
  {"78:F1:C6","Cisco Systems Inc"},
  {"34:1B:2D","Cisco Systems Inc"},
  {"08:6E:9C","Huawei Device Co. L"},
  {"44:16:FA","Samsung Electronics "},
  {"64:B5:F2","Samsung Electronics "},
  {"98:66:10","zte corporation"},
  {"DC:0B:09","Cisco Systems Inc"},
  {"08:F3:FB","Cisco Systems Inc"},
  {"2C:A7:74","Texas Instruments"},
  {"30:05:05","Intel Corporate"},
  {"B0:DC:EF","Intel Corporate"},
  {"74:13:EA","Intel Corporate"},
  {"70:B3:06","Apple Inc."},
  {"B8:49:6D","Apple Inc."},
  {"9C:92:4F","Apple Inc."},
  {"20:0E:2B","Apple Inc."},
  {"F0:D7:93","Apple Inc."},
  {"DC:F3:1C","Texas Instruments"},
  {"54:45:38","Texas Instruments"},
  {"30:3D:51","IEEE Registration Au"},
  {"BC:7B:72","Huawei Device Co. L"},
  {"F8:2B:7F","Huawei Device Co. L"},
  {"40:C3:BC","Huawei Device Co. L"},
  {"D8:68:A0","Samsung Electronics "},
  {"04:29:2E","Samsung Electronics "},
  {"34:5D:A8","Cisco Systems Inc"},
  {"70:50:E7","IEEE Registration Au"},
  {"3C:26:E4","Cisco Systems Inc"},
  {"38:91:B7","Cisco Systems Inc"},
  {"B0:E4:5C","Samsung Electronics "},
  {"BC:4C:A0","HUAWEI TECHNOLOGIES "},
  {"74:34:2B","HUAWEI TECHNOLOGIES "},
  {"C4:12:EC","HUAWEI TECHNOLOGIES "},
  {"20:08:89","zte corporation"},
  {"08:51:04","Huawei Device Co. L"},
  {"78:5B:64","Huawei Device Co. L"},
  {"54:E1:5B","Huawei Device Co. L"},
  {"24:26:D6","HUAWEI TECHNOLOGIES "},
  {"EC:81:9C","HUAWEI TECHNOLOGIES "},
  {"C4:A1:0E","IEEE Registration Au"},
  {"20:0B:16","Texas Instruments"},
  {"88:01:F9","Texas Instruments"},
  {"F8:55:48","Texas Instruments"},
  {"68:E7:4A","Texas Instruments"},
  {"74:6F:88","zte corporation"},
  {"74:71:8B","Apple Inc."},
  {"70:31:7F","Apple Inc."},
  {"A4:CF:99","Apple Inc."},
  {"4C:2E:B4","Apple Inc."},
  {"B4:19:74","Apple Inc."},
  {"60:95:BD","Apple Inc."},
  {"EC:11:27","Texas Instruments"},
  {"18:A5:9C","IEEE Registration Au"},
  {"EC:55:1C","HUAWEI TECHNOLOGIES "},
  {"B4:83:51","Intel Corporate"},
  {"AC:2A:A1","Cisco Systems Inc"},
  {"F8:E9:4F","Cisco Systems Inc"},
  {"30:89:4A","Intel Corporate"},
  {"E0:6C:C5","Huawei Device Co. L"},
  {"30:96:3B","Huawei Device Co. L"},
  {"8C:6B:DB","Huawei Device Co. L"},
  {"10:DA:49","Huawei Device Co. L"},
  {"60:18:3A","Huawei Device Co. L"},
  {"18:C0:07","Huawei Device Co. L"},
  {"98:59:7A","Intel Corporate"},
  {"64:49:7D","Intel Corporate"},
  {"B8:D6:1A","Espressif Inc."},
  {"00:D4:9E","Intel Corporate"},
  {"8C:17:59","Intel Corporate"},
  {"6C:67:EF","HUAWEI TECHNOLOGIES "},
  {"88:69:3D","HUAWEI TECHNOLOGIES "},
  {"00:99:1D","HUAWEI TECHNOLOGIES "},
  {"B0:4A:6A","Samsung Electronics "},
  {"A8:79:8D","Samsung Electronics "},
  {"5C:ED:F4","Samsung Electronics "},
  {"28:3D:C2","Samsung Electronics "},
  {"B0:DE:28","Apple Inc."},
  {"D4:9F:DD","Huawei Device Co. L"},
  {"00:D8:A2","Huawei Device Co. L"},
  {"DC:6B:1B","Huawei Device Co. L"},
  {"34:28:40","Apple Inc."},
  {"18:E7:B0","Apple Inc."},
  {"50:57:8A","Apple Inc."},
  {"D4:FB:8E","Apple Inc."},
  {"E0:AE:A2","HUAWEI TECHNOLOGIES "},
  {"04:CF:4B","Intel Corporate"},
  {"6C:6C:0F","HUAWEI TECHNOLOGIES "},
  {"44:EA:30","Samsung Electronics "},
  {"84:5F:04","Samsung Electronics "},
  {"A4:F3:3B","zte corporation"},
  {"7C:B5:66","Intel Corporate"},
  {"50:A0:30","IEEE Registration Au"},
  {"E8:FA:23","Huawei Device Co. L"},
  {"EC:3A:52","Huawei Device Co. L"},
  {"44:1B:88","Apple Inc."},
  {"80:04:5F","Apple Inc."},
  {"9C:3E:53","Apple Inc."},
  {"C8:89:F3","Apple Inc."},
  {"10:B9:C4","Apple Inc."},
  {"60:10:9E","HUAWEI TECHNOLOGIES "},
  {"D8:4A:2B","zte corporation"},
  {"D0:F9:9B","zte corporation"},
  {"94:A9:A8","Texas Instruments"},
  {"60:26:AA","Cisco Systems Inc"},
  {"5C:31:92","Cisco Systems Inc"},
  {"88:C2:27","HUAWEI TECHNOLOGIES "},
  {"80:54:D9","HUAWEI TECHNOLOGIES "},
  {"7C:C2:25","Samsung Electronics "},
  {"9C:EC:61","Huawei Device Co. L"},
  {"74:70:69","Huawei Device Co. L"},
  {"14:FB:70","Huawei Device Co. L"},
  {"84:D3:D5","Huawei Device Co. L"},
  {"A0:A3:09","Apple Inc."},
  {"5C:50:D9","Apple Inc."},
  {"64:BF:6B","HUAWEI TECHNOLOGIES "},
  {"30:49:9E","HUAWEI TECHNOLOGIES "},
  {"88:4D:7C","Apple Inc."},
  {"A8:FE:9D","Apple Inc."},
  {"C4:75:AB","Intel Corporate"},
  {"F8:9E:94","Intel Corporate"},
  {"C4:03:A8","Intel Corporate"},
  {"48:BD:4A","HUAWEI TECHNOLOGIES "},
  {"A8:D4:E0","HUAWEI TECHNOLOGIES "},
  {"A0:40:6F","HUAWEI TECHNOLOGIES "},
  {"00:4F:1A","HUAWEI TECHNOLOGIES "},
  {"2C:0D:A7","Intel Corporate"},
  {"54:1F:8D","zte corporation"},
  {"2C:F1:BB","zte corporation"},
  {"BC:2C:E6","Cisco Systems Inc"},
  {"CC:ED:4D","Cisco Systems Inc"},
  {"4C:8D:53","HUAWEI TECHNOLOGIES "},
  {"C4:BD:E5","Intel Corporate"},
  {"70:09:71","Samsung Electronics "},
  {"D0:1B:49","Samsung Electronics "},
  {"30:35:C5","Huawei Device Co. L"},
  {"F8:20:A9","Huawei Device Co. L"},
  {"B0:BE:83","Apple Inc."},
  {"10:32:1D","HUAWEI TECHNOLOGIES "},
  {"F8:56:C3","zte corporation"},
  {"38:FD:F8","Cisco Systems Inc"},
  {"DC:F4:CA","Apple Inc."},
  {"7C:FC:16","Apple Inc."},
  {"88:B9:45","Apple Inc."},
  {"C8:9F:1A","HUAWEI TECHNOLOGIES "},
  {"D8:68:52","HUAWEI TECHNOLOGIES "},
  {"AC:64:90","HUAWEI TECHNOLOGIES "},
  {"24:3F:AA","Huawei Device Co. L"},
  {"D8:67:D3","Huawei Device Co. L"},
  {"48:47:4B","Huawei Device Co. L"},
  {"80:6F:1C","Huawei Device Co. L"},
  {"30:B9:30","zte corporation"},
  {"94:98:69","zte corporation"},
  {"2C:1A:05","Cisco Systems Inc"},
  {"F0:5E:CD","Texas Instruments"},
  {"2C:3A:91","Huawei Device Co. L"},
  {"64:F7:05","Huawei Device Co. L"},
  {"F0:B6:1E","Intel Corporate"},
  {"00:91:9E","Intel Corporate"},
  {"60:CE:41","HUAWEI TECHNOLOGIES "},
  {"28:17:09","HUAWEI TECHNOLOGIES "},
  {"C8:84:CF","HUAWEI TECHNOLOGIES "},
  {"28:77:77","zte corporation"},
  {"60:E3:2B","Intel Corporate"},
  {"28:DE:A8","zte corporation"},
  {"80:8A:BD","Samsung Electronics "},
  {"24:5E:48","Apple Inc."},
  {"08:C7:29","Apple Inc."},
  {"C4:C3:6B","Apple Inc."},
  {"E8:A7:30","Apple Inc."},
  {"60:06:E3","Apple Inc."},
  {"A8:64:F1","Intel Corporate"},
  {"B8:DA:E8","Huawei Device Co. L"},
  {"D4:54:8B","Intel Corporate"},
  {"60:A5:E2","Intel Corporate"},
  {"7C:70:DB","Intel Corporate"},
  {"84:EB:EF","Cisco Systems Inc"},
  {"70:A6:CC","Intel Corporate"},
  {"60:B6:E1","Texas Instruments"},
  {"6C:79:B8","Texas Instruments"},
  {"C4:FF:22","Huawei Device Co. L"},
  {"A0:A0:DC","Huawei Device Co. L"},
  {"0C:8D:CA","Samsung Electronics "},
  {"C8:51:42","Samsung Electronics "},
  {"10:E4:C2","Samsung Electronics "},
  {"7C:0A:3F","Samsung Electronics "},
  {"08:AA:89","zte corporation"},
  {"D0:E0:42","Cisco Systems Inc"},
  {"C8:BB:81","Huawei Device Co. L"},
  {"1C:47:2F","Huawei Device Co. L"},
  {"20:5E:64","Huawei Device Co. L"},
  {"F4:41:9E","Huawei Device Co. L"},
  {"90:F9:B7","HUAWEI TECHNOLOGIES "},
  {"F4:45:88","HUAWEI TECHNOLOGIES "},
  {"80:B6:55","Intel Corporate"},
  {"F4:4E:E3","Intel Corporate"},
  {"08:2F:E9","HUAWEI TECHNOLOGIES "},
  {"98:48:74","HUAWEI TECHNOLOGIES "},
  {"1C:A6:81","HUAWEI TECHNOLOGIES "},
  {"E8:A6:60","HUAWEI TECHNOLOGIES "},
  {"F0:4A:02","Cisco Systems Inc"},
  {"B8:81:FA","Apple Inc."},
  {"9C:76:0E","Apple Inc."},
  {"94:EA:32","Apple Inc."},
  {"50:F4:EB","Apple Inc."},
  {"28:C7:09","Apple Inc."},
  {"08:2E:36","Huawei Device Co. L"},
  {"C8:BF:FE","Huawei Device Co. L"},
  {"FC:4D:A6","HUAWEI TECHNOLOGIES "},
  {"B4:14:E6","HUAWEI TECHNOLOGIES "},
  {"AC:99:29","HUAWEI TECHNOLOGIES "},
  {"04:BA:1C","Huawei Device Co. L"},
  {"7C:3D:2B","Huawei Device Co. L"},
  {"E8:6C:C7","IEEE Registration Au"},
  {"C0:D4:6B","Huawei Device Co. L"},
  {"9C:95:67","Huawei Device Co. L"},
  {"A4:7B:1A","Huawei Device Co. L"},
  {"D8:59:82","HUAWEI TECHNOLOGIES "},
  {"48:B2:5D","HUAWEI TECHNOLOGIES "},
  {"80:45:DD","Intel Corporate"},
  {"E4:FD:45","Intel Corporate"},
  {"C4:D0:E3","Intel Corporate"},
  {"28:C8:7C","zte corporation"},
  {"30:7C:4A","Huawei Device Co. L"},
  {"04:F0:3E","Huawei Device Co. L"},
  {"E8:D7:65","HUAWEI TECHNOLOGIES "},
  {"6C:03:09","Cisco Systems Inc"},
  {"BC:D2:95","Cisco Systems Inc"},
  {"14:D1:9E","Apple Inc."},
  {"40:C7:11","Apple Inc."},
  {"5C:70:17","Apple Inc."},
  {"8C:EC:7B","Apple Inc."},
  {"78:E2:2C","Huawei Device Co. L"},
  {"C0:D0:26","Huawei Device Co. L"},
  {"A4:42:3B","Intel Corporate"},
  {"70:CF:49","Intel Corporate"},
  {"48:51:C5","Intel Corporate"},
  {"C0:E0:18","HUAWEI TECHNOLOGIES "},
  {"5C:E7:47","HUAWEI TECHNOLOGIES "},
  {"A8:FF:BA","HUAWEI TECHNOLOGIES "},
  {"F0:39:65","Samsung Electronics "},
  {"EC:7C:B6","Samsung Electronics "},
  {"58:A6:39","Samsung Electronics "},
  {"8C:0F:C9","Huawei Device Co. L"},
  {"30:4E:1B","Huawei Device Co. L"},
  {"08:9A:C7","zte corporation"},
  {"38:90:52","HUAWEI TECHNOLOGIES "},
  {"C0:F6:EC","HUAWEI TECHNOLOGIES "},
  {"CC:20:8C","HUAWEI TECHNOLOGIES "},
  {"70:61:7B","Cisco Systems Inc"},
  {"A0:02:4A","IEEE Registration Au"},
  {"14:6B:9A","zte corporation"},
  {"9C:28:B3","Apple Inc."},
  {"A0:78:17","Apple Inc."},
  {"5C:87:30","Apple Inc."},
  {"A4:AA:FE","Huawei Device Co. L"},
  {"F8:3B:7E","Huawei Device Co. L"},
  {"88:15:C5","Huawei Device Co. L"},
  {"B4:1B:B0","Apple Inc."},
  {"58:D3:49","Apple Inc."},
  {"F4:34:F0","Apple Inc."},
  {"B0:8C:75","Apple Inc."},
  {"70:40:FF","Huawei Device Co. L"},
  {"34:D6:93","Huawei Device Co. L"},
  {"E8:EB:34","Cisco Systems Inc"},
  {"5C:10:C5","Samsung Electronics "},
  {"F8:53:29","HUAWEI TECHNOLOGIES "},
  {"C4:DE:7B","Huawei Device Co. L"},
  {"6C:1A:75","Huawei Device Co. L"},
  {"84:1B:77","Intel Corporate"},
  {"E0:E2:E6","Espressif Inc."},
  {"6C:76:37","Huawei Device Co. L"},
  {"9C:73:70","HUAWEI TECHNOLOGIES "},
  {"98:3F:60","HUAWEI TECHNOLOGIES "},
  {"C0:3F:DD","HUAWEI TECHNOLOGIES "},
  {"7C:73:EB","Huawei Device Co. L"},
  {"E4:8F:1D","Huawei Device Co. L"},
  {"A4:17:8B","HUAWEI TECHNOLOGIES "},
  {"94:B2:71","HUAWEI TECHNOLOGIES "},
  {"18:CC:18","Intel Corporate"},
  {"C4:27:8C","Huawei Device Co. L"},
  {"D0:59:19","zte corporation"},
  {"B0:98:BC","Huawei Device Co. L"},
  {"24:01:6F","Huawei Device Co. L"},
  {"FC:CD:2F","IEEE Registration Au"},
  {"C0:3C:59","Intel Corporate"},
  {"A0:76:4E","Espressif Inc."},
  {"CC:4F:5C","IEEE Registration Au"},
  {"44:59:43","zte corporation"},
  {"34:36:54","zte corporation"},
  {"C8:E6:00","HUAWEI TECHNOLOGIES "},
  {"D4:D5:1B","HUAWEI TECHNOLOGIES "},
  {"24:91:BB","HUAWEI TECHNOLOGIES "},
  {"64:5E:10","HUAWEI TECHNOLOGIES "},
  {"30:96:10","Huawei Device Co. L"},
  {"FC:B3:BC","Intel Corporate"},
  {"74:8F:3C","Apple Inc."},
  {"40:F9:46","Apple Inc."},
  {"A4:AC:0F","Huawei Device Co. L"},
  {"CC:FF:90","Huawei Device Co. L"},
  {"6C:44:2A","HUAWEI TECHNOLOGIES "},
  {"A4:7C:C9","HUAWEI TECHNOLOGIES "},
  {"C4:0D:96","HUAWEI TECHNOLOGIES "},
  {"44:AF:28","Intel Corporate"},
  {"90:F6:44","Huawei Device Co. L"},
  {"A8:35:12","Huawei Device Co. L"},
  {"DC:41:A9","Intel Corporate"},
  {"8C:94:1F","Cisco Systems Inc"},
  {"68:7D:B4","Cisco Systems Inc"},
  {"30:CC:21","zte corporation"},
  {"BC:7F:7B","Huawei Device Co. L"},
  {"F0:FA:C7","Huawei Device Co. L"},
  {"5C:85:7E","IEEE Registration Au"},
  {"18:26:49","Intel Corporate"},
  {"A0:CF:F5","zte corporation"},
  {"98:B3:EF","Huawei Device Co. L"},
  {"50:F9:58","Huawei Device Co. L"},
  {"34:C9:3D","Intel Corporate"},
  {"E4:1F:7B","Cisco Systems Inc"},
  {"34:58:40","HUAWEI TECHNOLOGIES "},
  {"5C:64:7A","HUAWEI TECHNOLOGIES "},
  {"DC:EF:80","HUAWEI TECHNOLOGIES "},
  {"30:49:50","IEEE Registration Au"},
  {"E8:6D:CB","Samsung Electronics "},
  {"C0:FF:A8","HUAWEI TECHNOLOGIES "},
  {"30:66:D0","Huawei Device Co. L"},
  {"3C:B2:33","Huawei Device Co. L"},
  {"CC:C2:61","IEEE Registration Au"},
  {"64:0B:D7","Apple Inc."},
  {"A8:91:3D","Apple Inc."},
  {"0C:3B:50","Apple Inc."},
  {"4C:C9:5E","Samsung Electronics "},
  {"5C:91:57","HUAWEI TECHNOLOGIES "},
  {"34:7D:F6","Intel Corporate"},
  {"A4:88:73","Cisco Systems Inc"},
  {"B4:62:93","Samsung Electronics "},
  {"CC:D9:AC","Intel Corporate"},
  {"B8:80:4F","Texas Instruments"},
  {"18:3C:B7","Huawei Device Co. L"},
  {"A4:BD:C4","HUAWEI TECHNOLOGIES "},
  {"38:F7:CD","IEEE Registration Au"},
  {"9C:29:76","Intel Corporate"},
  {"A0:27:B6","Samsung Electronics "},
  {"10:39:17","Samsung Electronics "},
  {"98:80:EE","Samsung Electronics "},
  {"90:EE:C7","Samsung Electronics "},
  {"10:29:AB","Samsung Electronics "},
  {"18:4E:CB","Samsung Electronics "},
  {"78:2B:46","Intel Corporate"},
  {"78:57:73","HUAWEI TECHNOLOGIES "},
  {"AC:60:89","HUAWEI TECHNOLOGIES "},
  {"84:3E:92","HUAWEI TECHNOLOGIES "},
  {"70:8C:B6","HUAWEI TECHNOLOGIES "},
  {"50:46:4A","HUAWEI TECHNOLOGIES "},
  {"C4:A4:02","HUAWEI TECHNOLOGIES "},
  {"DC:33:3D","Huawei Device Co. L"},
  {"28:54:71","Huawei Device Co. L"},
  {"B8:8E:82","Huawei Device Co. L"},
  {"AC:3A:67","Cisco Systems Inc"},
  {"34:CF:F6","Intel Corporate"},
  {"B8:E3:B1","HUAWEI TECHNOLOGIES "},
  {"98:0D:51","Huawei Device Co. L"},
  {"00:AD:D5","Huawei Device Co. L"},
  {"AC:4A:67","Cisco Systems Inc"},
  {"4C:A6:4D","Cisco Systems Inc"},
  {"BC:16:95","zte corporation"},
  {"5C:A6:2D","Cisco Systems Inc"},
  {"BC:54:2F","Intel Corporate"},
  {"08:F4:58","Huawei Device Co. L"},
  {"CC:7F:75","Cisco Systems Inc"},
  {"20:E8:74","Apple Inc."},
  {"D0:3F:AA","Apple Inc."},
  {"7C:AB:60","Apple Inc."},
  {"44:C6:5D","Apple Inc."},
  {"40:EC:99","Intel Corporate"},
  {"F4:A4:D6","HUAWEI TECHNOLOGIES "},
  {"18:7E:B9","Apple Inc."},
  {"5C:C1:D7","Samsung Electronics "},
  {"2C:57:41","Cisco Systems Inc"},
  {"B0:B3:53","IEEE Registration Au"},
  {"A8:7E:EA","Intel Corporate"},
  {"B0:0A:D5","zte corporation"},
  {"98:00:6A","zte corporation"},
  {"74:D8:3E","Intel Corporate"},
  {"50:50:A4","Samsung Electronics "},
  {"08:F8:BC","Apple Inc."},
  {"90:A2:5B","Apple Inc."},
  {"88:A4:79","Apple Inc."},
  {"04:72:95","Apple Inc."},
  {"D4:46:E1","Apple Inc."},
  {"08:D2:3E","Intel Corporate"},
  {"3C:BF:60","Apple Inc."},
  {"AC:15:F4","Apple Inc."},
  {"78:D1:62","Apple Inc."},
  {"44:C7:FC","Huawei Device Co. L"},
  {"78:85:F4","Huawei Device Co. L"},
  {"80:86:D9","Samsung Electronics "},
  {"38:6A:77","Samsung Electronics "},
  {"A4:B2:39","Cisco Systems Inc"},
  {"54:8D:5A","Intel Corporate"},
  {"58:96:1D","Intel Corporate"},
  {"04:1D:C7","zte corporation"},
  {"B8:9A:2A","Intel Corporate"},
  {"DC:21:E2","HUAWEI TECHNOLOGIES "},
  {"FC:1B:D1","HUAWEI TECHNOLOGIES "},
  {"58:25:75","HUAWEI TECHNOLOGIES "},
  {"28:DE:E5","HUAWEI TECHNOLOGIES "},
  {"40:2C:76","IEEE Registration Au"},
  {"A0:22:4E","IEEE Registration Au"},
  {"6C:06:D6","Huawei Device Co. L"},
  {"0C:7A:15","Intel Corporate"},
  {"78:B4:6A","HUAWEI TECHNOLOGIES "},
  {"6C:EB:B6","HUAWEI TECHNOLOGIES "},
  {"4C:F5:5B","HUAWEI TECHNOLOGIES "},
  {"64:31:39","IEEE Registration Au"},
  {"14:87:6A","Apple Inc."},
  {"E0:B5:5F","Apple Inc."},
  {"F8:FF:C2","Apple Inc."},
  {"E0:EB:40","Apple Inc."},
  {"64:69:4E","Texas Instruments"},
  {"F8:33:31","Texas Instruments"},
  {"40:A6:B7","Intel Corporate"},
  {"C4:95:4D","IEEE Registration Au"},
  {"E8:3F:67","Huawei Device Co. L"},
  {"34:46:EC","Huawei Device Co. L"},
  {"18:70:3B","Huawei Device Co. L"},
  {"D8:9E:61","Huawei Device Co. L"},
  {"34:7E:00","Huawei Device Co. L"},
  {"5C:71:0D","Cisco Systems Inc"},
  {"98:AF:65","Intel Corporate"},
  {"74:9E:F5","Samsung Electronics "},
  {"68:BF:C4","Samsung Electronics "},
  {"A0:DF:15","HUAWEI TECHNOLOGIES "},
  {"5C:CD:5B","Intel Corporate"},
  {"10:B3:C6","Cisco Systems Inc"},
  {"10:B3:D6","Cisco Systems Inc"},
  {"04:B1:A1","Samsung Electronics "},
  {"CC:46:4E","Samsung Electronics "},
  {"A0:D8:07","Huawei Device Co. L"},
  {"2C:78:0E","Huawei Device Co. L"},
  {"34:B2:0A","Huawei Device Co. L"},
  {"98:F4:AB","Espressif Inc."},
  {"D8:BF:C0","Espressif Inc."},
  {"B0:08:75","HUAWEI TECHNOLOGIES "},
  {"84:76:37","HUAWEI TECHNOLOGIES "},
  {"FC:94:35","HUAWEI TECHNOLOGIES "},
  {"E0:24:81","HUAWEI TECHNOLOGIES "},
  {"2C:F8:9B","Cisco Systems Inc"},
  {"80:B0:7B","zte corporation"},
  {"C8:5A:9F","zte corporation"},
  {"10:01:77","HUAWEI TECHNOLOGIES "},
  {"44:A1:91","HUAWEI TECHNOLOGIES "},
  {"08:71:90","Intel Corporate"},
  {"5C:E8:83","HUAWEI TECHNOLOGIES "},
  {"A4:53:0E","Cisco Systems Inc"},
  {"C8:B1:CD","Apple Inc."},
  {"14:60:CB","Apple Inc."},
  {"B8:F1:2A","Apple Inc."},
  {"F8:87:F1","Apple Inc."},
  {"40:74:E0","Intel Corporate"},
  {"D0:5F:64","IEEE Registration Au"},
  {"44:FB:5A","zte corporation"},
  {"30:57:14","Apple Inc."},
  {"00:35:FF","Texas Instruments"},
  {"44:59:E3","HUAWEI TECHNOLOGIES "},
  {"44:D3:CA","Cisco Systems Inc"},
  {"98:35:ED","HUAWEI TECHNOLOGIES "},
  {"BC:97:40","IEEE Registration Au"},
  {"08:4F:0A","HUAWEI TECHNOLOGIES "},
  {"A8:49:4D","HUAWEI TECHNOLOGIES "},
  {"44:00:4D","HUAWEI TECHNOLOGIES "},
  {"18:CF:24","HUAWEI TECHNOLOGIES "},
  {"D8:9B:3B","HUAWEI TECHNOLOGIES "},
  {"88:40:3B","HUAWEI TECHNOLOGIES "},
  {"FC:87:43","HUAWEI TECHNOLOGIES "},
  {"04:88:5F","HUAWEI TECHNOLOGIES "},
  {"C8:50:CE","HUAWEI TECHNOLOGIES "},
  {"44:13:D0","zte corporation"},
  {"1C:82:59","IEEE Registration Au"},
  {"00:FA:21","Samsung Electronics "},
  {"7C:23:02","Samsung Electronics "},
  {"6C:AB:05","Cisco Systems Inc"},
  {"C0:9F:E1","zte corporation"},
  {"D4:9D:C0","Samsung Electronics "},
  {"84:FD:D1","Intel Corporate"},
  {"20:DA:22","HUAWEI TECHNOLOGIES "},
  {"20:65:8E","HUAWEI TECHNOLOGIES "},
  {"18:3D:5E","HUAWEI TECHNOLOGIES "},
  {"00:77:8D","Cisco Systems Inc"},
  {"00:87:64","Cisco Systems Inc"},
  {"78:DB:2F","Texas Instruments"},
  {"DC:FB:48","Intel Corporate"},
  {"DC:71:37","zte corporation"},
  {"A4:CF:12","Espressif Inc."},
  {"A0:51:0B","Intel Corporate"},
  {"74:88:BB","Cisco Systems Inc"},
  {"FC:D2:B6","IEEE Registration Au"},
  {"80:4A:14","Apple Inc."},
  {"70:3C:69","Apple Inc."},
  {"48:9D:D1","Samsung Electronics "},
  {"B0:6F:E0","Samsung Electronics "},
  {"00:2F:5C","Cisco Systems Inc"},
  {"D8:86:0B","IEEE Registration Au"},
  {"08:EC:F5","Cisco Systems Inc"},
  {"D0:76:50","IEEE Registration Au"},
  {"60:D0:A9","Samsung Electronics "},
  {"88:CE:FA","HUAWEI TECHNOLOGIES "},
  {"38:B1:9E","IEEE Registration Au"},
  {"70:C9:C6","Cisco Systems Inc"},
  {"48:F1:7F","Intel Corporate"},
  {"90:86:9B","zte corporation"},
  {"FC:94:CE","zte corporation"},
  {"28:EC:9A","Texas Instruments"},
  {"0C:D0:F8","Cisco Systems Inc"},
  {"F8:0F:6F","Cisco Systems Inc"},
  {"D8:F2:CA","Intel Corporate"},
  {"38:81:D7","Texas Instruments"},
  {"18:04:ED","Texas Instruments"},
  {"00:B8:B3","Cisco Systems Inc"},
  {"70:D3:13","HUAWEI TECHNOLOGIES "},
  {"9C:1D:36","HUAWEI TECHNOLOGIES "},
  {"CC:BB:FE","HUAWEI TECHNOLOGIES "},
  {"00:7C:2D","Samsung Electronics "},
  {"30:0A:60","IEEE Registration Au"},
  {"00:D6:FE","Cisco Systems Inc"},
  {"14:C2:13","Apple Inc."},
  {"A4:D9:31","Apple Inc."},
  {"BC:FE:D9","Apple Inc."},
  {"80:82:23","Apple Inc."},
  {"A4:ED:43","IEEE Registration Au"},
  {"00:AA:6E","Cisco Systems Inc"},
  {"00:72:04","Samsung Electronics "},
  {"A8:10:87","Texas Instruments"},
  {"E4:34:93","HUAWEI TECHNOLOGIES "},
  {"34:29:12","HUAWEI TECHNOLOGIES "},
  {"48:A4:72","Intel Corporate"},
  {"A0:28:33","IEEE Registration Au"},
  {"BC:A5:8B","Samsung Electronics "},
  {"80:CE:B9","Samsung Electronics "},
  {"6C:6C:D3","Cisco Systems Inc"},
  {"04:C3:E6","IEEE Registration Au"},
  {"14:D1:69","HUAWEI TECHNOLOGIES "},
  {"60:F1:8A","HUAWEI TECHNOLOGIES "},
  {"84:8A:8D","Cisco Systems Inc"},
  {"10:C1:72","HUAWEI TECHNOLOGIES "},
  {"8C:14:B4","zte corporation"},
  {"C0:B6:F9","Intel Corporate"},
  {"A4:DA:32","Texas Instruments"},
  {"78:04:73","Texas Instruments"},
  {"14:4F:8A","Intel Corporate"},
  {"00:C3:F4","Samsung Electronics "},
  {"78:72:5D","Cisco Systems Inc"},
  {"B4:6B:FC","Intel Corporate"},
  {"EC:8C:9A","HUAWEI TECHNOLOGIES "},
  {"B4:86:55","HUAWEI TECHNOLOGIES "},
  {"D0:D7:83","HUAWEI TECHNOLOGIES "},
  {"0C:73:EB","IEEE Registration Au"},
  {"F0:B5:D1","Texas Instruments"},
  {"0C:F5:A4","Cisco Systems Inc"},
  {"50:1D:93","HUAWEI TECHNOLOGIES "},
  {"48:0B:B2","IEEE Registration Au"},
  {"BC:E1:43","Apple Inc."},
  {"30:D9:D9","Apple Inc."},
  {"60:30:D4","Apple Inc."},
  {"F8:95:EA","Apple Inc."},
  {"18:F1:D8","Apple Inc."},
  {"64:70:33","Apple Inc."},
  {"84:68:78","Apple Inc."},
  {"C8:D0:83","Apple Inc."},
  {"3C:CD:5D","HUAWEI TECHNOLOGIES "},
  {"7C:76:68","HUAWEI TECHNOLOGIES "},
  {"00:3C:10","Cisco Systems Inc"},
  {"F0:41:C8","IEEE Registration Au"},
  {"4C:AB:FC","zte corporation"},
  {"7C:2A:31","Intel Corporate"},
  {"74:70:FD","Intel Corporate"},
  {"C4:9F:4C","HUAWEI TECHNOLOGIES "},
  {"0C:70:4A","HUAWEI TECHNOLOGIES "},
  {"FC:64:3A","Samsung Electronics "},
  {"40:BD:32","Texas Instruments"},
  {"CC:8E:71","Cisco Systems Inc"},
  {"A8:51:5B","Samsung Electronics "},
  {"3C:E8:24","HUAWEI TECHNOLOGIES "},
  {"B4:FB:F9","HUAWEI TECHNOLOGIES "},
  {"50:6F:77","HUAWEI TECHNOLOGIES "},
  {"0C:41:E9","HUAWEI TECHNOLOGIES "},
  {"88:BD:45","Samsung Electronics "},
  {"54:FC:F0","Samsung Electronics "},
  {"30:6A:85","Samsung Electronics "},
  {"4C:DD:31","Samsung Electronics "},
  {"B4:DE:31","Cisco Systems Inc"},
  {"A4:40:27","zte corporation"},
  {"70:EF:00","Apple Inc."},
  {"D0:81:7A","Apple Inc."},
  {"98:CA:33","Apple Inc."},
  {"68:AB:1E","Apple Inc."},
  {"7C:76:35","Intel Corporate"},
  {"F0:45:DA","Texas Instruments"},
  {"40:48:FD","IEEE Registration Au"},
  {"34:2A:F1","Texas Instruments"},
  {"0C:15:39","Apple Inc."},
  {"F8:7B:20","Cisco Systems Inc"},
  {"34:D0:B8","IEEE Registration Au"},
  {"D8:8F:76","Apple Inc."},
  {"40:9C:28","Apple Inc."},
  {"AC:1D:DF","IEEE Registration Au"},
  {"74:86:0B","Cisco Systems Inc"},
  {"74:1A:E0","IEEE Registration Au"},
  {"D0:B1:28","Samsung Electronics "},
  {"BC:54:51","Samsung Electronics "},
  {"90:4E:91","IEEE Registration Au"},
  {"C4:F3:12","Texas Instruments"},
  {"94:0E:6B","HUAWEI TECHNOLOGIES "},
  {"34:29:8F","IEEE Registration Au"},
  {"38:E2:DD","zte corporation"},
  {"88:5D:FB","zte corporation"},
  {"68:EC:C5","Intel Corporate"},
  {"28:8C:B8","zte corporation"},
  {"78:BC:1A","Cisco Systems Inc"},
  {"5C:54:6D","HUAWEI TECHNOLOGIES "},
  {"00:21:A1","Cisco Systems Inc"},
  {"58:E2:8F","Apple Inc."},
  {"78:7B:8A","Apple Inc."},
  {"2C:40:53","Samsung Electronics "},
  {"0C:8F:FF","HUAWEI TECHNOLOGIES "},
  {"54:B1:21","HUAWEI TECHNOLOGIES "},
  {"A8:0C:63","HUAWEI TECHNOLOGIES "},
  {"5C:C3:07","HUAWEI TECHNOLOGIES "},
  {"10:1B:54","HUAWEI TECHNOLOGIES "},
  {"7C:BA:CC","IEEE Registration Au"},
  {"28:7B:09","zte corporation"},
  {"88:B1:11","Intel Corporate"},
  {"D4:25:8B","Intel Corporate"},
  {"00:F8:2C","Cisco Systems Inc"},
  {"00:C1:B1","Cisco Systems Inc"},
  {"AC:AF:B9","Samsung Electronics "},
  {"F8:94:C2","Intel Corporate"},
  {"70:D3:79","Cisco Systems Inc"},
  {"28:B4:48","HUAWEI TECHNOLOGIES "},
  {"70:DB:98","Cisco Systems Inc"},
  {"30:D3:86","zte corporation"},
  {"2C:5A:0F","Cisco Systems Inc"},
  {"2C:31:24","Cisco Systems Inc"},
  {"B0:35:9F","Intel Corporate"},
  {"F8:0B:CB","Cisco Systems Inc"},
  {"50:3D:A1","Samsung Electronics "},
  {"50:32:37","Apple Inc."},
  {"B0:48:1A","Apple Inc."},
  {"B4:9C:DF","Apple Inc."},
  {"48:BF:6B","Apple Inc."},
  {"7C:38:66","Texas Instruments"},
  {"0C:61:CF","Texas Instruments"},
  {"9C:1D:58","Texas Instruments"},
  {"3C:05:18","Samsung Electronics "},
  {"90:06:28","Samsung Electronics "},
  {"9C:84:BF","Apple Inc."},
  {"1C:A0:D3","IEEE Registration Au"},
  {"BC:3F:8F","HUAWEI TECHNOLOGIES "},
  {"14:30:04","HUAWEI TECHNOLOGIES "},
  {"50:A4:D0","IEEE Registration Au"},
  {"14:AB:C5","Intel Corporate"},
  {"50:04:B8","HUAWEI TECHNOLOGIES "},
  {"40:ED:98","IEEE Registration Au"},
  {"00:B3:62","Apple Inc."},
  {"E4:E4:AB","Apple Inc."},
  {"60:33:4B","Apple Inc."},
  {"BC:A8:A6","Intel Corporate"},
  {"F4:8C:50","Intel Corporate"},
  {"7C:CB:E2","IEEE Registration Au"},
  {"44:C3:46","HUAWEI TECHNOLOGIES "},
  {"30:74:96","HUAWEI TECHNOLOGIES "},
  {"70:8A:09","HUAWEI TECHNOLOGIES "},
  {"68:1A:B2","zte corporation"},
  {"00:A2:EE","Cisco Systems Inc"},
  {"00:59:DC","Cisco Systems Inc"},
  {"C4:BE:84","Texas Instruments"},
  {"48:65:EE","IEEE Registration Au"},
  {"00:38:DF","Cisco Systems Inc"},
  {"EC:10:7B","Samsung Electronics "},
  {"F0:2F:A7","HUAWEI TECHNOLOGIES "},
  {"18:DE:D7","HUAWEI TECHNOLOGIES "},
  {"1C:23:2C","Samsung Electronics "},
  {"FC:D8:48","Apple Inc."},
  {"F0:AC:D7","IEEE Registration Au"},
  {"00:21:D2","Samsung Electronics "},
  {"00:21:D1","Samsung Electronics "},
  {"00:1F:CC","Samsung Electronics "},
  {"00:A6:CA","Cisco Systems Inc"},
  {"00:87:31","Cisco Systems Inc"},
  {"00:4A:77","zte corporation"},
  {"60:A1:0A","Samsung Electronics "},
  {"8C:71:F8","Samsung Electronics "},
  {"CC:05:1B","Samsung Electronics "},
  {"8C:77:12","Samsung Electronics "},
  {"94:63:D1","Samsung Electronics "},
  {"5C:49:7D","Samsung Electronics "},
  {"78:25:AD","Samsung Electronics "},
  {"EC:E0:9B","Samsung Electronics "},
  {"00:16:32","Samsung Electronics "},
  {"E4:E0:C5","Samsung Electronics "},
  {"20:D5:BF","Samsung Electronics "},
  {"00:16:DB","Samsung Electronics "},
  {"00:1E:E2","Samsung Electronics "},
  {"7C:11:CB","HUAWEI TECHNOLOGIES "},
  {"BC:20:A4","Samsung Electronics "},
  {"08:D4:2B","Samsung Electronics "},
  {"78:9E:D0","Samsung Electronics "},
  {"B0:C4:E7","Samsung Electronics "},
  {"C8:14:79","Samsung Electronics "},
  {"00:24:90","Samsung Electronics "},
  {"00:23:D7","Samsung Electronics "},
  {"54:9B:12","Samsung Electronics "},
  {"FC:A1:3E","Samsung Electronics "},
  {"A0:07:98","Samsung Electronics "},
  {"1C:AF:05","Samsung Electronics "},
  {"24:C6:96","Samsung Electronics "},
  {"94:D7:71","Samsung Electronics "},
  {"E8:4E:84","Samsung Electronics "},
  {"B0:DF:3A","Samsung Electronics "},
  {"80:57:19","Samsung Electronics "},
  {"34:BE:00","Samsung Electronics "},
  {"78:52:1A","Samsung Electronics "},
  {"00:1F:CD","Samsung Electronics "},
  {"38:EC:E4","Samsung Electronics "},
  {"94:51:03","Samsung Electronics "},
  {"5C:E8:EB","Samsung Electronics "},
  {"54:6C:0E","Texas Instruments"},
  {"04:9F:CA","HUAWEI TECHNOLOGIES "},
  {"50:01:6B","HUAWEI TECHNOLOGIES "},
  {"20:5E:F7","Samsung Electronics "},
  {"14:1F:78","Samsung Electronics "},
  {"00:28:F8","Intel Corporate"},
  {"74:B5:7E","zte corporation"},
  {"B4:74:43","Samsung Electronics "},
  {"18:68:6A","zte corporation"},
  {"DC:44:27","IEEE Registration Au"},
  {"BC:34:00","IEEE Registration Au"},
  {"A4:71:74","HUAWEI TECHNOLOGIES "},
  {"F4:CB:52","HUAWEI TECHNOLOGIES "},
  {"B8:08:D7","HUAWEI TECHNOLOGIES "},
  {"68:07:15","Intel Corporate"},
  {"C4:64:13","Cisco Systems Inc"},
  {"00:FE:C8","Cisco Systems Inc"},
  {"00:9E:1E","Cisco Systems Inc"},
  {"A8:60:B6","Apple Inc."},
  {"C4:B3:01","Apple Inc."},
  {"E0:5F:45","Apple Inc."},
  {"48:3B:38","Apple Inc."},
  {"1C:91:48","Apple Inc."},
  {"34:A2:A2","HUAWEI TECHNOLOGIES "},
  {"74:9D:8F","HUAWEI TECHNOLOGIES "},
  {"C8:64:C7","zte corporation"},
  {"E0:A3:AC","HUAWEI TECHNOLOGIES "},
  {"BC:75:74","HUAWEI TECHNOLOGIES "},
  {"20:A6:80","HUAWEI TECHNOLOGIES "},
  {"88:28:B3","HUAWEI TECHNOLOGIES "},
  {"F8:23:B2","HUAWEI TECHNOLOGIES "},
  {"00:6C:BC","Cisco Systems Inc"},
  {"48:51:B7","Intel Corporate"},
  {"74:97:81","zte corporation"},
  {"E4:A4:71","Intel Corporate"},
  {"10:F0:05","Intel Corporate"},
  {"7C:47:7C","IEEE Registration Au"},
  {"F8:77:B8","Samsung Electronics "},
  {"14:D1:1F","HUAWEI TECHNOLOGIES "},
  {"DC:09:4C","HUAWEI TECHNOLOGIES "},
  {"1C:67:58","HUAWEI TECHNOLOGIES "},
  {"24:BC:F8","HUAWEI TECHNOLOGIES "},
  {"DC:EE:06","HUAWEI TECHNOLOGIES "},
  {"00:8A:96","Cisco Systems Inc"},
  {"18:21:95","Samsung Electronics "},
  {"44:78:3E","Samsung Electronics "},
  {"30:63:6B","Apple Inc."},
  {"A4:F1:E8","Apple Inc."},
  {"14:BB:6E","Samsung Electronics "},
  {"18:67:B0","Samsung Electronics "},
  {"74:4A:A4","zte corporation"},
  {"28:CC:01","Samsung Electronics "},
  {"6C:F3:73","Samsung Electronics "},
  {"9C:3A:AF","Samsung Electronics "},
  {"78:1F:DB","Samsung Electronics "},
  {"18:3F:47","Samsung Electronics "},
  {"4C:A5:6D","Samsung Electronics "},
  {"B8:6C:E8","Samsung Electronics "},
  {"0C:B3:19","Samsung Electronics "},
  {"50:A4:C8","Samsung Electronics "},
  {"6C:83:36","Samsung Electronics "},
  {"7C:7A:91","Intel Corporate"},
  {"AC:7B:A1","Intel Corporate"},
  {"6C:29:95","Intel Corporate"},
  {"98:4F:EE","Intel Corporate"},
  {"8C:70:5A","Intel Corporate"},
  {"60:67:20","Intel Corporate"},
  {"FC:F8:AE","Intel Corporate"},
  {"60:36:DD","Intel Corporate"},
  {"00:1E:65","Intel Corporate"},
  {"00:1E:67","Intel Corporate"},
  {"00:22:FA","Intel Corporate"},
  {"00:15:00","Intel Corporate"},
  {"A0:88:B4","Intel Corporate"},
  {"64:80:99","Intel Corporate"},
  {"D0:7E:35","Intel Corporate"},
  {"E8:2A:EA","Intel Corporate"},
  {"60:57:18","Intel Corporate"},
  {"C4:D9:87","Intel Corporate"},
  {"10:0B:A9","Intel Corporate"},
  {"00:27:0E","Intel Corporate"},
  {"00:16:EB","Intel Corporate"},
  {"00:18:DE","Intel Corporate"},
  {"5C:E0:C5","Intel Corporate"},
  {"58:A8:39","Intel Corporate"},
  {"7C:5C:F8","Intel Corporate"},
  {"B0:D5:CC","Texas Instruments"},
  {"80:0A:80","IEEE Registration Au"},
  {"5C:6B:32","Texas Instruments"},
  {"84:DD:20","Texas Instruments"},
  {"00:17:E5","Texas Instruments"},
  {"00:17:EC","Texas Instruments"},
  {"00:17:E7","Texas Instruments"},
  {"00:17:E9","Texas Instruments"},
  {"1C:BA:8C","Texas Instruments"},
  {"00:18:31","Texas Instruments"},
  {"48:DB:50","HUAWEI TECHNOLOGIES "},
  {"A4:BA:76","HUAWEI TECHNOLOGIES "},
  {"00:50:C2","IEEE Registration Au"},
  {"44:00:10","Apple Inc."},
  {"00:56:CD","Apple Inc."},
  {"00:CD:FE","Apple Inc."},
  {"2C:6E:85","Intel Corporate"},
  {"E4:98:D6","Apple Inc."},
  {"E4:FA:FD","Intel Corporate"},
  {"94:65:9C","Intel Corporate"},
  {"48:45:20","Intel Corporate"},
  {"90:49:FA","Intel Corporate"},
  {"BC:0F:64","Intel Corporate"},
  {"00:13:20","Intel Corporate"},
  {"60:18:88","zte corporation"},
  {"F4:31:C3","Apple Inc."},
  {"64:A5:C3","Apple Inc."},
  {"FC:C8:97","zte corporation"},
  {"00:25:12","zte corporation"},
  {"34:4B:50","zte corporation"},
  {"E8:08:8B","HUAWEI TECHNOLOGIES "},
  {"0C:96:BF","HUAWEI TECHNOLOGIES "},
  {"60:E7:01","HUAWEI TECHNOLOGIES "},
  {"88:86:03","HUAWEI TECHNOLOGIES "},
  {"04:F9:38","HUAWEI TECHNOLOGIES "},
  {"AC:85:3D","HUAWEI TECHNOLOGIES "},
  {"48:46:FB","HUAWEI TECHNOLOGIES "},
  {"7C:60:97","HUAWEI TECHNOLOGIES "},
  {"CC:53:B5","HUAWEI TECHNOLOGIES "},
  {"60:DE:44","HUAWEI TECHNOLOGIES "},
  {"10:51:72","HUAWEI TECHNOLOGIES "},
  {"08:E8:4F","HUAWEI TECHNOLOGIES "},
  {"64:3E:8C","HUAWEI TECHNOLOGIES "},
  {"84:A8:E4","HUAWEI TECHNOLOGIES "},
  {"00:18:82","HUAWEI TECHNOLOGIES "},
  {"78:F5:FD","HUAWEI TECHNOLOGIES "},
  {"5C:7D:5E","HUAWEI TECHNOLOGIES "},
  {"20:F3:A3","HUAWEI TECHNOLOGIES "},
  {"0C:37:DC","HUAWEI TECHNOLOGIES "},
  {"BC:76:70","HUAWEI TECHNOLOGIES "},
  {"24:DB:AC","HUAWEI TECHNOLOGIES "},
  {"1C:1D:67","HUAWEI TECHNOLOGIES "},
  {"D0:2D:B3","HUAWEI TECHNOLOGIES "},
  {"E8:CD:2D","HUAWEI TECHNOLOGIES "},
  {"24:69:A5","HUAWEI TECHNOLOGIES "},
  {"EC:23:3D","HUAWEI TECHNOLOGIES "},
  {"E0:24:7F","HUAWEI TECHNOLOGIES "},
  {"00:46:4B","HUAWEI TECHNOLOGIES "},
  {"80:FB:06","HUAWEI TECHNOLOGIES "},
  {"90:67:1C","HUAWEI TECHNOLOGIES "},
  {"BC:25:E0","HUAWEI TECHNOLOGIES "},
  {"F4:E3:FB","HUAWEI TECHNOLOGIES "},
  {"70:E4:22","Cisco Systems Inc"},
  {"00:50:0F","Cisco Systems Inc"},
  {"00:50:A2","Cisco Systems Inc"},
  {"00:E0:B0","Cisco Systems Inc"},
  {"00:E0:FE","Cisco Systems Inc"},
  {"00:E0:34","Cisco Systems Inc"},
  {"00:E0:F9","Cisco Systems Inc"},
  {"20:3A:07","Cisco Systems Inc"},
  {"00:12:D2","Texas Instruments"},
  {"A8:63:F2","Texas Instruments"},
  {"D0:FF:50","Texas Instruments"},
  {"20:C3:8F","Texas Instruments"},
  {"7C:66:9D","Texas Instruments"},
  {"D8:DD:FD","Texas Instruments"},
  {"00:10:79","Cisco Systems Inc"},
  {"00:10:29","Cisco Systems Inc"},
  {"00:60:3E","Cisco Systems Inc"},
  {"00:60:2F","Cisco Systems Inc"},
  {"00:60:47","Cisco Systems Inc"},
  {"00:02:3D","Cisco Systems Inc"},
  {"00:50:2A","Cisco Systems Inc"},
  {"44:03:A7","Cisco Systems Inc"},
  {"B0:FA:EB","Cisco Systems Inc"},
  {"D0:5F:B8","Texas Instruments"},
  {"84:EB:18","Texas Instruments"},
  {"88:90:8D","Cisco Systems Inc"},
  {"F0:78:16","Cisco Systems Inc"},
  {"1C:DE:A7","Cisco Systems Inc"},
  {"F0:7F:06","Cisco Systems Inc"},
  {"BC:16:F5","Cisco Systems Inc"},
  {"FC:5B:39","Cisco Systems Inc"},
  {"34:6F:90","Cisco Systems Inc"},
  {"F4:CF:E2","Cisco Systems Inc"},
  {"A8:0C:0D","Cisco Systems Inc"},
  {"7C:AD:74","Cisco Systems Inc"},
  {"F4:1F:C2","Cisco Systems Inc"},
  {"44:AD:D9","Cisco Systems Inc"},
  {"0C:68:03","Cisco Systems Inc"},
  {"C0:8C:60","Cisco Systems Inc"},
  {"E8:ED:F3","Cisco Systems Inc"},
  {"E4:C7:22","Cisco Systems Inc"},
  {"64:E9:50","Cisco Systems Inc"},
  {"5C:FC:66","Cisco Systems Inc"},
  {"D4:6D:50","Cisco Systems Inc"},
  {"74:A0:2F","Cisco Systems Inc"},
  {"C0:7B:BC","Cisco Systems Inc"},
  {"24:E9:B3","Cisco Systems Inc"},
  {"88:F0:31","Cisco Systems Inc"},
  {"00:E0:4F","Cisco Systems Inc"},
  {"00:10:FF","Cisco Systems Inc"},
  {"00:10:54","Cisco Systems Inc"},
  {"00:10:F6","Cisco Systems Inc"},
  {"00:10:A6","Cisco Systems Inc"},
  {"F0:B2:E5","Cisco Systems Inc"},
  {"00:10:FA","Apple Inc."},
  {"00:50:E4","Apple Inc."},
  {"00:0D:93","Apple Inc."},
  {"00:19:E3","Apple Inc."},
  {"00:1B:63","Apple Inc."},
  {"00:1E:C2","Apple Inc."},
  {"00:1F:F3","Apple Inc."},
  {"00:23:32","Apple Inc."},
  {"00:23:6C","Apple Inc."},
  {"00:23:DF","Apple Inc."},
  {"00:25:00","Apple Inc."},
  {"00:25:BC","Apple Inc."},
  {"34:15:9E","Apple Inc."},
  {"58:B0:35","Apple Inc."},
  {"5C:59:48","Apple Inc."},
  {"C8:BC:C8","Apple Inc."},
  {"58:97:BD","Cisco Systems Inc"},
  {"5C:83:8F","Cisco Systems Inc"},
  {"EC:BD:1D","Cisco Systems Inc"},
  {"7C:FA:DF","Apple Inc."},
  {"24:AB:81","Apple Inc."},
  {"78:A3:E4","Apple Inc."},
  {"1C:AB:A7","Apple Inc."},
  {"E0:F8:47","Apple Inc."},
  {"28:E7:CF","Apple Inc."},
  {"E4:CE:8F","Apple Inc."},
  {"E8:04:0B","Apple Inc."},
  {"14:5A:05","Apple Inc."},
  {"14:8F:C6","Apple Inc."},
  {"28:6A:B8","Apple Inc."},
  {"28:E0:2C","Apple Inc."},
  {"E0:B9:BA","Apple Inc."},
  {"00:C6:10","Apple Inc."},
  {"7C:D1:C3","Apple Inc."},
  {"F0:DC:E2","Apple Inc."},
  {"A8:20:66","Apple Inc."},
  {"BC:52:B7","Apple Inc."},
  {"C0:84:7A","Apple Inc."},
  {"B8:F6:B1","Apple Inc."},
  {"8C:FA:BA","Apple Inc."},
  {"88:1F:A1","Apple Inc."},
  {"C8:E0:EB","Apple Inc."},
  {"98:B8:E3","Apple Inc."},
  {"88:53:95","Apple Inc."},
  {"78:6C:1C","Apple Inc."},
  {"4C:8D:79","Apple Inc."},
  {"1C:E6:2B","Apple Inc."},
  {"24:A2:E1","Apple Inc."},
  {"80:EA:96","Apple Inc."},
  {"60:03:08","Apple Inc."},
  {"04:F1:3E","Apple Inc."},
  {"98:F0:AB","Apple Inc."},
  {"08:74:02","Apple Inc."},
  {"94:F6:A3","Apple Inc."},
  {"98:E0:D9","Apple Inc."},
  {"CC:29:F5","Apple Inc."},
  {"28:5A:EB","Apple Inc."},
  {"74:81:14","Apple Inc."},
  {"18:F6:43","Apple Inc."},
  {"A4:5E:60","Apple Inc."},
  {"A0:18:28","Apple Inc."},
  {"D0:03:4B","Apple Inc."},
  {"24:A0:74","Apple Inc."},
  {"F0:24:75","Apple Inc."},
  {"2C:1F:23","Apple Inc."},
  {"54:9F:13","Apple Inc."},
  {"F0:DB:E2","Apple Inc."},
  {"0C:30:21","Apple Inc."},
  {"DC:86:D8","Apple Inc."},
  {"90:B9:31","Apple Inc."},
  {"D0:E1:40","Apple Inc."},
  {"10:41:7F","Apple Inc."},
  {"A8:66:7F","Apple Inc."},
  {"D0:25:98","Apple Inc."},
  {"78:3A:84","Apple Inc."},
  {"5C:8D:4E","Apple Inc."},
  {"88:63:DF","Apple Inc."},
  {"84:78:8B","Apple Inc."},
  {"80:BE:05","Apple Inc."},
  {"78:31:C1","Apple Inc."},
  {"0C:3E:9F","Apple Inc."},
  {"FC:FC:48","Apple Inc."},
  {"9C:29:3F","Apple Inc."},
  {"98:F4:28","zte corporation"},
  {"34:69:87","zte corporation"},
  {"58:7F:57","Apple Inc."},
  {"00:6D:52","Apple Inc."},
  {"AC:EE:9E","Samsung Electronics "},
  {"B8:57:D8","Samsung Electronics "},
  {"B8:44:D9","Apple Inc."},
  {"2C:CF:58","HUAWEI TECHNOLOGIES "},
  {"68:89:C1","HUAWEI TECHNOLOGIES "},
  {"14:3E:BF","zte corporation"},
  {"7C:A2:3E","HUAWEI TECHNOLOGIES "},
  {"88:A2:D7","HUAWEI TECHNOLOGIES "},
  {"9C:37:F4","HUAWEI TECHNOLOGIES "},
  {"3C:47:11","HUAWEI TECHNOLOGIES "},
  {"08:EC:A9","Samsung Electronics "},
  {"AC:5A:14","Samsung Electronics "},
  {"78:40:E4","Samsung Electronics "},
  {"E0:99:71","Samsung Electronics "},
  {"10:D3:8A","Samsung Electronics "},
  {"60:77:E2","Samsung Electronics "},
  {"FC:19:10","Samsung Electronics "},
  {"3C:A1:0D","Samsung Electronics "},
  {"64:6C:B2","Samsung Electronics "},
  {"68:05:71","Samsung Electronics "},
  {"14:B4:84","Samsung Electronics "},
  {"A8:A6:68","zte corporation"},
  {"20:89:86","zte corporation"},
  {"E4:77:23","zte corporation"},
  {"9C:A9:E4","zte corporation"},
  {"14:60:80","zte corporation"},
  {"2C:26:C5","zte corporation"},
  {"4C:09:B4","zte corporation"},
  {"D4:8C:B5","Cisco Systems Inc"},
  {"8C:60:4F","Cisco Systems Inc"},
  {"5C:50:15","Cisco Systems Inc"},
  {"D8:24:BD","Cisco Systems Inc"},
  {"08:D0:9F","Cisco Systems Inc"},
  {"D4:D7:48","Cisco Systems Inc"},
  {"00:08:30","Cisco Systems Inc"},
  {"2C:3F:38","Cisco Systems Inc"},
  {"70:CA:9B","Cisco Systems Inc"},
  {"68:BC:0C","Cisco Systems Inc"},
  {"E8:B7:48","Cisco Systems Inc"},
  {"E8:04:62","Cisco Systems Inc"},
  {"9C:4E:20","Cisco Systems Inc"},
  {"54:75:D0","Cisco Systems Inc"},
  {"54:7F:EE","Cisco Systems Inc"},
  {"04:FE:7F","Cisco Systems Inc"},
  {"EC:44:76","Cisco Systems Inc"},
  {"00:26:98","Cisco Systems Inc"},
  {"00:25:84","Cisco Systems Inc"},
  {"00:25:B4","Cisco Systems Inc"},
  {"00:23:EB","Cisco Systems Inc"},
  {"00:22:55","Cisco Systems Inc"},
  {"00:1F:C9","Cisco Systems Inc"},
  {"00:1F:6D","Cisco Systems Inc"},
  {"00:1E:7A","Cisco Systems Inc"},
  {"00:1D:E5","Cisco Systems Inc"},
  {"00:1E:14","Cisco Systems Inc"},
  {"00:1D:A1","Cisco Systems Inc"},
  {"00:1D:71","Cisco Systems Inc"},
  {"00:1D:45","Cisco Systems Inc"},
  {"00:1C:F6","Cisco Systems Inc"},
  {"00:1C:0F","Cisco Systems Inc"},
  {"00:1B:D5","Cisco Systems Inc"},
  {"00:1B:90","Cisco Systems Inc"},
  {"00:1B:0D","Cisco Systems Inc"},
  {"00:1A:E3","Cisco Systems Inc"},
  {"00:1A:A2","Cisco Systems Inc"},
  {"00:16:9C","Cisco Systems Inc"},
  {"00:16:47","Cisco Systems Inc"},
  {"00:15:F9","Cisco Systems Inc"},
  {"00:14:A9","Cisco Systems Inc"},
  {"00:14:1B","Cisco Systems Inc"},
  {"00:13:C3","Cisco Systems Inc"},
  {"00:12:DA","Cisco Systems Inc"},
  {"00:11:5C","Cisco Systems Inc"},
  {"00:11:5D","Cisco Systems Inc"},
  {"00:11:21","Cisco Systems Inc"},
  {"00:0F:F7","Cisco Systems Inc"},
  {"00:0F:90","Cisco Systems Inc"},
  {"00:0E:38","Cisco Systems Inc"},
  {"00:0D:29","Cisco Systems Inc"},
  {"00:0D:65","Cisco Systems Inc"},
  {"00:0C:CE","Cisco Systems Inc"},
  {"00:0C:CF","Cisco Systems Inc"},
  {"00:0B:FC","Cisco Systems Inc"},
  {"00:0B:45","Cisco Systems Inc"},
  {"00:0A:F3","Cisco Systems Inc"},
  {"00:08:A4","Cisco Systems Inc"},
  {"00:07:EB","Cisco Systems Inc"},
  {"00:07:EC","Cisco Systems Inc"},
  {"00:06:D6","Cisco Systems Inc"},
  {"00:06:52","Cisco Systems Inc"},
  {"00:05:9A","Cisco Systems Inc"},
  {"00:05:01","Cisco Systems Inc"},
  {"00:04:DD","Cisco Systems Inc"},
  {"00:04:C0","Cisco Systems Inc"},
  {"00:04:6E","Cisco Systems Inc"},
  {"00:03:E3","Cisco Systems Inc"},
  {"00:02:FC","Cisco Systems Inc"},
  {"00:30:78","Cisco Systems Inc"},
  {"00:B0:8E","Cisco Systems Inc"},
  {"00:30:B6","Cisco Systems Inc"},
  {"00:D0:FF","Cisco Systems Inc"},
  {"90:2C:09","Apple Inc."},
  {"A0:B4:0F","Apple Inc."},
  {"EC:0D:51","Apple Inc."},
  {"AC:DF:A1","Apple Inc."},
  {"80:7C:0A","zte corporation"},
  {"A8:7C:45","HUAWEI TECHNOLOGIES "},
  {"2C:ED:B0","HUAWEI TECHNOLOGIES "},
  {"2C:69:3E","HUAWEI TECHNOLOGIES "},
  {"14:DA:B9","Huawei Device Co. L"},
  {"B0:CA:E7","Huawei Device Co. L"},
  {"DC:62:1F","HUAWEI TECHNOLOGIES "},
  {"A4:10:B6","Cisco Systems Inc"},
  {"C8:47:09","Cisco Systems Inc"},
  {"4C:57:39","Samsung Electronics "},
  {"F0:37:CF","Huawei Device Co. L"},
  {"2C:C8:F5","Huawei Device Co. L"},
  {"80:65:99","Espressif Inc."},
  {"D8:E5:93","Apple Inc."},
  {"CC:68:E0","Apple Inc."},
  {"70:DA:48","Cisco Systems Inc"},
  {"20:10:8A","zte corporation"},
  {"58:FF:A1","zte corporation"},
  {"48:80:02","Cisco Systems Inc"},
  {"C4:21:B9","zte corporation"},
  {"08:A5:DF","Samsung Electronics "},
  {"6C:D6:3F","HUAWEI TECHNOLOGIES "},
  {"0C:18:4E","HUAWEI TECHNOLOGIES "},
  {"BC:B2:CC","Samsung Electronics "},
  {"8C:44:A5","Cisco Systems Inc"},
  {"F4:FE:3E","Apple Inc."},
  {"34:2B:6E","Apple Inc."},
  {"60:65:25","Apple Inc."},
  {"F4:39:A6","Apple Inc."},
  {"FC:55:57","Apple Inc."},
  {"8C:55:70","IEEE Registration Au"},
  {"78:CD:55","Texas Instruments"},
  {"8C:08:79","Texas Instruments"},
  {"68:23:B0","Texas Instruments"},
  {"20:5A:1D","zte corporation"},
  {"54:60:6D","HUAWEI TECHNOLOGIES "},
  {"50:5E:24","zte corporation"},
  {"D0:A0:11","IEEE Registration Au"},
  {"C4:3E:AB","Huawei Device Co. L"},
  {"CC:44:60","Huawei Device Co. L"},
  {"78:E9:96","IEEE Registration Au"},
  {"08:44:73","zte corporation"},
  {"94:35:89","HUAWEI TECHNOLOGIES "},
  {"94:26:1D","HUAWEI TECHNOLOGIES "},
  {"A4:5C:25","Texas Instruments"},
  {"98:F4:87","Texas Instruments"},
  {"9C:09:8B","Cisco Systems Inc"},
  {"9C:58:84","Apple Inc."},
  {"24:B3:39","Apple Inc."},
  {"80:A5:79","IEEE Registration Au"},
  {"10:5F:AD","Intel Corporate"},
  {"4C:B0:4A","Intel Corporate"},
  {"E0:8F:4C","Intel Corporate"},
  {"3C:0A:7A","Samsung Electronics "},
  {"24:24:B7","Samsung Electronics "},
  {"F0:05:1B","Samsung Electronics "},
  {"BC:A0:80","Samsung Electronics "},
  {"00:2B:70","Samsung Electronics "},
  {"C4:46:06","Cisco Systems Inc"},
  {"48:74:10","Cisco Systems Inc"},
  {"58:FE:7E","zte corporation"},
  {"7C:0C:FA","HUAWEI TECHNOLOGIES "},
  {"34:83:D5","HUAWEI TECHNOLOGIES "},
  {"8C:C9:E9","Huawei Device Co. L"},
  {"D8:54:F2","Huawei Device Co. L"},
  {"E4:54:E5","Huawei Device Co. L"},
  {"14:35:B7","Apple Inc."},
  {"64:48:42","Apple Inc."},
  {"F4:52:93","Apple Inc."},
  {"94:21:57","Apple Inc."},
  {"88:6B:DB","Apple Inc."},
  {"C4:AB:4D","Cisco Systems Inc"},
  {"10:E3:76","Cisco Systems Inc"},
  {"CC:B7:77","zte corporation"},
  {"30:89:A6","HUAWEI TECHNOLOGIES "},
  {"44:38:E8","Intel Corporate"},
  {"64:07:8C","HUAWEI TECHNOLOGIES "},
  {"48:02:34","HUAWEI TECHNOLOGIES "},
  {"28:AF:21","zte corporation"},
  {"0C:32:3A","Samsung Electronics "},
  {"D0:56:FB","Samsung Electronics "},
  {"C0:7A:D6","Samsung Electronics "},
  {"04:13:7A","Apple Inc."},
  {"70:F9:4A","Apple Inc."},
  {"90:B7:90","Apple Inc."},
  {"04:47:07","Texas Instruments"},
  {"94:50:44","Texas Instruments"},
  {"34:10:5D","Texas Instruments"},
  {"F0:D6:35","Apple Inc."},
  {"F8:7A:39","IEEE Registration Au"},
  {"C4:18:FC","Cisco Systems Inc"},
  {"EC:5B:CD","IEEE Registration Au"},
  {"6C:1D:2C","HUAWEI TECHNOLOGIES "},
  {"20:C2:B0","HUAWEI TECHNOLOGIES "},
  {"38:28:35","zte corporation"},
  {"C0:52:34","HUAWEI TECHNOLOGIES "},
  {"A0:0A:9A","Huawei Device Co. L"},
  {"28:07:08","Samsung Electronics "},
  {"08:DA:33","IEEE Registration Au"},
  {"00:56:F1","zte corporation"},
  {"74:42:18","Apple Inc."},
  {"90:4C:C5","Apple Inc."},
  {"EC:46:54","Apple Inc."},
  {"50:F3:51","Apple Inc."},
  {"20:2D:F6","Apple Inc."},
  {"1C:62:7E","HUAWEI TECHNOLOGIES "},
  {"60:56:B1","HUAWEI TECHNOLOGIES "},
  {"4C:22:C9","zte corporation"},
  {"B4:1D:C4","HUAWEI TECHNOLOGIES "},
  {"50:00:E0","Cisco Systems Inc"},
  {"74:E2:E7","Cisco Systems Inc"},
  {"BC:CD:7F","Huawei Device Co. L"},
  {"74:28:69","Huawei Device Co. L"},
  {"68:E5:80","Apple Inc."},
  {"58:66:6D","Apple Inc."},
  {"DC:9E:8F","Apple Inc."},
  {"B4:96:A5","Apple Inc."},
  {"38:09:FB","Apple Inc."},
  {"C4:63:C4","HUAWEI TECHNOLOGIES "},
  {"4C:5D:6A","Apple Inc."},
  {"E0:C2:9E","zte corporation"},
  {"34:C4:59","Texas Instruments"},
  {"44:88:BE","Texas Instruments"},
  {"FC:DE:C5","Texas Instruments"},
  {"58:4B:BC","zte corporation"},
  {"74:B8:A8","HUAWEI TECHNOLOGIES "},
  {"E0:F3:30","HUAWEI TECHNOLOGIES "},
  {"9C:03:51","HUAWEI TECHNOLOGIES "},
  {"0C:B7:87","HUAWEI TECHNOLOGIES "},
  {"24:A3:F0","IEEE Registration Au"},
  {"3C:DC:03","IEEE Registration Au"},
  {"2C:B6:C2","zte corporation"},
  {"BC:A0:B9","HUAWEI TECHNOLOGIES "},
  {"3C:59:C0","HUAWEI TECHNOLOGIES "},
  {"08:C7:B5","Apple Inc."},
  {"94:2B:68","Apple Inc."},
  {"BC:80:4E","Apple Inc."},
  {"D8:74:75","Apple Inc."},
  {"9C:B1:50","Intel Corporate"},
  {"24:EB:16","Intel Corporate"},
  {"70:08:10","Intel Corporate"},
  {"8C:33:96","Apple Inc."},
  {"74:CC:40","Apple Inc."},
  {"3C:50:02","Apple Inc."},
  {"74:50:CD","HUAWEI TECHNOLOGIES "},
  {"0C:44:C0","zte corporation"},
  {"28:DE:1C","Samsung Electronics "},
  {"34:70:69","Cisco Systems Inc"},
  {"EC:74:CD","IEEE Registration Au"},
  {"58:FB:3E","Huawei Device Co. L"},
  {"08:D5:93","Texas Instruments"},
  {"88:CF:CD","Texas Instruments"},
  {"F8:91:6F","Texas Instruments"},
  {"A0:C7:D2","Cisco Systems Inc"},
  {"04:BF:D5","Apple Inc."},
  {"44:A1:0E","Apple Inc."},
  {"7C:C8:DF","Apple Inc."},
  {"80:83:F6","Apple Inc."},
  {"94:7A:F4","HUAWEI TECHNOLOGIES "},
  {"8C:A9:6D","HUAWEI TECHNOLOGIES "},
  {"7C:DC:73","HUAWEI TECHNOLOGIES "},
  {"90:10:57","Intel Corporate"},
  {"C4:0F:08","Intel Corporate"},
  {"4C:CA:95","Huawei Device Co. L"},
  {"F0:5C:0E","Huawei Device Co. L"},
  {"40:C7:3C","Intel Corporate"},
  {"78:5E:CC","Apple Inc."},
  {"94:E7:F3","HUAWEI TECHNOLOGIES "},
  {"DC:9C:99","HUAWEI TECHNOLOGIES "},
  {"B4:59:76","Apple Inc."},
  {"DC:95:66","Apple Inc."},
  {"B8:45:EB","Apple Inc."},
  {"1C:61:BF","Apple Inc."},
  {"00:59:6C","Cisco Systems Inc"},
  {"38:16:5A","zte corporation"},
  {"80:88:00","zte corporation"},
  {"00:4B:12","Espressif Inc."},
  {"C8:95:CE","Intel Corporate"},
  {"94:39:0E","Intel Corporate"},
  {"40:D1:33","Intel Corporate"},
  {"20:BD:1D","Intel Corporate"},
  {"48:49:96","Huawei Device Co. L"},
  {"68:22:E5","Huawei Device Co. L"},
  {"68:04:89","Cisco Systems Inc"},
  {"20:A8:BF","HUAWEI TECHNOLOGIES "},
  {"00:E1:2F","HUAWEI TECHNOLOGIES "},
  {"28:2C:C4","HUAWEI TECHNOLOGIES "},
  {"38:91:48","zte corporation"},
  {"54:2B:76","zte corporation"},
  {"2C:EC:A6","HUAWEI TECHNOLOGIES "},
  {"98:C0:8A","HUAWEI TECHNOLOGIES "},
  {"3C:FA:80","HUAWEI TECHNOLOGIES "},
  {"3C:31:8A","Samsung Electronics "},
  {"80:75:BF","Samsung Electronics "},
  {"78:75:3E","Apple Inc."},
  {"90:AC:6D","Apple Inc."},
  {"74:E9:87","Apple Inc."},
  {"34:58:8A","Cisco Systems Inc"},
  {"E0:8C:3C","Cisco Systems Inc"},
  {"90:3F:C3","Huawei Device Co. L"},
  {"FC:A2:DF","IEEE Registration Au"},
  {"7C:69:2B","HUAWEI TECHNOLOGIES "},
  {"38:6E:B2","HUAWEI TECHNOLOGIES "},
  {"7C:C8:82","HUAWEI TECHNOLOGIES "},
  {"04:58:5D","IEEE Registration Au"},
  {"20:F4:D4","Apple Inc."},
  {"30:C0:AE","Apple Inc."},
  {"F8:E2:52","Apple Inc."},
  {"B0:CC:CE","IEEE Registration Au"},
  {"FC:B2:14","Apple Inc."},
  {"2C:95:20","Apple Inc."},
  {"DC:B4:D9","Espressif Inc."},
  {"E8:BF:E1","Intel Corporate"},
  {"64:4A:7D","Intel Corporate"},
  {"AC:3D:CB","Intel Corporate"},
  {"48:E1:50","Intel Corporate"},
  {"E4:9F:7D","Samsung Electronics "},
  {"C0:CD:D6","Espressif Inc."},
  {"3C:DC:75","Espressif Inc."},
  {"00:6A:5E","IEEE Registration Au"},
  {"FC:50:D6","Huawei Device Co. L"},
  {"60:5F:AA","Huawei Device Co. L"},
  {"24:76:45","Huawei Device Co. L"},
  {"28:35:3A","HUAWEI TECHNOLOGIES "},
  {"60:30:B3","HUAWEI TECHNOLOGIES "},
  {"E8:7E:1C","HUAWEI TECHNOLOGIES "},
  {"BC:45:29","zte corporation"},
  {"6C:1A:EA","Texas Instruments"},
  {"68:44:06","Texas Instruments"},
  {"84:0C:6D","Cisco Systems Inc"},
  {"E4:B1:6C","Apple Inc."},
  {"70:4C:A2","Apple Inc."},
  {"94:89:78","Apple Inc."},
  {"28:D5:B1","Apple Inc."},
  {"80:D1:CE","Apple Inc."},
  {"14:B9:03","HUAWEI TECHNOLOGIES "},
  {"50:0B:23","HUAWEI TECHNOLOGIES "},
  {"C8:B7:8A","HUAWEI TECHNOLOGIES "},
  {"40:54:93","zte corporation"},
  {"38:8C:EF","Samsung Electronics "},
  {"30:7A:D2","Apple Inc."},
  {"D4:2D:CC","Apple Inc."},
  {"04:2E:C1","Apple Inc."},
  {"B4:55:75","Apple Inc."},
  {"68:30:36","Apple Inc."},
  {"28:4B:54","Apple Inc."},
  {"A0:E3:90","Apple Inc."},
  {"40:26:41","HUAWEI TECHNOLOGIES "},
  {"50:8D:9E","HUAWEI TECHNOLOGIES "},
  {"54:59:25","HUAWEI TECHNOLOGIES "},
  {"6C:7F:49","Huawei Device Co. L"},
  {"60:83:06","Huawei Device Co. L"},
  {"80:13:16","Intel Corporate"},
  {"2C:EA:FC","Intel Corporate"},
  {"0C:BF:B4","IEEE Registration Au"},
  {"EC:A7:8D","Cisco Systems Inc"},
  {"FC:72:88","Cisco Systems Inc"},
  {"64:EB:94","zte corporation"},
  {"1C:70:55","HUAWEI TECHNOLOGIES "},
  {"30:0E:43","Apple Inc."},
  {"74:3F:8E","Apple Inc."},
  {"1C:8E:2A","Apple Inc."},
  {"58:76:07","IEEE Registration Au"},
  {"6C:77:F0","Huawei Device Co. L"},
  {"24:62:C6","Huawei Device Co. L"},
  {"14:20:04","zte corporation"},
  {"B4:72:D4","zte corporation"},
  {"28:DC:C3","HUAWEI TECHNOLOGIES "},
  {"10:94:EF","HUAWEI TECHNOLOGIES "},
  {"78:60:89","Samsung Electronics "},
  {"A8:D1:62","Samsung Electronics "},
  {"4C:EB:B0","Samsung Electronics "},
  {"E4:53:41","Apple Inc."},
  {"68:A7:29","Apple Inc."},
  {"74:29:17","Apple Inc."},
  {"CC:80:8F","Apple Inc."},
  {"E0:BA:78","Apple Inc."},
  {"98:2A:FD","HUAWEI TECHNOLOGIES "},
  {"6C:77:42","zte corporation"},
  {"10:CD:54","HUAWEI TECHNOLOGIES "},
  {"94:A2:5D","HUAWEI TECHNOLOGIES "},
  {"B4:C3:D9","HUAWEI TECHNOLOGIES "},
  {"54:26:18","HUAWEI TECHNOLOGIES "},
  {"64:D5:62","Huawei Device Co. L"},
  {"08:94:EC","Huawei Device Co. L"},
  {"CC:B7:75","Huawei Device Co. L"},
  {"98:A3:75","Huawei Device Co. L"},
  {"B8:75:2E","Huawei Device Co. L"},
  {"10:A8:79","Intel Corporate"},
  {"90:B1:76","Intel Corporate"},
  {"70:A0:4B","Intel Corporate"},
  {"0C:AE:39","Intel Corporate"},
  {"04:A6:C8","Intel Corporate"},
  {"94:9C:BE","HUAWEI TECHNOLOGIES "},
  {"98:F0:4C","Cisco Systems Inc"},
  {"F8:1E:49","Apple Inc."},
  {"BC:74:EA","Apple Inc."},
  {"70:AE:2A","Apple Inc."},
  {"18:B8:42","Apple Inc."},
  {"2C:1C:F7","Apple Inc."},
  {"B8:0B:9A","HUAWEI TECHNOLOGIES "},
  {"20:B3:7F","IEEE Registration Au"},
  {"78:E0:C5","Samsung Electronics "},
  {"80:1D:0D","IEEE Registration Au"},
  {"C0:A3:6D","HUAWEI TECHNOLOGIES "},
  {"34:10:D0","HUAWEI TECHNOLOGIES "},
  {"EC:A1:CC","Cisco Systems Inc"},
  {"F4:B8:21","Cisco Systems Inc"},
  {"C0:E5:79","Huawei Device Co. L"},
  {"C4:92:D9","zte corporation"},
  {"70:C2:88","Intel Corporate"},
  {"DC:1B:48","Texas Instruments"},
  {"34:26:01","HUAWEI TECHNOLOGIES "},
  {"DC:8E:6D","Huawei Device Co. L"},
  {"B0:64:E0","Samsung Electronics "},
  {"54:88:D5","zte corporation"},
  {"BC:4F:2D","Apple Inc."},
  {"8C:82:83","Apple Inc."},
  {"5C:B8:B7","Apple Inc."},
  {"10:9E:6B","Apple Inc."},
  {"EC:2C:0D","Apple Inc."},
  {"D8:46:CE","Apple Inc."},
  {"04:30:FA","Cisco Systems Inc"},
  {"F4:5B:B4","Cisco Systems Inc"},
  {"20:50:0D","Espressif Inc."},
  {"D8:85:AC","Espressif Inc."},
  {"D4:E9:F4","Espressif Inc."},
  {"1C:DB:D4","Espressif Inc."},
  {"5C:CF:7F","Espressif Inc."},
  {"BC:DD:C2","Espressif Inc."},
  {"CC:50:E3","Espressif Inc."},
  {"24:62:AB","Espressif Inc."},
  {"50:02:91","Espressif Inc."},
  {"8C:AA:B5","Espressif Inc."},
  {"7C:DF:A1","Espressif Inc."},
  {"AC:67:B2","Espressif Inc."},
  {"0C:DC:7E","Espressif Inc."},
  {"A0:20:A6","Espressif Inc."},
  {"24:B2:DE","Espressif Inc."},
  {"D8:A0:1D","Espressif Inc."},
  {"E0:72:A1","Espressif Inc."},
  {"AC:A7:04","Espressif Inc."},
  {"A4:F0:0F","Espressif Inc."},
  {"EC:94:CB","Espressif Inc."},
  {"44:17:93","Espressif Inc."},
  {"68:67:25","Espressif Inc."},
  {"34:94:54","Espressif Inc."},
  {"A4:E5:7C","Espressif Inc."},
  {"68:EE:8F","Espressif Inc."},
  {"F0:24:F9","Espressif Inc."},
  {"8C:BF:EA","Espressif Inc."},
  {"F4:65:0B","Espressif Inc."},
  {"38:18:2B","Espressif Inc."},
  {"10:20:BA","Espressif Inc."},
  {"B8:F8:62","Espressif Inc."},
  {"54:43:B2","Espressif Inc."},
  {"40:22:D8","Espressif Inc."},
  {"08:3A:8D","Espressif Inc."},
  {"9C:9E:6E","Espressif Inc."},
  {"78:EE:4C","Espressif Inc."},
  {"4C:C3:82","Espressif Inc."},
  {"10:B4:1D","Espressif Inc."},
  {"D8:13:2A","Espressif Inc."},
  {"E8:FE:BE","Apple Inc."},
  {"88:17:A8","Apple Inc."},
  {"74:D5:E8","Apple Inc."},
  {"44:63:B6","Apple Inc."},
  {"68:3B:09","Apple Inc."},
  {"34:36:38","HUAWEI TECHNOLOGIES "},
  {"60:79:C9","HUAWEI TECHNOLOGIES "},
  {"38:3E:51","Espressif Inc."},
  {"78:B5:F2","HUAWEI TECHNOLOGIES "},
  {"64:C0:45","Apple Inc."},
  {"80:DA:CE","Huawei Device Co. L"},
  {"24:BA:23","Cisco Systems Inc"},
  {"D0:92:82","Apple Inc."},
  {"50:3B:70","Apple Inc."},
  {"98:C3:77","Espressif Inc."},
  {"68:47:C5","Intel Corporate"},
  {"A4:42:80","Apple Inc."},
  {"CC:39:53","IEEE Registration Au"},
  {"C4:9E:7E","Espressif Inc."},
  {"CC:7E:1F","Espressif Inc."},
  {"38:C9:B1","zte corporation"},
  {"44:DB:BE","HUAWEI TECHNOLOGIES "},
  {"84:7D:7E","Cisco Systems Inc"},
  {"9C:4D:C2","Cisco Systems Inc"},
  {"44:55:2B","Samsung Electronics "},
  {"4C:7A:88","Cisco Systems Inc"},
  {"B4:DF:43","IEEE Registration Au"},
  {"C0:61:94","Huawei Device Co. L"},
  {"AC:04:16","zte corporation"},
  {"94:2A:D6","Texas Instruments"},
  {"E0:95:B3","Texas Instruments"},
  {"9C:A1:18","Huawei Device Co. L"},
  {"24:EA:9B","HUAWEI TECHNOLOGIES "},
  {"EC:BA:34","IEEE Registration Au"},
  {"90:69:89","Samsung Electronics "},
  {"A8:FD:07","Espressif Inc."},
  {"F8:43:EE","Espressif Inc."},
  {"00:FB:4A","Espressif Inc."},
  {"CC:82:7B","IEEE Registration Au"},
  {"E8:56:7A","zte corporation"},
  {"F0:5D:88","HUAWEI TECHNOLOGIES "},
  {"4C:63:1B","HUAWEI TECHNOLOGIES "},
  {"40:2B:D6","Espressif Inc."},
  {"50:81:14","Apple Inc."},
  {"3C:2C:CD","Apple Inc."},
  {"5C:89:BC","Apple Inc."},
  {"60:CA:3A","Apple Inc."},
  {"8C:45:98","Espressif Inc."},
  {"0C:72:FB","Cisco Systems Inc"},
  {"4C:81:BE","IEEE Registration Au"},
  {"CC:F7:22","IEEE Registration Au"},
  {"48:13:18","zte corporation"},
  {"E8:ED:BD","Espressif Inc."},
  {"1C:64:65","Espressif Inc."},
  {"A4:E9:72","Espressif Inc."},
  {"34:C9:34","Espressif Inc."},
  {"4C:09:1B","Apple Inc."},
  {"40:2F:53","Apple Inc."},
  {"5C:A1:2E","Apple Inc."},
  {"D4:C9:D7","Apple Inc."},
  {"BC:2A:51","Apple Inc."},
  {"90:1C:23","Huawei Device Co. L"},
  {"30:05:C8","Huawei Device Co. L"},
  {"80:70:39","Huawei Device Co. L"},
  {"78:9F:5B","HUAWEI TECHNOLOGIES "},
  {"D8:1E:A8","HUAWEI TECHNOLOGIES "},
  {"74:3E:EA","zte corporation"},
  {"D8:60:E6","zte corporation"},
  {"DC:EA:D8","Cisco Systems Inc"},
  {"DC:AB:39","Cisco Systems Inc"},
  {"A0:7C:E4","HUAWEI TECHNOLOGIES "},
  {"4C:AF:8E","HUAWEI TECHNOLOGIES "},
  {"B0:C5:93","IEEE Registration Au"},
  {"90:97:2E","Cisco Systems Inc"},
  {"D0:DC:2C","Cisco Systems Inc"},
  {"20:15:DE","Samsung Electronics "},
  {"E8:C8:29","Intel Corporate"},
  {"CC:E9:FA","Samsung Electronics "},
  {"64:66:D8","Samsung Electronics "},
  {"08:7B:87","Cisco Systems Inc"},
  {"58:D3:12","zte corporation"},
  {"D8:09:7F","zte corporation"},
  {"20:91:DF","Apple Inc."},
  {"A8:9C:78","Apple Inc."},
  {"7C:61:30","Apple Inc."},
  {"80:B9:89","Apple Inc."},
  {"C4:52:4F","Apple Inc."},
  {"60:3E:5F","Apple Inc."},
  {"68:DA:73","IEEE Registration Au"},
  {"08:70:73","HUAWEI TECHNOLOGIES "},
  {"FC:FA:21","zte corporation"},
  {"D0:F9:28","zte corporation"},
  {"2C:99:75","Samsung Electronics "},
  {"C4:7E:E0","Cisco Systems Inc"},
  {"10:91:D1","Intel Corporate"},
  {"6C:4C:E2","Intel Corporate"},
  {"98:9F:1E","HUAWEI TECHNOLOGIES "},
  {"94:47:88","HUAWEI TECHNOLOGIES "},
  {"54:12:CB","HUAWEI TECHNOLOGIES "},
  {"40:14:82","Cisco Systems Inc"},
  {"80:07:94","Samsung Electronics "},
  {"8C:EE:FD","zte corporation"},
  {"C0:49:43","zte corporation"},
  {"24:6C:84","Cisco Systems Inc"},
  {"90:EB:50","Cisco Systems Inc"},
  {"D4:E9:5E","Texas Instruments"},
  {"84:88:E1","Apple Inc."},
  {"10:BD:3A","Apple Inc."},
  {"18:4A:53","Apple Inc."},
  {"10:9F:41","Apple Inc."},
  {"70:72:FE","Apple Inc."},
  {"2C:C2:53","Apple Inc."},
  {"84:5A:3E","Cisco Systems Inc"},
  {"B0:21:6F","HUAWEI TECHNOLOGIES "},
  {"94:DF:34","HUAWEI TECHNOLOGIES "},
  {"0C:01:4B","zte corporation"},
  {"74:D6:E5","Huawei Device Co. L"},
  {"48:91:D5","Cisco Systems Inc"},
  {"20:0B:C5","Cisco Systems Inc"},
  {"90:E9:5E","Cisco Systems Inc"},
  {"88:67:DC","HUAWEI TECHNOLOGIES "},
  {"40:41:0D","HUAWEI TECHNOLOGIES "},
  {"C0:8B:2A","Cisco Systems Inc"},
  {"88:C6:E8","HUAWEI TECHNOLOGIES "},
  {"70:7C:E3","HUAWEI TECHNOLOGIES "},
  {"3C:6F:9B","zte corporation"},
  {"FC:9C:A7","Apple Inc."},
  {"48:E1:5C","Apple Inc."},
  {"74:15:F5","Apple Inc."},
  {"28:02:2E","Apple Inc."},
  {"70:5A:6F","IEEE Registration Au"},
  {"18:26:54","Samsung Electronics "},
  {"70:46:98","HUAWEI TECHNOLOGIES "},
  {"78:08:4D","HUAWEI TECHNOLOGIES "},
  {"EC:AA:8F","HUAWEI TECHNOLOGIES "},
  {"38:39:6C","Huawei Device Co. L"},
  {"50:66:E5","Huawei Device Co. L"},
  {"DC:77:94","Huawei Device Co. L"},
  {"CC:F8:26","Samsung Electronics "},
  {"90:CE:B8","Texas Instruments"},
  {"B4:BC:7C","Texas Instruments"},
  {"F8:8A:5E","Texas Instruments"},
  {"54:51:DE","Cisco Systems Inc"},
  {"2C:18:09","Apple Inc."},
  {"FC:47:D8","Apple Inc."},
  {"CC:08:7B","HUAWEI TECHNOLOGIES "},
  {"8C:8E:0D","zte corporation"},
  {"70:AE:D5","Apple Inc."},
  {"4C:74:A7","IEEE Registration Au"},
  {"B8:D4:BC","zte corporation"},
  {"E8:AA:CB","Samsung Electronics "},
  {"9C:63:5B","zte corporation"},
  {"D0:96:86","IEEE Registration Au"},
  {"54:10:2E","HUAWEI TECHNOLOGIES "},
  {"94:D5:4D","HUAWEI TECHNOLOGIES "},
  {"F8:07:5D","Huawei Device Co. L"},
  {"24:F0:D3","Samsung Electronics "},
  {"58:20:71","Samsung Electronics "},
  {"04:33:1F","Huawei Device Co. L"},
  {"D4:BA:BA","IEEE Registration Au"},
  {"E0:C2:64","Intel Corporate"},
  {"18:D6:DD","HUAWEI TECHNOLOGIES "},
  {"FC:18:03","HUAWEI TECHNOLOGIES "},
  {"68:96:2E","HUAWEI TECHNOLOGIES "},
  {"CC:3D:D1","HUAWEI TECHNOLOGIES "},
  {"C0:51:5C","zte corporation"},
  {"BC:89:A7","Apple Inc."},
  {"E4:EC:E8","Samsung Electronics "},
  {"C8:90:8A","Samsung Electronics "},
  {"10:FC:33","Huawei Device Co. L"},
  {"94:AD:23","Apple Inc."},
  {"20:A5:CB","Apple Inc."},
  {"F4:21:CA","Apple Inc."},
  {"70:9C:45","HUAWEI TECHNOLOGIES "},
  {"FC:07:36","Huawei Device Co. L"},
  {"94:A0:7D","Huawei Device Co. L"},
  {"68:83:CB","Apple Inc."},
  {"58:2B:0A","Texas Instruments"},
  {"08:9D:F4","Intel Corporate"},
  {"DC:46:28","Intel Corporate"},
  {"0C:91:92","Intel Corporate"},
  {"48:AD:9A","Intel Corporate"},
  {"D8:E8:44","zte corporation"},
  {"E4:B5:55","Huawei Device Co. L"},
  {"40:5E:F6","Samsung Electronics "},
  {"94:52:44","Samsung Electronics "},
  {"9C:2E:7A","Samsung Electronics "},
  {"94:28:6F","zte corporation"},
  {"40:0E:F3","zte corporation"},
  {"74:3A:F4","Intel Corporate"},
  {"68:7A:64","Intel Corporate"},
  {"BC:03:58","Intel Corporate"},
  {"C0:4E:30","Espressif Inc."},
  {"B8:B4:09","Samsung Electronics "},
  {"64:D8:14","Cisco Systems Inc"},
  {"40:3B:7B","Huawei Device Co. L"},
  {"5C:E9:1E","Apple Inc."},
  {"00:17:94","Cisco Systems Inc"},
  {"40:42:44","Cisco Systems Inc"},
  {"7C:EC:B1","Apple Inc."},
  {"C0:A9:38","HUAWEI TECHNOLOGIES "},
  {"F0:D4:15","Intel Corporate"},
  {"D4:D8:53","Intel Corporate"},
  {"0C:8B:95","Espressif Inc."},
  {"9C:BF:CD","HUAWEI TECHNOLOGIES "},
  {"B8:9F:CC","HUAWEI TECHNOLOGIES "},
  {"68:5E:1C","Texas Instruments"},
  {"38:AB:41","Texas Instruments"},
  {"A0:29:42","Intel Corporate"},
  {"E0:03:6B","Samsung Electronics "},
  {"18:69:D4","Samsung Electronics "},
  {"04:63:D0","Huawei Device Co. L"},
  {"00:A5:54","Intel Corporate"},
  {"0C:86:29","IEEE Registration Au"},
  {"B0:99:D7","Samsung Electronics "},
  {"30:F7:0D","Cisco Systems Inc"},
  {"20:78:CD","Apple Inc."},
  {"30:D5:3E","Apple Inc."},
  {"F4:12:FA","Espressif Inc."},
  {"F0:B2:B9","Intel Corporate"},
  {"D0:88:0C","Apple Inc."},
  {"1C:57:DC","Apple Inc."},
  {"60:4F:5B","Huawei Device Co. L"},
  {"50:23:A2","Apple Inc."},
  {"98:69:8A","Apple Inc."},
  {"78:FB:D8","Apple Inc."},
  {"A4:C3:37","Apple Inc."},
  {"B0:F1:D8","Apple Inc."},
  {"24:81:3B","Cisco Systems Inc"},
  {"38:F7:F1","Huawei Device Co. L"},
  {"40:76:A9","Huawei Device Co. L"},
  {"F4:38:C1","Huawei Device Co. L"},
  {"28:EA:2D","Apple Inc."},
  {"D0:04:B0","Samsung Electronics "},
  {"98:B0:8B","Samsung Electronics "},
  {"9C:25:95","Samsung Electronics "},
  {"04:BD:97","Cisco Systems Inc"},
  {"94:C9:B7","IEEE Registration Au"},
  {"A0:80:69","Intel Corporate"},
  {"7C:33:F9","HUAWEI TECHNOLOGIES "},
  {"B8:E6:0C","Apple Inc."},
  {"48:35:2B","Apple Inc."},
  {"4C:E6:C0","Apple Inc."},
  {"38:88:A4","Apple Inc."},
  {"44:DA:30","Apple Inc."},
  {"70:A8:D3","Intel Corporate"},
  {"2C:33:58","Intel Corporate"},
  {"1C:86:9A","Samsung Electronics "},
  {"34:08:E1","Texas Instruments"},
  {"D4:66:24","Cisco Systems Inc"},
  {"48:61:EE","Samsung Electronics "},
  {"A8:4B:4D","Samsung Electronics "},
  {"F4:F3:09","Samsung Electronics "},
  {"3C:86:9A","HUAWEI TECHNOLOGIES "},
  {"2C:27:68","HUAWEI TECHNOLOGIES "},
  {"54:69:90","HUAWEI TECHNOLOGIES "},
  {"D8:0A:60","HUAWEI TECHNOLOGIES "},
  {"F8:95:22","HUAWEI TECHNOLOGIES "},
  {"F8:B1:32","HUAWEI TECHNOLOGIES "},
  {"28:C5:38","Apple Inc."},
  {"04:99:B9","Apple Inc."},
  {"78:02:8B","Apple Inc."},
  {"F8:4D:89","Apple Inc."},
  {"C8:CB:9E","Intel Corporate"},
  {"E4:82:10","HUAWEI TECHNOLOGIES "},
  {"F8:F7:B9","HUAWEI TECHNOLOGIES "},
  {"24:97:45","HUAWEI TECHNOLOGIES "},
  {"1C:AE:3E","IEEE Registration Au"},
  {"F8:B5:4D","Intel Corporate"},
  {"38:A8:CD","IEEE Registration Au"},
  {"90:81:75","Samsung Electronics "},
  {"30:74:67","Samsung Electronics "},
  {"F0:CD:31","Samsung Electronics "},
  {"54:52:84","Huawei Device Co. L"},
  {"64:61:40","Huawei Device Co. L"},
  {"C4:17:0E","Huawei Device Co. L"},
  {"7C:83:34","IEEE Registration Au"},
  {"00:8A:76","Apple Inc."},
  {"E0:69:BA","Cisco Systems Inc"},
  {"24:36:DA","Cisco Systems Inc"},
  {"20:37:A5","Apple Inc."},
  {"DC:B5:4F","Apple Inc."},
  {"B8:37:4A","Apple Inc."},
  {"EC:7C:2C","HUAWEI TECHNOLOGIES "},
  {"28:36:13","IEEE Registration Au"},
  {"A8:D0:81","Huawei Device Co. L"},
  {"74:0C:EE","Huawei Device Co. L"},
  {"6C:B4:FD","Huawei Device Co. L"},
  {"24:F6:03","HUAWEI TECHNOLOGIES "},
  {"08:FA:28","HUAWEI TECHNOLOGIES "},
  {"A8:89:40","Huawei Device Co. L"},
  {"FC:12:2C","HUAWEI TECHNOLOGIES "},
  {"6C:D1:E5","HUAWEI TECHNOLOGIES "},
  {"84:14:4D","Intel Corporate"},
  {"00:D7:6D","Intel Corporate"},
  {"A8:5B:36","IEEE Registration Au"},
  {"AC:0B:FB","Espressif Inc."},
  {"94:5C:9A","Apple Inc."},
  {"8C:1F:64","IEEE Registration Au"},
  {"F4:7B:09","Intel Corporate"},
  {"E8:78:29","IEEE Registration Au"},
  {"FC:8A:3D","zte corporation"},
  {"00:F3:9F","Apple Inc."},
  {"64:C3:94","HUAWEI TECHNOLOGIES "},
  {"4C:77:CB","Intel Corporate"},
  {"5C:E4:2A","Intel Corporate"},
  {"58:35:5D","Huawei Device Co. L"},
  {"AC:7E:01","Huawei Device Co. L"},
  {"18:74:E2","IEEE Registration Au"},
  {"04:B9:E3","Samsung Electronics "},
  {"E8:5C:0A","Cisco Systems Inc"},
  {"98:43:FA","Intel Corporate"},
  {"70:B9:50","Texas Instruments"},
  {"C4:5E:5C","HUAWEI TECHNOLOGIES "},
  {"20:C1:9B","Intel Corporate"},
  {"2C:6D:C1","Intel Corporate"},
  {"D0:9F:D9","IEEE Registration Au"},
  {"A0:D7:22","Samsung Electronics "},
  {"50:49:B0","Samsung Electronics "},
  {"C8:F5:D6","IEEE Registration Au"},
  {"08:A8:42","Huawei Device Co. L"},
  {"88:E0:56","HUAWEI TECHNOLOGIES "},
  {"2C:8D:B1","Intel Corporate"},
  {"58:6C:25","Intel Corporate"},
  {"30:E3:96","Huawei Device Co. L"},
  {"D0:7D:33","Huawei Device Co. L"},
  {"C0:E1:BE","HUAWEI TECHNOLOGIES "},
  {"18:BF:B3","Samsung Electronics "},
  {"A4:9B:CD","Cisco Systems Inc"},
  {"E0:92:5C","Apple Inc."},
  {"D8:A3:5C","Samsung Electronics "},
  {"C0:92:96","zte corporation"},
  {"50:E2:4E","zte corporation"},
  {"78:E3:6D","Espressif Inc."},
  {"B0:24:91","Huawei Device Co. L"},
  {"98:75:1A","Huawei Device Co. L"},
  {"B4:89:01","HUAWEI TECHNOLOGIES "},
  {"44:9B:C1","HUAWEI TECHNOLOGIES "},
  {"1C:91:80","Apple Inc."},
  {"4C:B9:10","Apple Inc."},
  {"1C:A0:EF","IEEE Registration Au"},
  {"28:AF:FD","Cisco Systems Inc"},
  {"18:2A:57","HUAWEI TECHNOLOGIES "},
  {"F8:3E:95","HUAWEI TECHNOLOGIES "},
  {"48:12:58","HUAWEI TECHNOLOGIES "},
  {"CC:32:96","Huawei Device Co. L"},
  {"60:A7:51","Huawei Device Co. L"},
  {"10:2B:41","Samsung Electronics "},
  {"7C:F8:80","Cisco Systems Inc"},
  {"98:1A:35","HUAWEI TECHNOLOGIES "},
  {"AC:5A:FC","Intel Corporate"},
  {"F0:77:C3","Intel Corporate"},
  {"4C:79:6E","Intel Corporate"},
  {"F0:9E:4A","Intel Corporate"},
  {"00:68:2B","Huawei Device Co. L"},
  {"98:AD:1D","Huawei Device Co. L"},
  {"44:6F:D8","IEEE Registration Au"},
  {"34:31:8F","Apple Inc."},
  {"C4:14:11","Apple Inc."},
  {"CC:C9:5D","Apple Inc."},
  {"C8:33:E5","HUAWEI TECHNOLOGIES "},
  {"E8:6D:E9","HUAWEI TECHNOLOGIES "},
  {"14:46:58","HUAWEI TECHNOLOGIES "},
  {"58:BE:72","HUAWEI TECHNOLOGIES "},
  {"10:8F:FE","HUAWEI TECHNOLOGIES "},
  {"D8:47:BB","Huawei Device Co. L"},
  {"44:B6:BE","Cisco Systems Inc"},
  {"8C:DE:E6","Samsung Electronics "},
  {"10:EC:81","Samsung Electronics "},
  {"C4:5D:83","Samsung Electronics "},
  {"5C:BD:9A","Huawei Device Co. L"},
  {"14:A3:B4","Huawei Device Co. L"},
  {"70:F0:96","Cisco Systems Inc"},
  {"BC:9A:53","Huawei Device Co. L"},
  {"DC:27:27","Huawei Device Co. L"},
  {"F0:42:F5","Huawei Device Co. L"},
  {"E0:2E:3F","Huawei Device Co. L"},
  {"A4:53:EE","IEEE Registration Au"},
  {"48:70:1E","Texas Instruments"},
  {"AC:33:28","Huawei Device Co. L"},
  {"8C:47:6E","IEEE Registration Au"},
  {"68:79:12","IEEE Registration Au"},
  {"A8:81:7E","Apple Inc."},
  {"F8:66:5A","Apple Inc."},
  {"60:BE:C4","Apple Inc."},
  {"F8:B1:DD","Apple Inc."},
  {"E0:C3:77","Samsung Electronics "},
  {"E0:2B:E9","Intel Corporate"},
  {"6C:E8:74","HUAWEI TECHNOLOGIES "},
  {"C4:69:F0","HUAWEI TECHNOLOGIES "},
  {"BC:99:30","HUAWEI TECHNOLOGIES "},
  {"E8:68:E7","Espressif Inc."},
  {"64:79:24","Huawei Device Co. L"},
  {"D8:CC:98","Huawei Device Co. L"},
  {"64:03:7F","Samsung Electronics "},
  {"B4:9D:02","Samsung Electronics "},
  {"80:9F:F5","Samsung Electronics "},
  {"DC:4A:9E","IEEE Registration Au"},
  {"40:14:AD","Huawei Device Co. L"},
  {"A8:74:84","zte corporation"},
  {"08:93:56","HUAWEI TECHNOLOGIES "},
  {"B4:0E:DE","Intel Corporate"},
  {"6C:14:6E","HUAWEI TECHNOLOGIES "},
  {"44:E9:68","HUAWEI TECHNOLOGIES "},
  {"FC:45:C3","Texas Instruments"},
  {"BC:97:89","Huawei Device Co. L"},
  {"68:45:71","Huawei Device Co. L"},
  {"84:93:A0","Huawei Device Co. L"},
  {"9C:8E:9C","Huawei Device Co. L"},
  {"C8:B6:D3","HUAWEI TECHNOLOGIES "},
  {"E0:4B:A6","HUAWEI TECHNOLOGIES "},
  {"78:E3:DE","Apple Inc."},
  {"D0:D2:3C","Apple Inc."},
  {"64:D2:C4","Apple Inc."},
  {"DC:52:85","Apple Inc."},
  {"E8:81:52","Apple Inc."},
  {"90:81:58","Apple Inc."},
  {"18:FD:CB","IEEE Registration Au"},
  {"B0:FE:E5","Huawei Device Co. L"},
  {"64:23:15","Huawei Device Co. L"},
  {"A4:C7:4B","Huawei Device Co. L"},
  {"08:5B:D6","Intel Corporate"},
  {"58:D0:61","HUAWEI TECHNOLOGIES "},
  {"90:CC:DF","Intel Corporate"},
  {"54:84:DC","zte corporation"},
  {"38:54:9B","zte corporation"},
  {"04:C1:D8","Huawei Device Co. L"},
  {"C8:BC:9C","Huawei Device Co. L"},
  {"8C:8D:28","Intel Corporate"},
  {"E0:D4:64","Intel Corporate"},
  {"C0:F6:C2","HUAWEI TECHNOLOGIES "},
  {"C8:84:A1","Cisco Systems Inc"},
  {"C4:D7:38","Huawei Device Co. L"},
  {"60:98:66","Texas Instruments"},
  {"F4:69:D5","IEEE Registration Au"},
  {"C8:68:DE","Huawei Device Co. L"},
  {"D0:0D:F7","Huawei Device Co. L"},
  {"48:05:E2","Huawei Device Co. L"},
  {"CC:DB:93","Cisco Systems Inc"},
  {"C8:E2:65","Intel Corporate"},
  {"98:2F:F8","Huawei Device Co. L"},
  {"40:DC:A5","Huawei Device Co. L"},
  {"30:C5:0F","HUAWEI TECHNOLOGIES "},
  {"28:68:D2","HUAWEI TECHNOLOGIES "},
  {"1C:E6:1D","Samsung Electronics "},
  {"BC:17:B8","Intel Corporate"},
  {"EC:C0:1B","HUAWEI TECHNOLOGIES "},
  {"98:44:CE","HUAWEI TECHNOLOGIES "},
  {"F0:9B:B8","HUAWEI TECHNOLOGIES "},
  {"70:18:A7","Cisco Systems Inc"},
  {"30:42:40","zte corporation"},
  {"18:3E:EF","Apple Inc."},
  {"60:7E:C9","Apple Inc."},
  {"98:2C:BC","Intel Corporate"},
  {"80:2D:BF","Cisco Systems Inc"},
  {"8C:5E:BD","Huawei Device Co. L"},
  {"2C:A0:42","Huawei Device Co. L"},
  {"C0:83:C9","Huawei Device Co. L"},
  {"E8:A1:F8","zte corporation"},
  {"14:C8:8B","Apple Inc."},
  {"EC:26:51","Apple Inc."},
  {"F8:6B:D9","Cisco Systems Inc"},
  {"C0:14:FE","Cisco Systems Inc"},
  {"7C:AD:4F","Cisco Systems Inc"},
  {"70:69:79","IEEE Registration Au"},
  {"94:25:33","HUAWEI TECHNOLOGIES "},
  {"F8:2F:65","Huawei Device Co. L"},
  {"08:31:A4","Huawei Device Co. L"},
  {"A8:E9:78","Huawei Device Co. L"},
  {"E0:62:34","Texas Instruments"},
  {"E0:D4:62","Huawei Device Co. L"},
  {"90:98:38","Huawei Device Co. L"},
  {"F8:AC:65","Intel Corporate"},
  {"6C:2F:8A","Samsung Electronics "},
  {"84:CC:A8","Espressif Inc."},
  {"AC:7A:56","Cisco Systems Inc"},
  {"88:40:33","HUAWEI TECHNOLOGIES "},
  {"54:71:DD","Huawei Device Co. L"},
  {"00:06:2A","Cisco Systems Inc"},
  {"24:B6:57","Cisco Systems Inc"},
  {"E4:E1:12","Texas Instruments"},
  {"34:14:B5","Texas Instruments"},
  {"D0:03:EB","Texas Instruments"},
  {"08:BF:A0","Samsung Electronics "},
  {"70:1F:3C","Samsung Electronics "},
  {"D4:8A:39","Samsung Electronics "},
  {"E4:F3:C4","Samsung Electronics "},
  {"9C:2F:4E","zte corporation"},
  {"D8:A8:C8","zte corporation"},
  {"18:9E:2C","Huawei Device Co. L"},
  {"64:62:66","IEEE Registration Au"},
  {"3C:7D:0A","Apple Inc."},
  {"14:77:40","Huawei Device Co. L"},
  {"B8:90:47","Apple Inc."},
  {"90:9C:4A","Apple Inc."},
  {"90:8C:43","Apple Inc."},
  {"18:D9:8F","Huawei Device Co. L"},
  {"28:11:EC","HUAWEI TECHNOLOGIES "},
  {"38:EB:47","HUAWEI TECHNOLOGIES "},
  {"10:C3:AB","HUAWEI TECHNOLOGIES "},
  {"B0:B1:94","zte corporation"},
  {"3C:57:31","Cisco Systems Inc"},
  {"9C:FC:E8","Intel Corporate"},
  {"80:7B:3E","Samsung Electronics "},
  {"F8:F1:E6","Samsung Electronics "},
  {"88:A9:B7","Apple Inc."},
  {"EC:CE:D7","Apple Inc."},
  {"AC:90:85","Apple Inc."},
  {"50:DE:19","IEEE Registration Au"},
  {"D0:05:E4","Huawei Device Co. L"},
  {"30:AA:E4","Huawei Device Co. L"},
  {"5C:E1:76","Cisco Systems Inc"},
  {"4C:E1:75","Cisco Systems Inc"},
  {"C4:B2:39","Cisco Systems Inc"},
  {"A8:2B:CD","HUAWEI TECHNOLOGIES "},
  {"48:DC:2D","HUAWEI TECHNOLOGIES "},
  {"A8:E7:7D","Texas Instruments"},
  {"28:77:F1","Apple Inc."},
  {"3C:51:0E","Cisco Systems Inc"},
  {"6C:41:0E","Cisco Systems Inc"},
  {"6C:31:0E","Cisco Systems Inc"},
  {"14:A3:2F","Huawei Device Co. L"},
  {"04:D3:B5","Huawei Device Co. L"},
  {"00:BB:1C","Huawei Device Co. L"},
  {"50:62:55","IEEE Registration Au"},
  {"88:A3:03","Samsung Electronics "},
  {"FC:DE:90","Samsung Electronics "},
  {"18:54:CF","Samsung Electronics "},
  {"F0:A3:5A","Apple Inc."},
  {"60:83:73","Apple Inc."},
  {"84:AD:8D","Apple Inc."},
  {"74:42:8B","Apple Inc."},
  {"64:2C:AC","HUAWEI TECHNOLOGIES "},
  {"E8:84:C6","HUAWEI TECHNOLOGIES "},
  {"6C:71:0D","Cisco Systems Inc"},
  {"80:32:53","Intel Corporate"},
  {"8C:DC:02","zte corporation"},
  {"24:6F:8C","Huawei Device Co. L"},
  {"1C:13:86","Huawei Device Co. L"},
  {"BC:2E:F6","Huawei Device Co. L"},
  {"44:55:C4","Huawei Device Co. L"},
  {"E0:D0:83","Samsung Electronics "},
  {"D8:0B:9A","Samsung Electronics "},
  {"28:7F:CF","Intel Corporate"},
  {"80:31:F0","Samsung Electronics "},
  {"AC:8D:34","HUAWEI TECHNOLOGIES "},
  {"40:11:75","IEEE Registration Au"},
  {"28:33:34","Huawei Device Co. L"},
  {"30:A2:C2","Huawei Device Co. L"},
  {"DC:DF:D6","zte corporation"},
  {"10:B3:D5","Cisco Systems Inc"},
  {"00:0C:86","Cisco Systems Inc"},
  {"08:31:8B","HUAWEI TECHNOLOGIES "},
  {"FC:58:9A","Cisco Systems Inc"},
  {"AC:B3:B5","HUAWEI TECHNOLOGIES "},
  {"44:67:47","HUAWEI TECHNOLOGIES "},
  {"3C:9D:56","HUAWEI TECHNOLOGIES "},
  {"70:FD:45","HUAWEI TECHNOLOGIES "},
  {"44:D5:F2","IEEE Registration Au"},
  {"0C:DD:24","Intel Corporate"},
  {"50:EB:71","Intel Corporate"},
  {"FC:A4:7A","IEEE Registration Au"},
  {"50:7A:C5","Apple Inc."},
  {"4C:6B:E8","Apple Inc."},
  {"8C:86:1E","Apple Inc."},
  {"54:2B:8D","Apple Inc."},
  {"C0:64:E4","Cisco Systems Inc"},
  {"E4:FD:A1","HUAWEI TECHNOLOGIES "},
  {"E4:19:C1","HUAWEI TECHNOLOGIES "},
  {"B4:52:A9","Texas Instruments"},
  {"5C:87:9C","Intel Corporate"},
  {"24:EE:9A","Intel Corporate"},
  {"D0:C6:5B","HUAWEI TECHNOLOGIES "},
  {"D0:C8:57","IEEE Registration Au"},
  {"94:D0:0D","HUAWEI TECHNOLOGIES "},
  {"14:A2:A0","Cisco Systems Inc"},
  {"1C:20:DB","HUAWEI TECHNOLOGIES "},
  {"8C:FD:18","HUAWEI TECHNOLOGIES "},
  {"FC:BC:D1","HUAWEI TECHNOLOGIES "},
  {"74:60:FA","HUAWEI TECHNOLOGIES "},
  {"C4:06:83","HUAWEI TECHNOLOGIES "},
  {"8C:E5:C0","Samsung Electronics "},
  {"F0:8A:76","Samsung Electronics "},
  {"EC:AA:25","Samsung Electronics "},
  {"68:7D:6B","Samsung Electronics "},
  {"48:51:69","Samsung Electronics "},
  {"60:95:CE","IEEE Registration Au"},
  {"C0:FD:84","zte corporation"},
  {"DC:8C:37","Cisco Systems Inc"},
  {"24:DA:33","HUAWEI TECHNOLOGIES "},
  {"FC:AB:90","HUAWEI TECHNOLOGIES "},
  {"1C:27:04","zte corporation"},
  {"50:78:B3","zte corporation"},
  {"E0:CC:7A","HUAWEI TECHNOLOGIES "},
  {"58:93:D8","Texas Instruments"},
  {"50:51:A9","Texas Instruments"},
  {"F4:79:60","HUAWEI TECHNOLOGIES "},
  {"48:89:E7","Intel Corporate"},
  {"00:FD:22","Cisco Systems Inc"},
  {"44:18:FD","Apple Inc."},
  {"00:5B:94","Apple Inc."},
  {"E0:89:7E","Apple Inc."},
  {"64:4C:36","Intel Corporate"},
  {"E4:4C:C7","IEEE Registration Au"},
  {"D4:E8:80","Cisco Systems Inc"},
  {"3C:20:F6","Samsung Electronics "},
  {"7C:38:AD","Samsung Electronics "},
  {"2C:01:B5","Cisco Systems Inc"},
  {"A8:34:6A","Samsung Electronics "},
  {"3C:F0:11","Intel Corporate"},
  {"50:F7:22","Cisco Systems Inc"},
  {"84:1C:70","zte corporation"},
  {"D4:25:CC","IEEE Registration Au"},
  {"D4:C9:3C","Cisco Systems Inc"},
  {"CC:D3:9D","IEEE Registration Au"},
  {"00:16:9D","Cisco Systems Inc"},
  {"90:E2:02","Texas Instruments"},
  {"FC:77:74","Intel Corporate"},
  {"70:0B:4F","Cisco Systems Inc"},
  {"44:55:B1","HUAWEI TECHNOLOGIES "},
  {"98:F9:C7","IEEE Registration Au"},
  {"38:F9:D3","Apple Inc."},
  {"FC:18:3C","Apple Inc."},
  {"64:C7:53","Apple Inc."},
  {"F4:7D:EF","Samsung Electronics "},
  {"7C:8B:B5","Samsung Electronics "},
  {"D8:A9:8B","Texas Instruments"},
  {"70:19:2F","HUAWEI TECHNOLOGIES "},
  {"A8:3F:A1","IEEE Registration Au"},
  {"F4:DB:E6","Cisco Systems Inc"},
  {"90:E1:7B","Apple Inc."},
  {"D8:1C:79","Apple Inc."},
  {"58:E6:BA","Apple Inc."},
  {"04:EB:40","Cisco Systems Inc"},
  {"00:A5:BF","Cisco Systems Inc"},
  {"C4:4F:33","Espressif Inc."},
  {"30:09:F9","IEEE Registration Au"},
  {"DC:16:B2","HUAWEI TECHNOLOGIES "},
  {"24:FB:65","HUAWEI TECHNOLOGIES "},
  {"0C:B5:27","HUAWEI TECHNOLOGIES "},
  {"20:E8:82","zte corporation"},
  {"00:B5:D0","Samsung Electronics "},
  {"14:96:E5","Samsung Electronics "},
  {"D0:7F:A0","Samsung Electronics "},
  {"00:B6:70","Cisco Systems Inc"},
  {"00:BB:60","Intel Corporate"},
  {"0C:1C:57","Texas Instruments"},
  {"80:6F:B0","Texas Instruments"},
  {"34:79:16","HUAWEI TECHNOLOGIES "},
  {"D0:16:B4","HUAWEI TECHNOLOGIES "},
  {"D0:EF:C1","HUAWEI TECHNOLOGIES "},
  {"48:57:02","HUAWEI TECHNOLOGIES "},
  {"34:E1:2D","Intel Corporate"},
  {"2C:97:B1","HUAWEI TECHNOLOGIES "},
  {"00:BC:60","Cisco Systems Inc"},
  {"9C:71:3A","HUAWEI TECHNOLOGIES "},
  {"50:61:BF","Cisco Systems Inc"},
  {"70:0F:6A","Cisco Systems Inc"},
  {"10:8E:E0","Samsung Electronics "},
  {"FC:A6:21","Samsung Electronics "},
  {"3C:6A:A7","Intel Corporate"},
  {"8C:1C:DA","IEEE Registration Au"},
  {"F8:C3:9E","HUAWEI TECHNOLOGIES "},
  {"88:3F:4A","Texas Instruments"},
  {"08:F6:9C","Apple Inc."},
  {"20:16:B9","Intel Corporate"},
  {"50:A6:7F","Apple Inc."},
  {"60:DE:F3","HUAWEI TECHNOLOGIES "},
  {"14:09:DC","HUAWEI TECHNOLOGIES "},
  {"38:BA:F8","Intel Corporate"},
  {"14:20:5E","Apple Inc."},
  {"B8:41:A4","Apple Inc."},
  {"9C:E6:5E","Apple Inc."},
  {"C4:98:80","Apple Inc."},
  {"E0:33:8E","Apple Inc."},
  {"D4:61:DA","Apple Inc."},
  {"F0:18:98","Apple Inc."},
  {"88:19:08","Apple Inc."},
  {"5C:09:47","Apple Inc."},
  {"64:1C:AE","Samsung Electronics "},
  {"34:03:DE","Texas Instruments"},
  {"44:FF:BA","zte corporation"},
  {"94:B8:6D","Intel Corporate"},
  {"88:A9:A7","IEEE Registration Au"},
  {"EC:89:14","HUAWEI TECHNOLOGIES "},
  {"B8:94:36","HUAWEI TECHNOLOGIES "},
  {"F4:C2:48","Samsung Electronics "},
  {"F4:71:90","Samsung Electronics "},
  {"28:02:D8","Samsung Electronics "},
  {"DC:E5:33","IEEE Registration Au"},
  {"7C:39:53","zte corporation"},
  {"38:E1:AA","zte corporation"},
  {"48:C7:96","Samsung Electronics "},
  {"C4:64:E3","Texas Instruments"},
  {"64:1C:B0","Samsung Electronics "},
  {"C4:FF:BC","IEEE Registration Au"},
  {"80:41:26","HUAWEI TECHNOLOGIES "},
  {"AC:F9:70","HUAWEI TECHNOLOGIES "},
  {"58:D7:59","HUAWEI TECHNOLOGIES "},
  {"D4:90:9C","Apple Inc."},
  {"E4:E0:A6","Apple Inc."},
  {"54:B8:02","Samsung Electronics "},
  {"B4:DE:DF","zte corporation"},
  {"34:41:5D","Intel Corporate"},
  {"10:CE:A9","Texas Instruments"},
  {"6C:DD:30","Cisco Systems Inc"},
  {"94:88:54","Texas Instruments"},
  {"70:E5:6E","Texas Instruments"},
  {"54:7D:CD","Texas Instruments"},
  {"80:00:0B","Intel Corporate"},
  {"F8:B7:E2","Cisco Systems Inc"},
  {"00:81:F9","Texas Instruments"},
  {"80:B0:3D","Apple Inc."},
  {"E4:9A:DC","Apple Inc."},
  {"AC:E4:B5","Apple Inc."},
  {"D0:D2:B0","Apple Inc."},
  {"B0:C1:9E","zte corporation"},
  {"0C:37:47","zte corporation"},
  {"70:70:8B","Cisco Systems Inc"},
  {"18:13:2D","zte corporation"},
  {"44:EA:D8","Texas Instruments"},
  {"44:8F:17","Samsung Electronics "},
  {"74:D2:1D","HUAWEI TECHNOLOGIES "},
  {"38:90:A5","Cisco Systems Inc"},
  {"18:9B:A5","IEEE Registration Au"},
  {"CC:98:91","Cisco Systems Inc"},
  {"6C:96:CF","Apple Inc."},
  {"78:88:6D","Apple Inc."},
  {"74:E5:F9","Intel Corporate"},
  {"40:CE:24","Cisco Systems Inc"},
  {"40:01:7A","Cisco Systems Inc"},
  {"20:EE:28","Apple Inc."},
  {"B4:F6:1C","Apple Inc."},
  {"08:F4:AB","Apple Inc."},
  {"8C:85:90","Apple Inc."},
  {"A0:88:69","Intel Corporate"},
  {"60:2E:20","HUAWEI TECHNOLOGIES "},
  {"E4:72:E2","HUAWEI TECHNOLOGIES "},
  {"94:E3:6D","Texas Instruments"},
  {"F0:F8:F2","Texas Instruments"},
  {"34:15:13","Texas Instruments"},
  {"60:F6:77","Intel Corporate"},
  {"C4:44:A0","Cisco Systems Inc"},
  {"04:4F:4C","HUAWEI TECHNOLOGIES "},
  {"1C:15:1F","HUAWEI TECHNOLOGIES "},
  {"DC:44:B6","Samsung Electronics "},
  {"10:07:B6","Samsung Electronics "},
  {"34:2D:0D","Samsung Electronics "},
  {"48:59:A4","zte corporation"},
  {"54:BD:79","Samsung Electronics "},
  {"A0:C5:F2","IEEE Registration Au"},
  {"8C:14:7D","IEEE Registration Au"},
  {"A0:AF:BD","Intel Corporate"},
  {"A0:23:9F","Cisco Systems Inc"},
  {"70:F3:5A","Cisco Systems Inc"},
  {"F0:23:B9","IEEE Registration Au"},
  {"00:9A:D2","Cisco Systems Inc"},
  {"94:7B:E7","Samsung Electronics "},
  {"50:92:B9","Samsung Electronics "},
  {"DC:74:A8","Samsung Electronics "},
  {"90:70:65","Texas Instruments"},
  {"C4:AE:12","Samsung Electronics "},
  {"EC:8A:4C","zte corporation"},
  {"2C:AB:EB","Cisco Systems Inc"},
  {"28:FF:3E","zte corporation"},
  {"D4:AE:05","Samsung Electronics "},
  {"F0:EE:10","Samsung Electronics "},
  {"2C:33:11","Cisco Systems Inc"},
  {"50:82:D5","Apple Inc."},
  {"98:9E:63","Apple Inc."},
  {"88:6B:6E","Apple Inc."},
  {"D4:DC:CD","Apple Inc."},
  {"48:4B:AA","Apple Inc."},
  {"DC:A9:04","Apple Inc."},
  {"6C:AB:31","Apple Inc."},
  {"4C:74:BF","Apple Inc."},
  {"F8:59:71","Intel Corporate"},
  {"F4:E4:AD","zte corporation"},
  {"10:05:CA","Cisco Systems Inc"},
  {"2C:55:D3","HUAWEI TECHNOLOGIES "},
  {"DC:C6:4B","HUAWEI TECHNOLOGIES "},
  {"04:33:89","HUAWEI TECHNOLOGIES "},
  {"44:03:2C","Intel Corporate"},
  {"08:CC:A7","Cisco Systems Inc"},
  {"08:96:AD","Cisco Systems Inc"},
  {"28:52:61","Cisco Systems Inc"},
  {"28:6F:7F","Cisco Systems Inc"},
  {"F0:C8:50","HUAWEI TECHNOLOGIES "},
  {"68:9F:F0","zte corporation"},
  {"C8:14:51","HUAWEI TECHNOLOGIES "},
  {"2C:D0:2D","Cisco Systems Inc"},
  {"18:65:90","Apple Inc."},
  {"F8:62:14","Apple Inc."},
  {"78:4F:43","Apple Inc."},
  {"40:4D:7F","Apple Inc."},
  {"64:B0:A6","Apple Inc."},
  {"7C:04:D0","Apple Inc."},
  {"84:FC:AC","Apple Inc."},
  {"DC:0C:5C","Apple Inc."},
  {"64:13:6C","zte corporation"},
  {"70:70:0D","Apple Inc."},
  {"C8:0C:C8","HUAWEI TECHNOLOGIES "},
  {"04:25:C5","HUAWEI TECHNOLOGIES "},
  {"3C:FA:43","HUAWEI TECHNOLOGIES "},
  {"14:5F:94","HUAWEI TECHNOLOGIES "},
  {"24:4E:7B","IEEE Registration Au"},
  {"28:34:A2","Cisco Systems Inc"},
  {"00:6B:F1","Cisco Systems Inc"},
  {"34:F3:9A","Intel Corporate"},
  {"60:9A:C1","Apple Inc."},
  {"74:8D:08","Apple Inc."},
  {"9C:8B:A0","Apple Inc."},
  {"CC:08:8D","Apple Inc."},
  {"AC:64:DD","IEEE Registration Au"},
  {"20:DB:AB","Samsung Electronics "},
  {"38:3A:21","IEEE Registration Au"},
  {"F8:1D:78","IEEE Registration Au"},
  {"F0:98:38","HUAWEI TECHNOLOGIES "},
  {"C8:7E:75","Samsung Electronics "},
  {"00:26:5F","Samsung Electronics "},
  {"00:23:3A","Samsung Electronics "},
  {"00:07:AB","Samsung Electronics "},
  {"E8:E5:D6","Samsung Electronics "},
  {"10:DD:B1","Apple Inc."},
  {"38:2D:D1","Samsung Electronics "},
  {"D0:66:7B","Samsung Electronics "},
  {"E8:03:9A","Samsung Electronics "},
  {"30:CD:A7","Samsung Electronics "},
  {"3C:8B:FE","Samsung Electronics "},
  {"D4:E8:B2","Samsung Electronics "},
  {"00:23:39","Samsung Electronics "},
  {"50:01:BB","Samsung Electronics "},
  {"00:16:6C","Samsung Electronics "},
  {"00:15:99","Samsung Electronics "},
  {"00:12:FB","Samsung Electronics "},
  {"00:12:47","Samsung Electronics "},
  {"00:15:B9","Samsung Electronics "},
  {"00:24:91","Samsung Electronics "},
  {"00:1B:2A","Cisco Systems Inc"},
  {"F0:43:47","HUAWEI TECHNOLOGIES "},
  {"9C:B2:B2","HUAWEI TECHNOLOGIES "},
  {"A8:C8:3A","HUAWEI TECHNOLOGIES "},
  {"E4:92:FB","Samsung Electronics "},
  {"6C:B7:F4","Samsung Electronics "},
  {"18:1E:B0","Samsung Electronics "},
  {"68:48:98","Samsung Electronics "},
  {"14:89:FD","Samsung Electronics "},
  {"BC:85:1F","Samsung Electronics "},
  {"B8:5E:7B","Samsung Electronics "},
  {"2C:44:01","Samsung Electronics "},
  {"B8:D9:CE","Samsung Electronics "},
  {"1C:66:AA","Samsung Electronics "},
  {"5C:3C:27","Samsung Electronics "},
  {"BC:72:B1","Samsung Electronics "},
  {"78:F7:BE","Samsung Electronics "},
  {"60:64:05","Texas Instruments"},
  {"00:56:2B","Cisco Systems Inc"},
  {"88:83:22","Samsung Electronics "},
  {"E8:93:09","Samsung Electronics "},
  {"94:D4:69","Cisco Systems Inc"},
  {"B0:C5:CA","IEEE Registration Au"},
  {"74:19:F8","IEEE Registration Au"},
  {"00:1B:C5","IEEE Registration Au"},
  {"78:C3:E9","Samsung Electronics "},
  {"8C:1A:BF","Samsung Electronics "},
  {"30:CB:F8","Samsung Electronics "},
  {"A0:CB:FD","Samsung Electronics "},
  {"E4:5D:75","Samsung Electronics "},
  {"C0:1A:DA","Apple Inc."},
  {"90:C6:82","IEEE Registration Au"},
  {"58:FC:DB","IEEE Registration Au"},
  {"48:3C:0C","HUAWEI TECHNOLOGIES "},
  {"D0:D9:4F","IEEE Registration Au"},
  {"50:65:83","Texas Instruments"},
  {"B0:91:22","Texas Instruments"},
  {"98:39:8E","Samsung Electronics "},
  {"D0:FC:CC","Samsung Electronics "},
  {"20:F1:7C","HUAWEI TECHNOLOGIES "},
  {"34:6A:C2","HUAWEI TECHNOLOGIES "},
  {"0C:51:01","Apple Inc."},
  {"2C:F0:A2","Apple Inc."},
  {"68:FB:7E","Apple Inc."},
  {"84:A1:34","Apple Inc."},
  {"68:91:D0","IEEE Registration Au"},
  {"90:C7:D8","zte corporation"},
  {"00:3A:7D","Cisco Systems Inc"},
  {"FC:0F:4B","Texas Instruments"},
  {"84:AD:58","HUAWEI TECHNOLOGIES "},
  {"58:60:5F","HUAWEI TECHNOLOGIES "},
  {"98:6D:35","IEEE Registration Au"},
  {"10:D0:AB","zte corporation"},
  {"20:2D:07","Samsung Electronics "},
  {"B4:4B:D2","Apple Inc."},
  {"DC:41:5F","Apple Inc."},
  {"64:12:25","Cisco Systems Inc"},
  {"00:C8:8B","Cisco Systems Inc"},
  {"E8:B2:AC","Apple Inc."},
  {"E4:9A:79","Apple Inc."},
  {"F4:5C:89","Apple Inc."},
  {"20:76:8F","Apple Inc."},
  {"08:37:3D","Samsung Electronics "},
  {"C4:88:E5","Samsung Electronics "},
  {"0C:75:BD","Cisco Systems Inc"},
  {"50:56:BF","Samsung Electronics "},
  {"90:F1:AA","Samsung Electronics "},
  {"10:77:B1","Samsung Electronics "},
  {"FC:C7:34","Samsung Electronics "},
  {"84:25:DB","Samsung Electronics "},
  {"B0:EC:71","Samsung Electronics "},
  {"E4:58:B8","Samsung Electronics "},
  {"08:8C:2C","Samsung Electronics "},
  {"A4:9A:58","Samsung Electronics "},
  {"08:EE:8B","Samsung Electronics "},
  {"64:B8:53","Samsung Electronics "},
  {"38:94:96","Samsung Electronics "},
  {"74:45:8A","Samsung Electronics "},
  {"C4:47:3F","HUAWEI TECHNOLOGIES "},
  {"74:DA:EA","Texas Instruments"},
  {"00:F2:8B","Cisco Systems Inc"},
  {"34:13:E8","Intel Corporate"},
  {"34:E6:AD","Intel Corporate"},
  {"08:11:96","Intel Corporate"},
  {"18:3D:A2","Intel Corporate"},
  {"80:9B:20","Intel Corporate"},
  {"B4:B6:76","Intel Corporate"},
  {"3C:A9:F4","Intel Corporate"},
  {"9C:4E:36","Intel Corporate"},
  {"B8:8A:60","Intel Corporate"},
  {"78:FF:57","Intel Corporate"},
  {"00:27:10","Intel Corporate"},
  {"00:1B:21","Intel Corporate"},
  {"18:FF:0F","Intel Corporate"},
  {"AC:2B:6E","Intel Corporate"},
  {"00:0A:8A","Cisco Systems Inc"},
  {"00:23:14","Intel Corporate"},
  {"34:02:86","Intel Corporate"},
  {"00:1C:BF","Intel Corporate"},
  {"34:DE:1A","Intel Corporate"},
  {"E8:B1:FC","Intel Corporate"},
  {"CC:3D:82","Intel Corporate"},
  {"D0:22:12","IEEE Registration Au"},
  {"10:07:23","IEEE Registration Au"},
  {"A4:4F:29","IEEE Registration Au"},
  {"74:F8:DB","IEEE Registration Au"},
  {"A4:3B:FA","IEEE Registration Au"},
  {"00:1F:3C","Intel Corporate"},
  {"00:23:15","Intel Corporate"},
  {"00:16:6F","Intel Corporate"},
  {"00:19:D1","Intel Corporate"},
  {"00:19:D2","Intel Corporate"},
  {"D8:54:3A","Texas Instruments"},
  {"64:9C:8E","Texas Instruments"},
  {"10:2E:AF","Texas Instruments"},
  {"7C:8E:E4","Texas Instruments"},
  {"B4:EE:D4","Texas Instruments"},
  {"C4:ED:BA","Texas Instruments"},
  {"90:59:AF","Texas Instruments"},
  {"BC:6A:29","Texas Instruments"},
  {"84:7E:40","Texas Instruments"},
  {"C8:3E:99","Texas Instruments"},
  {"40:98:4E","Texas Instruments"},
  {"00:17:EB","Texas Instruments"},
  {"00:17:E6","Texas Instruments"},
  {"00:18:32","Texas Instruments"},
  {"3C:2D:B7","Texas Instruments"},
  {"D0:37:61","Texas Instruments"},
  {"24:00:BA","HUAWEI TECHNOLOGIES "},
  {"24:DF:6A","HUAWEI TECHNOLOGIES "},
  {"40:D8:55","IEEE Registration Au"},
  {"18:AF:61","Apple Inc."},
  {"5C:F9:38","Apple Inc."},
  {"34:AB:37","Apple Inc."},
  {"38:CA:DA","Apple Inc."},
  {"78:0C:B8","Intel Corporate"},
  {"18:5E:0F","Intel Corporate"},
  {"E8:4D:D0","HUAWEI TECHNOLOGIES "},
  {"0C:45:BA","HUAWEI TECHNOLOGIES "},
  {"44:82:E5","HUAWEI TECHNOLOGIES "},
  {"CC:44:63","Apple Inc."},
  {"6C:72:E7","Apple Inc."},
  {"74:1B:B2","Apple Inc."},
  {"7C:7D:3D","HUAWEI TECHNOLOGIES "},
  {"B0:5B:67","HUAWEI TECHNOLOGIES "},
  {"CC:A2:23","HUAWEI TECHNOLOGIES "},
  {"78:6A:89","HUAWEI TECHNOLOGIES "},
  {"14:B9:68","HUAWEI TECHNOLOGIES "},
  {"38:46:08","zte corporation"},
  {"4C:AC:0A","zte corporation"},
  {"B4:B3:62","zte corporation"},
  {"B0:75:D5","zte corporation"},
  {"D0:15:4A","zte corporation"},
  {"00:26:ED","zte corporation"},
  {"00:22:93","zte corporation"},
  {"70:A8:E3","HUAWEI TECHNOLOGIES "},
  {"F8:E8:11","HUAWEI TECHNOLOGIES "},
  {"20:0B:C7","HUAWEI TECHNOLOGIES "},
  {"F8:4A:BF","HUAWEI TECHNOLOGIES "},
  {"78:D7:52","HUAWEI TECHNOLOGIES "},
  {"10:47:80","HUAWEI TECHNOLOGIES "},
  {"94:77:2B","HUAWEI TECHNOLOGIES "},
  {"D4:40:F0","HUAWEI TECHNOLOGIES "},
  {"04:02:1F","HUAWEI TECHNOLOGIES "},
  {"50:A7:2B","HUAWEI TECHNOLOGIES "},
  {"0C:D6:BD","HUAWEI TECHNOLOGIES "},
  {"00:F8:1C","HUAWEI TECHNOLOGIES "},
  {"40:4D:8E","HUAWEI TECHNOLOGIES "},
  {"4C:54:99","HUAWEI TECHNOLOGIES "},
  {"08:7A:4C","HUAWEI TECHNOLOGIES "},
  {"AC:E2:15","HUAWEI TECHNOLOGIES "},
  {"34:6B:D3","HUAWEI TECHNOLOGIES "},
  {"70:72:3C","HUAWEI TECHNOLOGIES "},
  {"AC:E8:7B","HUAWEI TECHNOLOGIES "},
  {"F8:3D:FF","HUAWEI TECHNOLOGIES "},
  {"28:5F:DB","HUAWEI TECHNOLOGIES "},
  {"5C:F9:6A","HUAWEI TECHNOLOGIES "},
  {"F4:9F:F3","HUAWEI TECHNOLOGIES "},
  {"24:09:95","HUAWEI TECHNOLOGIES "},
  {"84:DB:AC","HUAWEI TECHNOLOGIES "},
  {"54:89:98","HUAWEI TECHNOLOGIES "},
  {"30:D1:7E","HUAWEI TECHNOLOGIES "},
  {"00:90:F2","Cisco Systems Inc"},
  {"74:D6:EA","Texas Instruments"},
  {"20:91:48","Texas Instruments"},
  {"60:73:5C","Cisco Systems Inc"},
  {"34:A8:4E","Cisco Systems Inc"},
  {"54:78:1A","Cisco Systems Inc"},
  {"E0:2F:6D","Cisco Systems Inc"},
  {"94:04:9C","HUAWEI TECHNOLOGIES "},
  {"68:8F:84","HUAWEI TECHNOLOGIES "},
  {"00:60:5C","Cisco Systems Inc"},
  {"00:06:C1","Cisco Systems Inc"},
  {"00:E0:14","Cisco Systems Inc"},
  {"00:50:F0","Cisco Systems Inc"},
  {"00:50:14","Cisco Systems Inc"},
  {"00:50:BD","Cisco Systems Inc"},
  {"00:90:6F","Cisco Systems Inc"},
  {"54:4A:16","Texas Instruments"},
  {"58:97:1E","Cisco Systems Inc"},
  {"B4:E9:B0","Cisco Systems Inc"},
  {"00:08:32","Cisco Systems Inc"},
  {"70:10:5C","Cisco Systems Inc"},
  {"10:F3:11","Cisco Systems Inc"},
  {"B8:38:61","Cisco Systems Inc"},
  {"58:0A:20","Cisco Systems Inc"},
  {"2C:3E:CF","Cisco Systems Inc"},
  {"50:87:89","Cisco Systems Inc"},
  {"38:1C:1A","Cisco Systems Inc"},
  {"BC:67:1C","Cisco Systems Inc"},
  {"34:62:88","Cisco Systems Inc"},
  {"CC:D8:C1","Cisco Systems Inc"},
  {"7C:0E:CE","Cisco Systems Inc"},
  {"A0:EC:F9","Cisco Systems Inc"},
  {"5C:A4:8A","Cisco Systems Inc"},
  {"1C:1D:86","Cisco Systems Inc"},
  {"50:17:FF","Cisco Systems Inc"},
  {"18:9C:5D","Cisco Systems Inc"},
  {"DC:A5:F4","Cisco Systems Inc"},
  {"54:7C:69","Cisco Systems Inc"},
  {"9C:57:AD","Cisco Systems Inc"},
  {"00:40:96","Cisco Systems Inc"},
  {"74:A2:E6","Cisco Systems Inc"},
  {"BC:F1:F2","Cisco Systems Inc"},
  {"C8:00:84","Cisco Systems Inc"},
  {"40:A6:E8","Cisco Systems Inc"},
  {"E8:65:49","Cisco Systems Inc"},
  {"B0:7D:47","Cisco Systems Inc"},
  {"38:ED:18","Cisco Systems Inc"},
  {"38:20:56","Cisco Systems Inc"},
  {"DC:CE:C1","Cisco Systems Inc"},
  {"60:FE:C5","Apple Inc."},
  {"E4:25:E7","Apple Inc."},
  {"BC:92:6B","Apple Inc."},
  {"10:1C:0C","Apple Inc."},
  {"08:00:07","Apple Inc."},
  {"40:D3:2D","Apple Inc."},
  {"C4:2C:03","Apple Inc."},
  {"90:27:E4","Apple Inc."},
  {"10:9A:DD","Apple Inc."},
  {"00:16:CB","Apple Inc."},
  {"00:17:F2","Apple Inc."},
  {"00:1F:5B","Apple Inc."},
  {"00:24:36","Apple Inc."},
  {"00:25:4B","Apple Inc."},
  {"7C:6D:62","Apple Inc."},
  {"6C:3E:6D","Apple Inc."},
  {"BC:67:78","Apple Inc."},
  {"20:C9:D0","Apple Inc."},
  {"68:96:7B","Apple Inc."},
  {"84:FC:FE","Apple Inc."},
  {"E4:8B:7F","Apple Inc."},
  {"58:1F:AA","Apple Inc."},
  {"88:C6:63","Apple Inc."},
  {"A4:67:06","Apple Inc."},
  {"8C:58:77","Apple Inc."},
  {"28:37:37","Apple Inc."},
  {"50:EA:D6","Apple Inc."},
  {"B8:17:C2","Apple Inc."},
  {"7C:11:BE","Apple Inc."},
  {"BC:3B:AF","Apple Inc."},
  {"3C:E0:72","Apple Inc."},
  {"38:48:4C","Apple Inc."},
  {"D8:D1:CB","Apple Inc."},
  {"A8:FA:D8","Apple Inc."},
  {"00:88:65","Apple Inc."},
  {"E0:F5:C6","Apple Inc."},
  {"A0:ED:CD","Apple Inc."},
  {"18:9E:FC","Apple Inc."},
  {"80:49:71","Apple Inc."},
  {"98:D6:BB","Apple Inc."},
  {"7C:F0:5F","Apple Inc."},
  {"5C:97:F3","Apple Inc."},
  {"D4:F4:6F","Apple Inc."},
  {"48:43:7C","Apple Inc."},
  {"34:A3:95","Apple Inc."},
  {"78:7E:61","Apple Inc."},
  {"C0:F2:FB","Apple Inc."},
  {"24:E3:14","Apple Inc."},
  {"80:E6:50","Apple Inc."},
  {"90:FD:61","Apple Inc."},
  {"2C:F0:EE","Apple Inc."},
  {"3C:15:C2","Apple Inc."},
  {"6C:70:9F","Apple Inc."},
  {"64:76:BA","Apple Inc."},
  {"34:E2:FD","Apple Inc."},
  {"04:48:9A","Apple Inc."},
  {"08:70:45","Apple Inc."},
  {"A8:88:08","Apple Inc."},
  {"A4:C3:61","Apple Inc."},
  {"B0:9F:BA","Apple Inc."},
  {"8C:29:37","Apple Inc."},
  {"AC:CF:5C","Apple Inc."},
  {"80:00:6E","Apple Inc."},
  {"84:8E:0C","Apple Inc."},
  {"F0:99:BF","Apple Inc."},
  {"94:E9:6A","Apple Inc."},
  {"AC:29:3A","Apple Inc."},
  {"9C:FC:01","Apple Inc."},
  {"60:F8:1D","Apple Inc."},
  {"5C:F5:DA","Apple Inc."},
  {"18:EE:69","Apple Inc."},
  {"64:9A:BE","Apple Inc."},
  {"9C:35:EB","Apple Inc."},
  {"50:7A:55","Apple Inc."},
  {"0C:4D:E9","Apple Inc."},
  {"F0:F6:1C","Apple Inc."},
  {"38:C9:86","Apple Inc."},
  {"D0:33:11","Apple Inc."},
  {"E0:36:76","HUAWEI TECHNOLOGIES "},
  {"EC:38:8F","HUAWEI TECHNOLOGIES "},
  {"D0:3E:5C","HUAWEI TECHNOLOGIES "},
  {"54:BE:53","zte corporation"},
  {"A4:DC:BE","HUAWEI TECHNOLOGIES "},
  {"D4:94:E8","HUAWEI TECHNOLOGIES "},
  {"38:D4:0B","Samsung Electronics "},
  {"20:9B:CD","Apple Inc."},
  {"E8:3A:12","Samsung Electronics "},
  {"80:65:6D","Samsung Electronics "},
  {"FC:F1:36","Samsung Electronics "},
  {"18:89:5B","Samsung Electronics "},
  {"7C:F9:0E","Samsung Electronics "},
  {"F8:BF:09","HUAWEI TECHNOLOGIES "},
  {"5C:B4:3E","HUAWEI TECHNOLOGIES "},
  {"50:F0:D3","Samsung Electronics "},
  {"78:BD:BC","Samsung Electronics "},
  {"94:A7:B7","zte corporation"},
  {"18:44:E6","zte corporation"},
  {"84:11:9E","Samsung Electronics "},
  {"8C:8B:83","Texas Instruments"},
  {"24:9E:AB","HUAWEI TECHNOLOGIES "},
  {"6C:A7:5F","zte corporation"},
  {"8C:79:67","zte corporation"},
  {"24:4B:81","Samsung Electronics "},
  {"D8:55:A3","zte corporation"},
  {"38:D8:2F","zte corporation"},
  {"24:4B:03","Samsung Electronics "},
  {"60:AF:6D","Samsung Electronics "},
  {"B8:5A:73","Samsung Electronics "},
  {"98:1D:FA","Samsung Electronics "},
  {"C4:42:02","Samsung Electronics "},
  {"10:30:47","Samsung Electronics "},
  {"5C:2E:59","Samsung Electronics "},
  {"F8:84:F2","Samsung Electronics "},
  {"E0:CB:EE","Samsung Electronics "},
  {"2C:95:7F","zte corporation"},
  {"F8:DF:A8","zte corporation"},
  {"34:E0:CF","zte corporation"},
  {"58:BF:EA","Cisco Systems Inc"},
  {"2C:54:2D","Cisco Systems Inc"},
  {"A4:18:75","Cisco Systems Inc"},
  {"F4:EA:67","Cisco Systems Inc"},
  {"00:2A:6A","Cisco Systems Inc"},
  {"00:08:31","Cisco Systems Inc"},
  {"00:08:2F","Cisco Systems Inc"},
  {"70:81:05","Cisco Systems Inc"},
  {"E8:40:40","Cisco Systems Inc"},
  {"C8:9C:1D","Cisco Systems Inc"},
  {"10:8C:CF","Cisco Systems Inc"},
  {"08:17:35","Cisco Systems Inc"},
  {"B4:A4:E3","Cisco Systems Inc"},
  {"D0:57:4C","Cisco Systems Inc"},
  {"AC:A0:16","Cisco Systems Inc"},
  {"08:1F:F3","Cisco Systems Inc"},
  {"30:37:A6","Cisco Systems Inc"},
  {"68:EF:BD","Cisco Systems Inc"},
  {"00:3A:9B","Cisco Systems Inc"},
  {"00:27:0D","Cisco Systems Inc"},
  {"00:26:0A","Cisco Systems Inc"},
  {"00:25:46","Cisco Systems Inc"},
  {"00:25:45","Cisco Systems Inc"},
  {"00:24:97","Cisco Systems Inc"},
  {"00:23:5D","Cisco Systems Inc"},
  {"00:23:04","Cisco Systems Inc"},
  {"00:22:BE","Cisco Systems Inc"},
  {"00:22:90","Cisco Systems Inc"},
  {"00:22:0C","Cisco Systems Inc"},
  {"00:1F:27","Cisco Systems Inc"},
  {"00:1F:26","Cisco Systems Inc"},
  {"00:1E:49","Cisco Systems Inc"},
  {"00:1D:E6","Cisco Systems Inc"},
  {"00:1C:B1","Cisco Systems Inc"},
  {"00:19:E8","Cisco Systems Inc"},
  {"00:19:AA","Cisco Systems Inc"},
  {"00:19:30","Cisco Systems Inc"},
  {"00:18:BA","Cisco Systems Inc"},
  {"00:16:C8","Cisco Systems Inc"},
  {"00:15:2B","Cisco Systems Inc"},
  {"00:15:2C","Cisco Systems Inc"},
  {"00:14:69","Cisco Systems Inc"},
  {"00:13:5F","Cisco Systems Inc"},
  {"00:13:1A","Cisco Systems Inc"},
  {"00:0F:34","Cisco Systems Inc"},
  {"00:0E:D7","Cisco Systems Inc"},
  {"00:0D:66","Cisco Systems Inc"},
  {"00:0D:BD","Cisco Systems Inc"},
  {"00:0C:85","Cisco Systems Inc"},
  {"00:0C:30","Cisco Systems Inc"},
  {"00:0B:5F","Cisco Systems Inc"},
  {"00:0B:60","Cisco Systems Inc"},
  {"00:0A:B7","Cisco Systems Inc"},
  {"00:0A:8B","Cisco Systems Inc"},
  {"00:09:B6","Cisco Systems Inc"},
  {"00:09:44","Cisco Systems Inc"},
  {"00:08:C2","Cisco Systems Inc"},
  {"00:08:A3","Cisco Systems Inc"},
  {"00:07:B4","Cisco Systems Inc"},
  {"00:07:B3","Cisco Systems Inc"},
  {"00:07:50","Cisco Systems Inc"},
  {"00:07:85","Cisco Systems Inc"},
  {"00:07:0D","Cisco Systems Inc"},
  {"00:07:0E","Cisco Systems Inc"},
  {"00:05:5F","Cisco Systems Inc"},
  {"00:05:74","Cisco Systems Inc"},
  {"00:05:32","Cisco Systems Inc"},
  {"00:01:96","Cisco Systems Inc"},
  {"00:30:94","Cisco Systems Inc"},
  {"00:30:40","Cisco Systems Inc"},
  {"00:D0:D3","Cisco Systems Inc"},
  {"00:30:80","Cisco Systems Inc"},
  {"00:50:A7","Cisco Systems Inc"},
  {"04:25:E8","Texas Instruments"},
  {"28:3C:90","Texas Instruments"},
  {"E4:FA:5B","Texas Instruments"},
  {"44:C3:B6","HUAWEI TECHNOLOGIES "},
  {"E8:F7:2F","HUAWEI TECHNOLOGIES "},
  {"50:A1:F3","Huawei Device Co. L"},
  {"DC:10:57","Apple Inc."},
  {"30:D8:75","Apple Inc."},
  {"48:5F:DF","zte corporation"},
  {"68:3E:C0","Apple Inc."},
  {"A4:00:4E","Cisco Systems Inc"},
  {"B0:2E:E0","Huawei Device Co. L"},
  {"A4:37:3E","Huawei Device Co. L"},
  {"C4:4F:5F","Huawei Device Co. L"},
  {"F4:1A:79","IEEE Registration Au"},
  {"78:16:99","HUAWEI TECHNOLOGIES "},
  {"E4:0A:16","HUAWEI TECHNOLOGIES "},
  {"80:95:3A","Apple Inc."},
  {"CC:60:23","Apple Inc."},
  {"0C:DB:EA","Apple Inc."},
  {"68:45:CC","Apple Inc."},
  {"AC:97:38","Apple Inc."},
  {"2C:C4:4F","IEEE Registration Au"},
  {"B0:47:E9","Intel Corporate"},
  {"6C:2F:80","Intel Corporate"},
  {"D0:65:78","Intel Corporate"},
  {"98:BD:80","Intel Corporate"},
  {"B8:7E:40","Huawei Device Co. L"},
  {"30:DC:E7","zte corporation"},
  {"28:4E:44","HUAWEI TECHNOLOGIES "},
  {"80:2E:C3","HUAWEI TECHNOLOGIES "},
  {"54:10:4F","Samsung Electronics "},
  {"B0:54:76","Samsung Electronics "},
  {"EC:90:C1","Samsung Electronics "},
  {"A8:BB:56","Apple Inc."},
  {"28:2D:7F","Apple Inc."},
  {"8C:26:AA","Apple Inc."},
  {"90:62:3F","Apple Inc."},
  {"78:30:5D","zte corporation"},
  {"94:0B:83","zte corporation"},
  {"7C:D3:E5","HUAWEI TECHNOLOGIES "},
  {"EC:19:2E","Cisco Systems Inc"},
  {"F4:F2:8A","HUAWEI TECHNOLOGIES "},
  {"94:E3:00","HUAWEI TECHNOLOGIES "},
  {"0C:E5:B5","HUAWEI TECHNOLOGIES "},
  {"FC:F7:38","HUAWEI TECHNOLOGIES "},
  {"8C:86:2A","HUAWEI TECHNOLOGIES "},
  {"C0:33:79","HUAWEI TECHNOLOGIES "},
  {"B0:C3:8E","Huawei Device Co. L"},
  {"14:3B:51","Huawei Device Co. L"},
  {"D0:73:80","Huawei Device Co. L"},
  {"64:70:60","Texas Instruments"},
  {"00:AA:FD","Texas Instruments"},
  {"0C:4B:EE","Texas Instruments"},
  {"60:E5:D8","zte corporation"},
  {"7C:B5:9F","HUAWEI TECHNOLOGIES "},
  {"50:5C:88","Cisco Systems Inc"},
  {"B0:D5:76","Apple Inc."},
  {"14:28:76","Apple Inc."},
  {"14:7F:CE","Apple Inc."},
  {"28:A0:6B","Intel Corporate"},
  {"A0:7D:9C","Samsung Electronics "},
  {"C0:AB:2B","Huawei Device Co. L"},
  {"50:8A:7F","HUAWEI TECHNOLOGIES "},
  {"9C:60:76","Apple Inc."},
  {"38:E1:3D","Apple Inc."},
  {"D0:D4:9F","Apple Inc."},
  {"88:7F:D5","zte corporation"},
  {"F4:74:70","Cisco Systems Inc"},
  {"60:A4:34","IEEE Registration Au"},
  {"2C:36:F2","HUAWEI TECHNOLOGIES "},
  {"E4:99:5F","HUAWEI TECHNOLOGIES "},
  {"A8:F0:59","HUAWEI TECHNOLOGIES "},
  {"10:63:A3","IEEE Registration Au"},
  {"C8:6E:08","Intel Corporate"},
  {"78:07:8F","HUAWEI TECHNOLOGIES "},
  {"30:9E:62","HUAWEI TECHNOLOGIES "},
  {"EC:72:5B","zte corporation"},
  {"E4:92:82","Samsung Electronics "},
  {"7C:72:E7","Texas Instruments"},
  {"30:30:D0","Texas Instruments"},
  {"54:FE:EB","Texas Instruments"},
  {"90:5F:7A","Apple Inc."},
  {"F8:F5:8C","Apple Inc."},
  {"0C:85:E1","Apple Inc."},
  {"20:DB:EA","Cisco Systems Inc"},
  {"2C:B7:A1","Huawei Device Co. L"},
  {"6C:82:43","Huawei Device Co. L"},
  {"B4:76:A4","Huawei Device Co. L"},
  {"94:24:53","HUAWEI TECHNOLOGIES "},
  {"48:E6:C6","IEEE Registration Au"},
  {"88:4F:59","Cisco Systems Inc"},
  {"C4:B3:49","Apple Inc."},
  {"34:F6:8D","Apple Inc."},
  {"CC:27:46","Apple Inc."},
  {"0C:01:A5","zte corporation"},
  {"FC:1A:46","Samsung Electronics "},
  {"98:3D:AE","Espressif Inc."},
  {"5C:5E:0A","Samsung Electronics "},
  {"64:DE:6D","Intel Corporate"},
  {"EC:4C:8C","Intel Corporate"},
  {"CC:76:3A","zte corporation"},
  {"5C:C1:F2","HUAWEI TECHNOLOGIES "},
  {"00:72:EE","Intel Corporate"},
  {"C8:58:B3","Intel Corporate"},
  {"E4:1F:D5","Intel Corporate"},
  {"1C:B4:6C","HUAWEI TECHNOLOGIES "},
  {"78:64:A0","Cisco Systems Inc"},
  {"68:87:BD","zte corporation"},
  {"30:58:EB","zte corporation"},
  {"44:05:B8","Huawei Device Co. L"},
  {"00:7D:3B","Samsung Electronics "},
  {"E8:BC:E4","Cisco Systems Inc"},
  {"A4:09:B3","HUAWEI TECHNOLOGIES "},
  {"3C:07:D7","Apple Inc."},
  {"A4:B0:F5","Texas Instruments"},
  {"2C:D3:AD","Texas Instruments"},
  {"E8:E7:C3","zte corporation"},
  {"1C:1D:D3","Apple Inc."},
  {"C8:1F:E8","Apple Inc."},
  {"7C:E5:3F","HUAWEI TECHNOLOGIES "},
  {"38:D0:9C","HUAWEI TECHNOLOGIES "},
  {"08:F4:F0","Cisco Systems Inc"},
  {"28:DB:02","zte corporation"},
  {"88:15:66","Huawei Device Co. L"},
  {"28:45:AC","Huawei Device Co. L"},
  {"A4:43:80","Huawei Device Co. L"},
  {"10:86:F4","Huawei Device Co. L"},
  {"DC:86:8D","HUAWEI TECHNOLOGIES "},
  {"48:CF:A9","HUAWEI TECHNOLOGIES "},
  {"74:25:84","IEEE Registration Au"},
  {"E4:4E:12","zte corporation"},
  {"B0:92:00","Apple Inc."},
  {"A0:EE:1A","Apple Inc."},
  {"9C:F3:AC","Apple Inc."},
  {"08:5D:53","Apple Inc."},
  {"54:29:06","Apple Inc."},
  {"70:15:FB","Intel Corporate"},
  {"B0:47:5E","IEEE Registration Au"},
  {"10:00:3B","Espressif Inc."},
  {"F8:73:1A","zte corporation"},
  {"28:A4:4A","Intel Corporate"},
  {"10:96:C6","Cisco Systems Inc"},
  {"28:9F:04","Samsung Electronics "},
  {"AC:EF:92","IEEE Registration Au"},
  {"0C:47:A9","IEEE Registration Au"},
  {"58:DF:59","Cisco Systems Inc"},
  {"30:EB:15","Huawei Device Co. L"},
  {"68:9B:43","Huawei Device Co. L"},
  {"E4:5D:39","Texas Instruments"},
  {"EC:FF:3A","Apple Inc."},
  {"70:13:84","Apple Inc."},
  {"34:66:91","Apple Inc."},
  {"E4:CD:A7","zte corporation"},
  {"90:95:07","HUAWEI TECHNOLOGIES "},
  {"88:63:C5","HUAWEI TECHNOLOGIES "},
  {"44:C2:0C","Cisco Systems Inc"},
  {"80:84:89","Intel Corporate"},
  {"FC:B3:AA","Intel Corporate"},
  {"4C:0F:3E","Intel Corporate"},
  {"88:DD:B8","Huawei Device Co. L"},
  {"BC:DF:E1","IEEE Registration Au"},
  {"40:B3:FA","Apple Inc."},
  {"F8:14:DD","Cisco Systems Inc"},
  {"B0:C6:1C","HUAWEI TECHNOLOGIES "},
  {"44:BE:0B","HUAWEI TECHNOLOGIES "},
  {"5C:5E:BB","HUAWEI TECHNOLOGIES "},
  {"04:A1:6F","IEEE Registration Au"},
  {"80:E4:BA","Intel Corporate"},
  {"4C:D0:F9","Cisco Systems Inc"},
  {"A8:79:71","HUAWEI TECHNOLOGIES "},
  {"60:DE:94","HUAWEI TECHNOLOGIES "},
  {"48:F7:BC","HUAWEI TECHNOLOGIES "},
  {"1C:32:AC","HUAWEI TECHNOLOGIES "},
  {"18:33:86","HUAWEI TECHNOLOGIES "},
  {"4C:DE:48","Huawei Device Co. L"},
  {"F8:2B:E6","IEEE Registration Au"},
  {"E4:A4:30","Samsung Electronics "},
  {"44:1D:64","Espressif Inc."},
  {"1C:FF:AD","HUAWEI TECHNOLOGIES "},
  {"8C:8A:CD","HUAWEI TECHNOLOGIES "},
  {"1C:FC:2A","HUAWEI TECHNOLOGIES "},
  {"2C:DA:46","Samsung Electronics "},
  {"48:EF:1C","Samsung Electronics "},
  {"EC:B5:50","Samsung Electronics "},
  {"E4:43:89","Apple Inc."},
  {"3C:CD:40","Apple Inc."},
  {"00:97:F1","Apple Inc."},
  {"B8:4F:A7","Apple Inc."},
  {"F4:81:C4","Apple Inc."},
  {"2C:7A:F4","IEEE Registration Au"},
  {"28:7A:B4","HUAWEI TECHNOLOGIES "},
  {"78:DC:87","HUAWEI TECHNOLOGIES "},
  {"D8:B2:AA","zte corporation"},
  {"2C:F8:14","Cisco Systems Inc"},
  {"CC:22:FE","Apple Inc."},
  {"34:DA:A1","Apple Inc."},
  {"88:DA:04","HUAWEI TECHNOLOGIES "},
  {"04:74:9E","HUAWEI TECHNOLOGIES "},
  {"EC:ED:04","Intel Corporate"},
  {"9C:97:1B","Intel Corporate"},
  {"F8:CF:52","Intel Corporate"},
  {"5C:67:83","Intel Corporate"},
  {"7C:7B:BF","Samsung Electronics "},
  {"8C:2E:72","Samsung Electronics "},
  {"80:F1:B2","Espressif Inc."},
  {"00:70:07","Espressif Inc."},
  {"00:4B:0D","Huawei Device Co. L"},
  {"E0:40:27","Huawei Device Co. L"},
  {"40:1C:D4","Huawei Device Co. L"},
  {"7C:7D:21","zte corporation"},
  {"A8:9A:8C","zte corporation"},
  {"98:61:10","HUAWEI TECHNOLOGIES "},
  {"AC:82:F0","Apple Inc."},
  {"0C:CC:5D","Apple Inc."},
  {"34:0E:22","Apple Inc."},
  {"68:4A:5F","Apple Inc."},
  {"E8:98:EE","Apple Inc."},
  {"D8:1D:13","Texas Instruments"},
  {"E0:23:3B","IEEE Registration Au"},
  {"48:08:EB","IEEE Registration Au"},
  {"B8:FE:90","Cisco Systems Inc"},
  {"34:C3:FD","Cisco Systems Inc"},
  {"08:FD:58","HUAWEI TECHNOLOGIES "},
  {"B4:43:89","HUAWEI TECHNOLOGIES "},
  {"24:A1:0D","IEEE Registration Au"},
  {"E4:2F:37","Apple Inc."},
  {"A4:93:AD","Huawei Device Co. L"},
  {"2C:3A:B1","Huawei Device Co. L"},
  {"1C:C3:AB","Espressif Inc."},
  {"64:BD:6D","Apple Inc."},
  {"E8:C3:86","Apple Inc."},
  {"E4:8E:C5","HUAWEI TECHNOLOGIES "},
  {"4C:E6:5E","HUAWEI TECHNOLOGIES "},
  {"94:27:0E","Intel Corporate"},
  {"98:53:5F","HUAWEI TECHNOLOGIES "},
  {"24:55:9A","Apple Inc."},
  {"4C:E6:50","Apple Inc."},
  {"E4:73:19","Huawei Device Co. L"},
  {"BC:BC:CA","Huawei Device Co. L"},
  {"28:D6:EC","HUAWEI TECHNOLOGIES "},
  {"AC:E0:11","HUAWEI TECHNOLOGIES "},
  {"E8:3D:C1","Espressif Inc."},
  {"24:71:21","Cisco Systems Inc"},
  {"BC:AB:F5","Cisco Systems Inc"},
  {"B8:C9:24","Cisco Systems Inc"},
  {"A0:F2:62","Espressif Inc."},
  {"60:B4:A2","Samsung Electronics "},
  {"14:0B:9E","Samsung Electronics "},
  {"90:8A:80","Cisco Systems Inc"},
  {"5C:13:AC","Apple Inc."},
  {"0C:E5:A1","Apple Inc."},
  {"0C:A3:B2","Apple Inc."},
  {"24:2A:EA","Apple Inc."},
  {"98:E8:59","Apple Inc."},
  {"5C:48:79","HUAWEI TECHNOLOGIES "},
  {"08:3C:03","IEEE Registration Au"},
  {"14:49:C5","Huawei Device Co. L"},
  {"B4:54:F2","Huawei Device Co. L"},
  {"68:F9:0F","Intel Corporate"},
  {"DC:7E:F5","HUAWEI TECHNOLOGIES "},
  {"8C:D0:66","Texas Instruments"},
  {"7C:62:E7","Cisco Systems Inc"},
  {"70:96:84","Apple Inc."},
  {"CC:BE:61","Apple Inc."},
  {"B8:57:D6","Cisco Systems Inc"},
  {"D8:85:5E","zte corporation"},
  {"8C:98:85","Samsung Electronics "},
  {"54:73:5A","Huawei Device Co. L"},
  {"E8:C3:C5","Huawei Device Co. L"},
  {"C8:30:49","Huawei Device Co. L"},
  {"D4:2B:6F","Cisco Systems Inc"},
  {"AC:22:41","HUAWEI TECHNOLOGIES "},
  {"D0:04:77","HUAWEI TECHNOLOGIES "},
  {"D4:73:27","HUAWEI TECHNOLOGIES "},
  {"58:92:04","zte corporation"},
  {"7C:4F:AD","Espressif Inc."},
  {"90:D7:33","HUAWEI TECHNOLOGIES "},
  {"34:4E:E2","Huawei Device Co. L"},
  {"7C:85:2F","Huawei Device Co. L"},
  {"78:96:6E","Huawei Device Co. L"},
  {"3C:38:1F","Huawei Device Co. L"},
  {"DC:87:F8","Samsung Electronics "},
  {"4C:EC:EE","Samsung Electronics "},
  {"28:72:C6","Samsung Electronics "},
  {"84:19:85","Samsung Electronics "},
  {"0C:26:43","Cisco Systems Inc"},
  {"08:63:8A","Cisco Systems Inc"},
  {"30:09:16","Apple Inc."},
  {"60:2E:D5","Apple Inc."},
  {"7C:4F:CD","Apple Inc."},
  {"F4:A1:A6","Apple Inc."},
  {"A0:87:BE","Apple Inc."},
  {"34:F8:DD","Apple Inc."},
  {"7C:D6:2C","Apple Inc."},
  {"08:3A:F2","Espressif Inc."},
  {"94:B9:7E","Espressif Inc."},
  {"4C:75:25","Espressif Inc."},
  {"9C:9C:1F","Espressif Inc."},
  {"98:CD:AC","Espressif Inc."},
  {"D4:D4:DA","Espressif Inc."},
  {"40:4C:CA","Espressif Inc."},
  {"FC:B4:67","Espressif Inc."},
  {"D8:BC:38","Espressif Inc."},
  {"E0:98:06","Espressif Inc."},
  {"F4:CF:A2","Espressif Inc."},
  {"10:52:1C","Espressif Inc."},
  {"40:F5:20","Espressif Inc."},
  {"34:86:5D","Espressif Inc."},
  {"84:F7:03","Espressif Inc."},
  {"1C:9D:C2","Espressif Inc."},
  {"4C:EB:D6","Espressif Inc."},
  {"44:BD:8D","Espressif Inc."},
  {"C8:85:41","Espressif Inc."},
  {"90:64:9B","Espressif Inc."},
  {"F4:2D:C9","Espressif Inc."},
  {"B0:CB:D8","Espressif Inc."},
  {"E8:F6:0A","Espressif Inc."},
  {"D4:F9:8D","Espressif Inc."},
  {"E8:31:CD","Espressif Inc."},
  {"D8:F1:5B","Espressif Inc."},
  {"30:AE:A4","Espressif Inc."},
  {"74:8B:23","Samsung Electronics "},
  {"94:54:C5","Espressif Inc."},
  {"78:42:1C","Espressif Inc."},
  {"5C:01:3B","Espressif Inc."},
  {"28:37:2F","Espressif Inc."},
  {"CC:7B:5C","Espressif Inc."},
  {"FC:E8:C0","Espressif Inc."},
  {"14:2B:2F","Espressif Inc."},
  {"88:57:21","Espressif Inc."},
  {"B8:1F:3F","Espressif Inc."},
  {"90:DA:72","Espressif Inc."},
  {"48:CA:43","Espressif Inc."},
  {"E8:06:90","Espressif Inc."},
  {"34:CD:B0","Espressif Inc."},
  {"14:33:5C","Espressif Inc."},
  {"98:88:E0","Espressif Inc."},
  {"98:A3:16","Espressif Inc."},
  {"74:A2:35","IEEE Registration Au"},
  {"4C:D0:12","Apple Inc."},
  {"08:E6:4B","Apple Inc."},
  {"8C:C2:46","Apple Inc."},
  {"F4:B2:4E","Huawei Device Co. L"},
  {"94:49:F6","Huawei Device Co. L"},
  {"38:73:6E","Huawei Device Co. L"},
  {"F4:06:A3","Huawei Device Co. L"},
  {"5C:23:C2","Apple Inc."},
  {"00:66:DC","Apple Inc."},
  {"7C:59:B1","Apple Inc."},
  {"84:C7:BB","Espressif Inc."},
  {"34:54:EF","Cisco Systems Inc"},
  {"D4:12:6E","Apple Inc."},
  {"EC:D5:08","Apple Inc."},
  {"10:A4:C9","Apple Inc."},
  {"28:C0:39","HUAWEI TECHNOLOGIES "},
  {"48:3F:72","Samsung Electronics "},
  {"60:D1:78","Cisco Systems Inc"},
  {"CC:91:5B","Huawei Device Co. L"},
  {"50:BA:84","Cisco Systems Inc"},
  {"FC:21:20","Cisco Systems Inc"},
  {"44:7B:30","Espressif Inc."},
  {"50:EE:B5","Texas Instruments"},
  {"D8:F0:2F","Texas Instruments"},
  {"D8:1B:F4","Texas Instruments"},
  {"18:14:F4","Texas Instruments"},
  {"0C:B7:EC","HUAWEI TECHNOLOGIES "},
  {"A4:38:28","HUAWEI TECHNOLOGIES "},
  {"28:A9:AE","HUAWEI TECHNOLOGIES "},
  {"00:3E:C4","Huawei Device Co. L"},
  {"C4:21:55","Huawei Device Co. L"},
  {"14:BB:CC","Texas Instruments"},
  {"60:46:D4","Texas Instruments"},
  {"D8:9D:13","Samsung Electronics "},
  {"10:DB:A2","Texas Instruments"},
  {"58:2B:D3","Espressif Inc."},
  {"98:42:F5","Apple Inc."},
  {"C4:EB:81","Apple Inc."},
  {"30:A7:F5","Apple Inc."},
  {"44:25:F4","Apple Inc."},
  {"E4:3A:85","Cisco Systems Inc"},
  {"C8:EA:71","Espressif Inc."},
  {"F0:B7:15","Huawei Device Co. L"},
  {"2C:F0:6A","Huawei Device Co. L"},
  {"A8:D6:01","Huawei Device Co. L"},
  {"F8:0C:4E","Espressif Inc."},
  {"7C:86:F3","zte corporation"},
  {"98:98:91","zte corporation"},
  {"D4:8E:83","Apple Inc."},
  {"80:C3:27","Apple Inc."},
  {"6C:2F:A0","Espressif Inc."},
  {"9C:AD:E0","Intel Corporate"},
  {"B8:E3:BF","zte corporation"},
  {"5C:6C:BB","IEEE Registration Au"},
  {"58:1F:8E","HUAWEI TECHNOLOGIES "},
  {"D8:EB:A7","HUAWEI TECHNOLOGIES "},
  {"A4:CB:F6","HUAWEI TECHNOLOGIES "},
  {"B4:41:16","Espressif Inc."},
  {"D0:E7:75","Huawei Device Co. L"},
  {"A4:FC:E7","Huawei Device Co. L"},
  {"F0:AB:1F","zte corporation"},
  {"7C:B3:0A","zte corporation"},
  {"F8:FE:5E","Intel Corporate"},
  {"D0:94:CF","HUAWEI TECHNOLOGIES "},
  {"C0:22:F1","IEEE Registration Au"},
  {"54:22:59","HUAWEI TECHNOLOGIES "},
  {"04:14:71","HUAWEI TECHNOLOGIES "},
  {"38:4A:80","Samsung Electronics "},
  {"C8:2E:18","Espressif Inc."},
  {"E8:6B:EA","Espressif Inc."},
  {"DC:68:80","zte corporation"},
  {"BC:8D:1F","Cisco Systems Inc"},
  {"88:A6:EF","IEEE Registration Au"},
  {"84:F5:EB","zte corporation"},
  {"E4:10:88","Samsung Electronics "},
  {"D0:DD:7C","zte corporation"},
  {"84:3C:99","zte corporation"},
  {"68:E5:9E","Cisco Systems Inc"},
  {"F8:E5:CE","Apple Inc."},
  {"08:23:C6","HUAWEI TECHNOLOGIES "},
  {"08:D1:F9","Espressif Inc."},
  {"34:B7:DA","Espressif Inc."},
  {"F0:20:FF","Intel Corporate"},
  {"C8:8A:9A","Intel Corporate"},
  {"C8:4C:78","zte corporation"},
  {"80:2D:1A","zte corporation"},
  {"A0:B3:39","Intel Corporate"},
  {"6C:F6:DA","Intel Corporate"},
  {"C8:6B:BC","IEEE Registration Au"},
  {"B0:FF:72","IEEE Registration Au"},
  {"34:88:18","Cisco Systems Inc"},
  {"B4:40:DC","Samsung Electronics "},
  {"64:17:CD","Samsung Electronics "},
  {"DC:69:E2","Samsung Electronics "},
  {"64:3E:0A","HUAWEI TECHNOLOGIES "},
  {"08:F9:E0","Espressif Inc."},
  {"48:31:B7","Espressif Inc."},
  {"54:32:04","Espressif Inc."},
  {"CC:B5:4C","Texas Instruments"},
  {"74:A5:8C","Texas Instruments"},
  {"3C:E0:02","Texas Instruments"},
  {"28:C1:A0","Apple Inc."},
  {"EC:2C:73","Apple Inc."},
  {"7C:C0:6F","Apple Inc."},
  {"EC:81:50","Apple Inc."},
  {"D4:2F:CA","Apple Inc."},
  {"D0:58:A5","Apple Inc."},
  {"F8:79:28","zte corporation"},
  {"98:03:8A","Texas Instruments"},
  {"70:06:92","IEEE Registration Au"},
  {"94:3F:D6","Apple Inc."},
  {"98:4B:06","HUAWEI TECHNOLOGIES "},
  {"AC:FF:6B","HUAWEI TECHNOLOGIES "},
  {"94:CB:CD","zte corporation"},
  {"C0:2C:17","Cisco Systems Inc"},
  {"7C:89:31","Huawei Device Co. L"},
  {"48:25:F3","Huawei Device Co. L"},
  {"F4:12:DA","zte corporation"},
  {"54:02:95","HUAWEI TECHNOLOGIES "},
  {"D0:93:95","IEEE Registration Au"},
  {"7C:45:F9","IEEE Registration Au"},
  {"C0:EA:C3","IEEE Registration Au"},
  {"FC:A0:F3","HUAWEI TECHNOLOGIES "},
  {"04:A8:1C","HUAWEI TECHNOLOGIES "},
  {"30:40:74","zte corporation"},
  {"10:CF:0F","Apple Inc."},
  {"1C:76:F2","Samsung Electronics "},
  {"A0:10:77","zte corporation"},
  {"14:84:73","Cisco Systems Inc"},
  {"3C:BC:D0","zte corporation"},
  {"64:6E:60","zte corporation"},
  {"4C:42:1E","Cisco Systems Inc"},
  {"48:31:DB","Huawei Device Co. L"},
  {"D0:39:FA","Samsung Electronics "},
  {"B4:0B:1D","Samsung Electronics "},
  {"AC:80:FB","Samsung Electronics "},
  {"14:7F:0F","Texas Instruments"},
  {"84:B3:86","IEEE Registration Au"},
  {"FC:31:5D","Apple Inc."},
  {"74:A6:CD","Apple Inc."},
  {"2C:7C:F2","Apple Inc."},
  {"30:D7:A1","Apple Inc."},
  {"88:74:77","HUAWEI TECHNOLOGIES "},
  {"DC:D2:FD","HUAWEI TECHNOLOGIES "},
  {"58:73:D1","HUAWEI TECHNOLOGIES "},
  {"4C:B0:87","HUAWEI TECHNOLOGIES "},
  {"88:B4:BE","HUAWEI TECHNOLOGIES "},
  {"F4:2D:06","zte corporation"},
  {"1C:67:4A","zte corporation"},
  {"E0:38:2D","IEEE Registration Au"},
  {"D8:31:2C","zte corporation"},
  {"E0:A1:CE","zte corporation"},
  {"6C:70:CB","Samsung Electronics "},
  {"90:7B:C6","Texas Instruments"},
  {"90:48:46","Texas Instruments"},
  {"20:1A:94","Apple Inc."},
  {"B0:E5:EF","Apple Inc."},
  {"28:8F:F6","Apple Inc."},
  {"D0:4E:99","HUAWEI TECHNOLOGIES "},
  {"20:A7:66","HUAWEI TECHNOLOGIES "},
  {"3C:05:8E","HUAWEI TECHNOLOGIES "},
  {"A4:11:BB","Cisco Systems Inc"},
  {"50:49:21","Cisco Systems Inc"},
  {"58:B9:65","Apple Inc."},
  {"74:31:74","Apple Inc."},
  {"F0:C7:25","Apple Inc."},
  {"7C:66:9A","HUAWEI TECHNOLOGIES "},
  {"CC:1E:97","HUAWEI TECHNOLOGIES "},
  {"B4:61:42","HUAWEI TECHNOLOGIES "},
  {"8C:84:42","Cisco Systems Inc"},
  {"BC:52:74","Samsung Electronics "},
  {"90:09:DF","Intel Corporate"},
  {"E4:0D:36","Intel Corporate"},
  {"64:DB:38","zte corporation"},
  {"2C:08:B4","Huawei Device Co. L"},
  {"E4:66:AB","zte corporation"},
  {"80:27:6C","Cisco Systems Inc"},
  {"6C:4E:F6","Cisco Systems Inc"},
  {"B4:04:21","zte corporation"},
  {"E8:43:68","zte corporation"},
  {"6C:7E:67","Apple Inc."},
  {"A4:C6:F0","Apple Inc."},
  {"A8:8F:D9","Apple Inc."},
  {"08:95:42","Apple Inc."},
  {"E4:9C:67","Apple Inc."},
  {"1C:6A:76","Apple Inc."},
  {"D4:F2:42","Huawei Device Co. L"},
  {"70:11:0E","zte corporation"},
  {"98:81:8A","Huawei Device Co. L"},
  {"A8:AA:7C","Huawei Device Co. L"},
  {"B4:C2:F7","Huawei Device Co. L"},
  {"1C:FC:17","Cisco Systems Inc"},
  {"BC:10:7B","Samsung Electronics "},
  {"28:01:1C","zte corporation"},
  {"98:A2:C0","Cisco Systems Inc"},
  {"FC:61:79","IEEE Registration Au"},
  {"CC:BA:6F","HUAWEI TECHNOLOGIES "},
  {"78:5C:5E","HUAWEI TECHNOLOGIES "},
  {"5C:3E:1B","Apple Inc."},
  {"7C:2A:CA","Apple Inc."},
  {"28:8E:EC","Apple Inc."},
  {"3C:E9:0E","Espressif Inc."},
  {"A8:42:E3","Espressif Inc."},
  {"0C:7F:ED","IEEE Registration Au"},
  {"3C:FE:AC","Cisco Systems Inc"},
  {"04:A7:41","Cisco Systems Inc"},
  {"F4:3B:D8","Intel Corporate"},
  {"A0:88:9D","Huawei Device Co. L"},
  {"6C:30:2A","Texas Instruments"},
  {"74:46:B3","Texas Instruments"},
  {"18:E9:1D","HUAWEI TECHNOLOGIES "},
  {"48:70:6F","HUAWEI TECHNOLOGIES "},
  {"98:D7:42","Samsung Electronics "},
  {"74:B7:25","Huawei Device Co. L"},
  {"40:8E:DF","Huawei Device Co. L"},
  {"D8:80:DC","Huawei Device Co. L"},
  {"84:93:B2","zte corporation"},
  {"4C:D0:DD","HUAWEI TECHNOLOGIES "},
  {"E4:90:2A","HUAWEI TECHNOLOGIES "},
  {"90:5E:44","HUAWEI TECHNOLOGIES "},
  {"04:99:BB","Apple Inc."},
  {"5C:1B:F4","Apple Inc."},
  {"A8:51:AB","Apple Inc."},
  {"2C:A7:9E","HUAWEI TECHNOLOGIES "},
  {"10:24:07","HUAWEI TECHNOLOGIES "},
  {"C4:DE:E2","Espressif Inc."},
  {"68:B6:B3","Espressif Inc."},
  {"90:79:CF","zte corporation"},
  {"8C:1E:80","Cisco Systems Inc"},
  {"A4:F9:33","Intel Corporate"},
  {"10:F6:0A","Intel Corporate"},
  {"70:D8:23","Intel Corporate"},
  {"88:8F:A4","Huawei Device Co. L"},
  {"50:68:AC","Huawei Device Co. L"},
  {"38:1F:26","IEEE Registration Au"},
  {"30:43:D7","IEEE Registration Au"},
  {"28:6B:35","Intel Corporate"},
  {"40:35:E6","Samsung Electronics "},
  {"74:04:F1","Intel Corporate"},
  {"10:54:D2","IEEE Registration Au"},
  {"B8:5D:C3","HUAWEI TECHNOLOGIES "},
  {"B4:3A:E2","HUAWEI TECHNOLOGIES "},
  {"F0:C8:B5","HUAWEI TECHNOLOGIES "},
  {"CC:5C:61","Huawei Device Co. L"},
  {"1C:F4:2B","Huawei Device Co. L"},
  {"6C:51:BF","Huawei Device Co. L"},
  {"6C:8D:77","Cisco Systems Inc"},
  {"74:11:B2","Cisco Systems Inc"},
  {"7C:C1:80","Apple Inc."},
  {"28:02:44","Apple Inc."},
  {"E8:5F:02","Apple Inc."},
  {"C0:49:EF","Espressif Inc."},
  {"EC:E7:A7","Intel Corporate"},
  {"94:B5:55","Espressif Inc."},
  {"3C:E9:F7","Intel Corporate"},
  {"18:5E:0B","zte corporation"},
  {"D0:BB:61","zte corporation"},
  {"60:A6:C5","HUAWEI TECHNOLOGIES "},
  {"20:8C:86","HUAWEI TECHNOLOGIES "},
  {"F0:A9:51","HUAWEI TECHNOLOGIES "},
  {"F4:CE:23","Intel Corporate"},
  {"A8:4F:B1","Cisco Systems Inc"},
  {"F4:B8:98","Texas Instruments"},
  {"B0:D2:78","Texas Instruments"},
  {"64:D6:9A","Intel Corporate"},
  {"04:CC:BC","HUAWEI TECHNOLOGIES "},
  {"1C:E5:04","HUAWEI TECHNOLOGIES "},
  {"2C:0B:AB","HUAWEI TECHNOLOGIES "},
  {"94:D2:BC","HUAWEI TECHNOLOGIES "},
  {"68:4A:E9","Samsung Electronics "},
  {"7C:97:E1","Huawei Device Co. L"},
  {"C8:3E:9E","Huawei Device Co. L"},
  {"E0:D0:45","Intel Corporate"},
  {"60:DD:70","Apple Inc."},
  {"98:A5:F9","Apple Inc."},
  {"EC:A9:07","Apple Inc."},
  {"BC:47:60","Samsung Electronics "},
  {"54:CF:8D","HUAWEI TECHNOLOGIES "},
  {"D4:88:66","HUAWEI TECHNOLOGIES "},
  {"18:45:B3","IEEE Registration Au"},
  {"60:E8:5B","Texas Instruments"},
  {"60:FF:12","Samsung Electronics "},
  {"24:C6:13","Samsung Electronics "},
  {"94:E1:29","Samsung Electronics "},
  {"D4:79:54","Huawei Device Co. L"},
  {"C8:39:AC","Huawei Device Co. L"},
  {"14:55:94","Huawei Device Co. L"},
  {"08:C0:6C","Huawei Device Co. L"},
  {"C4:34:5B","HUAWEI TECHNOLOGIES "},
  {"3C:21:9C","Intel Corporate"},
  {"18:59:F5","Cisco Systems Inc"},
  {"70:32:17","Intel Corporate"},
  {"C0:2C:5C","Apple Inc."},
  {"D4:57:63","Apple Inc."},
  {"1C:73:E2","HUAWEI TECHNOLOGIES "},
  {"8C:83:E8","HUAWEI TECHNOLOGIES "},
  {"98:6E:E8","IEEE Registration Au"},
  {"4C:03:4F","Intel Corporate"},
  {"88:D8:2E","Intel Corporate"},
  {"EC:01:D5","Cisco Systems Inc"},
  {"14:49:20","HUAWEI TECHNOLOGIES "},
  {"DC:A7:82","HUAWEI TECHNOLOGIES "},
  {"3C:E4:B0","Texas Instruments"},
  {"C8:BD:4D","Samsung Electronics "},
  {"88:81:B9","Huawei Device Co. L"},
  {"74:63:C2","Huawei Device Co. L"},
  {"D4:8F:A2","Huawei Device Co. L"},
  {"2C:15:BF","Samsung Electronics "},
  {"10:00:20","Apple Inc."},
  {"BC:1E:85","HUAWEI TECHNOLOGIES "},
  {"B8:56:00","HUAWEI TECHNOLOGIES "},
  {"8C:7A:AA","Apple Inc."},
  {"7C:24:99","Apple Inc."},
  {"7C:39:85","HUAWEI TECHNOLOGIES "},
  {"58:48:49","IEEE Registration Au"},
  {"44:AE:44","Huawei Device Co. L"},
  {"54:CE:82","zte corporation"},
  {"F4:A4:75","Intel Corporate"},
  {"F0:2A:2B","IEEE Registration Au"},
  {"04:EC:D8","Intel Corporate"},
  {"BC:09:1B","Intel Corporate"},
  {"8C:1D:96","Intel Corporate"},
  {"60:DD:8E","Intel Corporate"},
  {"1C:C1:0C","Intel Corporate"},
  {"F0:57:A6","Intel Corporate"},
  {"1C:E6:39","HUAWEI TECHNOLOGIES "},
  {"20:D7:78","Texas Instruments"},
  {"4C:2F:D7","Huawei Device Co. L"},
  {"D4:74:15","Huawei Device Co. L"},
  {"50:58:6F","Huawei Device Co. L"},
  {"F0:B1:3F","Huawei Device Co. L"},
  {"EC:F4:0C","Cisco Systems Inc"},
  {"10:06:ED","Cisco Systems Inc"},
  {"D4:EB:68","Cisco Systems Inc"},
  {"C4:4D:84","Cisco Systems Inc"},
  {"20:53:83","HUAWEI TECHNOLOGIES "},
  {"B8:85:7B","HUAWEI TECHNOLOGIES "},
  {"D8:8C:73","zte corporation"},
  {"E8:78:65","Apple Inc."},
  {"A0:4E:CF","Apple Inc."},
  {"08:87:C7","Apple Inc."},
  {"38:65:B2","Apple Inc."},
  {"D8:DE:3A","Apple Inc."},
  {"E8:4F:A7","Huawei Device Co. L"},
  {"44:9F:46","Huawei Device Co. L"},
  {"34:51:84","Huawei Device Co. L"},
  {"FC:F7:7B","Huawei Device Co. L"},
  {"20:CF:AE","Cisco Systems Inc"},
  {"CC:15:31","Intel Corporate"},
  {"C0:F9:B0","HUAWEI TECHNOLOGIES "},
  {"14:8C:4A","HUAWEI TECHNOLOGIES "},
  {"60:9B:B4","HUAWEI TECHNOLOGIES "},
  {"C0:23:8D","Samsung Electronics "},
  {"0C:9A:3C","Intel Corporate"},
  {"DC:21:48","Intel Corporate"},
  {"C4:78:A2","Huawei Device Co. L"},
  {"C0:FB:F9","IEEE Registration Au"},
  {"28:11:A8","Intel Corporate"},
  {"9C:9E:71","Huawei Device Co. L"},
  {"88:C9:B3","IEEE Registration Au"},
  {"20:1E:88","Intel Corporate"},
  {"20:CE:2A","IEEE Registration Au"},
  {"C8:BD:69","Samsung Electronics "},
  {"A8:76:50","Samsung Electronics "},
  {"54:D1:7D","Samsung Electronics "},
  {"60:3A:AF","Samsung Electronics "},
  {"64:27:53","Huawei Device Co. L"},
  {"28:53:4E","HUAWEI TECHNOLOGIES "},
  {"5C:B0:0A","HUAWEI TECHNOLOGIES "},
  {"38:52:47","Huawei Device Co. L"},
  {"C0:DC:D7","Huawei Device Co. L"},
  {"30:37:B3","HUAWEI TECHNOLOGIES "},
  {"84:8C:8D","Apple Inc."},
  {"0C:E4:41","Apple Inc."},
  {"B8:2A:A9","Apple Inc."},
  {"78:64:C0","Apple Inc."},
  {"E8:1C:D8","Apple Inc."},
  {"3C:06:30","Apple Inc."},
  {"00:17:E8","Texas Instruments"},
  {"E8:EA:4D","HUAWEI TECHNOLOGIES "},
  {"3C:FF:D8","HUAWEI TECHNOLOGIES "},
  {"4C:61:7E","Huawei Device Co. L"},
  {"E0:E3:7C","Huawei Device Co. L"},
  {"0C:5C:B5","IEEE Registration Au"},
  {"74:AD:98","Cisco Systems Inc"},
  {"B4:10:7B","Texas Instruments"},
  {"4C:5D:3C","Cisco Systems Inc"},
  {"34:73:2D","Cisco Systems Inc"},
  {"28:D0:EA","Intel Corporate"},
  {"E0:0C:E5","HUAWEI TECHNOLOGIES "},
  {"28:41:EC","HUAWEI TECHNOLOGIES "},
  {"7C:00:4D","HUAWEI TECHNOLOGIES "},
  {"1C:99:57","Intel Corporate"},
  {"8C:34:46","Huawei Device Co. L"},
  {"80:47:86","Samsung Electronics "},
  {"24:5D:FC","IEEE Registration Au"},
  {"98:27:82","IEEE Registration Au"},
  {"FC:40:09","zte corporation"},
  {"24:A6:5E","zte corporation"},
  {"7C:1B:93","Huawei Device Co. L"},
  {"DC:2D:3C","Huawei Device Co. L"},
  {"04:11:19","IEEE Registration Au"},
  {"64:07:F6","Samsung Electronics "},
  {"00:3D:E1","Huawei Device Co. L"},
  {"B0:60:88","Intel Corporate"},
  {"F4:D4:88","Apple Inc."},
  {"68:2F:67","Apple Inc."},
  {"50:ED:3C","Apple Inc."},
  {"F0:F5:64","Samsung Electronics "},
  {"84:5C:F3","Intel Corporate"},
  {"64:D7:C0","Huawei Device Co. L"},
  {"94:60:10","Huawei Device Co. L"},
  {"64:13:AB","HUAWEI TECHNOLOGIES "},
  {"6C:13:D5","Cisco Systems Inc"},
  {"14:23:0A","HUAWEI TECHNOLOGIES "},
  {"58:AE:A8","HUAWEI TECHNOLOGIES "},
  {"6C:D7:04","HUAWEI TECHNOLOGIES "},
  {"54:3A:D6","Samsung Electronics "},
  {"54:46:17","zte corporation"},
  {"D0:3C:1F","Intel Corporate"},
  {"A0:3D:6E","Cisco Systems Inc"},
  {"B0:8B:D0","Cisco Systems Inc"},
  {"58:AE:2B","Huawei Device Co. L"},
  {"7C:21:0D","Cisco Systems Inc"},
  {"A4:6B:B6","Intel Corporate"},
  {"24:9F:89","Texas Instruments"},
  {"24:76:25","Texas Instruments"},
  {"F8:7A:41","Cisco Systems Inc"},
  {"84:F1:47","Cisco Systems Inc"},
  {"74:E9:BF","HUAWEI TECHNOLOGIES "},
  {"D8:10:9F","HUAWEI TECHNOLOGIES "},
  {"3C:54:47","HUAWEI TECHNOLOGIES "},
  {"00:6B:6F","HUAWEI TECHNOLOGIES "},
  {"78:F0:9B","Huawei Device Co. L"},
  {"48:EF:61","Huawei Device Co. L"},
  {"E0:77:26","Huawei Device Co. L"},
  {"44:F2:1B","Apple Inc."},
  {"74:65:0C","Apple Inc."},
  {"E0:6D:17","Apple Inc."},
  {"F0:B3:EC","Apple Inc."},
  {"F4:65:A6","Apple Inc."},
  {"3C:A3:7E","HUAWEI TECHNOLOGIES "},
  {"68:72:C3","Samsung Electronics "},
  {"70:B1:3D","Samsung Electronics "},
  {"F8:5E:A0","Intel Corporate"},
  {"14:56:3A","Huawei Device Co. L"},
  {"70:90:B7","Huawei Device Co. L"},
  {"38:FC:98","Intel Corporate"},
  {"50:2F:9B","Intel Corporate"},
  {"C0:94:AD","zte corporation"},
  {"E8:DB:84","Espressif Inc."},
  {"9C:B2:E8","HUAWEI TECHNOLOGIES "},
  {"78:45:B3","Huawei Device Co. L"},
  {"20:DC:FD","Huawei Device Co. L"},
  {"FC:65:B3","Huawei Device Co. L"},
  {"10:9D:7A","Huawei Device Co. L"},
  {"40:1C:83","Intel Corporate"},
  {"68:3E:26","Intel Corporate"},
  {"8C:55:4A","Intel Corporate"},
  {"54:9F:C6","Cisco Systems Inc"},
  {"F0:1D:2D","Cisco Systems Inc"},
  {"88:89:2F","HUAWEI TECHNOLOGIES "},
  {"28:E5:B0","HUAWEI TECHNOLOGIES "},
  {"FC:44:9F","zte corporation"},
  {"98:60:CA","Apple Inc."},
  {"44:90:BB","Apple Inc."},
  {"34:FD:6A","Apple Inc."},
  {"44:35:83","Apple Inc."},
  {"98:FC:84","IEEE Registration Au"},
  {"D8:A4:91","Huawei Device Co. L"},
  {"68:13:24","Huawei Device Co. L"},
  {"A8:C0:92","Huawei Device Co. L"},
  {"F8:2E:3F","HUAWEI TECHNOLOGIES "},
  {"90:A5:AF","HUAWEI TECHNOLOGIES "},
  {"04:76:B0","Cisco Systems Inc"},
  {"40:F0:78","Cisco Systems Inc"},
  {"70:9C:D1","Intel Corporate"},
  {"24:5F:9F","Huawei Device Co. L"},
  {"CC:B0:A8","Huawei Device Co. L"},
  {"50:28:73","Huawei Device Co. L"},
  {"4C:93:A6","IEEE Registration Au"},
  {"68:54:5A","Intel Corporate"},
  {"BC:7E:8B","Samsung Electronics "},
  {"A8:37:59","Huawei Device Co. L"},
  {"50:F7:ED","Huawei Device Co. L"},
  {"54:88:DE","Cisco Systems Inc"},
  {"0C:31:DC","HUAWEI TECHNOLOGIES "},
  {"64:33:DB","Texas Instruments"},
  {"A4:06:E9","Texas Instruments"},
  {"B0:B1:13","Texas Instruments"},
  {"A4:46:B4","Huawei Device Co. L"},
  {"DC:D4:44","Huawei Device Co. L"},
  {"D4:F7:56","zte corporation"},
  {"A8:30:BC","Samsung Electronics "},
  {"78:46:D4","Samsung Electronics "},
  {"58:F2:FC","Huawei Device Co. L"},
  {"E8:13:6E","HUAWEI TECHNOLOGIES "},
  {"4C:AE:13","HUAWEI TECHNOLOGIES "},
  {"64:3A:EA","Cisco Systems Inc"},
  {"D0:14:11","IEEE Registration Au"},
  {"E4:26:8B","Huawei Device Co. L"},
  {"28:48:E7","Huawei Device Co. L"},
  {"2C:DB:07","Intel Corporate"},
  {"98:8D:46","Intel Corporate"},
  {"E4:3E:C6","HUAWEI TECHNOLOGIES "},
  {"38:88:1E","HUAWEI TECHNOLOGIES "},
  {"80:5F:C5","Apple Inc."},
  {"3C:4D:BE","Apple Inc."},
  {"48:26:2C","Apple Inc."},
  {"14:7D:DA","Apple Inc."},
  {"C4:91:0C","Apple Inc."},
  {"10:F9:20","Cisco Systems Inc"},
  {"90:77:EE","Cisco Systems Inc"},
  {"3C:13:CC","Cisco Systems Inc"},
  {"20:69:80","Apple Inc."},
  {"D8:DC:40","Apple Inc."},
  {"94:E3:EE","zte corporation"},
  {"90:16:BA","HUAWEI TECHNOLOGIES "},
  {"34:2E:B7","Intel Corporate"},
  {"60:AA:EF","Huawei Device Co. L"},
  {"D0:F3:F5","Huawei Device Co. L"},
  {"D4:46:49","HUAWEI TECHNOLOGIES "},
  {"94:00:B0","HUAWEI TECHNOLOGIES "},
  {"24:68:B0","Samsung Electronics "},
  {"B8:F0:09","Espressif Inc."},
  {"E8:B4:70","IEEE Registration Au"},
  {"B0:45:02","Huawei Device Co. L"},
  {"1C:1F:F1","Huawei Device Co. L"},
  {"14:DE:39","Huawei Device Co. L"},
  {"F0:D5:BF","Intel Corporate"},
  {"DC:D2:FC","HUAWEI TECHNOLOGIES "},
  {"60:F2:62","Intel Corporate"},
  {"A4:B1:C1","Intel Corporate"},
  {"A4:C5:4E","Huawei Device Co. L"},
  {"D4:BB:E6","Huawei Device Co. L"},
  {"40:B6:E7","Huawei Device Co. L"},
  {"D0:B4:5D","Huawei Device Co. L"},
  {"88:36:CF","Huawei Device Co. L"},
  {"94:05:BB","IEEE Registration Au"},
  {"E4:83:26","HUAWEI TECHNOLOGIES "},
  {"44:76:54","HUAWEI TECHNOLOGIES "},
  {"7C:D9:A0","HUAWEI TECHNOLOGIES "},
  {"F0:33:E5","HUAWEI TECHNOLOGIES "},
  {"6C:6A:77","Intel Corporate"},
  {"C8:B2:9B","Intel Corporate"},
  {"B4:F1:8C","Huawei Device Co. L"},
  {"6C:DD:BC","Samsung Electronics "},
  {"CC:7F:76","Cisco Systems Inc"},
  {"B0:CC:FE","Huawei Device Co. L"},
  {"54:0D:F9","Huawei Device Co. L"},
  {"00:66:19","Huawei Device Co. L"},
  {"E4:5E:37","Intel Corporate"},
  {"E4:90:FD","Apple Inc."},
  {"84:AB:1A","Apple Inc."},
  {"D0:65:44","Apple Inc."},
  {"90:E2:FC","IEEE Registration Au"},
  {"3C:58:C2","Intel Corporate"},
  {"CC:F9:E4","Intel Corporate"},
  {"14:AE:85","IEEE Registration Au"},
  {"14:16:9D","Cisco Systems Inc"},
  {"B4:B0:55","HUAWEI TECHNOLOGIES "},
  {"04:8C:16","HUAWEI TECHNOLOGIES "},
  {"8C:C6:81","Intel Corporate"},
  {"4C:49:4F","zte corporation"},
  {"C4:74:1E","zte corporation"},
  {"DC:89:83","Samsung Electronics "},
  {"78:C5:F8","Huawei Device Co. L"},
  {"5C:78:F8","Huawei Device Co. L"},
  {"B8:27:C5","Huawei Device Co. L"},
  {"5C:CB:99","Samsung Electronics "},
  {"90:B1:44","Samsung Electronics "},
  {"38:EC:0D","Apple Inc."},
  {"94:0C:98","Apple Inc."},
  {"E8:FB:E9","Apple Inc."},
  {"A4:30:7A","Samsung Electronics "},
  {"20:0A:0D","IEEE Registration Au"},
  {"B0:73:5D","Huawei Device Co. L"},
  {"10:08:2C","Texas Instruments"},
  {"C0:B5:CD","Huawei Device Co. L"},
  {"4C:50:77","Huawei Device Co. L"},
  {"7C:A1:AE","Apple Inc."},
  {"5C:3A:3D","zte corporation"},
  {"30:FD:65","HUAWEI TECHNOLOGIES "},
  {"3C:22:FB","Apple Inc."},
  {"44:03:77","IEEE Registration Au"},
  {"C8:09:A8","Intel Corporate"},
  {"DC:DC:E2","Samsung Electronics "},
  {"A0:AC:69","Samsung Electronics "},
  {"10:89:FB","Samsung Electronics "},
  {"AC:BD:70","Huawei Device Co. L"},
  {"30:E9:8E","HUAWEI TECHNOLOGIES "},
  {"C4:44:7D","HUAWEI TECHNOLOGIES "},
  {"10:DC:B6","IEEE Registration Au"},
  {"04:8C:9A","Huawei Device Co. L"},
  {"EC:3C:BB","Huawei Device Co. L"},
  {"34:ED:1B","Cisco Systems Inc"},
  {"C0:B8:83","Intel Corporate"},
  {"24:41:8C","Intel Corporate"},
  {"4C:4B:F9","IEEE Registration Au"},
  {"20:85:93","IEEE Registration Au"},
  {"BC:B0:E7","HUAWEI TECHNOLOGIES "},
  {"54:34:EF","HUAWEI TECHNOLOGIES "},
  {"AC:E3:42","HUAWEI TECHNOLOGIES "},
  {"90:17:C8","HUAWEI TECHNOLOGIES "},
  {"C8:2B:96","Espressif Inc."},
  {"DC:F8:B9","zte corporation"},
  {"24:15:10","IEEE Registration Au"},
  {"00:01:63","Cisco Systems Inc"},
  {"60:70:C0","Apple Inc."},
  {"F0:C3:71","Apple Inc."},
  {"18:55:E3","Apple Inc."},
  {"E0:00:84","HUAWEI TECHNOLOGIES "},
  {"94:BF:80","zte corporation"},
  {"E4:50:EB","Apple Inc."},
  {"88:64:40","Apple Inc."},
  {"58:F3:9C","Cisco Systems Inc"},
  {"8C:59:3C","IEEE Registration Au"},
  {"E4:15:F6","Texas Instruments"},
  {"18:19:D6","Samsung Electronics "},
  {"CC:90:70","Cisco Systems Inc"},
  {"28:41:C6","HUAWEI TECHNOLOGIES "},
  {"F4:1D:6B","HUAWEI TECHNOLOGIES "},
  {"B4:F5:8E","HUAWEI TECHNOLOGIES "},
  {"AC:F5:E6","Cisco Systems Inc"},
  {"D4:D2:52","Intel Corporate"},
  {"58:A0:23","Intel Corporate"},
  {"AC:00:D0","zte corporation"},
  {"E4:1E:0A","IEEE Registration Au"},
  {"90:78:41","Intel Corporate"},
  {"C8:63:14","IEEE Registration Au"},
  {"24:31:54","HUAWEI TECHNOLOGIES "},
  {"94:16:25","Apple Inc."},
  {"2C:58:E8","HUAWEI TECHNOLOGIES "},
  {"34:A8:EB","Apple Inc."},
  {"A4:83:E7","Apple Inc."},
  {"F4:AF:E7","Apple Inc."},
  {"AC:88:FD","Apple Inc."},
  {"64:89:F1","Samsung Electronics "},
  {"20:32:6C","Samsung Electronics "},
  {"24:58:6E","zte corporation"},
  {"D0:EC:35","Cisco Systems Inc"},
  {"38:00:25","Intel Corporate"},
  {"E4:58:E7","Samsung Electronics "},
  {"70:EA:1A","Cisco Systems Inc"},
  {"A8:6D:AA","Intel Corporate"},
  {"38:0B:3C","Texas Instruments"},
  {"00:32:17","Cisco Systems Inc"},
  {"DC:08:0F","Apple Inc."},
  {"F8:E9:4E","Apple Inc."},
  {"EC:2C:E2","Apple Inc."},
  {"40:BC:60","Apple Inc."},
  {"E8:36:17","Apple Inc."},
  {"9C:64:8B","Apple Inc."},
  {"34:42:62","Apple Inc."},
  {"14:D0:0D","Apple Inc."},
  {"20:79:18","Intel Corporate"},
  {"C0:BD:C8","Samsung Electronics "},
  {"64:7B:CE","Samsung Electronics "},
  {"A8:87:B3","Samsung Electronics "},
  {"6C:00:6B","Samsung Electronics "},
  {"A0:A4:C5","Intel Corporate"},
  {"F4:D1:08","Intel Corporate"},
  {"1C:FD:08","IEEE Registration Au"},
  {"70:6D:15","Cisco Systems Inc"},
  {"F0:63:F9","HUAWEI TECHNOLOGIES "},
  {"7C:C3:85","HUAWEI TECHNOLOGIES "},
  {"00:EA:BD","Cisco Systems Inc"},
  {"18:1D:EA","Intel Corporate"},
  {"18:56:80","Intel Corporate"},
  {"24:FC:E5","Samsung Electronics "},
  {"18:62:E4","Texas Instruments"},
  {"B0:8B:CF","Cisco Systems Inc"},
  {"30:A1:FA","HUAWEI TECHNOLOGIES "},
  {"70:FD:46","Samsung Electronics "},
  {"8C:83:E1","Samsung Electronics "},
  {"64:5D:86","Intel Corporate"},
  {"24:7E:51","zte corporation"},
  {"E8:B5:41","zte corporation"},
  {"88:9F:6F","Samsung Electronics "},
  {"34:12:F9","HUAWEI TECHNOLOGIES "},
  {"BC:E2:65","HUAWEI TECHNOLOGIES "},
  {"4C:D1:A1","HUAWEI TECHNOLOGIES "},
  {"88:BF:E4","HUAWEI TECHNOLOGIES "},
  {"F8:36:9B","Texas Instruments"},
  {"A0:93:51","Cisco Systems Inc"},
  {"FC:FB:FB","Cisco Systems Inc"},
  {"34:0A:98","HUAWEI TECHNOLOGIES "},
  {"64:6D:6C","HUAWEI TECHNOLOGIES "},
  {"C4:B8:B4","HUAWEI TECHNOLOGIES "},
  {"00:7E:95","Cisco Systems Inc"},
  {"40:06:A0","Texas Instruments"},
  {"80:B5:75","HUAWEI TECHNOLOGIES "},
  {"A4:BE:2B","HUAWEI TECHNOLOGIES "},
  {"68:E7:C2","Samsung Electronics "},
  {"58:B1:0F","Samsung Electronics "},
  {"A8:7D:12","HUAWEI TECHNOLOGIES "},
  {"3C:24:F0","IEEE Registration Au"},
  {"50:5D:AC","HUAWEI TECHNOLOGIES "},
  {"68:2C:7B","Cisco Systems Inc"},
  {"FC:69:47","Texas Instruments"},
  {"E0:7D:EA","Texas Instruments"},
  {"04:D3:B0","Intel Corporate"},
  {"4C:D0:CB","HUAWEI TECHNOLOGIES "},
  {"00:72:78","Cisco Systems Inc"},
  {"90:DD:5D","Apple Inc."},
  {"B4:CD:27","HUAWEI TECHNOLOGIES "},
  {"C8:19:F7","Samsung Electronics "},
  {"64:5A:ED","Apple Inc."},
  {"FC:2A:9C","Apple Inc."},
  {"A0:56:F3","Apple Inc."},
  {"54:99:63","Apple Inc."},
  {"C0:B6:58","Apple Inc."},
  {"48:A9:1C","Apple Inc."},
  {"50:BC:96","Apple Inc."},
  {"88:5F:E8","IEEE Registration Au"},
  {"F4:E1:1E","Texas Instruments"},
  {"90:94:97","HUAWEI TECHNOLOGIES "},
  {"DC:72:9B","HUAWEI TECHNOLOGIES "},
  {"A4:DA:22","IEEE Registration Au"},
  {"0C:C6:CC","HUAWEI TECHNOLOGIES "},
  {"78:58:60","HUAWEI TECHNOLOGIES "},
  {"4C:77:6D","Cisco Systems Inc"},
  {"3C:DC:BC","Samsung Electronics "},
  {"80:4E:70","Samsung Electronics "},
  {"D4:E6:B7","Samsung Electronics "},
  {"74:E1:82","Texas Instruments"},
  {"9C:43:1E","IEEE Registration Au"},
  {"E8:AB:F3","HUAWEI TECHNOLOGIES "},
  {"28:2C:02","IEEE Registration Au"},
  {"C4:84:66","Apple Inc."},
  {"34:7C:25","Apple Inc."},
  {"CC:2D:B7","Apple Inc."},
  {"5C:86:5C","Samsung Electronics "},
  {"00:24:BA","Texas Instruments"},
  {"1C:DF:52","Texas Instruments"},
  {"E4:A7:A0","Intel Corporate"},
  {"E4:BD:4B","zte corporation"},
  {"7C:01:0A","Texas Instruments"},
  {"70:1F:53","Cisco Systems Inc"},
  {"A0:4E:A7","Apple Inc."},
  {"F0:98:9D","Apple Inc."},
  {"E4:2B:34","Apple Inc."},
  {"3C:2E:F9","Apple Inc."},
  {"D8:08:31","Samsung Electronics "},
  {"50:0F:80","Cisco Systems Inc"},
  {"70:86:C1","Texas Instruments"},
  {"8C:68:C8","zte corporation"},
  {"EC:82:63","zte corporation"},
  {"6C:B7:49","HUAWEI TECHNOLOGIES "},
  {"98:9C:57","HUAWEI TECHNOLOGIES "},
  {"98:2D:68","Samsung Electronics "},
  {"34:00:8A","IEEE Registration Au"},
  {"40:A3:CC","Intel Corporate"},
  {"B0:19:C6","Apple Inc."},
  {"38:66:F0","Apple Inc."},
  {"E4:FB:5D","HUAWEI TECHNOLOGIES "},
  {"E8:68:19","HUAWEI TECHNOLOGIES "},
  {"3C:78:43","HUAWEI TECHNOLOGIES "},
  {"5C:09:79","HUAWEI TECHNOLOGIES "},
  {"30:99:35","zte corporation"},
  {"0C:72:D9","zte corporation"},
  {"80:19:34","Intel Corporate"},
  {"70:3E:AC","Apple Inc."},
  {"64:32:A8","Intel Corporate"},
  {"64:CF:D9","Texas Instruments"},
  {"8C:25:05","HUAWEI TECHNOLOGIES "},
  {"7C:2E:DD","Samsung Electronics "},
  {"3C:F7:A4","Samsung Electronics "},
  {"CC:2F:71","Intel Corporate"},
  {"70:6E:6D","Cisco Systems Inc"},
  {"9C:6F:52","zte corporation"},
  {"4C:65:A8","IEEE Registration Au"},
  {"1C:4D:70","Intel Corporate"},
  {"00:A3:D1","Cisco Systems Inc"},
  {"74:26:AC","Cisco Systems Inc"},
  {"50:33:8B","Texas Instruments"},
  {"60:14:66","zte corporation"},
  {"98:10:E8","Apple Inc."},
  {"C0:D0:12","Apple Inc."},
  {"BC:A9:20","Apple Inc."},
  {"00:11:92","Cisco Systems Inc"},
  {"48:A1:95","Apple Inc."},
  {"F8:03:77","Apple Inc."},
  {"F4:96:34","Intel Corporate"},
  {"A4:11:63","IEEE Registration Au"},
  {"DC:A4:CA","Apple Inc."},
  {"8C:8F:E9","Apple Inc."},
  {"2C:86:D2","Cisco Systems Inc"},
  {"F8:A3:4F","zte corporation"},
  {"54:25:EA","HUAWEI TECHNOLOGIES "},
  {"C8:94:BB","HUAWEI TECHNOLOGIES "},
  {"10:B1:F8","HUAWEI TECHNOLOGIES "},
  {"2C:20:0B","Apple Inc."},
  {"88:66:A5","Apple Inc."},
  {"50:0B:91","IEEE Registration Au"},
  {"38:BC:01","HUAWEI TECHNOLOGIES "},
  {"34:1E:6B","HUAWEI TECHNOLOGIES "},
  {"88:66:39","HUAWEI TECHNOLOGIES "},
  {"88:44:77","HUAWEI TECHNOLOGIES "},
  {"14:9D:09","HUAWEI TECHNOLOGIES "},
  {"00:42:5A","Cisco Systems Inc"},
  {"E0:7C:13","zte corporation"},
  {"F4:1F:88","zte corporation"},
  {"E4:7D:BD","Samsung Electronics "},
  {"00:1C:B3","Apple Inc."},
  {"1C:C0:E1","IEEE Registration Au"},
  {"24:92:0E","Samsung Electronics "},
  {"FC:42:03","Samsung Electronics "},
  {"A0:10:81","Samsung Electronics "},
  {"4C:F9:5D","HUAWEI TECHNOLOGIES "},
  {"84:21:F1","HUAWEI TECHNOLOGIES "},
  {"70:79:90","HUAWEI TECHNOLOGIES "},
  {"00:B0:E1","Cisco Systems Inc"},
  {"F0:79:60","Apple Inc."},
  {"A0:D7:95","Apple Inc."},
  {"F8:63:3F","Intel Corporate"},
  {"00:25:66","Samsung Electronics "},
  {"98:13:33","zte corporation"},
  {"04:18:0F","Samsung Electronics "},
  {"20:13:E0","Samsung Electronics "},
  {"70:F8:E7","IEEE Registration Au"},
  {"D4:2C:44","Cisco Systems Inc"},
  {"60:6B:BD","Samsung Electronics "},
  {"00:21:4C","Samsung Electronics "},
  {"00:16:6B","Samsung Electronics "},
  {"84:3D:C6","Cisco Systems Inc"},
  {"00:00:F0","Samsung Electronics "},
  {"8C:C8:CD","Samsung Electronics "},
  {"80:18:A7","Samsung Electronics "},
  {"F4:7B:5E","Samsung Electronics "},
  {"00:18:AF","Samsung Electronics "},
  {"00:1E:E1","Samsung Electronics "},
  {"00:5A:13","HUAWEI TECHNOLOGIES "},
  {"24:DB:ED","Samsung Electronics "},
  {"C4:50:06","Samsung Electronics "},
  {"D4:87:D8","Samsung Electronics "},
  {"18:46:17","Samsung Electronics "},
  {"38:0A:94","Samsung Electronics "},
  {"D0:DF:C7","Samsung Electronics "},
  {"D0:C1:B1","Samsung Electronics "},
  {"20:D3:90","Samsung Electronics "},
  {"94:01:C2","Samsung Electronics "},
  {"50:FC:9F","Samsung Electronics "},
  {"38:0B:40","Samsung Electronics "},
  {"70:F9:27","Samsung Electronics "},
  {"F0:72:8C","Samsung Electronics "},
  {"34:AA:8B","Samsung Electronics "},
  {"BC:44:86","Samsung Electronics "},
  {"A8:F2:74","Samsung Electronics "},
  {"98:84:E3","Texas Instruments"},
  {"38:D2:69","Texas Instruments"},
  {"C8:FD:19","Texas Instruments"},
  {"50:8C:B1","Texas Instruments"},
  {"B8:FF:61","Apple Inc."},
  {"2C:9D:1E","HUAWEI TECHNOLOGIES "},
  {"00:81:C4","Cisco Systems Inc"},
  {"58:E8:76","IEEE Registration Au"},
  {"F8:E6:1A","Samsung Electronics "},
  {"84:B5:41","Samsung Electronics "},
  {"00:6F:64","Samsung Electronics "},
  {"DC:66:72","Samsung Electronics "},
  {"9C:2A:83","Samsung Electronics "},
  {"1C:CA:E3","IEEE Registration Au"},
  {"E4:95:6E","IEEE Registration Au"},
  {"B4:37:D1","IEEE Registration Au"},
  {"A0:91:C8","zte corporation"},
  {"00:55:DA","IEEE Registration Au"},
  {"78:C2:C0","IEEE Registration Au"},
  {"2C:6A:6F","IEEE Registration Au"},
  {"00:B0:64","Cisco Systems Inc"},
  {"68:A0:F6","HUAWEI TECHNOLOGIES "},
  {"44:6E:E5","HUAWEI TECHNOLOGIES "},
  {"A0:60:90","Samsung Electronics "},
  {"BC:76:5E","Samsung Electronics "},
  {"B8:81:98","Intel Corporate"},
  {"D8:5B:2A","Samsung Electronics "},
  {"00:5F:86","Cisco Systems Inc"},
  {"00:F6:63","Cisco Systems Inc"},
  {"CC:D3:1E","IEEE Registration Au"},
  {"34:B3:54","HUAWEI TECHNOLOGIES "},
  {"00:62:EC","Cisco Systems Inc"},
  {"CC:16:7E","Cisco Systems Inc"},
  {"70:A2:B3","Apple Inc."},
  {"F4:0F:24","Apple Inc."},
  {"4C:57:CA","Apple Inc."},
  {"90:C1:C6","Apple Inc."},
  {"50:68:0A","HUAWEI TECHNOLOGIES "},
  {"48:E9:F1","Apple Inc."},
  {"FC:3F:7C","HUAWEI TECHNOLOGIES "},
  {"38:4C:4F","HUAWEI TECHNOLOGIES "},
  {"00:CA:E5","Cisco Systems Inc"},
  {"00:42:68","Cisco Systems Inc"},
  {"40:16:3B","Samsung Electronics "},
  {"04:A3:16","Texas Instruments"},
  {"00:78:88","Cisco Systems Inc"},
  {"50:FF:99","IEEE Registration Au"},
  {"C8:38:70","Samsung Electronics "},
  {"00:8E:73","Cisco Systems Inc"},
  {"90:03:25","HUAWEI TECHNOLOGIES "},
  {"98:E7:F5","HUAWEI TECHNOLOGIES "},
  {"1C:9E:46","Apple Inc."},
  {"9C:4F:DA","Apple Inc."},
  {"00:35:1A","Cisco Systems Inc"},
  {"00:AF:1F","Cisco Systems Inc"},
  {"C0:CC:F8","Apple Inc."},
  {"84:89:AD","Apple Inc."},
  {"00:17:5A","Cisco Systems Inc"},
  {"64:77:91","Samsung Electronics "},
  {"9C:E6:E7","Samsung Electronics "},
  {"9C:02:98","Samsung Electronics "},
  {"28:98:7B","Samsung Electronics "},
  {"0C:71:5D","Samsung Electronics "},
  {"BC:D1:1F","Samsung Electronics "},
  {"F4:42:8F","Samsung Electronics "},
  {"44:6D:6C","Samsung Electronics "},
  {"00:F4:6F","Samsung Electronics "},
  {"54:FA:3E","Samsung Electronics "},
  {"0C:89:10","Samsung Electronics "},
  {"78:AB:BB","Samsung Electronics "},
  {"D4:76:EA","zte corporation"},
  {"D8:C4:E9","Samsung Electronics "},
  {"7C:1C:F1","HUAWEI TECHNOLOGIES "},
  {"78:F5:57","HUAWEI TECHNOLOGIES "},
  {"E0:28:61","HUAWEI TECHNOLOGIES "},
  {"D0:D0:4B","HUAWEI TECHNOLOGIES "},
  {"48:00:31","HUAWEI TECHNOLOGIES "},
  {"00:DA:55","Cisco Systems Inc"},
  {"00:C2:C6","Intel Corporate"},
  {"5C:D2:E4","Intel Corporate"},
  {"28:B2:BD","Intel Corporate"},
  {"44:85:00","Intel Corporate"},
  {"0C:D2:92","Intel Corporate"},
  {"68:5D:43","Intel Corporate"},
  {"A0:36:9F","Intel Corporate"},
  {"64:D4:DA","Intel Corporate"},
  {"40:25:C2","Intel Corporate"},
  {"50:2D:A2","Intel Corporate"},
  {"78:92:9C","Intel Corporate"},
  {"4C:79:BA","Intel Corporate"},
  {"84:A6:C8","Intel Corporate"},
  {"58:91:CF","Intel Corporate"},
  {"0C:8B:FD","Intel Corporate"},
  {"84:3A:4B","Intel Corporate"},
  {"5C:51:4F","Intel Corporate"},
  {"A4:4E:31","Intel Corporate"},
  {"DC:A9:71","Intel Corporate"},
  {"58:94:6B","Intel Corporate"},
  {"00:24:D7","Intel Corporate"},
  {"00:24:D6","Intel Corporate"},
  {"00:1D:E0","Intel Corporate"},
  {"A0:A8:CD","Intel Corporate"},
  {"5C:C5:D4","Intel Corporate"},
  {"4C:EB:42","Intel Corporate"},
  {"F8:16:54","Intel Corporate"},
  {"60:6C:66","Intel Corporate"},
  {"4C:80:93","Intel Corporate"},
  {"AC:72:89","Intel Corporate"},
  {"00:1E:64","Intel Corporate"},
  {"00:21:5C","Intel Corporate"},
  {"00:21:6B","Intel Corporate"},
  {"00:22:FB","Intel Corporate"},
  {"00:15:17","Intel Corporate"},
  {"3C:FD:FE","Intel Corporate"},
  {"A4:C4:94","Intel Corporate"},
  {"90:2E:1C","Intel Corporate"},
  {"A4:34:D9","Intel Corporate"},
  {"00:17:83","Texas Instruments"},
  {"34:B1:F7","Texas Instruments"},
  {"90:D7:EB","Texas Instruments"},
  {"78:DE:E4","Texas Instruments"},
  {"00:18:33","Texas Instruments"},
  {"00:18:34","Texas Instruments"},
  {"00:17:E3","Texas Instruments"},
  {"00:18:30","Texas Instruments"},
  {"00:23:D4","Texas Instruments"},
  {"C0:E4:22","Texas Instruments"},
  {"D0:07:90","Texas Instruments"},
  {"3C:7D:B1","Texas Instruments"},
  {"F4:FC:32","Texas Instruments"},
  {"CC:46:D6","Cisco Systems Inc"},
  {"00:41:D2","Cisco Systems Inc"},
  {"0C:D7:46","Apple Inc."},
  {"60:A3:7D","Apple Inc."},
  {"68:DB:CA","Apple Inc."},
  {"08:66:98","Apple Inc."},
  {"BC:54:36","Apple Inc."},
  {"04:4B:ED","Apple Inc."},
  {"6C:8D:C1","Apple Inc."},
  {"2C:AB:00","HUAWEI TECHNOLOGIES "},
  {"A8:CA:7B","HUAWEI TECHNOLOGIES "},
  {"58:AC:78","Cisco Systems Inc"},
  {"FC:FF:AA","IEEE Registration Au"},
  {"00:13:02","Intel Corporate"},
  {"90:60:F1","Apple Inc."},
  {"EC:4D:47","HUAWEI TECHNOLOGIES "},
  {"A0:8D:16","HUAWEI TECHNOLOGIES "},
  {"08:18:1A","zte corporation"},
  {"00:1E:73","zte corporation"},
  {"00:15:EB","zte corporation"},
  {"EC:CB:30","HUAWEI TECHNOLOGIES "},
  {"F4:DC:F9","HUAWEI TECHNOLOGIES "},
  {"00:66:4B","HUAWEI TECHNOLOGIES "},
  {"9C:C1:72","HUAWEI TECHNOLOGIES "},
  {"24:7F:3C","HUAWEI TECHNOLOGIES "},
  {"C8:D1:5E","HUAWEI TECHNOLOGIES "},
  {"F4:55:9C","HUAWEI TECHNOLOGIES "},
  {"80:B6:86","HUAWEI TECHNOLOGIES "},
  {"10:C6:1F","HUAWEI TECHNOLOGIES "},
  {"CC:96:A0","HUAWEI TECHNOLOGIES "},
  {"58:1F:28","HUAWEI TECHNOLOGIES "},
  {"C0:70:09","HUAWEI TECHNOLOGIES "},
  {"80:38:BC","HUAWEI TECHNOLOGIES "},
  {"C4:07:2F","HUAWEI TECHNOLOGIES "},
  {"F4:8E:92","HUAWEI TECHNOLOGIES "},
  {"24:1F:A0","HUAWEI TECHNOLOGIES "},
  {"70:54:F5","HUAWEI TECHNOLOGIES "},
  {"90:17:AC","HUAWEI TECHNOLOGIES "},
  {"18:C5:8A","HUAWEI TECHNOLOGIES "},
  {"34:CD:BE","HUAWEI TECHNOLOGIES "},
  {"D8:49:0B","HUAWEI TECHNOLOGIES "},
  {"F8:01:13","HUAWEI TECHNOLOGIES "},
  {"A4:99:47","HUAWEI TECHNOLOGIES "},
  {"30:87:30","HUAWEI TECHNOLOGIES "},
  {"9C:28:EF","HUAWEI TECHNOLOGIES "},
  {"00:60:83","Cisco Systems Inc"},
  {"00:60:09","Cisco Systems Inc"},
  {"00:06:7C","Cisco Systems Inc"},
  {"00:E0:F7","Cisco Systems Inc"},
  {"00:50:73","Cisco Systems Inc"},
  {"00:90:0C","Cisco Systems Inc"},
  {"00:90:5F","Cisco Systems Inc"},
  {"00:10:0B","Cisco Systems Inc"},
  {"00:17:3B","Cisco Systems Inc"},
  {"00:10:7B","Cisco Systems Inc"},
  {"00:50:E2","Cisco Systems Inc"},
  {"08:00:28","Texas Instruments"},
  {"40:5F:C2","Texas Instruments"},
  {"20:CD:39","Texas Instruments"},
  {"B4:99:4C","Texas Instruments"},
  {"E4:D3:F1","Cisco Systems Inc"},
  {"84:78:AC","Cisco Systems Inc"},
  {"04:DA:D2","Cisco Systems Inc"},
  {"F0:29:29","Cisco Systems Inc"},
  {"20:BB:C0","Cisco Systems Inc"},
  {"4C:4E:35","Cisco Systems Inc"},
  {"00:90:A6","Cisco Systems Inc"},
  {"00:90:86","Cisco Systems Inc"},
  {"00:50:80","Cisco Systems Inc"},
  {"EC:24:B8","Texas Instruments"},
  {"7C:EC:79","Texas Instruments"},
  {"68:9E:19","Texas Instruments"},
  {"E0:E5:CF","Texas Instruments"},
  {"C4:14:3C","Cisco Systems Inc"},
  {"3C:08:F6","Cisco Systems Inc"},
  {"78:BA:F9","Cisco Systems Inc"},
  {"50:1C:BF","Cisco Systems Inc"},
  {"B0:00:B4","Cisco Systems Inc"},
  {"54:4A:00","Cisco Systems Inc"},
  {"00:E1:6D","Cisco Systems Inc"},
  {"BC:16:65","Cisco Systems Inc"},
  {"F8:72:EA","Cisco Systems Inc"},
  {"D0:C7:89","Cisco Systems Inc"},
  {"F8:4F:57","Cisco Systems Inc"},
  {"7C:69:F6","Cisco Systems Inc"},
  {"78:DA:6E","Cisco Systems Inc"},
  {"E0:D1:73","Cisco Systems Inc"},
  {"E0:89:9D","Cisco Systems Inc"},
  {"C4:72:95","Cisco Systems Inc"},
  {"B8:78:2E","Apple Inc."},
  {"00:05:02","Apple Inc."},
  {"34:BD:C8","Cisco Systems Inc"},
  {"DC:EB:94","Cisco Systems Inc"},
  {"84:B5:17","Cisco Systems Inc"},
  {"18:8B:9D","Cisco Systems Inc"},
  {"E4:AA:5D","Cisco Systems Inc"},
  {"98:03:D8","Apple Inc."},
  {"D8:9E:3F","Apple Inc."},
  {"B8:C7:5D","Apple Inc."},
  {"0C:74:C2","Apple Inc."},
  {"90:84:0D","Apple Inc."},
  {"E8:06:88","Apple Inc."},
  {"7C:C5:37","Apple Inc."},
  {"78:CA:39","Apple Inc."},
  {"18:E7:F4","Apple Inc."},
  {"70:CD:60","Apple Inc."},
  {"8C:7B:9D","Apple Inc."},
  {"00:22:41","Apple Inc."},
  {"00:26:4A","Apple Inc."},
  {"04:1E:64","Apple Inc."},
  {"00:0A:95","Apple Inc."},
  {"00:11:24","Apple Inc."},
  {"CC:78:5F","Apple Inc."},
  {"88:CB:87","Apple Inc."},
  {"68:5B:35","Apple Inc."},
  {"2C:B4:3A","Apple Inc."},
  {"68:9C:70","Apple Inc."},
  {"38:0F:4A","Apple Inc."},
  {"44:4C:0C","Apple Inc."},
  {"B4:F0:AB","Apple Inc."},
  {"80:92:9F","Apple Inc."},
  {"9C:04:EB","Apple Inc."},
  {"5C:96:9D","Apple Inc."},
  {"30:10:E4","Apple Inc."},
  {"A8:86:DD","Apple Inc."},
  {"F0:C1:F1","Apple Inc."},
  {"84:38:35","Apple Inc."},
  {"8C:00:6D","Apple Inc."},
  {"5C:95:AE","Apple Inc."},
  {"84:29:99","Apple Inc."},
  {"74:E2:F5","Apple Inc."},
  {"E0:C9:7A","Apple Inc."},
  {"A8:96:8A","Apple Inc."},
  {"F4:1B:A1","Apple Inc."},
  {"04:15:52","Apple Inc."},
  {"68:A8:6D","Apple Inc."},
  {"7C:C3:A1","Apple Inc."},
  {"70:73:CB","Apple Inc."},
  {"90:72:40","Apple Inc."},
  {"F8:27:93","Apple Inc."},
  {"40:30:04","Apple Inc."},
  {"60:C5:47","Apple Inc."},
  {"EC:85:2F","Apple Inc."},
  {"00:F4:B9","Apple Inc."},
  {"3C:AB:8E","Apple Inc."},
  {"60:92:17","Apple Inc."},
  {"84:B1:53","Apple Inc."},
  {"E0:66:78","Apple Inc."},
  {"48:D7:05","Apple Inc."},
  {"68:D9:3C","Apple Inc."},
  {"00:F7:6F","Apple Inc."},
  {"C8:85:50","Apple Inc."},
  {"E0:B5:2D","Apple Inc."},
  {"A4:31:35","Apple Inc."},
  {"70:14:A6","Apple Inc."},
  {"98:5A:EB","Apple Inc."},
  {"78:D7:5F","Apple Inc."},
  {"4C:7C:5F","Apple Inc."},
  {"68:64:4B","Apple Inc."},
  {"C8:1E:E7","Apple Inc."},
  {"6C:94:F8","Apple Inc."},
  {"90:8D:6C","Apple Inc."},
  {"B8:09:8A","Apple Inc."},
  {"C0:CE:CD","Apple Inc."},
  {"60:D9:C7","Apple Inc."},
  {"A4:B8:05","Apple Inc."},
  {"5C:AD:CF","Apple Inc."},
  {"BC:6C:21","Apple Inc."},
  {"2C:AE:2B","Samsung Electronics "},
  {"C8:69:CD","Apple Inc."},
  {"F8:98:B9","HUAWEI TECHNOLOGIES "},
  {"F4:0E:22","Samsung Electronics "},
  {"C0:11:73","Samsung Electronics "},
  {"BC:E6:3F","Samsung Electronics "},
  {"7C:91:22","Samsung Electronics "},
  {"AC:BC:32","Apple Inc."},
  {"54:4E:90","Apple Inc."},
  {"28:27:BF","Samsung Electronics "},
  {"30:0C:23","zte corporation"},
  {"F4:B8:A7","zte corporation"},
  {"44:F4:36","zte corporation"},
  {"FC:E3:3C","HUAWEI TECHNOLOGIES "},
  {"8C:BF:A6","Samsung Electronics "},
  {"BC:14:85","Samsung Electronics "},
  {"C8:A8:23","Samsung Electronics "},
  {"B0:C5:59","Samsung Electronics "},
  {"78:31:2B","zte corporation"},
  {"34:4D:EA","zte corporation"},
  {"4C:16:F1","zte corporation"},
  {"EC:1D:7F","zte corporation"},
  {"08:3D:88","Samsung Electronics "},
  {"10:92:66","Samsung Electronics "},
  {"60:8F:5C","Samsung Electronics "},
  {"A4:7E:39","zte corporation"},
  {"0C:12:62","zte corporation"},
  {"98:6C:F5","zte corporation"},
  {"4C:CB:F5","zte corporation"},
  {"78:E8:B6","zte corporation"},
  {"F0:84:C9","zte corporation"},
  {"E0:C3:F3","zte corporation"},
  {"F4:6D:E2","zte corporation"},
  {"0C:D9:96","Cisco Systems Inc"},
  {"10:BD:18","Cisco Systems Inc"},
  {"D8:67:D9","Cisco Systems Inc"},
  {"A4:4C:11","Cisco Systems Inc"},
  {"2C:36:F8","Cisco Systems Inc"},
  {"C8:F9:F9","Cisco Systems Inc"},
  {"A4:56:30","Cisco Systems Inc"},
  {"28:94:0F","Cisco Systems Inc"},
  {"0C:85:25","Cisco Systems Inc"},
  {"64:D9:89","Cisco Systems Inc"},
  {"20:37:06","Cisco Systems Inc"},
  {"E8:BA:70","Cisco Systems Inc"},
  {"B8:BE:BF","Cisco Systems Inc"},
  {"1C:AA:07","Cisco Systems Inc"},
  {"44:E4:D9","Cisco Systems Inc"},
  {"C0:62:6B","Cisco Systems Inc"},
  {"04:C5:A4","Cisco Systems Inc"},
  {"50:3D:E5","Cisco Systems Inc"},
  {"8C:B6:4F","Cisco Systems Inc"},
  {"B4:14:89","Cisco Systems Inc"},
  {"6C:50:4D","Cisco Systems Inc"},
  {"1C:DF:0F","Cisco Systems Inc"},
  {"68:BD:AB","Cisco Systems Inc"},
  {"DC:7B:94","Cisco Systems Inc"},
  {"D0:D0:FD","Cisco Systems Inc"},
  {"28:93:FE","Cisco Systems Inc"},
  {"00:26:99","Cisco Systems Inc"},
  {"00:26:CB","Cisco Systems Inc"},
  {"00:25:B5","Cisco Systems Inc"},
  {"00:24:F7","Cisco Systems Inc"},
  {"00:24:50","Cisco Systems Inc"},
  {"00:24:51","Cisco Systems Inc"},
  {"00:24:14","Cisco Systems Inc"},
  {"00:23:EA","Cisco Systems Inc"},
  {"00:23:5E","Cisco Systems Inc"},
  {"00:23:33","Cisco Systems Inc"},
  {"00:22:BD","Cisco Systems Inc"},
  {"00:23:05","Cisco Systems Inc"},
  {"00:22:0D","Cisco Systems Inc"},
  {"00:21:A0","Cisco Systems Inc"},
  {"00:21:1B","Cisco Systems Inc"},
  {"00:1F:CA","Cisco Systems Inc"},
  {"00:1E:F6","Cisco Systems Inc"},
  {"00:1E:BE","Cisco Systems Inc"},
  {"00:1E:BD","Cisco Systems Inc"},
  {"00:1E:4A","Cisco Systems Inc"},
  {"00:1E:79","Cisco Systems Inc"},
  {"00:1D:A2","Cisco Systems Inc"},
  {"00:1E:13","Cisco Systems Inc"},
  {"00:1D:46","Cisco Systems Inc"},
  {"00:1C:F9","Cisco Systems Inc"},
  {"00:1C:58","Cisco Systems Inc"},
  {"00:1C:0E","Cisco Systems Inc"},
  {"00:1B:D4","Cisco Systems Inc"},
  {"00:1B:54","Cisco Systems Inc"},
  {"00:1A:6D","Cisco Systems Inc"},
  {"00:1A:6C","Cisco Systems Inc"},
  {"00:1A:30","Cisco Systems Inc"},
  {"00:18:B9","Cisco Systems Inc"},
  {"00:19:2F","Cisco Systems Inc"},
  {"00:19:07","Cisco Systems Inc"},
  {"00:18:74","Cisco Systems Inc"},
  {"00:18:19","Cisco Systems Inc"},
  {"00:17:95","Cisco Systems Inc"},
  {"00:17:59","Cisco Systems Inc"},
  {"00:17:0F","Cisco Systems Inc"},
  {"00:15:FA","Cisco Systems Inc"},
  {"00:15:C6","Cisco Systems Inc"},
  {"00:15:62","Cisco Systems Inc"},
  {"00:14:F2","Cisco Systems Inc"},
  {"00:14:A8","Cisco Systems Inc"},
  {"00:14:1C","Cisco Systems Inc"},
  {"00:13:C4","Cisco Systems Inc"},
  {"00:13:7F","Cisco Systems Inc"},
  {"00:11:BC","Cisco Systems Inc"},
  {"00:0D:ED","Cisco Systems Inc"},
  {"00:0D:BC","Cisco Systems Inc"},
  {"00:0B:FD","Cisco Systems Inc"},
  {"00:0B:BE","Cisco Systems Inc"},
  {"00:0B:85","Cisco Systems Inc"},
  {"00:09:E8","Cisco Systems Inc"},
  {"00:09:E9","Cisco Systems Inc"},
  {"00:09:43","Cisco Systems Inc"},
  {"00:08:7D","Cisco Systems Inc"},
  {"00:08:7C","Cisco Systems Inc"},
  {"00:07:4F","Cisco Systems Inc"},
  {"00:06:28","Cisco Systems Inc"},
  {"00:05:DD","Cisco Systems Inc"},
  {"00:05:9B","Cisco Systems Inc"},
  {"00:05:DC","Cisco Systems Inc"},
  {"00:05:00","Cisco Systems Inc"},
  {"00:04:9A","Cisco Systems Inc"},
  {"00:04:4D","Cisco Systems Inc"},
  {"00:04:6D","Cisco Systems Inc"},
  {"00:04:28","Cisco Systems Inc"},
  {"00:03:32","Cisco Systems Inc"},
  {"00:03:9F","Cisco Systems Inc"},
  {"00:02:7E","Cisco Systems Inc"},
  {"00:02:16","Cisco Systems Inc"},
  {"00:02:4A","Cisco Systems Inc"},
  {"00:01:97","Cisco Systems Inc"},
  {"00:D0:90","Cisco Systems Inc"},
  {"00:D0:58","Cisco Systems Inc"},
  {"00:50:3E","Cisco Systems Inc"},
  {"84:BB:26","Texas Instruments"},
  {"EC:9A:34","Texas Instruments"},
  {"A4:F8:41","Apple Inc."},
  {"A0:52:72","Apple Inc."},
  {"34:B1:EB","Apple Inc."},
  {"20:04:84","Apple Inc."},
  {"F8:7D:3F","Huawei Device Co. L"},
  {"90:A5:7D","Huawei Device Co. L"},
  {"FC:51:B5","HUAWEI TECHNOLOGIES "},
  {"DC:E5:D8","zte corporation"},
  {"68:94:4A","zte corporation"},
  {"74:33:E9","zte corporation"},
  {"40:B7:0E","Huawei Device Co. L"},
  {"9C:B4:00","zte corporation"},
  {"0C:D5:D3","Cisco Systems Inc"},
  {"BC:4C:78","HUAWEI TECHNOLOGIES "},
  {"D4:5F:7A","HUAWEI TECHNOLOGIES "},
  {"F8:71:A6","Apple Inc."},
  {"78:A7:C7","Apple Inc."},
  {"98:FE:E1","Apple Inc."},
  {"D0:C0:50","Apple Inc."},
  {"84:94:37","Apple Inc."},
  {"2C:81:BF","Apple Inc."},
  {"28:34:FF","Apple Inc."},
  {"10:06:48","IEEE Registration Au"},
  {"4C:4C:D8","zte corporation"},
  {"D4:F3:2D","Intel Corporate"},
  {"2C:7B:A0","Intel Corporate"},
  {"FC:8A:F7","zte corporation"},
  {"30:8E:CF","HUAWEI TECHNOLOGIES "},
  {"D8:29:F8","HUAWEI TECHNOLOGIES "},
  {"78:39:2D","IEEE Registration Au"},
  {"D0:3E:07","Apple Inc."},
  {"50:B1:27","Apple Inc."},
  {"F8:FB:90","Texas Instruments"},
  {"44:6B:1F","Texas Instruments"},
  {"F0:10:A5","Texas Instruments"},
  {"28:AF:42","Samsung Electronics "},
  {"C0:63:80","Texas Instruments"},
  {"3C:90:E0","HUAWEI TECHNOLOGIES "},
  {"70:73:62","HUAWEI TECHNOLOGIES "},
  {"30:A3:0F","HUAWEI TECHNOLOGIES "},
  {"30:8D:D4","HUAWEI TECHNOLOGIES "},
  {"E4:37:9F","Cisco Systems Inc"},
  {"60:6B:B3","zte corporation"},
  {"E8:F0:85","HUAWEI TECHNOLOGIES "},
  {"3C:36:6A","HUAWEI TECHNOLOGIES "},
  {"EC:5A:A3","Huawei Device Co. L"},
  {"98:87:6C","Huawei Device Co. L"},
  {"0C:83:06","Huawei Device Co. L"},
  {"F0:ED:19","zte corporation"},
  {"04:6E:CB","zte corporation"},
  {"28:22:1E","HUAWEI TECHNOLOGIES "},
  {"0C:0A:DF","Texas Instruments"},
  {"DC:BE:04","Texas Instruments"},
  {"64:BA:A4","zte corporation"},
  {"C4:57:CD","HUAWEI TECHNOLOGIES "},
  {"BC:BB:58","Apple Inc."},
  {"30:3B:7C","Apple Inc."},
  {"00:81:2A","Apple Inc."},
  {"1C:E2:09","Apple Inc."},
  {"CC:6A:33","Cisco Systems Inc"},
  {"40:D1:60","Apple Inc."},
  {"94:9F:8B","zte corporation"},
  {"90:15:64","IEEE Registration Au"},
  {"D4:7F:35","Cisco Systems Inc"},
  {"30:C6:AB","zte corporation"},
  {"48:E6:63","IEEE Registration Au"},
  {"44:C5:32","HUAWEI TECHNOLOGIES "},
  {"30:D4:E2","HUAWEI TECHNOLOGIES "},
  {"48:49:82","Huawei Device Co. L"},
  {"28:36:F0","Huawei Device Co. L"},
  {"1C:13:FA","Huawei Device Co. L"},
  {"48:35:84","Huawei Device Co. L"},
  {"88:F6:DC","Huawei Device Co. L"},
  {"D4:95:5D","zte corporation"},
  {"9C:66:97","Cisco Systems Inc"},
  {"D0:E5:81","Apple Inc."},
  {"94:0B:CD","Apple Inc."},
  {"1C:3C:78","Apple Inc."},
  {"E4:5B:B3","zte corporation"},
  {"C4:B1:D9","HUAWEI TECHNOLOGIES "},
  {"70:70:13","HUAWEI TECHNOLOGIES "},
  {"C8:FF:BF","IEEE Registration Au"},
  {"C4:47:4E","Intel Corporate"},
  {"08:B4:D2","Intel Corporate"},
  {"5C:B4:7E","Intel Corporate"},
  {"38:AA:20","zte corporation"},
  {"2C:ED:89","HUAWEI TECHNOLOGIES "},
  {"80:05:18","HUAWEI TECHNOLOGIES "},
  {"70:6A:C9","zte corporation"},
  {"94:0D:4B","Cisco Systems Inc"},
  {"04:E3:87","Cisco Systems Inc"},
  {"BC:41:A0","zte corporation"},
  {"D8:3B:DA","Espressif Inc."},
  {"60:F5:49","Apple Inc."},
  {"10:DA:63","Apple Inc."},
  {"8C:08:AA","Apple Inc."},
  {"F4:A3:10","Apple Inc."},
  {"3C:3B:77","Apple Inc."},
  {"E8:4A:78","Apple Inc."},
  {"74:02:E1","Texas Instruments"},
  {"48:A1:70","Cisco Systems Inc"},
  {"A0:0E:98","HUAWEI TECHNOLOGIES "},
  {"04:4B:B1","Huawei Device Co. L"},
  {"F0:D7:EE","Huawei Device Co. L"},
  {"F4:5B:29","HUAWEI TECHNOLOGIES "},
  {"34:96:71","HUAWEI TECHNOLOGIES "},
  {"34:46:63","IEEE Registration Au"},
  {"2C:E3:8E","Cisco Systems Inc"},
  {"6C:1F:8A","Apple Inc."},
  {"6C:3A:FF","Apple Inc."},
  {"EC:97:A2","Apple Inc."},
  {"44:9E:8B","Apple Inc."},
  {"E0:C3:EA","Apple Inc."},
  {"4C:39:46","Samsung Electronics "},
  {"24:0A:3F","Samsung Electronics "},
  {"20:3B:67","Samsung Electronics "},
  {"24:60:B3","Samsung Electronics "},
  {"F4:20:55","IEEE Registration Au"},
  {"24:86:25","IEEE Registration Au"},
  {"B0:81:84","Espressif Inc."},
  {"74:3C:24","HUAWEI TECHNOLOGIES "},
  {"B8:D4:C3","HUAWEI TECHNOLOGIES "},
  {"00:A9:1D","HUAWEI TECHNOLOGIES "},
  {"E8:62:BE","Intel Corporate"},
  {"B4:A1:0A","Huawei Device Co. L"},
  {"F0:BD:EE","Huawei Device Co. L"},
  {"8C:4F:00","Espressif Inc."},
  {"E8:08:AF","zte corporation"},
  {"04:CB:01","Samsung Electronics "},
  {"E4:7F:3C","zte corporation"},
  {"C4:D8:D4","HUAWEI TECHNOLOGIES "},
  {"EC:1D:53","HUAWEI TECHNOLOGIES "},
  {"70:6E:10","HUAWEI TECHNOLOGIES "},
  {"B8:22:0C","Apple Inc."},
  {"9C:A9:C5","Apple Inc."},
  {"F0:27:A0","Apple Inc."},
  {"84:0F:4C","Apple Inc."},
  {"A0:D9:1A","Texas Instruments"},
  {"C0:4A:0E","Texas Instruments"},
  {"D4:06:0F","Texas Instruments"},
  {"9C:61:D7","HUAWEI TECHNOLOGIES "},
  {"98:4E:8A","Samsung Electronics "},
  {"4C:01:F7","Cisco Systems Inc"},
  {"3C:76:25","zte corporation"},
  {"60:B0:E8","Huawei Device Co. L"},
  {"B8:3C:20","Huawei Device Co. L"},
  {"B8:1E:9E","HUAWEI TECHNOLOGIES "},
  {"9C:97:93","HUAWEI TECHNOLOGIES "},
  {"48:D6:82","zte corporation"},
  {"24:DE:EB","HUAWEI TECHNOLOGIES "},
  {"A4:F9:21","Apple Inc."},
  {"FC:A5:C8","Apple Inc."},
  {"7C:D2:DA","Apple Inc."},
  {"80:AF:19","Apple Inc."},
  {"AC:16:DE","Intel Corporate"},
  {"D0:57:7E","Intel Corporate"},
  {"94:A9:90","Espressif Inc."},
  {"D4:5F:2C","zte corporation"},
  {"FC:4E:6D","HUAWEI TECHNOLOGIES "},
  {"F4:24:8B","HUAWEI TECHNOLOGIES "},
  {"44:E5:9B","HUAWEI TECHNOLOGIES "},
  {"54:DD:4F","Samsung Electronics "},
  {"74:F6:7A","Samsung Electronics "},
  {"A0:56:2C","Samsung Electronics "},
  {"0C:8B:A2","HUAWEI TECHNOLOGIES "},
  {"7C:36:26","HUAWEI TECHNOLOGIES "},
  {"A0:B0:BD","Samsung Electronics "},
  {"D4:E3:C5","zte corporation"},
  {"34:F5:D7","Huawei Device Co. L"},
  {"DC:42:C8","Huawei Device Co. L"},
  {"A4:C3:4E","Texas Instruments"},
  {"74:29:81","Texas Instruments"},
  {"D0:85:43","Cisco Systems Inc"},
  {"B0:18:31","Apple Inc."},
  {"D0:4D:86","Apple Inc."},
  {"F4:CB:E7","Apple Inc."},
  {"5C:9B:A6","Apple Inc."},
  {"38:C4:3A","Apple Inc."},
  {"5C:7D:AE","zte corporation"},
  {"A4:59:D3","IEEE Registration Au"},
  {"D8:74:DF","HUAWEI TECHNOLOGIES "},
  {"78:DA:AF","HUAWEI TECHNOLOGIES "},
  {"BC:A2:31","HUAWEI TECHNOLOGIES "},
  {"F0:03:BC","Cisco Systems Inc"},
  {"28:92:00","Intel Corporate"},
  {"0C:B7:8E","Huawei Device Co. L"},
  {"68:4C:25","Huawei Device Co. L"},
  {"D4:AB:61","Intel Corporate"},
  {"B8:F7:75","Intel Corporate"},
  {"10:0D:8C","Huawei Device Co. L"},
  {"FC:93:1D","HUAWEI TECHNOLOGIES "},
  {"1C:99:DB","HUAWEI TECHNOLOGIES "},
  {"B4:7B:1A","HUAWEI TECHNOLOGIES "},
  {"98:3C:8C","Apple Inc."},
  {"A4:09:87","Apple Inc."},
  {"4C:9F:F1","Apple Inc."},
  {"40:79:11","Apple Inc."},
  {"6C:41:DE","HUAWEI TECHNOLOGIES "},
  {"8C:A5:CF","HUAWEI TECHNOLOGIES "},
  {"C0:C7:DB","Apple Inc."},
  {"08:0F:E5","Cisco Systems Inc"},
  {"FC:E1:A6","HUAWEI TECHNOLOGIES "},
  {"0C:07:F3","HUAWEI TECHNOLOGIES "},
  {"98:24:7B","HUAWEI TECHNOLOGIES "},
  {"58:83:36","HUAWEI TECHNOLOGIES "},
  {"50:78:7D","Espressif Inc."},
  {"FC:6D:77","Intel Corporate"},
  {"E0:E2:58","Intel Corporate"},
  {"38:18:68","Intel Corporate"},
  {"88:7A:BC","Cisco Systems Inc"},
  {"7C:B3:53","Cisco Systems Inc"},
  {"B4:39:4C","HUAWEI TECHNOLOGIES "},
  {"C0:DA:5E","Huawei Device Co. L"},
  {"98:88:6C","Huawei Device Co. L"},
  {"24:27:E5","Huawei Device Co. L"},
  {"E0:0D:EE","Huawei Device Co. L"},
  {"0C:B5:B3","Huawei Device Co. L"},
  {"E8:79:A3","Cisco Systems Inc"},
  {"E0:2A:66","Cisco Systems Inc"},
  {"F4:FC:49","zte corporation"},
  {"04:55:B8","HUAWEI TECHNOLOGIES "},
  {"80:54:2D","Samsung Electronics "},
  {"24:A4:52","Samsung Electronics "},
  {"5C:DC:49","Samsung Electronics "},
  {"10:52:BD","HUAWEI TECHNOLOGIES "},
  {"B8:1D:1F","HUAWEI TECHNOLOGIES "},
  {"3C:34:64","Apple Inc."},
  {"88:D5:46","Apple Inc."},
  {"2C:DF:68","Apple Inc."},
  {"D8:9A:0D","zte corporation"},
  {"B4:7C:A6","zte corporation"},
  {"08:B3:D6","Huawei Device Co. L"},
  {"78:2B:60","Huawei Device Co. L"},
  {"70:B5:1A","Huawei Device Co. L"},
  {"FC:79:DD","Huawei Device Co. L"},
  {"58:72:C9","zte corporation"},
  {"30:FE:FA","Cisco Systems Inc"},
  {"6C:4F:A1","Cisco Systems Inc"},
  {"48:CA:68","Apple Inc."},
  {"74:77:86","Apple Inc."},
  {"A8:C4:07","HUAWEI TECHNOLOGIES "},
  {"50:8D:62","HUAWEI TECHNOLOGIES "},
  {"DC:12:1D","HUAWEI TECHNOLOGIES "},
  {"40:EB:21","HUAWEI TECHNOLOGIES "},
  {"68:FE:71","Espressif Inc."},
  {"78:78:35","IEEE Registration Au"},
  {"BC:D2:2C","Intel Corporate"},
  {"54:78:F0","zte corporation"},
  {"74:F4:41","Samsung Electronics "},
  {"E0:3A:AA","Intel Corporate"},
  {"20:E7:C8","Espressif Inc."},
  {"34:B5:F3","IEEE Registration Au"},
  {"E4:89:CA","Cisco Systems Inc"},
  {"14:BC:68","Cisco Systems Inc"},
  {"08:D9:45","HUAWEI TECHNOLOGIES "},
  {"64:2E:41","HUAWEI TECHNOLOGIES "},
  {"9C:C3:94","Apple Inc."},
  {"4C:AD:35","Apple Inc."},
  {"E0:26:11","Apple Inc."},
  {"F4:97:9D","IEEE Registration Au"},
  {"88:54:6B","Texas Instruments"},
  {"D4:A2:54","HUAWEI TECHNOLOGIES "},
  {"EC:81:52","HUAWEI TECHNOLOGIES "},
  {"78:11:9D","Cisco Systems Inc"},
  {"18:B0:A4","zte corporation"},
  {"AC:EB:E6","Espressif Inc."},
  {"C4:16:8F","Apple Inc."},
  {"F8:2A:E2","Apple Inc."},
  {"E0:CD:B8","Huawei Device Co. L"},
  {"B4:E5:C5","Huawei Device Co. L"},
  {"08:7C:43","Huawei Device Co. L"},
  {"70:E9:97","HUAWEI TECHNOLOGIES "},
  {"08:16:E3","HUAWEI TECHNOLOGIES "},
  {"C8:34:E5","Cisco Systems Inc"},
  {"98:3F:A4","zte corporation"},
  {"80:61:32","Cisco Systems Inc"},
  {"54:36:31","Intel Corporate"},
  {"84:92:65","Intel Corporate"},
  {"90:B0:21","Intel Corporate"},
  {"94:53:FF","Intel Corporate"},
  {"E0:C9:32","Intel Corporate"},
  {"60:A9:54","Cisco Systems Inc"},
  {"44:1A:5C","Cisco Systems Inc"},
  {"68:2A:DD","zte corporation"},
  {"9C:DF:8A","HUAWEI TECHNOLOGIES "},
  {"FC:A2:7E","HUAWEI TECHNOLOGIES "},
  {"94:5A:EA","HUAWEI TECHNOLOGIES "},
  {"74:8D:AA","HUAWEI TECHNOLOGIES "},
  {"00:92:35","Apple Inc."},
  {"F0:2F:BA","Apple Inc."},
  {"74:14:D0","Apple Inc."},
  {"3C:FB:02","Apple Inc."},
  {"90:35:A2","Apple Inc."},
  {"04:B5:B2","Apple Inc."},
  {"F4:78:AC","Apple Inc."},
  {"54:56:18","Huawei Device Co. L"},
  {"5C:51:36","Samsung Electronics "},
  {"04:B2:47","Espressif Inc."},
  {"B4:BF:E9","Espressif Inc."},
  {"B4:38:36","HUAWEI TECHNOLOGIES "},
  {"B0:42:B7","HUAWEI TECHNOLOGIES "},
  {"80:0D:3F","Samsung Electronics "},
  {"BC:27:7A","Samsung Electronics "},
  {"7C:87:67","Cisco Systems Inc"},
  {"14:19:23","Cisco Systems Inc"},
  {"C4:49:1B","Apple Inc."},
  {"80:47:15","Apple Inc."},
  {"7C:D1:AD","Apple Inc."},
  {"30:A0:33","Apple Inc."},
  {"20:9B:DD","HUAWEI TECHNOLOGIES "},
  {"3C:65:D1","HUAWEI TECHNOLOGIES "},
  {"80:77:86","IEEE Registration Au"},
  {"AC:27:6E","Espressif Inc."},
  {"88:F1:55","Espressif Inc."},
  {"F4:A1:57","Huawei Device Co. L"},
  {"A8:72:4D","Intel Corporate"},
  {"64:57:BA","Intel Corporate"},
  {"34:D7:F5","IEEE Registration Au"},
  {"34:3D:A9","HUAWEI TECHNOLOGIES "},
  {"C4:7B:E3","HUAWEI TECHNOLOGIES "},
  {"A8:61:EC","Texas Instruments"},
  {"74:6A:84","Texas Instruments"},
  {"F0:0C:51","zte corporation"},
  {"84:7C:EE","Cisco Systems Inc"},
  {"18:C3:E4","IEEE Registration Au"},
  {"A8:5F:61","Apple Inc."},
  {"C4:F4:45","Apple Inc."},
  {"58:56:AA","Apple Inc."},
  {"F8:CB:15","Apple Inc."},
  {"78:45:DC","HUAWEI TECHNOLOGIES "},
  {"10:49:0E","HUAWEI TECHNOLOGIES "},
  {"D4:CE:40","Apple Inc."},
  {"88:70:15","Apple Inc."},
  {"D8:62:CA","Cisco Systems Inc"},
  {"44:78:31","HUAWEI TECHNOLOGIES "},
  {"38:B1:4E","IEEE Registration Au"},
  {"F4:1A:F7","zte corporation"},
  {"DC:9D:ED","Samsung Electronics "},
  {"34:C2:32","Samsung Electronics "},
  {"9C:F2:7E","Samsung Electronics "},
  {"F0:A4:EA","Huawei Device Co. L"},
  {"A8:F0:7C","Huawei Device Co. L"},
  {"BC:B3:0E","Cisco Systems Inc"},
  {"CC:E7:DE","IEEE Registration Au"},
  {"80:99:CF","Texas Instruments"},
  {"0C:FE:E5","Texas Instruments"},
  {"A4:4F:3E","IEEE Registration Au"},
  {"40:0E:B9","HUAWEI TECHNOLOGIES "},
  {"08:DD:82","HUAWEI TECHNOLOGIES "},
  {"9C:09:CA","Huawei Device Co. L"},
  {"5C:85:05","Huawei Device Co. L"},
  {"58:0F:A5","Apple Inc."},
  {"48:0A:28","Apple Inc."},
  {"BC:89:C1","Apple Inc."},
  {"70:62:CB","Apple Inc."},
  {"38:44:BE","Espressif Inc."},
  {"30:76:F5","Espressif Inc."},
  {"3C:0F:02","Espressif Inc."},
  {"28:05:A5","Espressif Inc."},
  {"B8:7B:4D","Espressif Inc."},
  {"D4:05:92","Espressif Inc."},
  {"08:AD:0A","Espressif Inc."},
  {"18:FE:34","Espressif Inc."},
  {"A4:7B:9D","Espressif Inc."},
  {"84:F3:EB","Espressif Inc."},
  {"84:0D:8E","Espressif Inc."},
  {"F0:16:1D","Espressif Inc."},
  {"14:63:93","Espressif Inc."},
  {"30:30:F9","Espressif Inc."},
  {"7C:73:98","Espressif Inc."},
  {"6C:B4:56","Espressif Inc."},
  {"24:58:7C","Espressif Inc."},
  {"CC:8D:A2","Espressif Inc."},
  {"A0:DD:6C","Espressif Inc."},
  {"D0:EF:76","Espressif Inc."},
  {"C4:D8:D5","Espressif Inc."},
  {"EC:DA:3B","Espressif Inc."},
  {"84:FC:E6","Espressif Inc."},
  {"B0:A7:32","Espressif Inc."},
  {"B0:B2:1C","Espressif Inc."},
  {"A0:B7:65","Espressif Inc."},
  {"CC:DB:A7","Espressif Inc."},
  {"08:B6:1F","Espressif Inc."},
  {"E0:5A:1B","Espressif Inc."},
  {"04:83:08","Espressif Inc."},
  {"EC:E3:34","Espressif Inc."},
  {"10:51:DB","Espressif Inc."},
  {"0C:4E:A0","Espressif Inc."},
  {"48:3F:DA","Espressif Inc."},
  {"F0:08:D1","Espressif Inc."},
  {"7C:9E:BD","Espressif Inc."},
  {"30:83:98","Espressif Inc."},
  {"40:91:51","Espressif Inc."},
  {"E8:9F:6D","Espressif Inc."},
  {"48:55:19","Espressif Inc."},
  {"70:B8:F6","Espressif Inc."},
  {"0C:B8:15","Espressif Inc."},
  {"24:EC:4A","Espressif Inc."},
  {"90:15:06","Espressif Inc."},
  {"CC:BA:97","Espressif Inc."},
  {"84:1F:E8","Espressif Inc."},
  {"B0:3F:D3","Espressif Inc."},
  {"F0:40:D9","Apple Inc."},
  {"20:52:1D","Apple Inc."},
  {"D8:54:37","HUAWEI TECHNOLOGIES "},
  {"F4:53:E4","HUAWEI TECHNOLOGIES "},
  {"F4:25:FE","HUAWEI TECHNOLOGIES "},
  {"C0:3E:75","HUAWEI TECHNOLOGIES "},
  {"40:67:68","Huawei Device Co. L"},
  {"68:9D:D2","Espressif Inc."},
  {"90:74:F2","HUAWEI TECHNOLOGIES "},
  {"E4:C0:FE","Apple Inc."},
  {"7C:D5:44","Espressif Inc."},
  {"48:35:AB","Apple Inc."},
  {"FC:9D:D2","Apple Inc."},
  {"74:BC:6B","Intel Corporate"},
  {"34:A8:A0","HUAWEI TECHNOLOGIES "},
  {"14:03:38","HUAWEI TECHNOLOGIES "},
  {"B4:D1:F6","HUAWEI TECHNOLOGIES "},
  {"7C:E4:A1","IEEE Registration Au"},
  {"68:1C:52","Cisco Systems Inc"},
  {"80:4D:CB","Huawei Device Co. L"},
  {"8C:A2:F5","Huawei Device Co. L"},
  {"FC:E5:F0","Samsung Electronics "},
  {"48:9A:58","Samsung Electronics "},
  {"D0:DA:24","IEEE Registration Au"},
  {"04:EC:A9","IEEE Registration Au"},
  {"54:23:69","HUAWEI TECHNOLOGIES "},
  {"64:87:6C","HUAWEI TECHNOLOGIES "},
  {"FC:C7:66","Huawei Device Co. L"},
  {"58:AB:FB","Huawei Device Co. L"},
  {"BC:19:2F","Texas Instruments"},
  {"64:9E:F1","Texas Instruments"},
  {"50:DD:AB","Samsung Electronics "},
  {"30:DE:52","Samsung Electronics "},
  {"74:0C:2E","Cisco Systems Inc"},
  {"40:67:92","Cisco Systems Inc"},
  {"B8:22:27","Texas Instruments"},
  {"C4:4E:5D","Texas Instruments"},
  {"DC:5D:89","Cisco Systems Inc"},
  {"20:FF:0C","HUAWEI TECHNOLOGIES "},
  {"EC:D6:1B","Espressif Inc."},
  {"60:BB:EB","HUAWEI TECHNOLOGIES "},
  {"88:2C:31","Apple Inc."},
  {"20:8C:0A","Apple Inc."},
  {"BC:18:27","Apple Inc."},
  {"E4:01:3B","Apple Inc."},
  {"58:51:A3","Apple Inc."},
  {"C8:ED:8B","Espressif Inc."},
  {"BC:19:26","Espressif Inc."},
  {"84:67:E8","Huawei Device Co. L"},
  {"F0:21:0E","Huawei Device Co. L"},
  {"40:09:99","Cisco Systems Inc"},
  {"C0:28:97","Cisco Systems Inc"},
  {"E0:41:23","Huawei Device Co. L"},
  {"5C:AB:22","IEEE Registration Au"},
  {"8C:F4:F5","Apple Inc."},
  {"48:2B:75","Apple Inc."},
  {"88:03:9E","Apple Inc."},
  {"D4:40:CF","Apple Inc."},
  {"44:9D:76","Apple Inc."},
  {"D4:0C:FD","Apple Inc."},
  {"B8:F4:53","IEEE Registration Au"},
  {"34:1E:64","Huawei Device Co. L"},
  {"88:8A:F5","Intel Corporate"},
  {"04:7B:43","IEEE Registration Au"},
  {"8C:05:4D","HUAWEI TECHNOLOGIES "},
  {"80:FF:60","HUAWEI TECHNOLOGIES "},
  {"74:DF:B9","Cisco Systems Inc"},
  {"F0:B8:F7","Cisco Systems Inc"},
  {"E8:FB:99","Espressif Inc."},
  {"88:74:60","Huawei Device Co. L"},
  {"C8:91:9D","Huawei Device Co. L"},
  {"88:B8:99","Huawei Device Co. L"},
  {"A4:7A:EB","Huawei Device Co. L"},
  {"54:0E:30","Huawei Device Co. L"},
  {"0C:45:C6","IEEE Registration Au"},
  {"E4:DB:52","HUAWEI TECHNOLOGIES "},
  {"E0:38:B0","Cisco Systems Inc"},
  {"C8:5C:E2","IEEE Registration Au"},
  {"F8:C6:50","Cisco Systems Inc"},
  {"64:85:05","zte corporation"},
  {"E4:60:4D","zte corporation"},
  {"F4:E8:4F","zte corporation"},
  {"00:F9:52","HUAWEI TECHNOLOGIES "},
  {"2C:15:D9","HUAWEI TECHNOLOGIES "},
  {"D4:A9:23","HUAWEI TECHNOLOGIES "},
  {"28:E6:A9","Samsung Electronics "},
  {"4C:5F:70","Intel Corporate"},
  {"60:B9:C0","Cisco Systems Inc"},
  {"8C:94:61","Cisco Systems Inc"},
  {"54:91:AF","IEEE Registration Au"},
  {"9C:39:28","Samsung Electronics "},
  {"BC:0E:AB","Samsung Electronics "},
  {"98:FB:27","Samsung Electronics "},
  {"14:CA:56","zte corporation"},
  {"C8:A6:EF","Samsung Electronics "},
  {"68:79:09","Cisco Systems Inc"},
  {"E4:A4:1C","Cisco Systems Inc"},
  {"38:9C:B2","Apple Inc."},
  {"58:36:53","Apple Inc."},
  {"84:D3:28","Apple Inc."},
  {"40:79:12","Texas Instruments"},
  {"58:A1:5F","Texas Instruments"},
  {"10:CA:BF","Texas Instruments"},
  {"3C:C0:3E","HUAWEI TECHNOLOGIES "},
  {"70:D8:C2","Intel Corporate"},
  {"38:F6:CF","zte corporation"},
  {"90:F4:21","IEEE Registration Au"},
  {"24:DC:C3","Espressif Inc."},
  {"B4:4D:43","IEEE Registration Au"},
  {"34:F0:43","Samsung Electronics "},
  {"4C:66:A6","Samsung Electronics "},
  {"58:56:9F","Cisco Systems Inc"},
  {"64:1C:10","Texas Instruments"},
  {"C0:17:54","Apple Inc."},
  {"64:8F:3E","Cisco Systems Inc"},
  {"CC:B6:C8","Cisco Systems Inc"},
  {"6C:D6:E3","Cisco Systems Inc"},
  {"EC:C0:18","Cisco Systems Inc"},
  {"74:8F:C2","Cisco Systems Inc"},
  {"D0:16:F0","IEEE Registration Au"},
  {"10:12:D0","zte corporation"},
  {"44:A3:C7","zte corporation"},
  {"D8:B2:49","Huawei Device Co. L"},
  {"C4:9D:08","Huawei Device Co. L"},
  {"5C:4D:BF","zte corporation"},
  {"BC:C4:27","HUAWEI TECHNOLOGIES "},
  {"98:17:F1","zte corporation"},
  {"F0:D3:1F","Apple Inc."},
  {"B4:AE:C1","Apple Inc."},
  {"54:32:C7","Apple Inc."},
  {"38:68:A4","Samsung Electronics "},
  {"AC:1E:92","Samsung Electronics "},
  {"A4:16:C0","Apple Inc."},
  {"DC:45:B8","Apple Inc."},
  {"90:EC:EA","Apple Inc."},
  {"10:B5:88","Apple Inc."},
  {"38:0F:AD","HUAWEI TECHNOLOGIES "},
  {"E4:62:C4","Cisco Systems Inc"},
  {"60:77:71","Texas Instruments"},
  {"6C:AC:C2","Samsung Electronics "},
  {"BC:F7:30","Samsung Electronics "},
  {"C4:DB:04","HUAWEI TECHNOLOGIES "},
  {"94:7D:77","HUAWEI TECHNOLOGIES "},
  {"60:D0:39","Apple Inc."},
  {"C4:C1:7D","Apple Inc."},
  {"44:EE:14","Texas Instruments"},
  {"B4:AC:9D","Texas Instruments"},
  {"68:63:72","Huawei Device Co. L"},
  {"A0:C2:0D","Huawei Device Co. L"},
  {"4C:88:9E","Huawei Device Co. L"},
  {"BC:93:07","Samsung Electronics "},
  {"00:1B:8F","Cisco Systems Inc"},
  {"E0:BD:A0","Apple Inc."},
  {"58:73:D8","Apple Inc."},
  {"F4:E8:C7","Apple Inc."},
  {"14:85:09","Apple Inc."},
  {"24:D7:9C","Cisco Systems Inc"},
  {"50:0B:26","HUAWEI TECHNOLOGIES "},
  {"50:41:72","HUAWEI TECHNOLOGIES "},
  {"44:32:62","zte corporation"},
  {"0C:AF:31","Cisco Systems Inc"},
  {"CC:B7:C4","HUAWEI TECHNOLOGIES "},
  {"50:14:C1","HUAWEI TECHNOLOGIES "},
  {"60:A2:C6","HUAWEI TECHNOLOGIES "},
  {"1C:63:49","Texas Instruments"},
  {"E4:52:1E","Texas Instruments"},
  {"18:2C:65","Texas Instruments"},
  {"18:FA:B7","Apple Inc."},
  {"70:22:FE","Apple Inc."},
  {"88:1E:5A","Apple Inc."},
  {"00:C5:85","Apple Inc."},
  {"A8:7C:F8","Apple Inc."},
  {"84:DB:A4","Huawei Device Co. L"},
  {"24:5C:C5","Huawei Device Co. L"},
  {"5C:AC:3D","Samsung Electronics "},
  {"CC:E6:86","Samsung Electronics "},
  {"74:19:0A","Samsung Electronics "},
  {"10:A8:29","Cisco Systems Inc"},
  {"E4:60:17","Intel Corporate"},
  {"30:F6:EF","Intel Corporate"},
  {"58:6D:67","Intel Corporate"},
  {"58:47:CA","IEEE Registration Au"},
  {"CC:79:D7","Cisco Systems Inc"},
  {"E4:38:7E","Cisco Systems Inc"},
  {"68:F5:43","HUAWEI TECHNOLOGIES "},
  {"F8:5B:6E","Samsung Electronics "},
  {"68:27:5F","zte corporation"},
  {"44:41:F0","zte corporation"},
  {"A4:79:52","Huawei Device Co. L"},
  {"B8:7C:D0","Huawei Device Co. L"},
  {"D0:7E:01","Huawei Device Co. L"},
  {"F8:79:07","Huawei Device Co. L"},
  {"F8:7D:76","Apple Inc."},
  {"2C:76:00","Apple Inc."},
  {"18:C3:F4","IEEE Registration Au"},
  {"8C:6A:3B","Samsung Electronics "},
  {"24:11:53","Samsung Electronics "},
  {"88:9C:AD","Cisco Systems Inc"},
  {"EC:E6:1D","Huawei Device Co. L"},
  {"4C:63:AD","Huawei Device Co. L"},
  {"DC:DB:27","Huawei Device Co. L"},
  {"50:63:91","HUAWEI TECHNOLOGIES "},
  {"E8:A3:4E","HUAWEI TECHNOLOGIES "},
  {"04:18:92","HUAWEI TECHNOLOGIES "},
  {"14:65:6A","HUAWEI TECHNOLOGIES "},
  {"6C:B7:E2","HUAWEI TECHNOLOGIES "},
  {"C4:75:EA","HUAWEI TECHNOLOGIES "},
  {"90:25:F2","HUAWEI TECHNOLOGIES "},
  {"AC:BC:B5","Apple Inc."},
  {"08:25:73","Apple Inc."},
  {"AC:00:7A","Apple Inc."},
  {"F0:1F:C7","Apple Inc."},
  {"88:20:0D","Apple Inc."},
  {"F4:6D:3F","Intel Corporate"},
  {"DC:05:39","Cisco Systems Inc"},
  {"8C:51:09","IEEE Registration Au"},
  {"6C:60:D0","Huawei Device Co. L"},
  {"A4:75:B9","Samsung Electronics "},
  {"80:54:9C","Samsung Electronics "},
  {"1C:F8:D0","Samsung Electronics "},
  {"90:F9:70","HUAWEI TECHNOLOGIES "},
  {"04:CA:ED","HUAWEI TECHNOLOGIES "},
  {"44:88:16","Cisco Systems Inc"},
  {"E8:AC:23","HUAWEI TECHNOLOGIES "},
  {"68:D9:27","HUAWEI TECHNOLOGIES "},
  {"B8:F0:B9","zte corporation"},
  {"18:BB:1C","Huawei Device Co. L"},
  {"70:A9:83","Cisco Systems Inc"},
  {"BC:FA:EB","Cisco Systems Inc"},
  {"D8:88:63","HUAWEI TECHNOLOGIES "},
  {"C0:3E:50","HUAWEI TECHNOLOGIES "},
  {"80:60:36","HUAWEI TECHNOLOGIES "},
  {"1C:59:74","IEEE Registration Au"},
  {"1C:0D:7D","Apple Inc."},
  {"14:F2:87","Apple Inc."},
  {"58:55:95","Apple Inc."},
  {"14:94:6C","Apple Inc."},
  {"5C:A4:F4","zte corporation"},
  {"24:6C:60","Huawei Device Co. L"},
  {"88:FC:5D","Cisco Systems Inc"},
  {"F4:C8:8A","Intel Corporate"},
  {"30:3E:A7","Intel Corporate"},
  {"50:28:4A","Intel Corporate"},
  {"08:EB:F6","HUAWEI TECHNOLOGIES "},
  {"F8:4E:58","Samsung Electronics "},
  {"B4:70:64","Samsung Electronics "},
  {"4C:2E:5E","Samsung Electronics "},
  {"64:5D:F4","Samsung Electronics "},
  {"78:AF:08","Intel Corporate"},
  {"A0:09:2E","zte corporation"},
  {"48:27:C5","HUAWEI TECHNOLOGIES "},
  {"BC:D2:06","HUAWEI TECHNOLOGIES "},
  {"14:75:5B","Intel Corporate"},
  {"2C:F2:95","Huawei Device Co. L"},
  {"F8:E5:7E","Cisco Systems Inc"},
  {"68:FC:CA","Samsung Electronics "},
  {"A8:5B:B7","Apple Inc."},
  {"8C:17:B6","Huawei Device Co. L"},
  {"B8:2B:68","Huawei Device Co. L"},
  {"48:2E:72","Cisco Systems Inc"},
  {"08:26:AE","IEEE Registration Au"},
  {"24:4C:AB","Espressif Inc."},
  {"E0:41:02","zte corporation"},
  {"D8:40:08","HUAWEI TECHNOLOGIES "},
  {"6C:04:7A","HUAWEI TECHNOLOGIES "},
  {"6C:55:8D","HUAWEI TECHNOLOGIES "},
  {"70:04:1D","Espressif Inc."},
  {"E0:FF:F1","Texas Instruments"},
  {"3C:8B:7F","Cisco Systems Inc"},
  {"C0:F8:7F","Cisco Systems Inc"},
  {"F4:F6:47","zte corporation"},
  {"E8:81:75","zte corporation"},
  {"1C:71:25","Apple Inc."},
  {"34:FE:77","Apple Inc."},
  {"6C:E5:C9","Apple Inc."},
  {"04:FF:08","Huawei Device Co. L"},
  {"00:A4:5F","Huawei Device Co. L"},
  {"FC:E2:6C","Apple Inc."},
  {"4C:79:75","Apple Inc."},
  {"78:F2:38","Samsung Electronics "},
  {"64:D0:D6","Samsung Electronics "},
  {"78:EB:46","HUAWEI TECHNOLOGIES "},
  {"C4:16:C8","HUAWEI TECHNOLOGIES "},
  {"E4:DC:CC","HUAWEI TECHNOLOGIES "},
  {"3C:A1:61","HUAWEI TECHNOLOGIES "},
  {"B0:8B:92","zte corporation"},
  {"F4:70:0C","IEEE Registration Au"},
  {"78:9F:AA","Huawei Device Co. L"},
  {"E0:9D:13","Samsung Electronics "},
  {"A0:0F:37","Cisco Systems Inc"},
  {"4C:44:5B","Intel Corporate"},
  {"BC:6E:E2","Intel Corporate"},
  {"C0:8B:05","HUAWEI TECHNOLOGIES "},
  {"04:68:65","Apple Inc."},
  {"DC:53:92","Apple Inc."},
  {"1C:B3:C9","Apple Inc."},
  {"FC:AA:81","Apple Inc."},
  {"60:93:16","Apple Inc."},
  {"64:6D:2F","Apple Inc."},
  {"38:7A:0E","Intel Corporate"},
  {"04:20:84","zte corporation"},
  {"B4:5F:84","zte corporation"},
  {"00:DF:1D","Cisco Systems Inc"},
  {"78:72:64","IEEE Registration Au"},
  {"08:02:05","HUAWEI TECHNOLOGIES "},
  {"34:84:E4","Texas Instruments"},
  {"AC:4D:16","Texas Instruments"},
  {"B0:10:A0","Texas Instruments"},
  {"DC:91:66","Huawei Device Co. L"},
  {"D8:76:AE","HUAWEI TECHNOLOGIES "},
  {"0C:84:08","HUAWEI TECHNOLOGIES "},
  {"E8:6E:44","zte corporation"},
  {"00:E7:E3","zte corporation"},
  {"F0:70:4F","Samsung Electronics "},
  {"AC:6C:90","Samsung Electronics "},
  {"90:B6:22","Samsung Electronics "},
  {"0C:02:BD","Samsung Electronics "},
  {"5C:52:30","Apple Inc."},
  {"64:5A:36","Apple Inc."},
  {"6C:71:D2","HUAWEI TECHNOLOGIES "},
  {"F8:00:A1","HUAWEI TECHNOLOGIES "},
  {"20:32:C6","Apple Inc."},
  {"A0:D0:5B","Samsung Electronics "},
  {"9C:D5:7D","Cisco Systems Inc"},
  {"60:53:75","HUAWEI TECHNOLOGIES "},
  {"78:DD:33","HUAWEI TECHNOLOGIES "},
  {"A0:31:DB","HUAWEI TECHNOLOGIES "},
  {"08:E7:E5","Huawei Device Co. L"},
  {"A0:44:5C","HUAWEI TECHNOLOGIES "},
  {"64:6D:4E","HUAWEI TECHNOLOGIES "},
  {"08:5C:1B","HUAWEI TECHNOLOGIES "},
  {"50:9A:88","HUAWEI TECHNOLOGIES "},
  {"70:CD:0D","Intel Corporate"},
  {"18:56:C3","Apple Inc."},
  {"68:81:E0","HUAWEI TECHNOLOGIES "},
  {"4C:D6:29","HUAWEI TECHNOLOGIES "},
  {"F0:C4:78","HUAWEI TECHNOLOGIES "},
  {"D8:6D:17","HUAWEI TECHNOLOGIES "},
  {"7C:1A:C0","HUAWEI TECHNOLOGIES "},
  {"44:E5:17","Intel Corporate"},
  {"AC:49:DB","Apple Inc."},
  {"44:F0:9E","Apple Inc."},
  {"08:FF:44","Apple Inc."},
  {"D0:C2:4E","Samsung Electronics "},
  {"B8:8D:12","Apple Inc."},
  {"88:A0:BE","HUAWEI TECHNOLOGIES "},
  {"94:90:10","HUAWEI TECHNOLOGIES "},
  {"98:F0:83","HUAWEI TECHNOLOGIES "},
  {"28:DF:EB","Intel Corporate"},
  {"28:FB:AE","HUAWEI TECHNOLOGIES "},
  {"A4:78:06","Cisco Systems Inc"},
  {"C4:80:25","Huawei Device Co. L"},
  {"B8:14:5C","Huawei Device Co. L"},
  {"C8:9D:18","Huawei Device Co. L"},
  {"54:14:F3","Intel Corporate"},
  {"18:BB:41","Huawei Device Co. L"},
  {"78:18:A8","Huawei Device Co. L"},
  {"80:72:64","Huawei Device Co. L"},
  {"E8:F6:54","HUAWEI TECHNOLOGIES "},
  {"20:87:EC","HUAWEI TECHNOLOGIES "},
  {"08:6A:C5","Intel Corporate"},
  {"6C:FE:54","Intel Corporate"},
  {"3C:19:5E","Samsung Electronics "},
  {"6C:94:66","Intel Corporate"},
  {"54:F6:E2","HUAWEI TECHNOLOGIES "},
  {"A8:50:81","HUAWEI TECHNOLOGIES "},
  {"A0:D7:A0","Huawei Device Co. L"},
  {"E0:DA:90","HUAWEI TECHNOLOGIES "},
  {"A4:A4:6B","HUAWEI TECHNOLOGIES "},
  {"60:15:92","IEEE Registration Au"},
  {"F0:2F:4B","Apple Inc."},
  {"40:E6:4B","Apple Inc."},
  {"D4:77:98","Cisco Systems Inc"},
  {"B4:FA:48","Apple Inc."},
  {"38:B3:F7","Huawei Device Co. L"},
  {"84:E9:86","Huawei Device Co. L"},
  {"AC:1F:0F","Texas Instruments"},
  {"74:D2:85","Texas Instruments"},
  {"14:09:B4","zte corporation"},
  {"10:10:81","zte corporation"},
  {"78:CF:F9","Huawei Device Co. L"},
  {"94:A4:F9","HUAWEI TECHNOLOGIES "},
  {"6C:34:91","HUAWEI TECHNOLOGIES "},
  {"E8:4D:74","HUAWEI TECHNOLOGIES "},
  {"CC:89:5E","HUAWEI TECHNOLOGIES "},
  {"EC:63:D7","Intel Corporate"},
  {"5C:17:20","Huawei Device Co. L"},
  {"60:5E:4F","Huawei Device Co. L"},
  {"1C:E6:AD","Huawei Device Co. L"},
  {"14:85:7F","Intel Corporate"},
  {"94:E2:3C","Intel Corporate"},
  {"58:56:C2","HUAWEI TECHNOLOGIES "},
  {"A0:36:79","HUAWEI TECHNOLOGIES "},
  {"B8:D6:F6","HUAWEI TECHNOLOGIES "},
  {"2C:52:AF","HUAWEI TECHNOLOGIES "},
  {"48:68:4A","Intel Corporate"},
  {"14:89:CB","HUAWEI TECHNOLOGIES "},
  {"6C:26:36","HUAWEI TECHNOLOGIES "},
  {"BC:F1:71","Intel Corporate"},
  {"84:71:6A","Huawei Device Co. L"},
  {"48:8C:63","Huawei Device Co. L"},
  {"70:DD:EF","Huawei Device Co. L"},
  {"54:A6:DB","Huawei Device Co. L"},
  {"14:98:77","Apple Inc."},
  {"88:66:5A","Apple Inc."},
  {"B0:E5:F9","Apple Inc."},
  {"14:EB:08","HUAWEI TECHNOLOGIES "},
  {"B0:16:56","HUAWEI TECHNOLOGIES "},
  {"78:D4:F1","IEEE Registration Au"},
  {"54:07:64","Huawei Device Co. L"},
  {"DC:D7:A0","Huawei Device Co. L"},
  {"F8:8F:07","Samsung Electronics "},
  {"8C:EA:48","Samsung Electronics "},
  {"08:79:8C","HUAWEI TECHNOLOGIES "},
  {"5C:9A:A1","Huawei Device Co. L"},
  {"BC:F4:5F","zte corporation"},
  {"54:8A:BA","Cisco Systems Inc"},
  {"64:A1:98","Huawei Device Co. L"},
  {"14:18:C3","Intel Corporate"},
  {"44:AE:25","Cisco Systems Inc"},
  {"BC:E7:12","Cisco Systems Inc"},
  {"CC:CC:81","HUAWEI TECHNOLOGIES "},
  {"C0:E3:FB","HUAWEI TECHNOLOGIES "},
  {"30:E2:83","Texas Instruments"},
  {"F8:A7:3A","Cisco Systems Inc"},
  {"B8:11:4B","Cisco Systems Inc"},
  {"2C:07:86","Huawei Device Co. L"},
  {"A8:6E:4E","Huawei Device Co. L"},
  {"C4:0B:31","Apple Inc."},
  {"84:11:C2","IEEE Registration Au"},
  {"5C:C0:A0","HUAWEI TECHNOLOGIES "},
  {"04:F3:52","HUAWEI TECHNOLOGIES "},
  {"48:8B:0A","Cisco Systems Inc"},
  {"18:5B:B3","Samsung Electronics "},
  {"9C:5F:B0","Samsung Electronics "},
  {"E8:7F:6B","Samsung Electronics "},
  {"EC:A1:D1","HUAWEI TECHNOLOGIES "},
  {"A4:6D:A4","HUAWEI TECHNOLOGIES "},
  {"24:A4:87","Huawei Device Co. L"},
  {"C4:5A:86","Huawei Device Co. L"},
  {"B0:EC:DD","HUAWEI TECHNOLOGIES "},
  {"E4:DC:43","Huawei Device Co. L"},
  {"24:30:F8","Huawei Device Co. L"},
  {"80:F5:B5","Texas Instruments"},
  {"84:CC:63","Huawei Device Co. L"},
  {"C0:78:31","Huawei Device Co. L"},
  {"C4:FB:AA","HUAWEI TECHNOLOGIES "},
  {"B0:A6:51","Cisco Systems Inc"},
  {"00:17:C9","Samsung Electronics "},
  {"38:98:E9","Huawei Device Co. L"},
  {"48:A5:16","Huawei Device Co. L"},
  {"AC:DC:CA","HUAWEI TECHNOLOGIES "},
  {"B8:5F:B0","HUAWEI TECHNOLOGIES "},
  {"C4:DD:57","Espressif Inc."},
  {"58:20:8A","IEEE Registration Au"},
  {"BC:A5:A9","Apple Inc."},
  {"C4:16:88","Huawei Device Co. L"},
  {"64:B0:E8","Huawei Device Co. L"},
  {"30:A9:98","Huawei Device Co. L"},
  {"04:E7:95","HUAWEI TECHNOLOGIES "},
  {"20:E2:A8","Apple Inc."},
  {"A0:FB:C5","Apple Inc."},
  {"00:7D:60","Apple Inc."},
  {"C0:61:9A","IEEE Registration Au"},
  {"40:06:34","Huawei Device Co. L"},
  {"C4:2B:44","Huawei Device Co. L"},
  {"68:9E:0B","Cisco Systems Inc"},
  {"00:42:38","Intel Corporate"},
  {"B0:7D:64","Intel Corporate"},
  {"B0:A4:60","Intel Corporate"},
  {"28:B7:7C","IEEE Registration Au"},
  {"00:14:6A","Cisco Systems Inc"},
  {"D8:EF:42","Huawei Device Co. L"},
  {"80:CC:12","Huawei Device Co. L"},
  {"18:AA:0F","Huawei Device Co. L"},
  {"54:D9:C6","Huawei Device Co. L"},
  {"30:8A:F7","Huawei Device Co. L"},
  {"64:E7:D8","Samsung Electronics "},
  {"00:E4:06","HUAWEI TECHNOLOGIES "},
  {"44:22:7C","HUAWEI TECHNOLOGIES "},
  {"CC:B1:82","HUAWEI TECHNOLOGIES "},
  {"24:81:C7","Huawei Device Co. L"},
  {"FC:86:2A","Huawei Device Co. L"},
  {"EC:75:3E","HUAWEI TECHNOLOGIES "},
  {"F8:64:B8","zte corporation"},
  {"14:51:20","Huawei Device Co. L"},
  {"C0:D1:93","Huawei Device Co. L"},
  {"78:04:E3","Huawei Device Co. L"},
  {"A4:3B:0E","Huawei Device Co. L"},
  {"1C:3D:2F","HUAWEI TECHNOLOGIES "},
  {"18:AB:1D","Samsung Electronics "},
  {"B0:76:1B","HUAWEI TECHNOLOGIES "},
  {"84:37:D5","Samsung Electronics "},
  {"34:82:C5","Samsung Electronics "},
  {"F0:D7:AF","IEEE Registration Au"},
  {"98:06:3C","Samsung Electronics "},
  {"7C:6D:F8","Apple Inc."},
  {"E8:7F:95","Apple Inc."},
  {"88:C0:8B","Apple Inc."},
  {"4C:7C:D9","Apple Inc."},
  {"14:13:FB","HUAWEI TECHNOLOGIES "},
  {"F0:55:01","Huawei Device Co. L"},
  {"EC:6C:B5","zte corporation"},
  {"C0:B1:01","zte corporation"},
  {"94:FB:A7","IEEE Registration Au"},
  {"80:CF:A2","Huawei Device Co. L"},
  {"00:94:EC","Huawei Device Co. L"},
  {"74:45:2D","Huawei Device Co. L"},
  {"14:01:52","Samsung Electronics "},
  {"DC:1B:A1","Intel Corporate"},
  {"EC:23:7B","zte corporation"},
  {"90:17:3F","HUAWEI TECHNOLOGIES "},
  {"60:7E:CD","HUAWEI TECHNOLOGIES "},
  {"BC:4A:56","Cisco Systems Inc"},
  {"F8:AF:05","Huawei Device Co. L"},
  {"94:E9:EE","Huawei Device Co. L"},
  {"64:BC:58","Intel Corporate"},
  {"AC:12:03","Intel Corporate"},
  {"28:E3:4E","HUAWEI TECHNOLOGIES "},
  {"F4:90:CB","IEEE Registration Au"},
  {"44:5C:E9","Samsung Electronics "},
  {"40:2E:71","Texas Instruments"},
  {"8C:68:3A","HUAWEI TECHNOLOGIES "},
  {"B4:6E:08","HUAWEI TECHNOLOGIES "},
  {"28:64:B0","Huawei Device Co. L"},
  {"04:F1:69","Huawei Device Co. L"},
  {"50:21:EC","Huawei Device Co. L"},
  {"C8:58:C0","Intel Corporate"},
  {"4C:B1:6C","HUAWEI TECHNOLOGIES "},
  {"BC:09:63","Apple Inc."},
  {"D8:4C:90","Apple Inc."},
  {"24:D0:DF","Apple Inc."},
  {"6C:4A:85","Apple Inc."},
  {"28:F0:33","Apple Inc."},
  {"9C:A5:13","Samsung Electronics "},
  {"30:90:48","Apple Inc."},
  {"44:4A:DB","Apple Inc."},
  {"8C:5A:C1","Huawei Device Co. L"},
  {"A8:5A:E0","Huawei Device Co. L"},
  {"A4:B6:1E","Huawei Device Co. L"},
  {"C4:67:D1","HUAWEI TECHNOLOGIES "},
  {"04:33:C2","Intel Corporate"},
  {"C8:C4:65","HUAWEI TECHNOLOGIES "},
  {"1C:43:63","HUAWEI TECHNOLOGIES "},
  {"E0:F4:42","Huawei Device Co. L"},
  {"F0:C4:2F","Huawei Device Co. L"},
  {"C0:B4:7D","Huawei Device Co. L"},
  {"F4:A5:9D","Huawei Device Co. L"},
  {"A4:B4:39","Cisco Systems Inc"},
  {"A0:B4:39","Cisco Systems Inc"},
  {"D4:B7:09","zte corporation"},
  {"AC:67:5D","Intel Corporate"},
  {"84:C5:A6","Intel Corporate"},
  {"5C:80:B6","Intel Corporate"},
  {"F0:78:07","Apple Inc."},
  {"08:2C:B6","Apple Inc."},
  {"F8:4E:73","Apple Inc."},
  {"3C:CD:36","Apple Inc."},
  {"F8:E4:E3","Intel Corporate"},
  {"A0:1C:8D","HUAWEI TECHNOLOGIES "},
  {"F4:DE:AF","HUAWEI TECHNOLOGIES "},
  {"60:12:3C","HUAWEI TECHNOLOGIES "},
  {"C0:D2:DD","Samsung Electronics "},
  {"94:2D:DC","Samsung Electronics "},
  {"7C:31:0E","Cisco Systems Inc"},
  {"48:4C:86","Huawei Device Co. L"},
  {"54:F2:94","Huawei Device Co. L"},
  {"24:5A:B5","Samsung Electronics "},
  {"7C:21:0E","Cisco Systems Inc"},
  {"F4:E5:F2","HUAWEI TECHNOLOGIES "},
  {"54:13:10","HUAWEI TECHNOLOGIES "},
  {"8C:E5:EF","HUAWEI TECHNOLOGIES "},
  {"4C:71:0D","Cisco Systems Inc"},
  {"4C:71:0C","Cisco Systems Inc"},
  {"E4:47:B3","zte corporation"},
  {"48:79:4D","Samsung Electronics "},
  {"C0:DC:DA","Samsung Electronics "},
  {"04:B4:29","Samsung Electronics "},
  {"A8:C2:52","Huawei Device Co. L"},
  {"A0:41:47","Huawei Device Co. L"},
  {"68:4A:AE","HUAWEI TECHNOLOGIES "},
  {"60:D7:55","HUAWEI TECHNOLOGIES "},
  {"1C:AE:CB","HUAWEI TECHNOLOGIES "},
  {"04:ED:33","Intel Corporate"},
  {"04:4A:6C","HUAWEI TECHNOLOGIES "},
  {"38:FB:14","HUAWEI TECHNOLOGIES "},
  {"F0:E4:A2","HUAWEI TECHNOLOGIES "},
  {"7C:B2:7D","Intel Corporate"},
  {"74:E1:B6","Apple Inc."},
  {"24:A5:2C","HUAWEI TECHNOLOGIES "},
  {"00:24:E9","Samsung Electronics "},
  {"68:3B:78","Cisco Systems Inc"},
  {"F4:0E:01","Apple Inc."},
  {"14:95:CE","Apple Inc."},
  {"50:DE:06","Apple Inc."},
  {"CC:66:0A","Apple Inc."},
  {"FC:1D:43","Apple Inc."},
  {"D4:AD:BD","Cisco Systems Inc"},
  {"1C:B7:96","HUAWEI TECHNOLOGIES "},
  {"38:47:BC","HUAWEI TECHNOLOGIES "},
  {"54:92:09","HUAWEI TECHNOLOGIES "},
  {"74:59:09","HUAWEI TECHNOLOGIES "},
  {"7C:94:2A","HUAWEI TECHNOLOGIES "},
  {"E4:7E:9A","zte corporation"},
  {"2C:16:BD","IEEE Registration Au"},
  {"5C:5A:C7","Cisco Systems Inc"},
  {"B4:A2:EB","IEEE Registration Au"},
  {"C8:A7:76","HUAWEI TECHNOLOGIES "},
  {"A4:00:E2","HUAWEI TECHNOLOGIES "},
  {"C4:C6:03","Cisco Systems Inc"},
  {"2C:4F:52","Cisco Systems Inc"},
  {"68:A0:3E","HUAWEI TECHNOLOGIES "},
  {"B8:C3:85","HUAWEI TECHNOLOGIES "},
  {"C4:F7:D5","Cisco Systems Inc"},
  {"B0:FD:0B","IEEE Registration Au"},
  {"4C:BC:48","Cisco Systems Inc"},
  {"4C:11:AE","Espressif Inc."},
  {"D4:78:9B","Cisco Systems Inc"},
  {"48:3F:E9","HUAWEI TECHNOLOGIES "},
  {"14:3C:C3","HUAWEI TECHNOLOGIES "},
  {"A8:E5:44","HUAWEI TECHNOLOGIES "},
  {"1C:7F:2C","HUAWEI TECHNOLOGIES "},
  {"88:BC:C1","HUAWEI TECHNOLOGIES "},
  {"8C:42:6D","HUAWEI TECHNOLOGIES "},
  {"F8:30:02","Texas Instruments"},
  {"A4:C3:F0","Intel Corporate"},
  {"74:5B:C5","IEEE Registration Au"},
  {"54:62:E2","Apple Inc."},
  {"14:9D:99","Apple Inc."},
  {"B8:B2:F8","Apple Inc."},
  {"98:46:0A","Apple Inc."},
  {"B8:5D:0A","Apple Inc."},
  {"7C:9A:1D","Apple Inc."},
  {"10:30:25","Apple Inc."},
  {"4C:BC:98","IEEE Registration Au"},
  {"2C:F4:32","Espressif Inc."},
  {"F4:B5:AA","zte corporation"},
  {"E8:AC:AD","zte corporation"},
  {"2C:73:A0","Cisco Systems Inc"},
  {"04:BA:8D","Samsung Electronics "},
  {"D8:55:75","Samsung Electronics "},
  {"D4:11:A3","Samsung Electronics "},
  {"E0:5A:9F","IEEE Registration Au"},
  {"00:29:C2","Cisco Systems Inc"},
  {"34:DA:B7","zte corporation"},
  {"D4:AD:71","Cisco Systems Inc"},
  {"B8:BC:5B","Samsung Electronics "},
  {"4C:91:7A","IEEE Registration Au"},
  {"CC:70:ED","Cisco Systems Inc"},
  {"34:F8:E7","Cisco Systems Inc"},
  {"EC:F0:FE","zte corporation"},
  {"70:B3:17","Cisco Systems Inc"},
  {"B0:90:7E","Cisco Systems Inc"},
  {"E4:CA:12","zte corporation"},
  {"D4:9E:05","zte corporation"},
  {"58:5F:F6","zte corporation"},
  {"94:B0:1F","Apple Inc."},
  {"94:F6:D6","Apple Inc."},
  {"F8:2D:7C","Apple Inc."},
  {"C0:9A:D0","Apple Inc."},
  {"50:76:AF","Intel Corporate"},
  {"6C:5C:3D","IEEE Registration Au"},
  {"90:63:3B","Samsung Electronics "},
  {"FC:AA:B6","Samsung Electronics "},
  {"78:23:27","Samsung Electronics "},
  {"DC:F7:56","Samsung Electronics "},
  {"1C:59:9B","HUAWEI TECHNOLOGIES "},
  {"80:69:33","HUAWEI TECHNOLOGIES "},
  {"BC:26:C7","Cisco Systems Inc"},
  {"74:B5:87","Apple Inc."},
  {"FC:B6:D8","Apple Inc."},
  {"3C:6A:2C","IEEE Registration Au"},
  {"18:81:0E","Apple Inc."},
  {"60:8C:4A","Apple Inc."},
  {"24:1B:7A","Apple Inc."},
  {"8C:FE:57","Apple Inc."},
  {"C0:A6:00","Apple Inc."},
  {"DC:39:79","Cisco Systems Inc"},
  {"DC:90:88","HUAWEI TECHNOLOGIES "},
  {"50:2F:A8","Cisco Systems Inc"},
  {"C0:83:59","IEEE Registration Au"},
  {"9C:F6:DD","IEEE Registration Au"},
  {"CC:21:19","Samsung Electronics "},
  {"00:45:1D","Cisco Systems Inc"},
  {"00:03:93","Apple Inc."},
  {"90:2B:D2","HUAWEI TECHNOLOGIES "},
  {"B4:69:21","Intel Corporate"},
  {"3C:42:7E","IEEE Registration Au"},
  {"70:2A:D5","Samsung Electronics "},
  {"B4:4B:D6","IEEE Registration Au"},
  {"40:EE:DD","HUAWEI TECHNOLOGIES "},
  {"AC:75:1D","HUAWEI TECHNOLOGIES "},
  {"28:9E:97","HUAWEI TECHNOLOGIES "},
  {"A0:19:B2","IEEE Registration Au"},
  {"4C:3F:D3","Texas Instruments"},
  {"8C:15:C7","HUAWEI TECHNOLOGIES "},
  {"60:FA:9D","HUAWEI TECHNOLOGIES "},
  {"38:6E:88","zte corporation"},
  {"DC:99:14","HUAWEI TECHNOLOGIES "},
  {"74:EB:80","Samsung Electronics "},
  {"0C:E0:DC","Samsung Electronics "},
  {"D8:68:C3","Samsung Electronics "},
  {"C4:93:D9","Samsung Electronics "},
  {"A8:2B:B9","Samsung Electronics "},
  {"F4:BF:80","HUAWEI TECHNOLOGIES "},
  {"30:45:96","HUAWEI TECHNOLOGIES "},
  {"C0:F4:E6","HUAWEI TECHNOLOGIES "},
  {"70:01:B5","Cisco Systems Inc"},
  {"E0:19:1D","HUAWEI TECHNOLOGIES "},
  {"1C:1A:C0","Apple Inc."},
  {"3C:15:FB","HUAWEI TECHNOLOGIES "},
  {"E0:38:3F","zte corporation"},
  {"D4:72:26","zte corporation"},
  {"0C:2C:54","HUAWEI TECHNOLOGIES "},
  {"88:11:96","HUAWEI TECHNOLOGIES "},
  {"E4:0E:EE","HUAWEI TECHNOLOGIES "},
  {"88:AE:07","Apple Inc."},
  {"40:83:1D","Apple Inc."},
  {"DC:D3:A2","Apple Inc."},
  {"5C:1D:D9","Apple Inc."},
  {"68:FE:F7","Apple Inc."},
  {"70:69:5A","Cisco Systems Inc"},
  {"00:BF:77","Cisco Systems Inc"},
  {"0C:AE:7D","Texas Instruments"},
  {"30:45:11","Texas Instruments"},
  {"30:1F:9A","IEEE Registration Au"},
  {"28:FD:80","IEEE Registration Au"},
  {"04:79:70","HUAWEI TECHNOLOGIES "},
  {"A0:57:E3","HUAWEI TECHNOLOGIES "},
  {"B0:26:80","Cisco Systems Inc"},
  {"D4:6D:6D","Intel Corporate"},
  {"B4:1C:30","zte corporation"},
  {"70:5A:AC","Samsung Electronics "},
  {"38:DE:AD","Intel Corporate"},
  {"F4:84:4C","Texas Instruments"},
  {"84:74:60","zte corporation"},
  {"2C:61:F6","Apple Inc."},
  {"D4:A3:3D","Apple Inc."},
  {"0C:A8:A7","Samsung Electronics "},
  {"B4:E6:2D","Espressif Inc."},
  {"F0:76:6F","Apple Inc."},
  {"40:98:AD","Apple Inc."},
  {"6C:4D:73","Apple Inc."},
  {"68:5A:CF","Samsung Electronics "},
  {"68:EF:43","Apple Inc."},
  {"D0:2B:20","Apple Inc."},
  {"C8:DF:84","Texas Instruments"},
  {"38:73:EA","IEEE Registration Au"},
  {"EC:1D:8B","Cisco Systems Inc"},
  {"38:0E:4D","Cisco Systems Inc"},
  {"9C:8C:6E","Samsung Electronics "},
  {"9C:E3:3F","Apple Inc."},
  {"78:67:D7","Apple Inc."},
  {"B8:C1:11","Apple Inc."},
  {"00:BF:61","Samsung Electronics "},
  {"F8:F2:1E","Intel Corporate"},
  {"70:7D:B9","Cisco Systems Inc"},
  {"A4:07:B6","Samsung Electronics "},
  {"08:78:08","Samsung Electronics "},
  {"88:75:98","Samsung Electronics "},
  {"C0:17:4D","Samsung Electronics "},
  {"00:22:91","Cisco Systems Inc"},
  {"08:15:2F","Samsung Electronics "},
  {"CC:22:37","IEEE Registration Au"},
  {"BC:3D:85","HUAWEI TECHNOLOGIES "},
  {"20:54:FA","HUAWEI TECHNOLOGIES "},
  {"38:37:8B","HUAWEI TECHNOLOGIES "},
  {"A4:34:F1","Texas Instruments"},
  {"C0:A5:3E","Apple Inc."},
  {"A8:BE:27","Apple Inc."},
  {"00:2E:C7","HUAWEI TECHNOLOGIES "},
  {"48:8E:EF","HUAWEI TECHNOLOGIES "},
  {"5C:03:39","HUAWEI TECHNOLOGIES "},
  {"5C:51:81","Samsung Electronics "},
  {"60:8E:08","Samsung Electronics "},
  {"F8:8A:3C","IEEE Registration Au"},
  {"58:C5:CB","Samsung Electronics "},
  {"B4:BF:F6","Samsung Electronics "},
  {"00:A3:8E","Cisco Systems Inc"},
  {"84:C0:EF","Samsung Electronics "},
  {"48:A7:4E","zte corporation"},
  {"28:C6:3F","Intel Corporate"},
  {"08:ED:02","IEEE Registration Au"},
  {"84:A9:C4","HUAWEI TECHNOLOGIES "},
  {"A0:08:6F","HUAWEI TECHNOLOGIES "},
  {"D0:6F:82","HUAWEI TECHNOLOGIES "},
  {"A0:F4:79","HUAWEI TECHNOLOGIES "},
  {"84:47:65","HUAWEI TECHNOLOGIES "},
  {"C4:FF:1F","HUAWEI TECHNOLOGIES "},
  {"60:D7:E3","IEEE Registration Au"},
  {"18:93:D7","Texas Instruments"},
  {"D4:61:9D","Apple Inc."},
  {"14:BD:61","Apple Inc."},
  {"00:2C:C8","Cisco Systems Inc"},
  {"7C:50:49","Apple Inc."},
  {"9C:DA:3E","Intel Corporate"},
  {"C4:B9:CD","Cisco Systems Inc"},
  {"C0:D3:C0","Samsung Electronics "},
  {"94:8B:C1","Samsung Electronics "},
  {"14:56:8E","Samsung Electronics "},
  {"40:F3:85","IEEE Registration Au"},
  {"88:78:73","Intel Corporate"},
  {"F8:75:88","HUAWEI TECHNOLOGIES "},
  {"F4:4C:7F","HUAWEI TECHNOLOGIES "},
  {"F8:A5:C5","Cisco Systems Inc"},
  {"A0:A3:3B","HUAWEI TECHNOLOGIES "},
  {"7C:67:A2","Intel Corporate"},
  {"28:16:AD","Intel Corporate"},
  {"D0:FF:98","HUAWEI TECHNOLOGIES "},
  {"68:27:37","Samsung Electronics "},
  {"3C:F8:62","Intel Corporate"},
  {"B0:E5:ED","HUAWEI TECHNOLOGIES "},
  {"C4:86:E9","HUAWEI TECHNOLOGIES "},
  {"2C:0B:E9","Cisco Systems Inc"},
  {"20:AB:37","Apple Inc."},
  {"60:F4:45","Apple Inc."},
  {"58:40:4E","Apple Inc."},
  {"D0:C5:F3","Apple Inc."},
  {"BC:9F:EF","Apple Inc."},
  {"A4:58:0F","IEEE Registration Au"},
  {"C0:BF:C0","HUAWEI TECHNOLOGIES "},
  {"A0:8C:F8","HUAWEI TECHNOLOGIES "},
  {"C8:F7:33","Intel Corporate"},
  {"A0:3D:6F","Cisco Systems Inc"},
  {"A0:E0:AF","Cisco Systems Inc"},
  {"8C:19:2D","IEEE Registration Au"},
  {"B4:96:91","Intel Corporate"},
  {"00:76:86","Cisco Systems Inc"},
  {"D0:60:8C","zte corporation"},
  {"70:1C:E7","Intel Corporate"},
  {"C8:21:58","Intel Corporate"},
  {"14:A5:1A","HUAWEI TECHNOLOGIES "},
  {"04:75:03","HUAWEI TECHNOLOGIES "},
  {"2C:BA:BA","Samsung Electronics "},
  {"40:D3:AE","Samsung Electronics "},
  {"88:E8:7F","Apple Inc."},
  {"9C:F4:8E","Apple Inc."},
  {"5C:F7:E6","Apple Inc."},
  {"B8:53:AC","Apple Inc."},
  {"20:3C:AE","Apple Inc."},
  {"A0:3B:E3","Apple Inc."},
  {"4C:32:75","Apple Inc."},
  {"9C:7D:A3","HUAWEI TECHNOLOGIES "},
  {"A4:C6:4F","HUAWEI TECHNOLOGIES "},
  {"00:D7:8F","Cisco Systems Inc"},
  {"70:2E:22","zte corporation"},
  {"38:16:D1","Samsung Electronics "},
  {"D0:17:6A","Samsung Electronics "},
  {"D4:88:90","Samsung Electronics "},
  {"54:92:BE","Samsung Electronics "},
  {"00:1A:8A","Samsung Electronics "},
  {"3C:5A:37","Samsung Electronics "},
  {"F4:9F:54","Samsung Electronics "},
  {"34:C3:AC","Samsung Electronics "},
  {"44:F4:59","Samsung Electronics "},
  {"00:26:5D","Samsung Electronics "},
  {"00:25:67","Samsung Electronics "},
  {"BC:B1:F3","Samsung Electronics "},
  {"00:23:99","Samsung Electronics "},
  {"7C:F8:54","Samsung Electronics "},
  {"C4:73:1E","Samsung Electronics "},
  {"00:1C:43","Samsung Electronics "},
  {"00:23:D6","Samsung Electronics "},
  {"00:1B:98","Samsung Electronics "},
  {"00:2A:10","Cisco Systems Inc"},
  {"00:A2:89","Cisco Systems Inc"},
  {"B8:BF:83","Intel Corporate"},
  {"84:E0:F4","IEEE Registration Au"},
  {"D8:30:62","Apple Inc."},
  {"8C:0D:76","HUAWEI TECHNOLOGIES "},
  {"84:BE:52","HUAWEI TECHNOLOGIES "},
  {"84:9F:B5","HUAWEI TECHNOLOGIES "},
  {"A4:CA:A0","HUAWEI TECHNOLOGIES "},
  {"14:F4:2A","Samsung Electronics "},
  {"08:08:C2","Samsung Electronics "},
  {"CC:FE:3C","Samsung Electronics "},
  {"28:BA:B5","Samsung Electronics "},
  {"E4:40:E2","Samsung Electronics "},
  {"10:3B:59","Samsung Electronics "},
  {"D8:90:E8","Samsung Electronics "},
  {"E4:12:1D","Samsung Electronics "},
  {"1C:62:B8","Samsung Electronics "},
  {"CC:F9:E8","Samsung Electronics "},
  {"D8:57:EF","Samsung Electronics "},
  {"18:E2:C2","Samsung Electronics "},
  {"98:52:B1","Samsung Electronics "},
  {"C4:62:EA","Samsung Electronics "},
  {"18:26:66","Samsung Electronics "},
  {"30:D6:C9","Samsung Electronics "},
  {"CC:07:AB","Samsung Electronics "},
  {"B4:3A:28","Samsung Electronics "},
  {"78:A8:73","Samsung Electronics "},
  {"58:FB:84","Intel Corporate"},
  {"C0:D3:91","IEEE Registration Au"},
  {"E8:EB:11","Texas Instruments"},
  {"C8:1F:BE","HUAWEI TECHNOLOGIES "},
  {"20:3D:B2","HUAWEI TECHNOLOGIES "},
  {"48:D5:39","HUAWEI TECHNOLOGIES "},
  {"C8:8D:83","HUAWEI TECHNOLOGIES "},
  {"00:A7:42","Cisco Systems Inc"},
  {"54:09:55","zte corporation"},
  {"18:33:9D","Cisco Systems Inc"},
  {"08:21:EF","Samsung Electronics "},
  {"34:14:5F","Samsung Electronics "},
  {"A0:3E:6B","IEEE Registration Au"},
  {"98:02:D8","IEEE Registration Au"},
  {"64:FB:81","IEEE Registration Au"},
  {"2C:26:5F","IEEE Registration Au"},
  {"D4:A1:48","HUAWEI TECHNOLOGIES "},
  {"D0:65:CA","HUAWEI TECHNOLOGIES "},
  {"8C:EB:C6","HUAWEI TECHNOLOGIES "},
  {"B0:89:00","HUAWEI TECHNOLOGIES "},
  {"E4:02:9B","Intel Corporate"},
  {"84:51:81","Samsung Electronics "},
  {"00:EB:D5","Cisco Systems Inc"},
  {"F4:5E:AB","Texas Instruments"},
  {"C4:A3:66","zte corporation"},
  {"60:73:BC","zte corporation"},
  {"D0:57:7B","Intel Corporate"},
  {"08:C0:21","HUAWEI TECHNOLOGIES "},
  {"60:08:10","HUAWEI TECHNOLOGIES "},
  {"48:43:5A","HUAWEI TECHNOLOGIES "},
  {"78:00:9E","Samsung Electronics "},
  {"AC:C3:3A","Samsung Electronics "},
  {"54:F2:01","Samsung Electronics "},
  {"70:28:8B","Samsung Electronics "},
  {"34:8A:7B","Samsung Electronics "},
  {"C4:7C:8D","IEEE Registration Au"},
  {"7C:B0:C2","Intel Corporate"},
  {"E0:0E:DA","Cisco Systems Inc"},
  {"8C:8E:F2","Apple Inc."},
  {"90:B0:ED","Apple Inc."},
  {"04:D3:CF","Apple Inc."},
  {"E0:C7:9D","Texas Instruments"},
  {"04:2A:E2","Cisco Systems Inc"},
  {"E0:B6:F5","IEEE Registration Au"},
  {"C4:F0:81","HUAWEI TECHNOLOGIES "},
  {"80:13:82","HUAWEI TECHNOLOGIES "},
  {"94:FE:22","HUAWEI TECHNOLOGIES "},
  {"60:83:34","HUAWEI TECHNOLOGIES "},
  {"E4:7E:66","HUAWEI TECHNOLOGIES "},
  {"94:DB:DA","HUAWEI TECHNOLOGIES "},
  {"1C:3A:DE","Samsung Electronics "},
  {"50:9E:A7","Samsung Electronics "},
  {"A8:81:95","Samsung Electronics "},
  {"88:AD:D2","Samsung Electronics "},
  {"A4:BF:01","Intel Corporate"},
  {"B8:05:AB","zte corporation"},
  {"78:96:82","zte corporation"},
  {"98:07:2D","Texas Instruments"},
  {"F0:C7:7F","Texas Instruments"},
  {"9C:52:F8","HUAWEI TECHNOLOGIES "},
  {"5C:F2:86","IEEE Registration Au"},
  {"00:CC:FC","Cisco Systems Inc"},
  {"54:5A:A6","Espressif Inc."},
  {"38:FD:FE","IEEE Registration Au"},
  {"B4:8B:19","Apple Inc."},
  {"BC:EC:5D","Apple Inc."},
  {"28:A0:2B","Apple Inc."},
  {"A0:C5:89","Intel Corporate"},
  {"38:B8:EB","IEEE Registration Au"},
  {"78:CA:83","IEEE Registration Au"},
  {"0C:11:67","Cisco Systems Inc"},
  {"50:F5:20","Samsung Electronics "},
  {"64:B3:10","Samsung Electronics "},
  {"A4:EB:D3","Samsung Electronics "},
  {"B8:C6:8E","Samsung Electronics "},
  {"04:FE:31","Samsung Electronics "},
  {"4C:BC:A5","Samsung Electronics "},
  {"D8:31:CF","Samsung Electronics "},
  {"B0:D0:9C","Samsung Electronics "},
  {"50:C8:E5","Samsung Electronics "},
  {"18:83:31","Samsung Electronics "},
  {"9C:65:B0","Samsung Electronics "},
  {"84:55:A5","Samsung Electronics "},
  {"A8:7C:01","Samsung Electronics "},
  {"34:37:59","zte corporation"},
  {"BC:62:0E","HUAWEI TECHNOLOGIES "},
  {"74:A5:28","HUAWEI TECHNOLOGIES "},
  {"5C:F6:DC","Samsung Electronics "},
  {"A0:D3:7A","Intel Corporate"},
  {"B8:03:05","Intel Corporate"},
  {"E0:97:96","HUAWEI TECHNOLOGIES "},
  {"5C:F8:21","Texas Instruments"},
  {"14:1F:BA","IEEE Registration Au"},
  {"80:7B:85","IEEE Registration Au"},
  {"CC:1B:E0","IEEE Registration Au"},
  {"F4:0E:11","IEEE Registration Au"},
  {"C4:85:08","Intel Corporate"},
  {"68:05:CA","Intel Corporate"},
  {"8C:A9:82","Intel Corporate"},
  {"BC:77:37","Intel Corporate"},
  {"24:77:03","Intel Corporate"},
  {"74:E5:0B","Intel Corporate"},
  {"D8:FC:93","Intel Corporate"},
  {"00:57:D2","Cisco Systems Inc"},
  {"64:7B:D4","Texas Instruments"},
  {"D8:95:2F","Texas Instruments"},
  {"B8:FF:FE","Texas Instruments"},
  {"C8:A0:30","Texas Instruments"},
  {"78:C5:E5","Texas Instruments"},
  {"04:E4:51","Texas Instruments"},
  {"50:56:63","Texas Instruments"},
  {"88:33:14","Texas Instruments"},
  {"44:C1:5C","Texas Instruments"},
  {"00:22:A5","Texas Instruments"},
  {"00:17:E4","Texas Instruments"},
  {"00:E0:FC","HUAWEI TECHNOLOGIES "},
  {"60:69:44","Apple Inc."},
  {"64:16:F0","HUAWEI TECHNOLOGIES "},
  {"AC:CF:85","HUAWEI TECHNOLOGIES "},
  {"18:8B:45","Cisco Systems Inc"},
  {"38:71:DE","Apple Inc."},
  {"70:81:EB","Apple Inc."},
  {"00:13:E8","Intel Corporate"},
  {"00:13:CE","Intel Corporate"},
  {"B8:B8:1E","Intel Corporate"},
  {"B4:6D:83","Intel Corporate"},
  {"C8:34:8E","Intel Corporate"},
  {"4C:34:88","Intel Corporate"},
  {"10:02:B5","Intel Corporate"},
  {"88:C2:55","Texas Instruments"},
  {"CC:78:AB","Texas Instruments"},
  {"74:A7:8E","zte corporation"},
  {"04:52:F3","Apple Inc."},
  {"98:F5:37","zte corporation"},
  {"5C:4C:A9","HUAWEI TECHNOLOGIES "},
  {"F4:C7:14","HUAWEI TECHNOLOGIES "},
  {"28:6E:D4","HUAWEI TECHNOLOGIES "},
  {"00:1E:10","HUAWEI TECHNOLOGIES "},
  {"54:39:DF","HUAWEI TECHNOLOGIES "},
  {"74:88:2A","HUAWEI TECHNOLOGIES "},
  {"88:E3:AB","HUAWEI TECHNOLOGIES "},
  {"C4:05:28","HUAWEI TECHNOLOGIES "},
  {"3C:DF:BD","HUAWEI TECHNOLOGIES "},
  {"50:9F:27","HUAWEI TECHNOLOGIES "},
  {"8C:34:FD","HUAWEI TECHNOLOGIES "},
  {"58:7F:66","HUAWEI TECHNOLOGIES "},
  {"64:A6:51","HUAWEI TECHNOLOGIES "},
  {"28:3C:E4","HUAWEI TECHNOLOGIES "},
  {"08:63:61","HUAWEI TECHNOLOGIES "},
  {"80:71:7A","HUAWEI TECHNOLOGIES "},
  {"F4:B8:5E","Texas Instruments"},
  {"68:C9:0B","Texas Instruments"},
  {"D4:F5:13","Texas Instruments"},
  {"50:72:24","Texas Instruments"},
  {"08:19:A6","HUAWEI TECHNOLOGIES "},
  {"3C:F8:08","HUAWEI TECHNOLOGIES "},
  {"48:62:76","HUAWEI TECHNOLOGIES "},
  {"B4:15:13","HUAWEI TECHNOLOGIES "},
  {"AC:4E:91","HUAWEI TECHNOLOGIES "},
  {"28:31:52","HUAWEI TECHNOLOGIES "},
  {"00:90:21","Cisco Systems Inc"},
  {"00:90:B1","Cisco Systems Inc"},
  {"04:BD:70","HUAWEI TECHNOLOGIES "},
  {"00:1A:B6","Texas Instruments"},
  {"00:12:D1","Texas Instruments"},
  {"00:12:37","Texas Instruments"},
  {"00:10:2F","Cisco Systems Inc"},
  {"00:10:0D","Cisco Systems Inc"},
  {"00:10:07","Cisco Systems Inc"},
  {"00:10:14","Cisco Systems Inc"},
  {"00:40:0B","Cisco Systems Inc"},
  {"00:90:BF","Cisco Systems Inc"},
  {"00:50:D1","Cisco Systems Inc"},
  {"00:90:D9","Cisco Systems Inc"},
  {"00:90:92","Cisco Systems Inc"},
  {"A0:E6:F8","Texas Instruments"},
  {"70:FF:76","Texas Instruments"},
  {"D0:39:72","Texas Instruments"},
  {"5C:31:3E","Texas Instruments"},
  {"00:60:70","Cisco Systems Inc"},
  {"00:E0:1E","Cisco Systems Inc"},
  {"1C:E6:C7","Cisco Systems Inc"},
  {"18:E7:28","Cisco Systems Inc"},
  {"D0:72:DC","Cisco Systems Inc"},
  {"28:C7:CE","Cisco Systems Inc"},
  {"F4:0F:1B","Cisco Systems Inc"},
  {"F8:C2:88","Cisco Systems Inc"},
  {"6C:99:89","Cisco Systems Inc"},
  {"1C:6A:7A","Cisco Systems Inc"},
  {"50:67:AE","Cisco Systems Inc"},
  {"F0:9E:63","Cisco Systems Inc"},
  {"CC:D5:39","Cisco Systems Inc"},
  {"50:06:04","Cisco Systems Inc"},
  {"4C:00:82","Cisco Systems Inc"},
  {"7C:95:F3","Cisco Systems Inc"},
  {"34:DB:FD","Cisco Systems Inc"},
  {"88:5A:92","Cisco Systems Inc"},
  {"04:6C:9D","Cisco Systems Inc"},
  {"84:B2:61","Cisco Systems Inc"},
  {"00:10:1F","Cisco Systems Inc"},
  {"54:A2:74","Cisco Systems Inc"},
  {"A0:55:4F","Cisco Systems Inc"},
  {"20:4C:9E","Cisco Systems Inc"},
  {"84:B8:02","Cisco Systems Inc"},
  {"B0:AA:77","Cisco Systems Inc"},
  {"BC:C4:93","Cisco Systems Inc"},
  {"A4:6C:2A","Cisco Systems Inc"},
  {"D0:A5:A6","Cisco Systems Inc"},
  {"3C:5E:C3","Cisco Systems Inc"},
  {"64:F6:9D","Cisco Systems Inc"},
  {"00:1D:4F","Apple Inc."},
  {"00:23:12","Apple Inc."},
  {"80:E0:1D","Cisco Systems Inc"},
  {"00:0A:27","Apple Inc."},
  {"34:51:C9","Apple Inc."},
  {"40:6C:8F","Apple Inc."},
  {"D0:23:DB","Apple Inc."},
  {"70:DE:E2","Apple Inc."},
  {"F0:CB:A1","Apple Inc."},
  {"18:20:32","Apple Inc."},
  {"60:FA:CD","Apple Inc."},
  {"00:3E:E1","Apple Inc."},
  {"FC:25:3F","Apple Inc."},
  {"18:34:51","Apple Inc."},
  {"0C:77:1A","Apple Inc."},
  {"D8:A2:5E","Apple Inc."},
  {"58:55:CA","Apple Inc."},
  {"DC:2B:61","Apple Inc."},
  {"40:A6:D9","Apple Inc."},
  {"28:6A:BA","Apple Inc."},
  {"4C:B1:99","Apple Inc."},
  {"C0:9F:42","Apple Inc."},
  {"70:56:81","Apple Inc."},
  {"04:F7:E4","Apple Inc."},
  {"34:C0:59","Apple Inc."},
  {"F0:D1:A9","Apple Inc."},
  {"04:0C:CE","Apple Inc."},
  {"40:3C:FC","Apple Inc."},
  {"48:60:BC","Apple Inc."},
  {"AC:3C:0B","Apple Inc."},
  {"70:11:24","Apple Inc."},
  {"60:FB:42","Apple Inc."},
  {"64:B9:E8","Apple Inc."},
  {"14:10:9F","Apple Inc."},
  {"04:26:65","Apple Inc."},
  {"EC:35:86","Apple Inc."},
  {"54:EA:A8","Apple Inc."},
  {"28:E1:4C","Apple Inc."},
  {"E4:C6:3D","Apple Inc."},
  {"54:E4:3A","Apple Inc."},
  {"04:DB:56","Apple Inc."},
  {"DC:9B:9C","Apple Inc."},
  {"54:72:4F","Apple Inc."},
  {"8C:7C:92","Apple Inc."},
  {"B0:34:95","Apple Inc."},
  {"F4:37:B7","Apple Inc."},
  {"78:FD:94","Apple Inc."},
  {"2C:BE:08","Apple Inc."},
  {"E8:80:2E","Apple Inc."},
  {"00:61:71","Apple Inc."},
  {"04:E5:36","Apple Inc."},
  {"A8:BB:CF","Apple Inc."},
  {"AC:7F:3E","Apple Inc."},
  {"20:A2:E4","Apple Inc."},
  {"BC:4C:C4","Apple Inc."},
  {"28:0B:5C","Apple Inc."},
  {"AC:FD:EC","Apple Inc."},
  {"D8:CF:9C","Apple Inc."},
  {"DC:37:14","Apple Inc."},
  {"6C:40:08","Apple Inc."},
  {"28:F0:76","Apple Inc."},
  {"40:33:1A","Apple Inc."},
  {"CC:C7:60","Apple Inc."},
  {"7C:01:91","Apple Inc."},
  {"AC:64:62","zte corporation"},
  {"48:13:7E","Samsung Electronics "},
  {"E4:35:C8","HUAWEI TECHNOLOGIES "},
  {"80:D6:05","Apple Inc."},
  {"DC:2B:2A","Apple Inc."},
  {"E8:BD:D1","HUAWEI TECHNOLOGIES "},
  {"38:2D:E8","Samsung Electronics "},
  {"C0:89:97","Samsung Electronics "},
  {"90:D8:F3","zte corporation"},
  {"38:01:95","Samsung Electronics "},
  {"5C:B3:95","HUAWEI TECHNOLOGIES "},
  {"30:F3:35","HUAWEI TECHNOLOGIES "},
  {"18:16:C9","Samsung Electronics "},
  {"84:2E:27","Samsung Electronics "},
  {"E0:DB:10","Samsung Electronics "},
  {"3C:DA:2A","zte corporation"},
  {"14:32:D1","Samsung Electronics "},
  {"90:00:DB","Samsung Electronics "},
  {"B4:EF:39","Samsung Electronics "},
  {"D8:74:95","zte corporation"},
  {"18:3A:2D","Samsung Electronics "},
  {"74:A0:63","HUAWEI TECHNOLOGIES "},
  {"6C:2F:2C","Samsung Electronics "},
  {"20:6E:9C","Samsung Electronics "},
  {"18:22:7E","Samsung Electronics "},
  {"30:C7:AE","Samsung Electronics "},
  {"34:DE:34","zte corporation"},
  {"30:F3:1D","zte corporation"},
  {"A0:EC:80","zte corporation"},
  {"6C:8B:2F","zte corporation"},
  {"CC:1A:FA","zte corporation"},
  {"B4:98:42","zte corporation"},
  {"DC:02:8E","zte corporation"},
  {"F4:7F:35","Cisco Systems Inc"},
  {"3C:CE:73","Cisco Systems Inc"},
  {"F0:F7:55","Cisco Systems Inc"},
  {"6C:9C:ED","Cisco Systems Inc"},
  {"30:E4:DB","Cisco Systems Inc"},
  {"00:07:7D","Cisco Systems Inc"},
  {"64:00:F1","Cisco Systems Inc"},
  {"40:55:39","Cisco Systems Inc"},
  {"C4:71:FE","Cisco Systems Inc"},
  {"00:06:F6","Cisco Systems Inc"},
  {"F8:66:F2","Cisco Systems Inc"},
  {"00:3A:9C","Cisco Systems Inc"},
  {"64:16:8D","Cisco Systems Inc"},
  {"00:26:CA","Cisco Systems Inc"},
  {"00:26:52","Cisco Systems Inc"},
  {"00:24:98","Cisco Systems Inc"},
  {"00:23:AB","Cisco Systems Inc"},
  {"00:22:56","Cisco Systems Inc"},
  {"00:21:56","Cisco Systems Inc"},
  {"00:21:D8","Cisco Systems Inc"},
  {"00:21:D7","Cisco Systems Inc"},
  {"00:21:1C","Cisco Systems Inc"},
  {"00:1F:9E","Cisco Systems Inc"},
  {"00:1E:F7","Cisco Systems Inc"},
  {"00:1C:B0","Cisco Systems Inc"},
  {"00:1C:57","Cisco Systems Inc"},
  {"00:1B:53","Cisco Systems Inc"},
  {"00:1B:67","Cisco Systems Inc"},
  {"00:1B:2B","Cisco Systems Inc"},
  {"00:1A:A1","Cisco Systems Inc"},
  {"00:19:E7","Cisco Systems Inc"},
  {"00:19:55","Cisco Systems Inc"},
  {"00:18:18","Cisco Systems Inc"},
  {"00:18:73","Cisco Systems Inc"},
  {"00:17:DF","Cisco Systems Inc"},
  {"00:15:63","Cisco Systems Inc"},
  {"00:13:80","Cisco Systems Inc"},
  {"00:13:60","Cisco Systems Inc"},
  {"00:12:D9","Cisco Systems Inc"},
  {"00:12:01","Cisco Systems Inc"},
  {"00:12:00","Cisco Systems Inc"},
  {"00:12:44","Cisco Systems Inc"},
  {"00:11:93","Cisco Systems Inc"},
  {"00:11:20","Cisco Systems Inc"},
  {"00:0F:8F","Cisco Systems Inc"},
  {"00:0F:23","Cisco Systems Inc"},
  {"00:0F:24","Cisco Systems Inc"},
  {"00:0F:35","Cisco Systems Inc"},
  {"00:0E:83","Cisco Systems Inc"},
  {"00:0E:D6","Cisco Systems Inc"},
  {"00:0E:39","Cisco Systems Inc"},
  {"00:0D:28","Cisco Systems Inc"},
  {"00:0C:31","Cisco Systems Inc"},
  {"00:0B:BF","Cisco Systems Inc"},
  {"00:0B:46","Cisco Systems Inc"},
  {"00:0A:F4","Cisco Systems Inc"},
  {"00:0A:41","Cisco Systems Inc"},
  {"00:0A:42","Cisco Systems Inc"},
  {"00:09:B7","Cisco Systems Inc"},
  {"00:09:11","Cisco Systems Inc"},
  {"00:09:12","Cisco Systems Inc"},
  {"00:08:E2","Cisco Systems Inc"},
  {"00:07:84","Cisco Systems Inc"},
  {"00:06:53","Cisco Systems Inc"},
  {"00:04:DE","Cisco Systems Inc"},
  {"00:05:31","Cisco Systems Inc"},
  {"00:04:9B","Cisco Systems Inc"},
  {"00:04:4E","Cisco Systems Inc"},
  {"00:03:FD","Cisco Systems Inc"},
  {"00:03:FE","Cisco Systems Inc"},
  {"00:04:27","Cisco Systems Inc"},
  {"00:02:FD","Cisco Systems Inc"},
  {"00:03:31","Cisco Systems Inc"},
  {"00:03:6B","Cisco Systems Inc"},
  {"00:03:6C","Cisco Systems Inc"},
  {"00:02:B9","Cisco Systems Inc"},
  {"00:02:BA","Cisco Systems Inc"},
  {"00:02:4B","Cisco Systems Inc"},
  {"00:01:C9","Cisco Systems Inc"},
  {"00:B0:C2","Cisco Systems Inc"},
  {"00:01:43","Cisco Systems Inc"},
  {"00:30:19","Cisco Systems Inc"},
  {"00:30:24","Cisco Systems Inc"},
  {"00:D0:BC","Cisco Systems Inc"},
  {"00:D0:06","Cisco Systems Inc"},
  {"00:D0:BB","Cisco Systems Inc"},
  {"00:D0:C0","Cisco Systems Inc"},
  {"C0:D6:0A","Texas Instruments"},
  {"28:83:C9","Apple Inc."},
  {"18:3F:70","Apple Inc."},
  {"A4:F6:E8","Apple Inc."},
  {"64:41:E6","Apple Inc."},
  {"70:BB:5B","Apple Inc."},
  {"74:0E:A4","Apple Inc."},
  {"60:57:C8","Apple Inc."},
  {"44:A0:38","Huawei Device Co. L"},
  {"D0:D7:BE","HUAWEI TECHNOLOGIES "},
  {"20:6B:F4","Huawei Device Co. L"},
  {"E8:2B:C5","Huawei Device Co. L"},
  {"08:27:6B","Huawei Device Co. L"},
  {"3C:13:BB","HUAWEI TECHNOLOGIES "},
  {"CC:36:CF","Cisco Systems Inc"},
  {"F4:DD:06","Samsung Electronics "},
  {"64:51:F4","Huawei Device Co. L"},
  {"48:63:45","Huawei Device Co. L"},
  {"38:90:AF","zte corporation"},
  {"18:79:FD","zte corporation"},
  {"0C:67:43","HUAWEI TECHNOLOGIES "},
  {"F4:79:46","HUAWEI TECHNOLOGIES "},
  {"94:33:D8","Cisco Systems Inc"},
  {"D0:6B:78","Apple Inc."},
  {"0C:53:B7","Apple Inc."},
  {"7C:F3:4D","Apple Inc."},
  {"70:BC:48","Cisco Systems Inc"},
  {"D0:C7:30","zte corporation"},
  {"A0:BC:6F","Cisco Systems Inc"},
  {"B0:8D:57","Cisco Systems Inc"},
  {"18:93:41","Intel Corporate"},
  {"DC:45:46","Intel Corporate"},
  {"94:CE:0F","Huawei Device Co. L"},
  {"88:3F:27","Huawei Device Co. L"},
  {"24:E2:9D","Huawei Device Co. L"},
  {"2C:20:80","Huawei Device Co. L"},
  {"CC:BC:2B","Huawei Device Co. L"},
  {"DC:97:BA","Intel Corporate"},
  {"A0:D3:65","Intel Corporate"},
  {"5C:16:7D","HUAWEI TECHNOLOGIES "},
  {"A4:A4:90","Samsung Electronics "},
  {"B8:A8:25","Samsung Electronics "},
  {"CC:F9:F0","Samsung Electronics "},
  {"DC:C4:9C","Samsung Electronics "},
  {"F8:42:88","Apple Inc."},
  {"88:B7:EB","Apple Inc."},
  {"10:A2:D3","Apple Inc."},
  {"98:D7:E1","Cisco Systems Inc"},
  {"F8:39:18","Cisco Systems Inc"},
  {"4C:97:CC","Apple Inc."},
  {"34:EE:16","Apple Inc."},
  {"48:84:9D","Texas Instruments"},
  {"60:0F:6B","Apple Inc."},
  {"34:96:77","zte corporation"},
  {"24:75:FC","zte corporation"},
  {"28:F8:C6","IEEE Registration Au"},
  {"94:40:F3","HUAWEI TECHNOLOGIES "},
  {"40:6F:27","HUAWEI TECHNOLOGIES "},
  {"18:CA:A7","zte corporation"},
  {"9C:38:18","Cisco Systems Inc"},
  {"B4:4C:90","Cisco Systems Inc"},
  {"8C:A6:82","IEEE Registration Au"},
  {"BC:62:9C","zte corporation"},
  {"68:49:83","HUAWEI TECHNOLOGIES "},
  {"E8:DA:3E","Huawei Device Co. L"},
  {"EC:B8:78","Huawei Device Co. L"},
  {"E0:DA:D7","zte corporation"},
  {"34:C8:D6","IEEE Registration Au"},
  {"28:1D:FB","HUAWEI TECHNOLOGIES "},
  {"0C:23:8D","HUAWEI TECHNOLOGIES "},
  {"DC:61:80","HUAWEI TECHNOLOGIES "},
  {"48:A3:BD","Texas Instruments"},
  {"04:23:22","Texas Instruments"},
  {"EC:C3:42","zte corporation"},
  {"AC:07:75","Apple Inc."},
  {"84:2F:57","Apple Inc."},
  {"68:34:21","Intel Corporate"},
  {"34:E3:FB","Samsung Electronics "},
  {"98:5F:41","Intel Corporate"},
  {"98:5A:98","HUAWEI TECHNOLOGIES "},
  {"E0:AD:9B","HUAWEI TECHNOLOGIES "},
  {"64:0C:91","Apple Inc."},
  {"58:93:E8","Apple Inc."},
  {"F0:04:E1","Apple Inc."},
  {"70:8C:F2","Apple Inc."},
  {"F8:73:DF","Apple Inc."},
  {"14:1B:A0","Apple Inc."},
  {"9C:4F:AC","zte corporation"},
  {"CC:81:7D","Apple Inc."},
  {"74:23:8D","zte corporation"},
  {"D0:69:C1","HUAWEI TECHNOLOGIES "},
  {"54:2F:2B","HUAWEI TECHNOLOGIES "},
  {"44:A3:BB","Intel Corporate"},
  {"94:B6:09","Intel Corporate"},
  {"78:34:09","HUAWEI TECHNOLOGIES "},
  {"14:9A:A3","HUAWEI TECHNOLOGIES "},
  {"A0:AD:62","HUAWEI TECHNOLOGIES "},
  {"5C:87:D8","IEEE Registration Au"},
  {"8C:C5:D0","Samsung Electronics "},
  {"28:B5:91","Cisco Systems Inc"},
  {"08:02:3C","Samsung Electronics "},
  {"78:B6:FE","Samsung Electronics "},
  {"2C:CA:16","Apple Inc."},
  {"14:14:7D","Apple Inc."},
  {"7C:2C:67","Espressif Inc."},
  {"C8:60:8F","Cisco Systems Inc"},
  {"00:83:20","Huawei Device Co. L"},
  {"7C:68:B9","Huawei Device Co. L"},
  {"20:A2:00","HUAWEI TECHNOLOGIES "},
  {"20:F3:07","zte corporation"},
  {"B0:F2:F6","Samsung Electronics "},
  {"84:FF:C2","Cisco Systems Inc"},
  {"78:85:17","Cisco Systems Inc"},
  {"74:1E:B1","Samsung Electronics "},
  {"A4:9F:E7","Samsung Electronics "},
  {"A4:1A:6E","zte corporation"},
  {"CC:3F:36","Apple Inc."},
  {"10:2F:CA","Apple Inc."},
  {"80:06:D9","zte corporation"},
  {"80:C0:1E","Intel Corporate"},
  {"C8:82:34","Cisco Systems Inc"},
  {"AC:86:D1","IEEE Registration Au"},
  {"F8:B3:B7","Espressif Inc."},
  {"E4:B3:23","Espressif Inc."},
  {"70:9A:C4","Huawei Device Co. L"},
  {"C4:FF:84","IEEE Registration Au"},
  {"34:4A:1B","zte corporation"},
  {"A0:33:4F","Cisco Systems Inc"},
  {"A0:A4:7F","Cisco Systems Inc"},
  {"10:A3:0F","HUAWEI TECHNOLOGIES "},
  {"C4:F7:C1","Apple Inc."},
  {"38:62:33","Apple Inc."},
  {"3C:8A:1F","Espressif Inc."},
  {"20:43:A8","Espressif Inc."},
  {"74:86:6F","zte corporation"},
  {"7C:60:DB","zte corporation"},
  {"C0:48:2F","IEEE Registration Au"},
  {"C8:E5:E0","HUAWEI TECHNOLOGIES "},
  {"BC:FF:54","zte corporation"},
  {"4C:2B:3B","Huawei Device Co. L"},
  {"E4:B1:07","Huawei Device Co. L"},
  {"58:B1:8F","Huawei Device Co. L"},
  {"B0:7A:DF","HUAWEI TECHNOLOGIES "},
  {"34:FF:F3","HUAWEI TECHNOLOGIES "},
  {"9C:67:D6","Intel Corporate"},
  {"6C:12:70","Apple Inc."},
  {"10:57:25","Cisco Systems Inc"},
  {"9C:A9:B8","Cisco Systems Inc"},
  {"40:F4:9F","Cisco Systems Inc"},
  {"30:29:4B","HUAWEI TECHNOLOGIES "},
  {"E0:4E:5D","HUAWEI TECHNOLOGIES "},
  {"9C:49:29","HUAWEI TECHNOLOGIES "},
  {"9C:83:06","Samsung Electronics "},
  {"68:DF:E4","Samsung Electronics "},
  {"78:26:A6","zte corporation"},
  {"CC:20:AC","Samsung Electronics "},
  {"30:01:AF","Cisco Systems Inc"},
  {"B4:CA:DD","Cisco Systems Inc"},
  {"4C:DA:38","Texas Instruments"},
  {"CC:DA:B5","Texas Instruments"},
  {"30:E4:D8","Huawei Device Co. L"},
  {"38:AA:09","Cisco Systems Inc"},
  {"D0:AA:5F","IEEE Registration Au"},
  {"A0:9A:8E","Apple Inc."},
  {"BC:9F:58","Apple Inc."},
  {"90:CD:E8","Apple Inc."},
  {"84:FE:40","HUAWEI TECHNOLOGIES "},
  {"EC:E9:F5","HUAWEI TECHNOLOGIES "},
  {"B0:5A:7B","Huawei Device Co. L"},
  {"BC:CD:99","Intel Corporate"},
  {"AC:45:EF","Intel Corporate"},
  {"28:0C:50","Intel Corporate"},
  {"38:7F:8B","Apple Inc."},
  {"5C:13:CC","Apple Inc."},
  {"4C:CD:B6","Apple Inc."},
  {"A0:48:39","HUAWEI TECHNOLOGIES "},
  {"F4:89:18","HUAWEI TECHNOLOGIES "},
  {"F4:68:02","HUAWEI TECHNOLOGIES "},
  {"44:A7:F4","Apple Inc."},
  {"18:66:96","IEEE Registration Au"},
  {"9C:E5:49","IEEE Registration Au"},
  {"90:B9:42","zte corporation"},
  {"20:1E:1D","HUAWEI TECHNOLOGIES "},
  {"98:FE:3E","Intel Corporate"},
  {"C0:A8:10","Intel Corporate"},
  {"04:F0:EE","Intel Corporate"},
  {"BC:F1:05","Intel Corporate"},
  {"78:1C:3C","Espressif Inc."},
  {"38:3F:E8","HUAWEI TECHNOLOGIES "},
  {"F8:68:FF","Cisco Systems Inc"},
  {"C4:CC:F9","zte corporation"},
  {"20:20:51","zte corporation"},
  {"78:52:37","zte corporation"},
  {"60:BD:83","HUAWEI TECHNOLOGIES "},
  {"10:67:A3","HUAWEI TECHNOLOGIES "},
  {"FC:4C:EF","Huawei Device Co. L"},
  {"A8:46:74","Espressif Inc."},
  {"8C:B5:0E","Cisco Systems Inc"},
  {"A8:46:16","HUAWEI TECHNOLOGIES "},
  {"A4:F6:E6","Apple Inc."},
  {"D4:63:C0","Apple Inc."},
  {"84:05:11","Apple Inc."},
  {"84:D7:DE","HUAWEI TECHNOLOGIES "},
  {"F0:12:04","IEEE Registration Au"},
  {"B0:0B:22","Huawei Device Co. L"},
  {"8C:05:72","Huawei Device Co. L"},
  {"54:A6:37","HUAWEI TECHNOLOGIES "},
  {"30:61:A2","HUAWEI TECHNOLOGIES "},
  {"D4:A0:FB","IEEE Registration Au"},
  {"64:75:20","zte corporation"},
  {"9C:13:9E","Espressif Inc."},
  {"A4:97:00","Cisco Systems Inc"},
  {"68:A5:93","Apple Inc."},
  {"A8:2C:89","Apple Inc."},
  {"80:12:42","Apple Inc."},
  {"B8:01:1F","Apple Inc."},
  {"DC:93:96","Apple Inc."},
  {"18:E6:71","Apple Inc."},
  {"D0:C6:7F","HUAWEI TECHNOLOGIES "},
  {"98:F3:F6","HUAWEI TECHNOLOGIES "},
  {"48:F6:EE","Espressif Inc."},
  {"24:F4:0A","Samsung Electronics "},
  {"78:C1:1D","Samsung Electronics "},
  {"E8:C9:13","Samsung Electronics "},
  {"4C:A9:54","Intel Corporate"},
  {"08:EB:21","Intel Corporate"},
  {"08:92:72","Espressif Inc."},
  {"54:DD:21","Huawei Device Co. L"},
  {"C8:E3:1D","HUAWEI TECHNOLOGIES "},
  {"50:AC:B9","HUAWEI TECHNOLOGIES "},
  {"28:57:5D","Apple Inc."},
  {"34:10:BE","Apple Inc."},
  {"D8:52:FA","Texas Instruments"},
  {"F4:33:B7","Apple Inc."},
  {"38:E2:C4","Texas Instruments"},
  {"C8:C8:3F","Texas Instruments"},
  {"E0:D4:91","Cisco Systems Inc"},
  {"A4:DC:D5","Cisco Systems Inc"},
  {"50:FA:CB","IEEE Registration Au"},
  {"B8:52:13","zte corporation"},
  {"9C:E4:50","IEEE Registration Au"},
  {"78:79:84","Apple Inc."},
  {"70:EB:A5","Huawei Device Co. L"},
  {"C8:90:F7","HUAWEI TECHNOLOGIES "},
  {"F0:40:AF","IEEE Registration Au"},
  {"C8:78:F7","Cisco Systems Inc"},
  {"E0:72:56","Intel Corporate"},
  {"84:D1:C1","Intel Corporate"},
  {"E8:F6:D7","IEEE Registration Au"},
  {"14:5E:BC","HUAWEI TECHNOLOGIES "},
  {"10:88:D3","HUAWEI TECHNOLOGIES "},
  {"FC:88:27","Apple Inc."},
  {"04:34:CF","Apple Inc."},
  {"60:DE:18","Apple Inc."},
  {"10:BC:36","Huawei Device Co. L"},
  {"B4:F4:9B","Huawei Device Co. L"},
  {"74:24:35","Huawei Device Co. L"},
  {"0C:0E:CB","Huawei Device Co. L"},
  {"E8:80:E7","Huawei Device Co. L"},
  {"5C:5C:75","IEEE Registration Au"},
  {"68:B5:E3","HUAWEI TECHNOLOGIES "},
  {"C4:6D:D1","HUAWEI TECHNOLOGIES "},
  {"34:A1:37","HUAWEI TECHNOLOGIES "},
  {"D8:31:39","zte corporation"},
  {"48:9D:31","Espressif Inc."},
  {"14:E2:2A","Cisco Systems Inc"},
  {"5C:D3:3D","Samsung Electronics "},
  {"58:AD:08","IEEE Registration Au"},
  {"68:1A:47","Apple Inc."},
  {"28:49:E9","Apple Inc."},
  {"78:96:0D","Apple Inc."},
  {"80:1D:39","Apple Inc."},
  {"CC:72:2A","Apple Inc."},
  {"60:15:9F","IEEE Registration Au"},
  {"84:16:23","zte corporation"},
  {"D0:F8:15","HUAWEI TECHNOLOGIES "},
  {"20:9B:A9","Espressif Inc."},
  {"2C:63:A1","Huawei Device Co. L"},
  {"B4:91:07","HUAWEI TECHNOLOGIES "},
  {"FC:EF:D7","HUAWEI TECHNOLOGIES "},
  {"68:09:47","Espressif Inc."},
  {"70:AF:09","Espressif Inc."},
  {"90:47:C2","Intel Corporate"},
  {"48:40:D5","Intel Corporate"},
  {"64:9B:8F","Texas Instruments"},
  {"28:9E:1E","Texas Instruments"},
  {"6C:47:80","IEEE Registration Au"},
  {"50:71:64","Cisco Systems Inc"},
  {"18:A0:84","Apple Inc."},
  {"58:2A:93","Apple Inc."},
  {"64:C9:05","Apple Inc."},
  {"50:63:82","HUAWEI TECHNOLOGIES "},
  {"BC:68:C3","HUAWEI TECHNOLOGIES "},
  {"3C:BF:D7","Apple Inc."},
  {"88:7E:9B","Apple Inc."},
  {"54:2A:43","Apple Inc."},
  {"A4:93:FE","HUAWEI TECHNOLOGIES "},
  {"44:9A:52","zte corporation"},
  {"64:AC:E0","Samsung Electronics "},
  {"24:68:00","Samsung Electronics "},
  {"F0:67:B1","Samsung Electronics "},
  {"90:0A:48","Samsung Electronics "},
  {"EC:B9:A5","Huawei Device Co. L"},
  {"04:80:1A","Huawei Device Co. L"},
  {"FC:EB:7B","HUAWEI TECHNOLOGIES "},
  {"00:CC:05","HUAWEI TECHNOLOGIES "},
  {"B4:15:84","Samsung Electronics "},
  {"04:1C:6C","Intel Corporate"},
  {"10:9A:BA","Intel Corporate"},
  {"AC:05:C7","Intel Corporate"},
  {"14:3E:C2","Intel Corporate"},
  {"4C:6E:44","IEEE Registration Au"},
  {"84:98:A7","Texas Instruments"},
  {"44:32:1D","HUAWEI TECHNOLOGIES "},
  {"94:46:67","Cisco Systems Inc"},
  {"8C:14:2A","Cisco Systems Inc"},
  {"20:AE:B6","Huawei Device Co. L"},
  {"7C:16:2A","Huawei Device Co. L"},
  {"E0:A4:47","zte corporation"},
  {"B0:DE:31","Samsung Electronics "},
  {"80:E8:A4","zte corporation"},
  {"90:4D:E2","Apple Inc."},
  {"EC:DC:AA","Apple Inc."},
  {"08:24:0B","Apple Inc."},
  {"0C:0E:C1","IEEE Registration Au"},
  {"84:DD:84","Cisco Systems Inc"},
  {"A0:24:90","IEEE Registration Au"},
  {"2C:3A:E8","Espressif Inc."},
  {"EC:FA:BC","Espressif Inc."},
  {"DC:4F:22","Espressif Inc."},
  {"44:B1:76","Espressif Inc."},
  {"9C:CC:01","Espressif Inc."},
  {"A4:CB:8F","Espressif Inc."},
  {"90:70:69","Espressif Inc."},
  {"20:6E:F1","Espressif Inc."},
  {"18:8B:0E","Espressif Inc."},
  {"08:A6:F7","Espressif Inc."},
  {"2C:BC:BB","Espressif Inc."},
  {"EC:C9:FF","Espressif Inc."},
  {"E4:B0:63","Espressif Inc."},
  {"1C:69:20","Espressif Inc."},
  {"88:13:BF","Espressif Inc."},
  {"34:5F:45","Espressif Inc."},
  {"C0:5D:89","Espressif Inc."},
  {"DC:DA:0C","Espressif Inc."},
  {"74:4D:BD","Espressif Inc."},
  {"30:C9:22","Espressif Inc."},
  {"EC:64:C9","Espressif Inc."},
  {"F0:F5:BD","Espressif Inc."},
  {"EC:62:60","Espressif Inc."},
  {"C8:F0:9E","Espressif Inc."},
  {"DC:54:75","Espressif Inc."},
  {"48:27:E2","Espressif Inc."},
  {"A8:03:2A","Espressif Inc."},
  {"60:55:F9","Espressif Inc."},
  {"94:3C:C6","Espressif Inc."},
  {"30:C6:F7","Espressif Inc."},
  {"10:97:BD","Espressif Inc."},
  {"78:21:84","Espressif Inc."},
  {"7C:87:CE","Espressif Inc."},
  {"58:BF:25","Espressif Inc."},
  {"24:D7:EB","Espressif Inc."},
  {"64:E8:33","Espressif Inc."},
  {"64:B7:08","Espressif Inc."},
  {"3C:71:BF","Espressif Inc."},
  {"24:A1:60","Espressif Inc."},
  {"B4:3A:45","Espressif Inc."},
  {"68:25:DD","Espressif Inc."},
  {"6C:C8:40","Espressif Inc."},
  {"28:56:2F","Espressif Inc."},
  {"D4:8C:49","Espressif Inc."},
  {"DC:1E:D5","Espressif Inc."},
  {"30:ED:A0","Espressif Inc."},
  {"30:62:22","Samsung Electronics "},
  {"D0:CF:13","Espressif Inc."},
  {"E4:70:10","Apple Inc."},
  {"C0:58:2E","Cisco Systems Inc"},
  {"E4:13:5C","Cisco Systems Inc"},
  {"D8:C9:60","Huawei Device Co. L"},
  {"30:E2:26","Apple Inc."},
  {"84:27:89","Apple Inc."},
  {"B4:A6:4A","Espressif Inc."},
  {"88:F2:CE","Apple Inc."},
  {"88:10:32","Apple Inc."},
  {"34:C3:86","Apple Inc."},
  {"AC:E6:FB","Apple Inc."},
  {"80:3F:D4","Apple Inc."},
  {"44:E8:53","Apple Inc."},
  {"DC:E5:41","Apple Inc."},
  {"DC:0A:69","Espressif Inc."},
  {"B4:28:02","Intel Corporate"},
  {"08:25:32","IEEE Registration Au"},
  {"48:AF:F3","Espressif Inc."},
  {"CC:68:C7","Espressif Inc."},
  {"34:AC:2F","zte corporation"},
  {"80:53:E0","Espressif Inc."},
  {"1C:29:04","Espressif Inc."},
  {"20:25:65","Espressif Inc."},
  {"84:3C:FC","HUAWEI TECHNOLOGIES "},
  {"10:3B:54","HUAWEI TECHNOLOGIES "},
  {"34:EF:D7","HUAWEI TECHNOLOGIES "},
  {"78:49:D7","Samsung Electronics "},
  {"90:F8:0C","Samsung Electronics "},
  {"1C:84:A6","Cisco Systems Inc"},
  {"1C:22:26","Cisco Systems Inc"},
  {"48:82:DF","Huawei Device Co. L"},
  {"4C:3C:E2","Huawei Device Co. L"},
  {"F4:89:74","Cisco Systems Inc"},
  {"DC:55:B1","Espressif Inc."},
  {"54:9D:EA","Espressif Inc."},
  {"64:89:14","Espressif Inc."},
  {"C8:B0:B2","zte corporation"},
  {"AC:9A:3F","Texas Instruments"},
  {"D8:93:33","HUAWEI TECHNOLOGIES "},
  {"7C:19:60","HUAWEI TECHNOLOGIES "},
  {"24:77:55","Huawei Device Co. L"},
  {"4C:CB:EA","Huawei Device Co. L"},
  {"14:A6:B9","Samsung Electronics "},
  {"BC:EB:E8","Samsung Electronics "},
  {"F0:E4:26","Samsung Electronics "},
  {"94:B4:3A","Samsung Electronics "},
  {"68:7D:AC","Samsung Electronics "},
  {"20:CC:73","Samsung Electronics "},
  {"78:0E:3E","HUAWEI TECHNOLOGIES "},
  {"F8:29:3A","HUAWEI TECHNOLOGIES "},
  {"34:2D:0F","zte corporation"},
  {"E4:07:B4","HUAWEI TECHNOLOGIES "},
  {"74:89:27","Espressif Inc."},
  {"14:04:98","Apple Inc."},
  {"14:D5:5C","Apple Inc."},
  {"C8:F1:0A","IEEE Registration Au"},
  {"4C:84:21","Espressif Inc."},
  {"80:84:26","Huawei Device Co. L"},
  {"3C:E2:55","Espressif Inc."},
  {"60:C8:07","Apple Inc."},
  {"CC:E7:32","Espressif Inc."},
  {"08:F6:79","Huawei Device Co. L"},
  {"4C:64:C9","Huawei Device Co. L"},
  {"50:25:FE","Huawei Device Co. L"},
  {"70:BE:8E","Huawei Device Co. L"},
  {"E4:C1:D8","HUAWEI TECHNOLOGIES "},
  {"04:95:8E","HUAWEI TECHNOLOGIES "},
  {"D4:3F:38","HUAWEI TECHNOLOGIES "},
  {"BC:90:1C","HUAWEI TECHNOLOGIES "},
  {"EC:87:7C","Huawei Device Co. L"},
  {"F0:52:4D","Samsung Electronics "},
  {"08:A7:E9","Cisco Systems Inc"},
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
      // Randomisierte MAC - Typ (WechselMAC vs. fest) wird mit angezeigt
      return randomMacLabel(mac);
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
  {"fffa","DRONE REMOTE ID"},  // ASTM F3411 Drone Remote ID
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
    } else if(frameType == 0x10) {  // URL Frame — KLAARTEXT!
      // Eddystone URL: Frame Type (0x10) + Tx Power (1 byte) + URL Scheme (1 byte) + URL
      uint8_t urlScheme = (uint8_t)eddystoneData[2];
      String scheme = "";
      if(urlScheme == 0x00) scheme = "http://www.";
      else if(urlScheme == 0x01) scheme = "https://www.";
      else if(urlScheme == 0x02) scheme = "http://";
      else if(urlScheme == 0x03) scheme = "https://";
      
      String url = scheme;
      for(size_t i = 3; i < eddystoneData.length(); i++) {
        char c = (char)eddystoneData[i];
        if(c >= 32 && c < 127) url += c;
      }
      result = "URL: " + url;
    } else if(frameType == 0x20) {  // TLM Frame
      result = "Eddystone TLM";
    }
  }
  
  // 3. Google Find My Device Network (UUID FD44) — Android-Tracker
  // (Chipolo, Pebblebee etc.): Gegenstueck zu Apple FindMy. Erst pruefen,
  // Tracker-Kategorie schlaegt Modellnamen.
  static const NimBLEUUID fmdnUUID("FD44");
  std::string fmdnData = adv->getServiceData(fmdnUUID);
  if (fmdnData.length() > 0) {
    return "Android Tracker (FMDN)";
  }

  // 3b. Google Fast Pair (UUID FE2C): 24-bit Modell-ID -> Klartext
  // Format A (Kopplungsmodus, laut Spec): 3 Bytes = Modell-ID (big-endian)
  // Format B: [0]=Version/Flags 0x00, [1]=(Len<<4)|0x7, [2..2+Len]=Modell-ID
  static const NimBLEUUID fastPairUUID("FE2C");
  std::string fpData = adv->getServiceData(fastPairUUID);
  if (fpData.length() >= 3) {
    uint32_t modelId = 0;
    bool pairingMode = false;
    if (fpData.length() == 3) {
      modelId = ((uint32_t)(uint8_t)fpData[0] << 16) | ((uint32_t)(uint8_t)fpData[1] << 8) | (uint8_t)fpData[2];
      pairingMode = true;  // Spec: 3 Bytes = discoverable/Kopplungsmodus
    } else if (((uint8_t)fpData[1] & 0x0F) == 0x07) {
      uint8_t mlen = ((uint8_t)fpData[1] >> 4) & 0x07;
      if (mlen == 3 && fpData.length() >= 5) {
        modelId = ((uint32_t)(uint8_t)fpData[2] << 16) | ((uint32_t)(uint8_t)fpData[3] << 8) | (uint8_t)fpData[4];
      }
    }
    if (modelId != 0) {
      const char* fpName = lookupFastPairModel(modelId);
      if (fpName != nullptr) {
        String fpLabel = String("Fast Pair: ") + fpName;
        if (pairingMode) fpLabel += " (Kopplung)";
        return fpLabel;
      }
      // Unbekannte Modell-ID: nur im Kopplungsmodus melden — sonst wuerde
      // ein generisches Label echte GAP-Namen ueberschreiben.
      if (pairingMode) return "Google Fast Pair (Kopplung)";
    }
  }

  // 3c. iBeacon (kann auch Service Data haben, aber meist Manufacturer Data)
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

  // 4) Samsung EasySetup (Company 0x0075): Galaxy Watch/Buds-Kopplungs-Popup
  // Formate (Bruce/Flipper ble_spam, BLE-Payloads): FF 75 00 01 ... = Watch
  // (Len 0x0E), FF 75 00 42 ... = Buds. Rest generisch.
  if (companyId == 0x0075) {
    std::vector<uint8_t> sPayload = adv->getPayload();
    for (size_t i = 1; i + 3 < sPayload.size(); ++i) {
      if (sPayload[i] == 0xFF && sPayload[i + 1] == 0x75 && sPayload[i + 2] == 0x00) {
        uint8_t type = sPayload[i + 3];
        if (type == 0x01 && sPayload[i - 1] == 0x0E) return "Galaxy Watch (EasySetup)";
        if (type == 0x42) return "Galaxy Buds (EasySetup)";
        return "Samsung (EasySetup)";
      }
    }
    return "Samsung (EasySetup)";
  }

  // 5) Microsoft Swift Pair / CDP (Company 0x0006)
  // Swift Pair Beacon 0x03 (+ Sub-Scenario 0x00/0x01/0x02, Reserved 0x80) wird
  // laut MS-Doku NUR im Kopplungsmodus gesendet = jemand koppelt gerade.
  // CDP Beacon 0x01 = Nearby/Continue-on-PC-Umgebung.
  if (companyId == 0x0006) {
    std::vector<uint8_t> mPayload = adv->getPayload();
    for (size_t i = 1; i + 3 < mPayload.size(); ++i) {
      if (mPayload[i] == 0xFF && mPayload[i + 1] == 0x06 && mPayload[i + 2] == 0x00) {
        uint8_t beacon = mPayload[i + 3];
        if (beacon == 0x03) return "Microsoft Swift Pair (Kopplung)";
        if (beacon == 0x01) return "Microsoft (CDP)";
        return "Microsoft (Beacon)";
      }
    }
    return "Microsoft (Beacon)";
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

  for (size_t i = 0; i + 3 < len; ++i) {
    // Continuity = MANUFACTURER-DATA 0xFF 0x4C 0x00 (NICHT Service-Data!)
    if (data[i] == 0xFF && data[i + 1] == 0x4C && data[i + 2] == 0x00) return true;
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
      if (gDebugLogs) addLogLine("AIRTAG GEFUNDEN (OfflineFinding)! MAC=" + mac + " Offset=" + String(i));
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
      if (gDebugLogs) addLogLine("AIRTAG GEFUNDEN (Continuity deviceType=0x00)! MAC=" + mac + " Offset=" + String(i));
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
  
  // Continuity-Header: MANUFACTURER-DATA 0xFF 0x4C 0x00 [Subtyp] [Len] [Daten]
  // (alte Version suchte 0x16 0xFE 0x2C = Service-Data -> fand NIE etwas!)
  for(size_t i = 0; i + 3 < len; ++i) {
    if(data[i] == 0xFF && data[i+1] == 0x4C && data[i+2] == 0x00) {

      if(i + 3 < len) {
        uint8_t deviceType = data[i + 3];  // Continuity-SUBTYP (acble.lua-Katalog)
        
        // ─── CONTINUITY-SUBTYPEN (ECHTER KATALOG: acble.lua / furiousMAC) ───
        if(deviceType == 0x01) return "AirDrop Hash";
        if(deviceType == 0x02) return "iBeacon";
        if(deviceType == 0x03) return "AirPrint";
        if(deviceType == 0x05) return "AirDrop";
        if(deviceType == 0x06) return "HomeKit";
        if(deviceType == 0x07) {
          // Proximity Pairing: AirPods/Beats, Modell = uint16 LE bei +2
          // Layout: [Modell:2] [Status] [Akku1] [Akku2] [Deckel] [Farbe]
          // Akku-Nibbles = Zehnerschritte in % (0-10), 0x0F = nicht vorhanden
          uint16_t model = 0;
          if(i + 6 < len) model = (uint16_t)data[i + 5] | ((uint16_t)data[i + 6] << 8);
          String mn;
          switch(model) {
            case 0x2002: mn = "AirPods"; break;
            case 0x2003: mn = "Powerbeats 3"; break;
            case 0x2005: mn = "BeatsX"; break;
            case 0x2006: mn = "Beats Solo 3"; break;
            case 0x200A: mn = "AirPods Max"; break;
            case 0x200B: mn = "Powerbeats Pro"; break;
            case 0x200C: mn = "Beats Solo Pro"; break;
            case 0x200E: mn = "AirPods Pro"; break;
            case 0x200F: mn = "AirPods 2"; break;
            case 0x2010: mn = "Beats Flex"; break;
            case 0x2011: mn = "Beats Studio Buds"; break;
            case 0x2012: mn = "Beats Fit Pro"; break;
            case 0x2013: mn = "AirPods 3"; break;
            case 0x2014: mn = "AirPods Pro 2"; break;
            default:     mn = "Fake AirPods"; break;  // unbekannte Modell-ID = Fake (oder neues Apple-Modell nachtragen!)
          }
          // Zustand + Akku (Peters Vision: 'AirPods Pro 2 Ohr 70/80/60')
          if(i + 8 < len) {
            uint8_t st = data[i + 7];
            uint8_t b1 = data[i + 8];
            uint8_t b2 = (i + 9 < len) ? data[i + 9] : 0x0F;
            String zustand;
            if((st & 0x0F) == 0x0B)      zustand = "Ohr";   // beide im Ohr
            else if((st & 0x70) == 0x70) zustand = "Case";  // im Case
            else                          zustand = "aus";  // draussen
            auto pct = [](uint8_t nib) -> int { return (nib <= 10) ? nib * 10 : -1; };
            int l = pct(b1 & 0x0F), r = pct(b1 >> 4), c = pct(b2 & 0x0F);
            char buf[28];
            snprintf(buf, sizeof(buf), " %s/%d/%d/%d", zustand.c_str(), l, r, c);  // 'aus/20/20/20' (Peters Slash)
            String bat = String(buf);
            bat.replace("/-1", "/?");  // fehlende Nibbles ehrlich als ? zeigen
            if(bat.endsWith(" ?")) bat = bat.substring(0, bat.length() - 2);
            return mn + bat;
          }
          return mn;
        }
        if(deviceType == 0x08) return "Hey Siri";
        if(deviceType == 0x09) return "Apple AirPlay";
        if(deviceType == 0x0A) return "AirPlay Quelle";
        if(deviceType == 0x0B) return "Apple Pencil";
        if(deviceType == 0x0C) return "Apple Handoff";  // iPhone/iPad/Mac
        if(deviceType == 0x0D) return "Apple Tethering";
        if(deviceType == 0x0E) return "Instant Hotspot";
        if(deviceType == 0x0F) {
          // Nearby Action: letztes Byte = GERAETEKLASSE (acble.lua)
          uint8_t cls = 0;
          if(i + 4 < len) {
            uint8_t dlen = data[i + 4];
            if(dlen >= 1 && (i + 4 + dlen) < len) cls = data[i + 4 + dlen];
          }
          switch(cls & 0x0F) {
            case 0x2: return "iPhone (Setup)";
            case 0x4: return "iPod";
            case 0x6: return "iPad (Setup)";
            case 0x8: return "HomePod";
            case 0xA: return "Mac (Setup)";
            case 0xC: return "Apple TV";
            case 0xE: return "Apple Watch (Setup)";
            default:  return "Apple Nearby Action";
          }
        }
        if(deviceType == 0x10) {
          // Nearby Info: AKTIVITAET im unteren Nibble (acble.lua)
          if(i + 5 < len) {
            uint8_t act = data[i + 5] & 0x0F;
            switch(act) {
              case 0x03: return "iPhone (ruhig)";
              case 0x05: return "iPhone (Audio)";
              case 0x07: return "iPhone (entsperrt)";  // Peters Beobachtung: zeigt entsperrtes Handy in Benutzung
              case 0x0A: return "Apple Watch getragen";  // Aktivitaet: Uhr am Handgelenk
              case 0x0B: return "iPhone (frisch genutzt)";
              case 0x0D: return "iPhone (aktiv)";  // 'faehrt' war zu viel behauptet: nur 'in Bewegung/nicht ruhend' (Peters Call)
              case 0x0E: return "iPhone (Telefonat)";
              default:   return "Apple Nearby";
            }
          }
          return "Apple Nearby";
        }
        if(deviceType == 0x12) return "Apple FindMy";
        // Unbekannter Subtyp: faellt durch zum Debug-Log unten
        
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
      if (gDebugLogs) addLogLine("APPLE CONTINUITY: Unbekannter Device-Typ 0x" + String(deviceType, HEX) +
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
  
  // ─── SPEZIAL-GERÄTE MAPPING ───
  // Bekannte Geräte die umbenannt werden sollen
  if (gapName.indexOf("DS80QY") >= 0) {
    return "LG Soundbar DS80Q";
  }
  if (gapName.indexOf("LG_Speaker") >= 0) {
    return "LG Soundbar";
  }
  if (gapName.indexOf("LE_WF-1000XM4") >= 0 || gapName.indexOf("LE_WF_1000XM4") >= 0) {
    return "Sony WF 1000XM4";  // Peters Uebersetzung 15.12.26 (echte GAP: LE_WF-1000XM4)
  }
  if (gapName.indexOf("LE_BWHP") >= 0) {
    return "B&W Headphones";  // Bowers & Wilkins Kopfhoerer (Peters Name 14.12.26)
  }
  // ─── ENDE SPEZIAL-GERÄTE ───
  
  // ─── JABRA SPEZIAL-ERKENNUNG ───
  // Jabra sendet oft keinen Namen wenn schon verbunden — aber OUI 0x00A8 verrät es
  if (ouiManufacturer.indexOf("Jabra") >= 0 || companyFromManuData.indexOf("Jabra") >= 0) {
    // Prüfe ob GAP-Name vorhanden ist
    if (gapName.length() > 0 && gapName.indexOf("Jabra") >= 0) {
      return gapName;  // "Jabra Elite 45h" etc.
    }
    // Kein Name — aber wir wissen es ist Jabra
    return "Jabra (Audio)";
  }
  // ─── ENDE JABRA SPEZIAL ───
  
  // Apple-Erkennung (inkl. Deep-Packet-Signatur für AirTag)
  bool isAirTagDevice = isAirTag(adv);
  
  // ─── TRACKER-ERKENNUNG (Qwendolin Signaturen) ───
  String trackerLabel = "";
  
  // Drone Remote ID (ASTM F3411) — Manufacturer ID 0x0E
  if (companyId == 0x000E) {
    trackerLabel = "DRONE REMOTE ID";
    addLogLine("DRONE REMOTE ID (ASTM F3411) erkannt! CID=0x0E MAC=" + mac);
  }
  // Samsung SmartTag (Company ID 0x0075)
  else if (companyId == 0x0075 && manuData.length() >= 3) {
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
    isSuppressedOut = false;  // Tracker NICHT unterdrücken - wir WOLLEN sie sehen!
    return trackerLabel;
  }
  // ─── POLIZEI / MILITÄR BLE-ERKENNUNG ───
  
  // Motorola APX / MOT (Company ID 0x000F = Motorola)
  if (companyId == 0x000F) {
    trackerLabel = "POL-RADIO?";
    addLogLine("MIL/LEO: Motorola BLE erkannt! MAC=" + mac);
  }
  // Motorola Solutions (0x01D3)
  else if (companyId == 0x01D3) {
    trackerLabel = "POL-RADIO?";
    addLogLine("MIL/LEO: Motorola Solutions! MAC=" + mac);
  }
  // L3Harris (Company ID 0x0427)
  else if (companyId == 0x0427) {
    trackerLabel = "POL-RADIO?";
    addLogLine("MIL/LEO: L3Harris erkannt! MAC=" + mac);
  }
  // Name-basierte Erkennung (Fallback)
  else {
    String devName = String(adv->getName().c_str());
    if (devName.length() > 0) {
      String nameUpper = devName;
      nameUpper.toUpperCase();
      if (nameUpper.indexOf("APX") >= 0 || nameUpper.indexOf("MOTOROLA") >= 0) {
        trackerLabel = "POL-RADIO?";
        addLogLine("MIL/LEO: APX per Name erkannt! " + devName + " MAC=" + mac);
      } else if (nameUpper.indexOf("HARRIS") >= 0 || nameUpper.indexOf("L3HARRIS") >= 0) {
        trackerLabel = "POL-RADIO?";
        addLogLine("MIL/LEO: L3Harris per Name erkannt! " + devName + " MAC=" + mac);
      } else if (nameUpper.indexOf("STINGRAY") >= 0 || nameUpper.indexOf("HAILSTORM") >= 0 || nameUpper.indexOf("KINGFISH") >= 0) {
        trackerLabel = "ABHÖRGERÄT!";
        addLogLine("WARNING: Möglicher IMSI Catcher! " + devName + " MAC=" + mac);
      }
    }
  }
  
  // Erkannt → sofort zurückgeben
  if (trackerLabel.length() > 0 && trackerLabel != "Samsung SmartTag" && trackerLabel != "Samsung SmartTag+" && trackerLabel != "Tile Tracker" && trackerLabel != "Tile" && trackerLabel != "Chipolo" && trackerLabel != "Eufy Tracker" && trackerLabel != "Pebblebee" && trackerLabel != "FindMy Tracker" && trackerLabel != "FindMy Zubehoer") {
    isSuppressedOut = false;  // Tracker NICHT unterdrücken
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
      if (gDebugLogs) addLogLine("AIRTAG ERKANNT in bestBleLabel: MAC=" + mac);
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
      // AirTags NICHT unterdrücken - wir wollen sie sehen!
      // Nur generische Apple-Geräte (iPhone, Mac, etc.) unterdrücken
      isSuppressedOut = !isAirTagDevice;
      
      // Priorität: Continuity-Device-Type > AirTag > generisch
      if(appleDeviceType.length() > 0) {
        // Spezifischer Apple-Gerätetyp erkannt (Watch, AirPods, etc.)
      if (gDebugLogs) addLogLine("APPLE CONTINUITY: " + appleDeviceType + " MAC=" + mac);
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
        return "Apple Continuity";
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
      // AirTags NICHT unterdrücken - nur generische Apple-Geräte
      isSuppressedOut = (nameLower.indexOf("airtag") < 0);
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
        String mn = String(value.c_str());
        String friendly = lookupAppleModel(mn);  // "iPhone14,2" -> "iPhone 13 Pro"
        cache.modelNumber = (friendly.length() > 0) ? friendly : mn;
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
      label = randomMacLabel(mac);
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

  // Starke Indiz-Hersteller: seltene Profi-Funk-Ausrüstung (BOS, Sicherheit).
  // Peters Logik: "wer bitte benutzt das sonst?" -> Label als Indiz kennzeichnen.
  if (isProfiVendor(label) && label.indexOf("BOS-Indiz") < 0) {
    label += " (BOS-Indiz)";
  }

  int rssiE = emaUpdate(label, rssi);

  bool alarmRelevant = !(isApple || isNonAlarmLabel(label) || isSupp || supByBrand);
  // Ein BOS-Indiz ist IMMER alarmrelevant — genau dafür sind wir hier.
  if (label.indexOf("BOS-Indiz") >= 0) alarmRelevant = true;
  // NEU (Peters Policy): eindeutig erkannte Apple-Geräte duerfen warnen.
  // 'Apple' allein bleibt ruhig — aber 'iPhone (Telefonat)' oder
  // 'Uhr am Arm (aktiv)' ist eindeutig und damit alarmwuerdig.
  if (isApple && isSpecificAppleLabel(label)) alarmRelevant = true;
  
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
      if (gDebugLogs) addLogLine("APPLE UPSERT: MAC=" + mac + " Key=" + deviceKey + " Label='" + label + "' RSSI=" + String(rssiE) +
                 " AlarmRelevant=" + String(alarmRelevant) + " DisplayRSSI=" + String(BLE_DISPLAY_RSSI_DBM));
      lastAppleUpsertLog = now;
    }
  }
  
  upsertDevice(deviceKey, label, "BLE", rssiE, alarmRelevant);
  
  // Während LEARN-Modus: Automatisch alle gefundenen Geräte zur Whitelist hinzufügen
  if (gMode == MODE_LEARN) {
    if (!inWhitelist(mac)) {
      gTempWhitelist[mac] = millis();
      addLogLine("LEARN: Whitelist MAC " + mac + " (MAC-Whitelist: " + String(gTempWhitelist.size()) + " Einträge)");
    }
    if (!inLabelWhitelist(label)) {
      gLabelWhitelist.insert(normLabelKey(label));
      addLogLine("LEARN: Whitelist Label " + label + " (Label-Whitelist: " + String(gLabelWhitelist.size()) + " Einträge)");
    }
  }

  {
    // Fix 1 (Peters Wunsch): Treffer zaehlen PRO MAC, nicht pro Label.
    // Vorher bildeten drei 'iPhone (ruhig)' mit je einem starken Paket
    // zusammen 3 Treffer = Alarm. Jetzt muss DASSELBE Geraet 2x stark sein.
    uint8_t &hits = gConsecStrongHits[mac];
    if (alarmRelevant && rssiE >= BLE_ALARM_RSSI_DBM) {
      if (hits < 250) hits++;
    } else {
      hits = 0;
    }
    if (gConsecStrongHits.size() > 48) gConsecStrongHits.clear();  // Speicherbremse gegen MAC-Rotation
  }

  // Diagnose: Warum feuert kein Alarm? (rate-limited 1x/2s pro Label)
  if (gMode == MODE_ARMED && alarmRelevant && !gAlarmActive &&
      rssiE >= BLE_ALARM_RSSI_DBM && emaGet(label) >= BLE_ALARM_RSSI_DBM) {
    static uint32_t lastAlarmDiag = 0;
    if ((int32_t)(millis() - lastAlarmDiag) >= 2000) {
      lastAlarmDiag = millis();
      addLogLine("ALARM-DIAG: '" + label + "' blockiert durch: " +
                 String(inWhitelist(mac) ? "[MAC-Whitelist] " : "") +
                 String(inLabelWhitelist(label) ? "[Label-Whitelist] " : "") +
                 String(isDeviceMuted(label) ? "[Muted] " : "") +
                 String(gConsecStrongHits[mac] < ALARM_MIN_CONSEC_HITS ? "[Zu wenige Hits]" : "[ALLE OK]"));
    }
  }

  // Alarm-Trigger-Logik
  // PETERS VISION-REGEL: 'Wir wollen Personen finden, an ihren Devices.'
  // Die Label-Whitelist war zu grob: nach dem ersten 'iPhone (ruhig)'
  // waeren alle weiteren ruhigen iPhones dauerhaft stumm — aber das sind
  // NEUE Menschen. Neue Person = neue MAC = neuer Alarm. Deshalb sperren
  // nur noch MAC-Whitelist + Mute; die Label-Whitelist bleibt fuer LEARN
  // und die Diagnose erhalten.
  if (gMode == MODE_ARMED
      && alarmRelevant
      && !inWhitelist(mac)
      && !isDeviceMuted(label)
      && emaGet(label) >= BLE_ALARM_RSSI_DBM
      && gConsecStrongHits[mac] >= ALARM_MIN_CONSEC_HITS)
  {
    if (!gAlarmActive) {
      gLastAlarmInfo  = label;
      gLastAlarmMac   = mac;
      gLastAlarmRssi  = rssiE;
      gAlarmActive    = true;
      gAlarmStartedMs = millis();
      gAlarmBlinkMs   = 0;
      gCriticalAlarm  = isCriticalLabel(label);  // Rot-Alarm wenn kritisches Gerät
      muteDevice(label, ALARM_DEVICE_MUTE_MS);
      piezoStart(gCriticalAlarm ? 3 : 1);  // Piepser: 3x rot, 1x orange
      
      // Automatisch zur Whitelist hinzufügen nach Alarm
      if (!inWhitelist(mac)) {
        gTempWhitelist[mac] = millis();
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
// ---- GRID-Detektor (Peters Idee 16.12.26, 'No Grid detected') ----
// Jedes sichtbare WLAN = Steckdose = Grid. Mobile Hotspots zaehlen NICHT
// (Peter: sonst deuten wir ein Handy als Infrastruktur). 'Vodafone Hotspot/
// Homespot' bleibt drin: feste Traeger-APs = echtes Grid. Wenn die Liste
// LEER ist, spricht das Geraet — volle Liste = kein Wort (die Stille ist
// die Meldung). Zombieland: Leere wo Leere unmoeglich sein sollte.
static int gGridCount = 0;
static bool gGridScanSeen = false;
static int gGridEmptyStreak = 0;  // Peter 16.12.: erst 2 leere Durchlaeufe = Zombie

static bool isMobileHotspotSsid(const char* s) {
  if (!s || !*s) return false;
  char l[33];
  size_t k = 0;
  for (; s[k] && k < 32; k++) l[k] = (char)tolower((unsigned char)s[k]);
  l[k] = 0;
  if (strstr(l, "androidap") || strstr(l, "tethering") || strstr(l, "persoenlicher") || strstr(l, "pers\xC3\xB6nlicher") || strstr(l, "personal hotspot")) return true;
  if (strstr(l, "hotspot") && !strstr(l, "vodafone") && !strstr(l, "homespot") && !strstr(l, "telekom") && !strstr(l, "fritz")) return true;
  return false;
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
    // GRID (16.12.): echte Leere ist DER Zombieland-Fall — ABER erst wenn
    // ZWEI Durchlaeufe hintereinander leer sind (Peter). Ein Zwischen-Zwicken
    // (BLE/WiFi-Gezerre liefert manchmal 0 statt Fehler) zaehlt nicht.
    gGridEmptyStreak++;
    if (gGridEmptyStreak >= 2) {
      gGridCount = 0;
      gGridScanSeen = true;
    }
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
  
  // CLEANUP 15.12.26 (Peters Clock-Regel: Logik drosseln statt System sterben
  // lassen). Feste Puffer statt String-Ketten: vorher ~8 Temporaries pro Netz
  // (x20 Netze = ~160 Allokationen pro Scan im sys_evt-Umfeld), jetzt 2
  // unvermeidbare beim upsertDevice-Aufruf. ABSTRICHE (dokumentiert, wie
  // verabredet): SSID/Name auf feste Laenge gekappt (SSID-Standard ist 32
  // Bytes = kein echter Verlust), MAC wird aus rohen Bytes formatiert
  // (toUpperMac entfaellt in dieser Schleife).
  gGridCount = 0;          // GRID: pro Scan neu zaehlen
  gGridEmptyStreak = 0;    // gefuellter Scan = Leere-Zaehler weg
  gGridScanSeen = true;
  char bssidBuf[18];
  char ssidBuf[33];
  char nameBuf[72];
  char keyBuf[24];
  char logBuf[96];
  for(int i = 0; i < maxProcess; ++i){
    const uint8_t* bssidRaw = WiFi.BSSID(i);
    if(!bssidRaw) continue;
    snprintf(bssidBuf, sizeof(bssidBuf), "%02X:%02X:%02X:%02X:%02X:%02X",
             bssidRaw[0], bssidRaw[1], bssidRaw[2], bssidRaw[3], bssidRaw[4], bssidRaw[5]);
    int32_t rssi = WiFi.RSSI(i);
    WiFi.SSID(i).toCharArray(ssidBuf, sizeof(ssidBuf));
    if (!isMobileHotspotSsid(ssidBuf)) gGridCount++;  // GRID: Steckdose gefunden
    if(!ssidBuf[0]) continue;
    
    // Prüfe Verschlüsselungstyp
    wifi_auth_mode_t encType = WiFi.encryptionType(i);
    bool isOpen = (encType == WIFI_AUTH_OPEN || encType == WIFI_AUTH_WEP);
    
    // Markiere offene WLANs mit unsichtbarem Marker für rote Anzeige
    snprintf(nameBuf, sizeof(nameBuf), "%s", ssidBuf);

    // ---- Drohnen (WiFi-SSID) ----
    // Autel sendet häufig SSIDs wie "Autel_XXXX"
    if (strncasecmp(ssidBuf, "autel_", 6) == 0) {
      const char* p = ssidBuf + 6;
      while (*p == ' ') p++;
      char suffix[33];
      snprintf(suffix, sizeof(suffix), "%s", p);
      size_t L = strlen(suffix);
      while (L > 0 && suffix[L-1] == ' ') suffix[--L] = 0;
      if (L > 0) snprintf(nameBuf, sizeof(nameBuf), "Autel Drone %s", suffix);
      else       snprintf(nameBuf, sizeof(nameBuf), "Autel Drone");
    }
    if(isOpen) {
      if(encType == WIFI_AUTH_OPEN) {
        snprintf(nameBuf, sizeof(nameBuf), "\xFFOPEN\xFF%s", ssidBuf);  // Unsichtbarer Marker
      } else if(encType == WIFI_AUTH_WEP) {
        snprintf(nameBuf, sizeof(nameBuf), "\xFFWEP\xFF%s", ssidBuf);  // Unsichtbarer Marker
      }
      openNetworksProcessed++;
      snprintf(logBuf, sizeof(logBuf),
               "WIFI OPEN in handleWifiScanResults: %s RSSI: %d Type: %s",
               ssidBuf, (int)rssi, (encType == WIFI_AUTH_OPEN ? "OPEN" : "WEP"));
      addLogLine(logBuf);
    }
    
    snprintf(keyBuf, sizeof(keyBuf), "WIFI:%s", bssidBuf);
    upsertDevice(keyBuf, nameBuf, "WiFi", rssi, /*alarmRelevant*/false);
    processed++;
  }
  
  if(processed > 0) {
    char sumBuf[64];
    snprintf(sumBuf, sizeof(sumBuf), "WiFi: %d Netze verarbeitet, %d offene", processed, openNetworksProcessed);
    addLogLine(sumBuf);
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
// CLEANUP 15.12.26 (Peters Clock-Regel): kein String mehr in diesem heissen
// Pfad — fester Ausgabepuffer. Logik IDENTISCH (dedup per Teilstring wie
// vorher, MAX_SSIDS 10, Printable-Filter, Null-Byte-Abbruch).
// ABSTRICHE: KEINE — 336 Bytes sind der Max-Fall der alten Logik
// (10x32 Zeichen + 9 Kommas + Terminierung).
static bool extractProbeRequestSsids(const uint8_t* p, uint16_t len, char* out, size_t outLen) {
  out[0] = 0;
  if (len < 24 || outLen < 2) return false;  // Mindestlänge für Management Frame Header
  
  size_t outPos = 0;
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
        char ssid[33];
        int ssidLen = 0;
        bool hasValidChars = false;
        
        // Extrahiere SSID (kann auch leer sein für "any SSID")
        for (uint8_t i = 0; i < ieLen && i < 32; i++) {
          char c = (char)p[offset + 2 + i];
          if (c >= 32 && c <= 126) {  // Printable ASCII
            ssid[ssidLen++] = c;
            hasValidChars = true;
          } else if (c == 0) {
            // Null-Byte bedeutet "any SSID" - überspringen
            break;
          }
        }
        ssid[ssidLen] = 0;
        
        // Füge SSID hinzu wenn sie gültig ist und nicht leer
        if (hasValidChars && ssidLen > 0) {
          // Prüfe ob SSID bereits in Liste ist (Duplikate vermeiden,
          // Teilstring-Semantik wie die alte indexOf-Lösung)
          if (outPos == 0 || strstr(out, ssid) == NULL) {
            size_t need = (outPos > 0 ? 1 : 0) + (size_t)ssidLen;
            if (outPos + need + 1 <= outLen) {
              if (outPos > 0) out[outPos++] = ',';
              memcpy(out + outPos, ssid, ssidLen);
              outPos += ssidLen;
              out[outPos] = 0;
              ssidCount++;
            }
          }
        }
      }
    }
    
    // Nächstes IE: ID (1 Byte) + Length (1 Byte) + Data (ieLen Bytes)
    offset += 2 + ieLen;
    if (offset >= len) break;
  }
  
  return outPos > 0;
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

      // Extrahiere SSID-Liste jetzt im Loop (CLEANUP 15.12.26: fester Puffer,
      // ein einziges String-Temp fuer die Folgelogik)
      char ssidListBuf[336];
      extractProbeRequestSsids(snap.frame, snap.frameLen, ssidListBuf, sizeof(ssidListBuf));
      String ssidList(ssidListBuf);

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

      // WALD-REGEL (Peter 15.12.26): wer nach Heimnetzen ruft, hat sich
      // gezeigt - eigene Poster-Zeile, auch ohne BLE-Zwilling. Name traegt
      // ein '?' = "fragt nach Zuhause". Zufalls-MACs bleiben draussen
      // (Zeilenflut ohne Identitaet); BLE-Zwillinge reichert findProbeRequestMatch
      // wie bisher an. Clock-Regel: feste Puffer, nur die Lookup-Strings.
      if (!isRandom && ssidList.length() > 0) {
        char rowName[48];
        char pkey[24];
        char macShort[9];
        snprintf(macShort, sizeof(macShort), "%.8s", macC);  // "XX:XX:XX"
        String probeLabel = translateMacAddressIfNeeded(mac);
        if (probeLabel.length() == 17 && probeLabel.indexOf(':') >= 0) {
          // Kein Hersteller bekannt -> nur MAC-Schwanz
          snprintf(rowName, sizeof(rowName), "Unbekannt %s?", macShort);
        } else {
          char lbl[32];
          probeLabel.toCharArray(lbl, sizeof(lbl));
          snprintf(rowName, sizeof(rowName), "%s %s?", lbl, macShort);
        }
        snprintf(pkey, sizeof(pkey), "PROBE:%s", macC);
        upsertDevice(pkey, rowName, "WiFi", snap.rssi, /*alarmRelevant*/false);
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
        gCriticalAlarm = false;  // DJI = orangener Alarm
        piezoStart(1);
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
    bool shouldBeHigh = true;  // IMMER HIGH - wir wollen alles sehen!
    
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
          gCriticalAlarm = false;  // Radar = orangener Alarm
          piezoStart(1);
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
// Blau für Microsoft (Testphase, Marke #00A4EF -> RGB565)
#define MICROSOFT_BLUE 0x053F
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
#define SOFT_GRAY  0x94B2  // Peters Apple-Auge: etwas dunkler als LIGHT_GRAY (Search-Screen)
// Dunkleres Grau für MAC-Adressen als Kontrast zu normalem Text (RGB565: RGB(128,128,128) = 0x8410)
#define MAC_GRAY 0x8410
#define SNIFFER_BLUE 0x053F  // helles Azur (Peters Regel 13.12.26: rot = Warnung,
                             // der Sniffer darf nicht warnen. Wie MICROSOFT_BLUE,
                             // aber andere Zone: Status oben/Balken, nicht Liste.)
// Thermal-Graustufen: Hintergrund wird grauer je mehr gedrosselt wird (nur ohne Alarm!)
#define THERMAL_GRAY_WARN 0x18C3  // dunkelgrau ~10% bei Throttle (>=55°C)
#define THERMAL_GRAY_CRIT 0x39E7  // mittelgrau ~23% bei Notfall (>=60°C)

uint16_t getBgColor(){
  // Alarm faerbt NUR noch den Kopf-Block (lokal in updateDisplay).
  // Der Hintergrund bleibt schwarz — die Liste laeuft waehrend Alarms weiter.

  // Thermal-Stufen: je wärmer, desto grauer der Hintergrund
  if (gThermalCritical)   return THERMAL_GRAY_CRIT;   // >=60°C Notfallmodus
  if (gThermalThrottled)  return THERMAL_GRAY_WARN;   // >=55°C Throttle

  // DontPanik (ARMED ohne Alarm) / LEARN "Searchin": reines Schwarz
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
    return String(cm / 100) + "." + String((cm % 100) / 10) + "m";
  }
  const int last = (int)(sizeof(pts) / sizeof(pts[0])) - 1;
  if (rssi <= pts[last].rssi) {
    int cm = pts[last].cm;
    return String(cm / 100) + "." + String((cm % 100) / 10) + "m";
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
      return String(cm / 100) + "." + String((cm % 100) / 10) + "m";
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
  static const int ALARM_HEADER_H = 104;  // Kopf: Name (Size 2) + MAC-Zeile + Rand
  static int alarmHeaderBottom = ALARM_HEADER_H;  // tatsaechliche Kopf-Hoehe (Name kann 1-3 Zeilen haben)
  String currentModeStr;
  if (gMode == MODE_LEARN) {
    currentModeStr = "Searching+field";  // MUSS exakt zu modeStr unten passen (sonst Flackern!)
  } else if (gAlarmActive) {
    currentModeStr = "";  // Bei Alarm kein Mode-Text
  } else {
    // Capture-Zustand MITfalten (Bug 13.12.26: Sniffer-Start blieb unsichtbar,
    // bis ein Alarm zufaellig neu zeichnete). MUSS exakt zu modeStr unten passen!
    if ((int32_t)(millis() - gCaptureUntilMs) < 0) currentModeStr = "DontPanic|sniff";
    else currentModeStr = gRadarEnabled ? "DontPanic|radar" : "DontPanic";
    if (espNowEarActive()) currentModeStr += "|ear";  // MUSS exakt zu modeStr unten passen!
  }
  
  // Full redraw wenn sich Hintergrundfarbe, Alarm-Status, Modus ODER Modus-String ändert
  // AUSNAHME (Peters Wunsch: smooth switchen): Radar-Toggle
  // 'DontPanic' <-> 'DontPanic|radar' ist KEIN Full-Redraw — nur der
  // Wort-Bereich wird neu gemalt, die Zahlen (x>=130) und die Liste bleiben.
  bool radarOnlyChange = (currentModeStr != lastModeStr) &&
                         currentModeStr.startsWith("DontPanic") &&
                         lastModeStr.startsWith("DontPanic");
  bool needsFullRedraw = (bgColor != lastBgColor) || (gAlarmActive != lastAlarmState) || 
                         (gMode != lastMode) || ((currentModeStr != lastModeStr) && !radarOnlyChange);
  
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
    if (!gAlarmActive && lastAlarmState) {
      // ALARM -> DontPanic: KEIN fillScreen! Der Wisch waere sichtbar,
      // weil der orangene Kopf von oben nach unten verschwindet (wirkt
      // langsam). Stattdessen Kopf-Bereich sofort loeschen und den
      // Listen-Bereich schwarz-auf-schwarz (unsichtbar) vorbereiten.
      tft.fillRect(0, 0, 170, ALARM_HEADER_H, bgColor);
      tft.fillRect(0, ALARM_HEADER_H, 170, 320 - ALARM_HEADER_H, bgColor);
    } else {
      tft.fillScreen(bgColor);
    }
    lastBgColor = bgColor;
    lastAlarmState = gAlarmActive;
    // Reset alle Cached-Werte bei Full-Redraw
    lastModeStr = "";
    lastAlarmCause = "";
    lastAlarmHeader = "";
    lastLdStr = "";
    lastDeviceCount = -1;
  }

  if (radarOnlyChange) {
    // Nur die Woerter ('Don't/Panic..' <-> 'Radar active') loeschen — bis x=136
    // ('Panic..' reicht bis 131); die Zahlen werden im selben Frame neu gemalt.
    // Ohr-Wechsel faellt ebenfalls hierher: Clear muss die Titelfarbe wissen,
    // sonst wischt Schwarz das Violett weg (Peters Beobachtung 15.12.26).
    tft.fillRect(0, 0, 136, 62, titleBgColor());
  }
  
  // Im Alarm-Modus dunkles Grau für besseren Kontrast, sonst helles Grau
  uint16_t defaultTextColor = TEXT_GRAY;  // Hintergrund bleibt immer schwarz (auch im Alarm)
  tft.setTextColor(defaultTextColor, bgColor);

  // WICHTIG: Wenn wir aus dem Alarm zurückkommen, darf das Löschen des Alarm-Headers
  // nicht den gerade gezeichneten Mode-Text übermalen. Deshalb: vor dem Mode-Rendering löschen.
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
  bool modeTwoLinesLeft = false;  // "Dont" / "Panic" linksbuendig, je eigene Zeile
  if (gMode == MODE_LEARN) {
    modeStr = "Searching+field";  // zwei Zeilen wie "Don't/Panic"
    modeTwoLinesLeft = true;
  } else if (!gAlarmActive) {
    if ((int32_t)(millis() - gCaptureUntilMs) < 0) modeStr = "DontPanic|sniff";  // Capture an = roter 'Sniffer active'-Text
    else modeStr = gRadarEnabled ? "DontPanic|radar" : "DontPanic";  // ARMED ohne Alarm; Radar-Wechsel erzwingt Redraw
    if (espNowEarActive()) modeStr += "|ear";  // Ohr da = Titel violett (Redraw-Trigger)
    modeTextColor = DARK_ORANGE;  // DontPanic in Alarm-Hintergrundfarbe (Orange)
    modeTwoLinesLeft = true;
  } else {
    modeStr = "";  // Bei Alarm kein Mode-Text
  }
  
  if (modeStr != lastModeStr || needsFullRedraw) {
    if (lastModeStr.length() > 0 && !needsFullRedraw) {
      // Sehr großer Bereich zum Löschen - TextSize 3 braucht viel Platz, extra Padding gegen Ghosting
      tft.fillRect(0, 0, 170, 62, bgColor);
    }
    if (modeStr.length() > 0) {
      // Ohr-Indikator (Peter 15.12.26): Titelblock schwarz allein, dunkel-
      // violett wenn ein Ohr (Sniffy) funk. Nur DontPanic-Schirm, nicht Poster.
      uint16_t titleBg = titleBgColor();
      // Peter: der GANZE Kopfblock wird violett (nur Hintergrund aendern)
      if (titleBg != bgColor) tft.fillRect(0, 0, 170, 62, titleBg);
      tft.setTextSize(3);
      tft.setTextColor(modeTextColor, titleBg);  // Verwende spezielle Farbe für Mode-Text
      if (modeTwoLinesLeft) {
        if (gMode == MODE_LEARN) {
          // Peters Satz (8 Zeilen): der Bildschirm erklaert das Geraet.
          // Zeilen die bei Size 3 zu breit sind ('continuously', 'and
          // notify') fallen automatisch auf Size 2 — gleiche Philosophie
          // wie beim Alarm-Titel.
          const char* lines[8] = {"Don't", "Panic", "we", "continuously",
                                  "scan your", "EM Field", "and notify", "you"};
          for (int wi = 0; wi < 8; wi++) {
            String w = lines[wi];
            // 'Don't Panic,' in Orange (Identitaet), der Rest in Grau
            tft.setTextColor(wi < 2 ? DARK_ORANGE : SOFT_GRAY, bgColor);
            tft.setTextSize(3);
            int16_t wx1, wy1;
            uint16_t ww, wh;
            tft.getTextBounds(w, 0, 0, &wx1, &wy1, &ww, &wh);
            if (ww > 160) tft.setTextSize(2);
            tft.setCursor(5, 5 + wi * 28);
            tft.print(w);
          }
        } else {
          // Peters blendende Idee: der Radar-Status IST der Modustext.
          // Radar an = 'Radar active' in ROT statt 'Don't Panic' (orange)
          // — spart den Status-Knopf oben rechts.
          if ((int32_t)(millis() - gCaptureUntilMs) < 0) {
            // Capture laeuft: 'Sniffer active' in BLAU (Peters Regel: rot = Warnscreen!)
            tft.setTextColor(SNIFFER_BLUE, titleBg);
            tft.setCursor(5, 5);
            tft.print("Sniffer");
            tft.setCursor(5, 33);
            tft.print("active");
          } else if (gRadarEnabled) {
            tft.setTextColor(ST77XX_RED, titleBg);
            tft.setCursor(5, 5);
            tft.print("Radar");
            tft.setCursor(5, 33);
            tft.print("active");
          } else {
            tft.setTextColor(modeTextColor, titleBg);
            tft.setCursor(5, 5);
            tft.print("Don't");
            tft.setCursor(5, 33);
            tft.print("Panic");
          }
        }
      } else {
        int16_t x1, y1;
        uint16_t w, h;
        tft.getTextBounds(modeStr, 0, 0, &x1, &y1, &w, &h);
        tft.setCursor((170 - w) / 2, 5);
        tft.print(modeStr);
      }
    }
    // Version einblenden (klein, horizontal zentriert im unteren Drittel, nur 5 Sekunden)
    // Globale Variablen für Version-Ausblendung am Ende von updateDisplay
    // (Version-Anzeige ist jetzt permanent am Ende von updateDisplay)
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

    String headerSig = deviceName + "|" + macStr + "|" + distStr + (gCriticalAlarm ? "|R" : "|O");
    if (headerSig != lastAlarmHeader || needsFullRedraw) {
      // ALARM-KOPF wie die DontPanic-Seite (Peters Bahnhof-Design):
      // Oranger Block oben (ROT bei kritischem), Rest bleibt schwarz —
      // die Liste laeuft waehrend des Alarms einfach weiter.
      const uint16_t alarmBg = gCriticalAlarm ? ST77XX_RED : DARK_ORANGE;
      tft.fillRect(0, 0, 170, ALARM_HEADER_H, alarmBg);

      // SCHWARZ auf Orange - maximaler Kontrast fuer Fernsicht
      const uint16_t alarmTextColor = 0x0000;
      int16_t x1, y1;
      uint16_t w, h;

      // Geraetename: TextSize 2 wie die MAC, Wortumbruch in max 3 Zeilen:
      // Zeile 1 laesst rechts Platz fuer die Distanz.
      // TOKENSPLIT (Peters Wunsch: einheitlich gross): an Leerzeichen UND
      // an Trennern (- _ . /) trennen. Sonst faellt ein langes Einzelwort
      // wie 'LE_WF-1000XM4' komplett auf Size 1 ('XM4' klein). Getrennte
      // Tokens kleben am Vorgaenger (gap 0), Wortluecken bleiben 12px.
      tft.setTextColor(alarmTextColor, alarmBg);
      String toks[24];
      uint8_t gaps[24];  // px-Abstand VOR dem Token
      int nToks = 0;
      {
        String cur = "";
        int tokStart = -1;
        for (unsigned i = 0; i <= deviceName.length() && nToks < 24; i++) {
          char c = (i < deviceName.length()) ? deviceName[i] : ' ';
          bool isSep = (i < deviceName.length()) && (c == '-' || c == '_' || c == '.' || c == '/');
          if (c != ' ' && tokStart < 0) tokStart = (int)i;
          if (c == ' ' || isSep || i == deviceName.length()) {
            if (isSep) cur += c;
            if (cur.length() > 0) {
              toks[nToks] = cur;
              gaps[nToks] = (tokStart > 0 && deviceName[tokStart - 1] == ' ') ? 12 : 0;
              nToks++;
              cur = ""; tokStart = -1;
            }
          } else {
            cur += c;
          }
        }
      }
      int wordLines = 0;
      int lineW = 0;
      // Zeile-1-Breite REAL berechnen: nur so viel reservieren wie die
      // Distanz tatsaechlich braucht (frueher pauschal 100px — 'Microsoft'
      // (106px) fiel dadurch auf Size 1, obwohl '3m' nur ~34px braucht).
      uint16_t distW2, distH2;
      tft.setTextSize(2);
      tft.getTextBounds(distStr, 0, 0, &x1, &y1, &distW2, &distH2);
      int lineLimit = 168 - (int)distW2 - 12 - 5;
      if (lineLimit < 60) lineLimit = 60;
      for (int ti = 0; ti < nToks && wordLines < 3; ti++) {
        String word = toks[ti];
        if (lineW > 0) lineW += gaps[ti];
        tft.setTextSize(2);
        tft.getTextBounds(word, 0, 0, &x1, &y1, &w, &h);
        // Reihenfolge (Peters 'iPhone (telefonat)'-Bug): erst UMBRECHEN,
        // dann ggf. schrumpfen. Frueher verglich die Groessenpruefung das
        // Token mit der Zeile-1-Breite (100px) — '(telefonat)' (120px)
        // faelte auf Size 1, obwohl die Folgezeile 160px breit ist.
        if (lineW + w > lineLimit && lineW > 0) {  // Umbruch
          wordLines++;
          lineW = 0;
          lineLimit = 160;  // Folgezeilen duerfen breiter sein
          if (wordLines >= 3) break;
        }
        if (w > lineLimit) {  // passt auch allein nicht: letzter Griff
          tft.setTextSize(1);
          tft.getTextBounds(word, 0, 0, &x1, &y1, &w, &h);
        }
        tft.setCursor(5 + lineW, 5 + wordLines * 24);
        tft.print(word);
        lineW += w;
      }
      int nameRows = (wordLines == 0) ? 1 : (lineW > 0 ? wordLines + 1 : wordLines);

      // Distanz rechts oben — wie das Wort "Radar" auf der DontPanic-Seite.
      // Bewusst NICHT gross: RSSI-Distanz ist ein Richtwert, keine Wahrheit.
      tft.setTextSize(2);
      tft.getTextBounds(distStr, 0, 0, &x1, &y1, &w, &h);
      tft.setCursor(168 - w, 7);
      tft.print(distStr);

      // MAC gross — ohne Doppelpunkte, damit TextSize 2 auf 170px passt
      if (macStr.length() > 0 && macStr != "-") {
        String macBig = macStr;
        macBig.replace(":", "");
        tft.setTextSize(2);
        tft.getTextBounds(macBig, 0, 0, &x1, &y1, &w, &h);
        if (w > 160) {
          tft.setTextSize(1);
          tft.getTextBounds(macBig, 0, 0, &x1, &y1, &w, &h);
        }
        tft.setCursor(5, 5 + nameRows * 24);  // direkt unter dem Namen
        tft.print(macBig);
      }

      // Kein sinnloses Orange unter der MAC: Kopf endet genau unter dem Inhalt
      int contentBottom = 5 + nameRows * 24 + 28;
      if (contentBottom > ALARM_HEADER_H) contentBottom = ALARM_HEADER_H;
      if (contentBottom < ALARM_HEADER_H) {
        tft.fillRect(0, contentBottom, 170, ALARM_HEADER_H - contentBottom, bgColor);
      }
      alarmHeaderBottom = contentBottom;

      lastAlarmHeader = headerSig;
    }
  } else {
    // Alarm nicht aktiv - nichts tun (Header wird oben vor Mode-Text bereinigt)
  }

  // Geräte-Liste - abhängig vom verfügbaren Platz
  int lineHeight = 11;  // Kompakt aber lesbar, direkt nacheinander ohne Abstand
  // Listen-Unterkante: Searchin 295 (Versionsstreifen), ueberall sonst 315 —
  // dort lebt nichts (Capture-Balken bei 317 bleibt frei). Peters Bug-Report:
  // die Alarm-Liste erreichte den Display-Boden nicht.
  int listBottom = (gMode == MODE_LEARN) ? 295 : 315;
  // SYNC (Peters Wunsch): Kopf-Inhalt + GENAU 1 kleine Zeile Abstand —
  // in allen vier Bildschirmen gleich (Search, DontPanic, Alarm orange,
  // Alarm rot). Frueher: Alarm 0px, Modus-Bildschirme 16px.
  int startY;
  if (gAlarmActive) {
    startY = alarmHeaderBottom + lineHeight;  // Alarm-Kopf: uniform 1 Zeile
  } else {
    int headBottom = (gMode == MODE_LEARN) ? (5 + 7 * 28 + 24)   // 8-zeiliger Satz: 'field' endet bei 225
                       : (modeTwoLinesLeft ? (33 + 24) : (5 + 24));  // Mode-Text Ende (Size 3 = 24px Hoehe)
    // Poster-Luft (Peters Jony-Ive-Tweak 15.12.26): Searchin ist die Anleitung
    // ('wie eine Ikea-Anleitung') und braucht 3 Zeilen Luft. DontPanic bleibt 1.
    startY = headBottom + lineHeight * ((gMode == MODE_LEARN) ? 2 : 1);
  }
  int maxRows = (listBottom - startY) / lineHeight;
  if (maxRows < 1) maxRows = 1;
  if (maxRows > 27) maxRows = 27;

  DeviceEntry devices[27];
  int deviceCount = 0;
  // VOLLE Liste holen (bis 27) — die HOEHE entscheidet spaeter, wieviele
  // Zeilen sichtbar sind. FRUEHER wurde hier schon auf 11px-Basis gekappt,
  // wodurch die Zeilenreduktion (11->10->9) nie ausloesen KONNTE: die
  // Schalt-Bedingung 'deviceCount*11 > avail' war nach dem Kappen unerreichbar.
  // (Peters Bug-Report: 3-zeiliger Alarmkopf kappte die Liste 'unnötig'.)
  getNearestBleDevices(devices, 27, &deviceCount);
  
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

  // DYNAMISCHE ZEILENHOEHE (Peters Wunsch): wenn die Liste sonst unten
  // abgeschnitten wuerde (z.B. 4-zeiliger Alarmkopf + viele Geräte),
  // passt sich die Zeilenhoehe an: 11 -> 10 -> 9px, bis alles reinpasst.
  // 9px ist der Boden (Size-1-Glyphen sind 8px hoch). Bei Hoehe-Wechsel
  // Full-Redraw erzwingen, weil die gespeicherten Zeilenpositionen stimmen
  // wuerden (sonst Flackern/Fehlstellen).
  {
    int avail = listBottom - startY;
    lineHeight = 11;
    if (deviceCount > 0 && deviceCount * lineHeight > avail) {
      lineHeight = avail / deviceCount;
      if (lineHeight < 9) lineHeight = 9;
    }
    static int lastLineHeight = -1;
    if (lineHeight != lastLineHeight) {
      needsFullRedraw = true;
      lastLineHeight = lineHeight;
    }
    maxRows = avail / lineHeight;
    if (maxRows < 1) maxRows = 1;
    if (maxRows > 27) maxRows = 27;
  }

  // Optimiertes Update: Nur geänderte Zeilen neu zeichnen (reduziert Flackern)
  if (needsFullRedraw) {
    // Bei Full-Redraw: Ganzen Bereich löschen (volle Hoehe — wichtig bei
    // dynamischer Zeilenhoehe, sonst bleiben Reste der aelteren Zeilen)
    if (lastDeviceCount > 0 || deviceCount > 0) {
      tft.fillRect(0, startY - 5, 170, listBottom - startY + 15, bgColor);
    }
  }
  
  // Zeige/Update Geräte
  if (needsFullRedraw) {
    // Full-Redraw: Alles neu zeichnen
    if (deviceCount == 0 && gMode == MODE_ARMED) {
      // Keine Geräte - zeige "Keine Geräte"
      tft.setTextSize(1);
      uint16_t emptyTextColor = TEXT_GRAY;
      tft.setTextColor(emptyTextColor, bgColor);
      tft.setCursor(5, startY + 10);
      tft.print("Keine Gerate");
    } else {
      // Zeige alle Geräte neu
      for (int i = 0; i < deviceCount && i < maxRows; i++) {
        int yPos = startY + (i * lineHeight);
        String originalName = devices[i].name;
        if (originalName.c_str() == nullptr) originalName = String("");  // nie ohne Puffer
        String deviceName = translateMacAddressIfNeeded(devices[i].name);
        String displayName = truncateDeviceName(deviceName, 27);
        
        // AirTags gruppieren: zeige Anzahl als "AirTag xN"
        if ((displayName == "AirTag" || deviceName == "AirTag") && devices[i].count > 1) {
          displayName = "AirTag x" + String(devices[i].count);
        }
        
        // (Debug-Logging 'DISPLAY APPLE' entfernt: es lief PRO ZEILE im
        //  Redraw und hat den Rahmen spuerbar aufgehalten = 'Aufbau von oben')
        
        // Farbe bestimmen
        tft.setTextSize(1);
        uint16_t deviceTextColor = TEXT_GRAY;  // einheitlich (Peters LG-Report 15.12.26)
        // MAC-Adressen (oder Labels die eine MAC enthalten) in hellgrau darstellen
        // (aber Special-Colors wie OPEN/AirTag/DJI/Apple behalten Vorrang)
        bool looksLikeMacLine = (displayName.length() == 17 && displayName.indexOf(':') >= 0) ||
                                (deviceName.length() == 17 && deviceName.indexOf(':') >= 0) ||
                                (displayName.indexOf(':') >= 0 && displayName.length() >= 8);
        if (displayName.startsWith("\xFFOPEN\xFF")) {
          displayName = displayName.substring(6);
          deviceTextColor = ST77XX_GREEN;  // beruhigend: offenes WLAN (Design-Update)
        } else if (displayName.startsWith("\xFFWEP\xFF")) {
          displayName = displayName.substring(5);
          deviceTextColor = ST77XX_GREEN;
        } else if (displayName.startsWith("AirTag") || deviceName == "AirTag") {
          // AirTags sollen türkis sein (auch bei Gruppierung "AirTag xN")
          deviceTextColor = TURQUOISE;
        } else if (displayName.startsWith("Samsung SmartTag") || deviceName.startsWith("Samsung SmartTag") ||
                   displayName.startsWith("Android Tracker") || deviceName.startsWith("Android Tracker")) {
          // SmartTag+ wie AirTag in türkis
          deviceTextColor = TURQUOISE;
        } else if (displayName.startsWith("DJI ") || deviceName.startsWith("DJI ")) {
          deviceTextColor = DJI_ORANGE;
        } else if (displayName.indexOf("Microsoft") >= 0 || deviceName.indexOf("Microsoft") >= 0 ||
                   displayName.indexOf("Samsung") >= 0 || deviceName.indexOf("Samsung") >= 0 ||
                   displayName.indexOf("Galaxy") >= 0 || deviceName.indexOf("Galaxy") >= 0) {
          deviceTextColor = MICROSOFT_BLUE;  // testweise blau (Peters Wunsch)
        } else if (isAppleDisplayLabel(displayName) || isAppleDisplayLabel(deviceName) || isAppleDisplayLabel(originalName)) {
          deviceTextColor = APPLE_VIOLET;  // die ganze Apfelwelt lila (Peters Design)
        } else if (looksLikeMacLine) {
          deviceTextColor = MAC_GRAY;
        }
        // Kritisches in ROT: Abhör-/Behörden-Ausrüstung (Design-Update)
        if (isCriticalLabel(displayName) || isCriticalLabel(deviceName)) {
          deviceTextColor = ST77XX_RED;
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
        uint16_t emptyTextColor = TEXT_GRAY;  // einheitlich: Listen-BG ist immer schwarz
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
          // Neues Gerät hinzugekommen - Zeile leeren UND zeichnen (Ghost-Killer:
          // sonst bleibt stehen was dort mal stand)
          tft.fillRect(0, yPos, 170, lineHeight, bgColor);
          needsUpdate = true;
        } else {
          // Bestehendes Gerät - prüfe ob Name, ZAHLER oder RSSI sich geändert hat
          String currentName = devices[i].name;
          String lastName = lastDevices[i].name;
          int currentRssi = devices[i].rssi;
          int lastRssi = lastDevices[i].rssi;
          // Peters Foto-Bug 15.12.26: '(3)'->'(4)' aendert nur den Zaehler, nicht
          // den Namen — die Erkennung war blind, das laengere alte '(13)' blieb
          // als Geist stehen. Darum: count mitvergleichen.
          if (currentName != lastName || devices[i].count != lastDevices[i].count ||
              abs(currentRssi - lastRssi) > 3) {
            // Zeile hat sich geändert - lösche und neu zeichnen
            tft.fillRect(0, yPos, 170, lineHeight, bgColor);
            needsUpdate = true;
          }
        }
        
        // Zeichne Zeile neu wenn nötig
        if (needsUpdate && i < deviceCount && i < maxRows) {
          String originalName = devices[i].name;
        if (originalName.c_str() == nullptr) originalName = String("");  // nie ohne Puffer
          String deviceName = translateMacAddressIfNeeded(devices[i].name);
          String displayName = truncateDeviceName(deviceName, 27);
          
          // AirTags gruppieren: zeige Anzahl als "AirTag xN"
          if ((displayName == "AirTag" || deviceName == "AirTag") && devices[i].count > 1) {
            displayName = "AirTag x" + String(devices[i].count);
          }
          
          // Farbe bestimmen
          tft.setTextSize(1);
          uint16_t deviceTextColor = TEXT_GRAY;
          bool looksLikeMacLine = (displayName.length() == 17 && displayName.indexOf(':') >= 0) ||
                                  (deviceName.length() == 17 && deviceName.indexOf(':') >= 0) ||
                                  (displayName.indexOf(':') >= 0 && displayName.length() >= 8);
          if (displayName.startsWith("\xFFOPEN\xFF")) {
            displayName = displayName.substring(6);
            deviceTextColor = ST77XX_GREEN;  // beruhigend: offenes WLAN (Design-Update)
          } else if (displayName.startsWith("\xFFWEP\xFF")) {
            displayName = displayName.substring(5);
            deviceTextColor = ST77XX_GREEN;
          } else if (displayName.startsWith("AirTag") || deviceName == "AirTag") {
            // AirTags sollen türkis sein (auch bei Gruppierung "AirTag xN")
            deviceTextColor = TURQUOISE;
          } else if (displayName.startsWith("Samsung SmartTag") || deviceName.startsWith("Samsung SmartTag") ||
                   displayName.startsWith("Android Tracker") || deviceName.startsWith("Android Tracker")) {
            // SmartTag+ wie AirTag in türkis
            deviceTextColor = TURQUOISE;
          } else if (displayName.startsWith("DJI ") || deviceName.startsWith("DJI ")) {
            deviceTextColor = DJI_ORANGE;
          } else if (displayName.indexOf("Microsoft") >= 0 || deviceName.indexOf("Microsoft") >= 0 ||
                   displayName.indexOf("Samsung") >= 0 || deviceName.indexOf("Samsung") >= 0 ||
                   displayName.indexOf("Galaxy") >= 0 || deviceName.indexOf("Galaxy") >= 0) {
            deviceTextColor = MICROSOFT_BLUE;  // testweise blau (Peters Wunsch)
          } else if (isAppleDisplayLabel(displayName) || isAppleDisplayLabel(deviceName) || isAppleDisplayLabel(originalName)) {
            deviceTextColor = APPLE_VIOLET;  // die ganze Apfelwelt lila (Peters Design)
          } else if (looksLikeMacLine) {
            deviceTextColor = MAC_GRAY;
          }
          // Kritisches in ROT: Abhör-/Behörden-Ausrüstung (Design-Update)
          if (isCriticalLabel(displayName) || isCriticalLabel(deviceName)) {
            deviceTextColor = ST77XX_RED;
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
  
  // (Radar-Wort entfernt: Peters Idee — der Radar-Status lebt jetzt im
  //  Modustext 'Radar active' in Rot. Spart den Knopf oben rechts.)

  // Personen-Zwei-Zahlen oben rechts (Peters Wunsch): 'sicher' und
  // 'vermutlich' — rechtsbuendig ueber dem Radar-Wort, nur auf den
  // Scan-Bildschirmen. Alarm bleibt frei.
  if (modeTwoLinesLeft && !gAlarmActive && gMode != MODE_LEARN) {
    // Peters Korrektur: auf 'Searchin' keine Zahlen — nur Phrase + Liste.
    int nCertain = 0, nLikely = 0;
    for (int i = 0; i < deviceCount; i++) {
      String nm = translateMacAddressIfNeeded(devices[i].name);
      int n = (devices[i].count > 1) ? devices[i].count : 1;  // Geraete zaehlen, nicht Zeilen
      if (isPersonCertainLabel(nm)) nCertain += n;
      else if (isPersonLikelyLabel(nm)) nLikely += n;
    }
    static int lastCertain = -1, lastLikely = -1;
    if (nCertain != lastCertain || nLikely != lastLikely || needsFullRedraw || radarOnlyChange) {
      lastCertain = nCertain;
      lastLikely = nLikely;
      // Zwei Zahlen gestapelt, ohne Worte und Klammern (Peters Wunsch):
      // oben 'sicher' (orange wenn > 0 = bewiesener Koerper), darunter
      // 'vermutlich' (SOFT_GRAY = Hinweis). Size 2 wie gewaehlt.
      tft.setTextSize(2);
      int16_t px1, py1;
      uint16_t pw, ph;
      // Schmale Box rechts (Peters Fix): zwei Stellen genuegen, '99+' als
      // ehrliche Obergrenze — die Box darf 'Radar active'/'Panic' nicht
      // mehr am rechten Rand anschneiden.
      // Vertikal mittig zu 'Don't/Panic' (Textblock y=5..57, Zentrum 31)
      tft.fillRect(130, 5, 40, 44, titleBgColor());  // Ohr-Violett mitfärben
      String sA = (nCertain > 99) ? String("99+") : String(nCertain);
      tft.setTextColor(nCertain > 0 ? DARK_ORANGE : SOFT_GRAY, titleBgColor());
      tft.getTextBounds(sA, 0, 0, &px1, &py1, &pw, &ph);
      tft.setCursor(168 - pw, 9);   // 4px hoeher (Peters Tweak 15.12.26)
      tft.print(sA);
      String sB = (nLikely > 99) ? String("99+") : String(nLikely);
      tft.setTextColor(SOFT_GRAY, titleBgColor());
      tft.getTextBounds(sB, 0, 0, &px1, &py1, &pw, &ph);
      tft.setCursor(168 - pw, 29);
      tft.print(sB);
      // 'Devices' als leise Beschriftung (Peters Wunsch): Listenschrift
      // (Size 1), rechtsbuendig, DIREKT unter den Zahlen. Seit 'Panic'
      // ohne Punkte ist die Spalte frei (Panic endet bei x=95).
      tft.setTextSize(1);
      tft.getTextBounds("Devices", 0, 0, &px1, &py1, &pw, &ph);
      tft.fillRect(122, 44, 48, 12, titleBgColor());
      tft.setTextColor(SOFT_GRAY, titleBgColor());
      tft.setCursor(168 - pw, 46);  // 1px tiefer (Peters Auge 15.12.26)
      tft.print("Devices");
      tft.setTextSize(2);
    }
  }
  
  // ---- ZOMBIE-MODUS (Peters Idee 16.12.26) ----
  // Kein einziges Grid-Netz = 'No Grid detected' + PvZ-Walker unten in der
  // leeren Bucht (halbe Displaybreite). Volle Liste = kein Wort — die Stille
  // ist die Meldung. Mobile Hotspots zaehlen nicht als Grid.
  {
    // HARTER 16.12.26 (Peters Walker-Fehlalarm): Zombieland heisst WLAN tot
    // UND BLE tot. Solange das Radio noch etwas hoert (BLE < 120s), sind
    // leere WiFi-Scans nur Rauschen (2710 Zwischen-Zwicken im Log!). Der
    // Walker kann in der Stadt so gar nicht mehr falsch auftauchen.
    bool bleAlive = (gLastBleSeenMs != 0) && ((millis() - gLastBleSeenMs) < 120000);
    bool zombieMode = gGridForceZombie ||
                      (gGridScanSeen && (gGridCount == 0) && (gGridEmptyStreak >= 2) && !bleAlive);
    static bool lastZombieMode = false;
    bool changed = (zombieMode != lastZombieMode);
    if (changed) {
      lastZombieMode = zombieMode;
      if (zombieMode) {
        addLogLine("GRID: No Grid detected — Zombieland!");
      } else {
        addLogLine("GRID: wieder Grid da (" + String(gGridCount) + " Netze)");
        tft.fillRect(0, 155, 170, 165, bgColor);  // Walker-Bucht NUR beim Verlassen leeren
      }
    }
    // Walker nur zeichnen wenn er da ist (EINTRITT oder nach Voll-Refresh) —
    // niemals Balken ueber die Liste (Fehler 16.12.: fuhr bei jedem
    // needsFullRedraw ein Rechteck in die Listenmitte).
    if (zombieMode && (changed || needsFullRedraw)) {
      // Peter 16.12.: kein Schriftzug — der Walker erklaert sich selbst
      tft.drawRGBBitmap((170 - ZOMBIE_W) / 2, 203, ZOMBIE_BMP, ZOMBIE_W, ZOMBIE_H);
    }
  }

  // Version-Ausblendung: Nach 5 Sekunden Bereich löschen (am Ende von updateDisplay)
  {
    static bool versionWasVisible = false;
    // Prüfen ob Version gerade sichtbar ist (aus dem Mode-Block)
    // Wir verwenden einen eigenen Timer hier
    // Start-Screen-Info (Peters Wunsch): Mini-Anleitung was das Geraet
    // IST, plus Version — NUR auf 'Searchin'. Untere Zeilen unter der
    // Liste (endet bei 295). DontPanic und Alarm bleiben frei.
    if (gMode == MODE_LEARN && !gAlarmActive) {
      tft.setTextSize(1);
      tft.fillRect(0, 295, 170, 25, bgColor);
      // (Peters Wunsch: keine 'Situation awareness device'-Zeile —
      //  der Satz oben erklaert das Geraet bereits.)
      // Nur bei unsauberem Reset den Grund mitzeigen (Peters Design-Regel:
      // sauberer Start = saubere Zeile; WDT/PANIC/BROWNOUT = orange).
      String vtxt = FIRMWARE_VERSION;
      bool unclean = resetWasUnclean();
      if (unclean) vtxt += String("  ") + resetReasonName();
      // (REC-Zahl entfernt 13.12.26 — der Capture-Balken unten ist der Status)
      tft.setTextColor(unclean ? DARK_ORANGE : LIGHT_GRAY, bgColor);
      int16_t vx1, vy1;
      uint16_t vw, vh;
      tft.getTextBounds(vtxt, 0, 0, &vx1, &vy1, &vw, &vh);
      tft.setCursor(165 - vw, 305);  // Version rechts unten, allein
      tft.print(vtxt);
    } else {
      // Kein Reste-Loescher mehr: die Liste reicht jetzt bis 315 und ihre
      // eigene Reinigung ueberdeckt den alten Versions-Streifen (295-315).
    }
  }

  // Capture-Progress-Bar (Peters Ersatz fuer den REC-Countdown): 3px ganz
  // unten (y=317), laeuft waehrend Capture von links nach rechts, dann weg.
  // NACH dem Version-Block zeichnen — dessen Loesch-Rechteck reicht bis 319!
  static bool barWasOn = false;
  bool barActive = false;
  if ((int32_t)(millis() - gCaptureUntilMs) < 0) {
    // Capture: 2-Min-Balken
    barActive = true;
    uint32_t left = gCaptureUntilMs - millis();
    int w = (int)(((uint64_t)(CAPTURE_MS - left) * 170) / CAPTURE_MS);
    if (w < 1) w = 1;
    if (w > 170) w = 170;
    tft.fillRect(0, 317, w, 3, SNIFFER_BLUE);  // blau wie der Text (rot = Warnung)
    if (w < 170) tft.fillRect(w, 317, 170 - w, 3, bgColor);
  } else if (gMode == MODE_LEARN && !gAlarmActive) {
    // Lern-Countdown (Peters Wunsch 15.12.26): zeigt wie lange der Search-
    // Screen noch 'faengt' bis das Geraet scharf wird (LEARN_DURATION_MS).
    uint32_t elapsed = millis() - gStartMs;
    if (elapsed < LEARN_DURATION_MS) {
      barActive = true;
      int w = (int)(((uint64_t)elapsed * 170) / LEARN_DURATION_MS);
      if (w < 1) w = 1;
      if (w > 170) w = 170;
      tft.fillRect(0, 317, w, 3, SNIFFER_BLUE);
      if (w < 170) tft.fillRect(w, 317, 170 - w, 3, bgColor);
    }
  }
  if (barActive) {
    barWasOn = true;
  } else if (barWasOn) {
    barWasOn = false;
    tft.fillRect(0, 317, 170, 3, bgColor);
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
    captureToggle();  // Long-Press = 2-Min Sniff-Capture (Peters Feld-Idee, ersetzt voruebergehend Radar)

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

// ================== ESP-NOW Empfang (v1.7, Peters Sniffy-Verbund) ==================
// Sniffys senden blind alle 5s ihre Liste ("S1|MAC|rssi|name" pro Zeile).
// Empfangs-Callback laeuft im WiFi-Task: KEINE Allokationen dort
// (sys_evt-PANIC-Lektion) — nur kopieren, im Loop verschlucken.
// Kanalsuche: Sniffys Kanal ist unbekannt -> v1 rotiert 1..13 bis zum ersten
// Paket, dann steht der Kanal (Log sagt welcher).
static void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  (void)info;  // Absender brauchen wir v1 nicht
  gEspNowChannelLocked = true;  // Kanal gefunden = fuer immer behalten
  if (!data || len <= 0 || len >= (int)sizeof(gEspNowRing[0])) return;
  uint8_t slot = gEspNowHead;
  memcpy(gEspNowRing[slot], data, len);
  gEspNowRing[slot][len] = 0;
  gEspNowHead = (uint8_t)((slot + 1) % ESPNOW_RING);
  if (gEspNowCount < ESPNOW_RING) gEspNowCount++;
  gEspNowLastRxMs = millis();
}

void handleEspNowRing() {
  // Kanalsuche: solange Funkstille, alle 15s einen Kanal weiter.
  // ABER: einmal empfangen = Kanal verriegelt (Sniffys AP-Kanal ist fest).
  // Frueher sprang er nach 20s Stille weg — das liess das Ohr 'verschwinden'.
  if (!gEspNowChannelLocked &&
      (millis() - gEspNowLastRxMs) >= 20000 && (millis() - gEspNowLastHopMs) >= 15000) {
    gEspNowLastHopMs = millis();
    gEspNowChannel = (uint8_t)((gEspNowChannel % 13) + 1);
    esp_wifi_set_channel(gEspNowChannel, WIFI_SECOND_CHAN_NONE);
  }
  // RUECKWEG (Peters Flackern 15.12.26): WiFi-Scan und DJI parken das Radio
  // auf ihren Kanaelen und geben es nicht zurueck. Wenn verriegelt und seit
  // >10s Funkstille: auf Sniffys Kanal zurueck — aber hoeflich, nicht mitten
  // im Scan/DJI (sonst stoeren wir die — 'ueberschneidet sich was').
  if (gEspNowChannelLocked && (millis() - gEspNowLastRxMs) >= 10000 &&
      !gDjiPromiscuousActive && (millis() - gEspNowLastHopMs) >= 5000) {
    int scanStatus = WiFi.scanComplete();
    if (scanStatus != WIFI_SCAN_RUNNING) {
      gEspNowLastHopMs = millis();
      esp_wifi_set_channel(gEspNowChannel, WIFI_SECOND_CHAN_NONE);
    }
  }
  while (gEspNowCount > 0) {
    uint8_t slot = (uint8_t)((gEspNowHead + ESPNOW_RING - gEspNowCount) % ESPNOW_RING);
    char* p = gEspNowRing[slot];
    gEspNowCount--;
    // Kanal merken: das Paket kam auf Sniffys Kanal an
    {
      uint8_t pC = 0;
      wifi_second_chan_t sC = WIFI_SECOND_CHAN_NONE;
      if (esp_wifi_get_channel(&pC, &sC) == ESP_OK && pC >= 1 && pC <= 13) gEspNowChannel = pC;
    }
    char* line = p;
    while (line && *line) {
      char* nl = strchr(line, '\n');
      if (nl) *nl = 0;
      if (strncmp(line, "S1|", 3) == 0) {
        char* p1 = strchr(line + 3, '|');
        char* p2 = p1 ? strchr(p1 + 1, '|') : nullptr;
        if (p1 && p2) {
          *p1 = 0; *p2 = 0;
          const char* macRaw = line + 3;
          int rssi = atoi(p1 + 1);
          const char* name = p2 + 1;
          // ORDNUNG (Peters Regel 16.12.26): Sniffy schickt MACs klein —
          // normalisieren, sonst gibt es jedes Gerät doppelt (klein/gross)
          // und die Zeilen mischen sich.
          String macU = toUpperMac(String(macRaw));
          const char* mac = macU.c_str();
          char key[24];
          snprintf(key, sizeof(key), "BLE:%s", mac);
          // "Staerkerer gewinnt" (v1): nur uebernehmen wenn besser oder alt
          bool take = true;
          String k(key);
          auto it = gActiveDevices.find(k);
          if (it != gActiveDevices.end()) {
            if (it->second.rssi >= rssi && (millis() - it->second.lastSeen) < 30000) take = false;
          }
          // FIX 16.12.26 (Peters Sniffy-Entdeckung): Sniffys Roh-Liste kennt
          // nur den GAP-Namen — leer wenn das Geraet nichts funkt. Leere Namen
          // gruppierten sich zu ' (10)'-Zeilen. Kein Name = MAC uebernehmen,
          // dann greift die GLEICHE Hersteller-Uebersetzung wie bei eigenen
          // Funden (translateMacAddressIfNeeded).
          if (take) upsertDevice(k, (name && *name) ? name : mac, "BLE", rssi, /*alarmRelevant*/false);
        }
      }
      line = nl ? nl + 1 : nullptr;
    }
  }
}

void setup() {
  Serial.begin(115200);
  // LEBENSVERSICHERUNG (Peters Einfrierer 16.12.26): haengt die loop(), gibt
  // es nach 30s einen sauberen Neustart statt eines erstarrten Schirms.
  {
    esp_task_wdt_config_t wdtCfg = {};
    wdtCfg.timeout_ms = 30000;
    wdtCfg.idle_core_mask = 0;
    wdtCfg.trigger_panic = true;
    esp_task_wdt_init(&wdtCfg);
    esp_task_wdt_add(NULL);  // loopTask mitschreiben lassen
  }
  delay(100);

  // BOOT-Ignore-Fenster initialisieren (siehe Kommentar oben)
  gBootIgnoreUntilMs = millis() + BOOT_IGNORE_AFTER_START_MS;
  
  addLogLine("=== HikeDetect " FIRMWARE_VERSION " ===");
  addLogLine(String("RESET-GRUND: ") + resetReasonName());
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
  pinMode(PIEZO_PIN, OUTPUT);
  digitalWrite(PIEZO_PIN, LOW);
  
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
  // ESP-NOW Empfang (v1.7): Sniffy-Verbund (Broadcast braucht keinen Peer)
  if (esp_now_init() == ESP_OK) {
    esp_now_register_recv_cb(onEspNowRecv);
    addLogLine("ESP-NOW: Empfang bereit");
  } else {
    addLogLine("ESP-NOW: Init fehlgeschlagen");
  }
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
  gLastBleSeenMs = millis();  // Waechter-Uhr ab Boot (16.12.26: tote Starts abfangen)
  gScan->setActiveScan(BLE_ACTIVE_SCAN);
  gScan->setDuplicateFilter(!BLE_WANT_DUPES);
  gBleSnapMutex = xSemaphoreCreateMutex();
  gScan->setScanCallbacks(&gBleSnapCb, true);  // true = auch Updates/Duplikate
  // PANIC-Fix: NimBLEs interne Geraeteliste war UNBEGRENZT (0xFF) — jedes
  // neue Geraet blieb als ~100B-Objekt FUER IMMER im Heap. Stunden am
  // Bahnhof = Hunderte Objekte = Heap-Tod = bad_alloc an zufaelliger Stelle.
  // 0 = Callback-Modus: Loeschen NACH dem Callback. Wir nutzen ausschliesslich
  // unsere eigenen Snapshots (getResults() nie), also geht uns nichts verloren.
  gScan->setMaxResults(0);
  gBleSnapshot.resize(32);   // KASERNE: 32 feste Plätze, einmal gebaut (PANIC 15.12.26)
  Serial.printf("[SNAP] sizeof(NimBLEAdvertisedDevice)=%u cap=%u\n",
    (unsigned)sizeof(NimBLEAdvertisedDevice), (unsigned)gBleSnapshot.capacity());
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
  piezoUpdate();  // nicht blockierende Piepser (Piezo-Piepser)

  // [HEAP] Heartbeat alle 15s — PANIC-Diagnose 13.12.26: Crash-Site ist
  // zufaellig wenn der Heap am Rand steht, deshalb Trend mitschreiben.
  {
    static uint32_t lastHeapLogMs = 0;
    if (millis() - lastHeapLogMs >= 15000) {
      lastHeapLogMs = millis();
      Serial.printf("[HEAP] free=%u min=%u maxblock=%u dev=%u\n",
        ESP.getFreeHeap(), ESP.getMinFreeHeap(), ESP.getMaxAllocHeap(),
        (unsigned)gActiveDevices.size());
    }
  }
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
     
    Serial.printf("[HEAP] free=%u min=%u max_alloc=%u stack=%u temp=%.1f°C\n", freeHeap, minHeap, ESP.getMaxAllocHeap(),
                  (unsigned)uxTaskGetStackHighWaterMark(nullptr), tempC);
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
                gTempWhitelist[mac] = millis();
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
  
  // Long-Press Capture-Toggle (BOOT)
  handleRadarToggleButton();
  handleCapture();       // Capture-Ende erkennen (CAPEND + 2x piep)
  sosTick();             // NOTFALL-MODUS: rotiert die HILFE-Pop-ups
  esp_task_wdt_reset();  // Lebensversicherung: loop() lebt (16.12.26)
  handleEspNowRing();    // v1.7: Sniffy-Empfang verschlucken (feste Puffer)

  // BLE-SCAN-WAECHTER (Peters Bericht 16.12.26): der Scan kann still-
  // schweigend sterben (Log: 'STATS: Total BLE: 0' bei laufendem WLAN) —
  // die Liste duennt sich dann Eintrag fuer Eintrag aus, bis nur noch die
  // WiFi-Zeilen stehen. Wenn seit 120s kein BLE-Paket kam, ist der Scan
  // tot (Radio lebt ja, wie die WLAN-Scans zeigen): neu starten wie
  // beim Moduswechsel. Anti-Flut: Takt wird beim Eingreifen zurueckgesetzt.
  // RADIO-REGEL: nicht ins Radio greifen waehrend ein WLAN-Scan laeuft
  // (Einfrierer 16.12.26 — das war gegen unsere eigene Regel).
  if (gLastBleSeenMs != 0 && (millis() - gLastBleSeenMs) > 120000 &&
      WiFi.scanComplete() != WIFI_SCAN_RUNNING) {
    gLastBleSeenMs = millis();
    addLogLine("BLE-WATCHDOG: kein BLE seit 120s — Scan neu gestartet");
    gScan->stop();
    gScan->setInterval(BLE_SCAN_INTERVAL_HIGH);
    gScan->setWindow(BLE_SCAN_WINDOW_HIGH);
    gScan->start(0, false);
  }
  handleCaptureDump();   // USB dump: gibt Capture-Puffer aus

  // LD1020 Sensor immer prüfen (auch in LEARN, dort aber ohne Alarm-Trigger).
  // So sieht man sofort, ob der Pin/Trigger korrekt reagiert.
  checkLd1020Sensor();
  
  // BLE Scan Ergebnisse verarbeiten
  if (gScan) {
    static uint32_t lastBleProcess = 0;
    // PERFORMANCE: Alle 100ms statt 200ms — noch schnellere Erkennung
    if ((int32_t)(now - lastBleProcess) >= 100) {
      // NULL-Check für gScan
      if (!gScan) {
        lastBleProcess = now;
        return;
      }
      
      // Snapshot abholen — im Callback tief kopiert, KEINE NimBLE-Objekte hier!
      // localSnap ist STATISCH (PANIC-Fix 13.12.26): beim Swap wandert die
      // Kapazitaet hin und her statt kaputtgeschmissen zu werden — vorher
      // musste gBleSnapshot nach jedem Takt von Null wachsen (Realloc-THROW).
      static std::vector<NimBLEAdvertisedDevice> localSnap;
      if (localSnap.capacity() < 32) localSnap.resize(32);  // Kaserne: feste Plätze
      // KEIN clear() — die 32 Plätze bleiben bewohnt, damit die Zuweisung im
      // Callback alte Puffer wiederverwendet (Kasernen-Prinzip, PANIC 15.12.26).
      if (gBleSnapMutex &&
          xSemaphoreTake(gBleSnapMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        localSnap.swap(gBleSnapshot);
        xSemaphoreGive(gBleSnapMutex);
      }
      int count = (int)gBleSnapCount;  // Zähler reist mit dem Swap
      gBleSnapCount = 0;
      
      // Debug: Logge BLE-Status gelegentlich
      static uint32_t lastBleStatusLog = 0;
      if ((int32_t)(now - lastBleStatusLog) >= 10000) {  // Alle 10 Sekunden
        addLogLine("BLE Status: " + String(count) + " Pakete im Snapshot");
        lastBleStatusLog = now;
      }
      
      // ALLE Pakete verarbeiten — alles sind unsere eigenen Kopien
      for (int i = 0; i < count; i++) {
        handleBleDevice(&localSnap[i]);
      }
      
      // Heap-Canary einmal pro Takt
      if (!heap_caps_check_integrity_all(true)) {
        Serial.printf("[HEAP] CORRUPT NACH BLE-Takt (%d Geräte)!\n", count);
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
  
  // Alarm-Auto-Reset — Rot-Alarm bleibt DOPPELT so lange stehen (Design-Update)
  uint32_t alarmHoldMs = gCriticalAlarm ? (2 * ALARM_AUTO_RESET_MS) : ALARM_AUTO_RESET_MS;
  if (gAlarmActive && (int32_t)(now - gAlarmStartedMs) >= (int32_t)alarmHoldMs) {
    gAlarmActive = false;
    gCriticalAlarm = false;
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
    // STOPPUHR (16.12.26): macht das Display kriechen, sieht man hier.
    uint32_t t0 = millis();
    updateDisplay();
    uint32_t dt = millis() - t0;
    static uint32_t lastTimingLog = 0;
    if (millis() - lastTimingLog > 10000) {
      lastTimingLog = millis();
      addLogLine("[TIMING] update=" + String(dt) + "ms map=" + String(gActiveDevices.size()) +
                 " heap=" + String(ESP.getFreeHeap()));
    }
    lastDisplayUpdate = now;
  }
  
  delay(50);  // Kurze Verzögerung
}

