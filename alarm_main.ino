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
#include "oui_shared.h"     // GEMEINSAME Identitaets-Basis (Peters Kurznamen
                            // leben hier; Sniffy benutzt DIESE Datei — 16.12.26)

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
// SOLO/DJI-SCHALTER (18.12.26, Peters Isolier-Test): per USB-Kommando
// abschaltbar, um Variablen zu trennen — 'espnow' = Solo (Sniffy stumm),
// 'dji' = Promiscuous-Fenster aus. Ohne Reflash testbar.
static bool gEspNowOff = false;
static bool gDjiOff = true;  // A/B-TEST 20.12.26: Fenster DEFAULT AUS (RAM vergisst den
                             // Schalter bei jedem Reboot — der Test brach sich selbst).
                             // Nach dem Test wieder false.
// LOG-SCHALTER (18.12.26, Peters Production-Frage): im Betrieb ohne USB
// loggt er NICHT (jede Zeile kostet Speicher-Stueckelung + UART-Zeit).
// 'log' schaltet um — geht nur per USB, d.h. Logging laeuft nur wenn
// jemand zuhoert. Reset-Grund + Panic bleiben IMMER sichtbar (Beweis).
static bool gLogOn = false;
static uint32_t gFullRedraws = 0;  // Redraw-Sturmer-Zaehler (18.12.26)
// DRAW-PROBE (18.12.26): wieviele Zeilen landen WIRKLICH auf dem Schirm,
// und wieviele sind leer (= unsichtbar)? Entscheidet 'haengt der Stream
// oder das Zeichnen?'.
static int gDrawRows = 0, gDrawEmpty = 0;
static String gDrawFirst = "";
static int gDrawYMin = -1, gDrawYMax = 0, gDrawStartY = 0, gDrawMaxRows = 0;
static int gBuildGet = -1, gBuildExp = -1;  // Nahtsonde: getNearest vs expandWrapped
static String gTopSig = "";   // Sortier-Signatur: bewegt sich die Reihenfolge?
static uint32_t gBuildTicks = 0;  // Bremse: wie oft neu gebaut?
static int gPartRows = 0;     // partiell gezeichnete Zeilen

// RUHE-MODUS (18.12.26): USB 'calm' — alle drei Alarm-Ausloeser stumm,
// nur die Liste laeuft (Schwebebetrieb zum Ueberblick-Holen).
static bool gCalmMode = false;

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
      } else if (line == "espnow") {
        gEspNowOff = !gEspNowOff;  // Solo-Modus: Sniffy-Empfang wird ignoriert
        Serial.println(String("ESPNOW|") + (gEspNowOff ? "off" : "on"));
      } else if (line == "dji") {
        gDjiOff = !gDjiOff;  // DJI-Promiscuous-Fenster an/aus
        Serial.println(String("DJISW|") + (gDjiOff ? "off" : "on"));
      } else if (line == "calm") {
        gCalmMode = !gCalmMode;  // RUHE-Modus (18.12.): alle Alarme stumm, nur Liste
        Serial.println(gCalmMode ? "CALM|on (alle Alarme stumm, nur Liste)" : "CALM|off");
      } else if (line == "log") {
        gLogOn = !gLogOn;  // Logging an/aus (Production: aus)
        Serial.println(String("LOG|") + (gLogOn ? "on" : "off"));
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
// ALARM-RUHE (18.12.26, Peters 'Anzeige haengt'): nach einem Alarm 60s keine
// neuen Ausloeser. Sonst kippt das Layout alle paar Sekunden (7s Auto-Reset
// + sofortiger Re-Trigger durch Uhr/Radar/DJI) — die Liste wirkte 'gehaengt',
// weil sie dauernd zwischen drei Layouts (startY 68/92/247) sprang.
static uint32_t gAlarmCooldownUntilMs = 0;
// RUHE-MODUS (18.12.26, Peters Ueberblick-Wunsch): USB 'calm' schaltet ALLE
// drei Ausloeser (Person/DJI/LD1020) ueber diese eine Stelle stumm — nur die
// Liste bleibt. Schwebebetrieb: laeuft sie dann sauber, ist der Kern gesund.
static bool gAlarmCooling(uint32_t now){ return gCalmMode || (int32_t)(now - gAlarmCooldownUntilMs) < 0; }
const uint32_t ALARM_BLINK_PERIOD_MS = 250;
const uint32_t ALARM_AUTO_RESET_MS   = 20000;  // 20s (18.12.26): 7s liess das Layout alle paar Sekunden kippen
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
    // VERSCHMELZUNG (16.12.26, Peters "wollen wir das gruppieren?"): alle
    // anonymen Mengen in EINE Zeile 'Unbekannt (N)'. WechselMAC/RandomMAC
    // waren drei Zeilen fuer dieselbe Aussage; die Details bleiben im Log.
    bool isCrowd = (groupName.length() == 17 && groupName.indexOf(':') >= 0) ||
                   groupName.startsWith("WechselMAC") || groupName.startsWith("RandomMAC") ||
                   groupName.startsWith("Unbekannt");
    if (isCrowd) {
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
static void addLogLine(const String& s){ if (gLogOn) Serial.println(s); }
#endif

// ================== BLE ===========================
NimBLEScan* gScan=nullptr;
static volatile uint32_t gLastBleSeenMs = 0;  // BLE-Scan-Waechter (16.12.26)
// SOFORT-NEUSTART (18.12.26, Peters 'Liste schlaft ein'): BLE_GAP_EVENT_
// DISC_COMPLETE beendet die Suche (Radio-Vorrang WiFi & co) — NimBLE startet
// sie NICHT wieder. Vorher merkte es erst der 120s-Waechter. Jetzt flaggt
// onScanEnd und die Schleife startet sofort neu (Radio-Regel beachtet).
static volatile uint32_t gScanEndPendingMs = 0;
static volatile int gScanEndReason = 0;
// RADIO-SPERRE (18.12.26, Peters 'zu schnelles switchen'): kein zweiter
// Radio-Griff (BLE-Neustart, WiFi-Scan-Start, Moduswechsel) innerhalb von
// 2s nach dem letzten. Zwei Griffe kurz hintereinander reissen das Radio
// auf und toeten BLE stillschweigend (kein DISC_COMPLETE, nur Stille).
static uint32_t gRadioLastOpMs = 0;
static const uint32_t RADIO_COOLDOWN_MS = 2000;
static uint32_t gLastDataMs = 0;  // Stoppuhr: Datenpfad-Anteil (16.12.26)
static uint8_t gBleWatchdogStage = 0;  // 0=Neustart versucht, 1=Reboot steht an

// ---- Race-freie BLE-Snapshot-Kette ----
// getResults() liefert flache Pointer in NimBLE-internen Speicher, den der BLE-Task
// parallel umschreibt -> halb geschriebene Strings -> Heap-Overflow -> Resets.
// LÖSUNG: IM Callback kopieren (dort ist das Objekt stabil), der Loop verarbeitet
// NUR noch unsere eigenen Kopien. getResults() wird nie wieder angefasst.
static SemaphoreHandle_t gBleSnapMutex = nullptr;
static std::vector<NimBLEAdvertisedDevice> gBleSnapshot;  // 32 feste Plätze (resize in setup)
static uint8_t gBleSnapCount = 0;  // belegte Plätze (size() ist immer 32!)

static volatile uint32_t gCbDiscovered = 0;  // Freeze-Forschung 18.12.: JEDES Paket
static volatile uint32_t gCbResult = 0;      // ... und erst die Wartekette
static volatile uint32_t gSnapDrops = 0;     // Fang-Code: still geschluckte Pakete
static volatile uint32_t gSwapFails = 0;     // Tausch versagte (Mutex)
static volatile uint32_t gCbzFires = 0;      // CB-ZOMBIE-Waechter: Feuer
static uint32_t gDjiWindows = 0;             // DJI-Fenster gesamt (Korrelation)
static volatile uint32_t gCbzLevel = 0;      // 0=ruhig 1/2=Neustart 3=Reboot
class BleSnapCallbacks : public NimBLEScanCallbacks {
  void onDiscovered(const NimBLEAdvertisedDevice* dev) override {
    gCbDiscovered++;
  }
  void onResult(const NimBLEAdvertisedDevice* dev) override {
    if (!dev || !gBleSnapMutex) return;
    gCbResult++;
    gLastBleSeenMs = millis();  // Scan lebt (Waechter 16.12.26)
    gBleWatchdogStage = 0;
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
          gSnapDrops++;  // 18.12.: vorher STILL — genau so 'fror' die Karte ein
        }
      }
      xSemaphoreGive(gBleSnapMutex);
    }
  }
  // Die Suche wurde beendet (DISC_COMPLETE) — oft stillschweigend durch
  // Radio-Vorrang. Nur flaggen (Laeuft im BLE-Task!), der Neustart selbst
  // passiert in loop() mit Radio-Regel.
  void onScanEnd(const NimBLEScanResults& scanResults, int reason) override {
    gScanEndReason = reason;
    gScanEndPendingMs = millis();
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
  {0x0087,"Huawei","Huawei",false},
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

// Prüfe ob MAC-Adresse randomisiert ist (für Anzeige)

// Konvertiere MAC-Adresse OUI (erste 3 Bytes) zu Herstellernamen

// Prüfe ob String eine MAC-Adresse ist und übersetze sie
static String translateMacAddressIfNeeded(const String& label) {
  // SCHNELLSPUR (18.12.26): ohne Doppelpunkt kann es keine MAC sein, und
  // \x02-Zeilen sind bereits fertig. VORHER kopierte JEHER Aufruf den
  // String — 54x pro Takt = hunderte Allokationen pro Sekunde, die den Heap
  // zerbrueseln (Peters Pre-Koma-Serie).
  if (label.length() == 0 || label.charAt(0) == '\x02') return label;
  if (label.indexOf(':') < 0) return label;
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
static String specialDeviceLabel(const String& gapName) {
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
  return "";
}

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
  {
    String special = specialDeviceLabel(gapName);
    if (special.length() > 0) return special;
  }
  // ─── ENDE SPEZIAL-GERÄTE ───
  
// SPEZIAL-GERÄTE (17.12.26: aus bestBleLabel ausgegliedert): kryptische
// GAP-Namen auf Klarnamen. EIGENE Funktion, damit sie auch der ESP-NOW-Merge
// beim Eingang aufrufen kann — sonst ueberschreibt jedes Sniffy-Paket den
// Klarnamen wieder mit dem Rohnamen (Peter: 'LE_BWHP steht da').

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
      && !gAlarmCooling(millis())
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
  // RADIO-REGEL 2 (18.12.26): der WiFi-Scan darf das DJI-Fenster nicht
  // ueberrennen — die Kollision verklemmt genau diesen Scan (Freeze-Serie).
  if (gDjiPromiscuousActive) return;
  // RADIO-SPERRE: auch nicht dicht hinter einem BLE-Neustart (18.12.26)
  if ((int32_t)(now - gRadioLastOpMs) <= (int32_t)RADIO_COOLDOWN_MS) return;
  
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
  gRadioLastOpMs = now;    // Radio-Sperre (18.12.26)
  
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
  
  // Timeout-Check: Wenn Scan länger als 10 Sekunden läuft, abbrechen.
  // ZAHNE (18.12.26, Peters Freeze-Serie): scanDelete() loescht nur die
  // ERGEBNISSE — der Treiber scannt weiter, scanComplete() bleibt RUNNING,
  // das Radio bleibt besetzt, BLE verhungert, und die Radio-Regel blockiert
  // jede Heilung (BLE-Neustart wartet auf 'WiFi fertig' = nie). Zusatz:
  // der alte Code setzte gWifiScanStartMs=0, damit konnte der Timeout nie
  // wieder ausloesen — einmal verklemmt, bis zum Reset. Jetzt:
  // esp_wifi_scan_stop() = echter Abbruch im Treiber + wieder bewaffnen.
  if (n == WIFI_SCAN_RUNNING && gWifiScanStartMs > 0) {
    uint32_t scanDuration = now - gWifiScanStartMs;
    if (scanDuration > 10000) {  // 10 Sekunden Timeout
      addLogLine("WiFi Scan TIMEOUT nach " + String(scanDuration) + "ms - hart abbrechen");
      esp_wifi_scan_stop();
      WiFi.scanDelete();
      if (WiFi.scanComplete() == WIFI_SCAN_RUNNING) {
        gWifiScanStartMs = now;  // Abbruch hat nicht gegriffen: in 10s erneut
      } else {
        gWifiScanStartMs = 0;
      }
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
      if (alarmRelevant && !gAlarmActive && gMode == MODE_ARMED && !gAlarmCooling(now)) {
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
  if (gDjiOff) {
    if (gDjiPromiscuousActive) {
      esp_wifi_set_promiscuous_rx_cb(nullptr);
      esp_wifi_set_promiscuous(false);
      gDjiPromiscuousActive = false;
      addLogLine("DJI Promiscuous Mode: DEAKTIVIERT (per Kommando)");
    }
    return;
  }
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
        // SERIELLES RADIO (20.12.26, Peters 'seriell ohne stress' + Todesfaelle
        // CBZ-CTX: jeder Zombie starb 3-9s nach einem DJI-Fenster): vorher den
        // BLE-Scan SAUBER stoppen — zwei Besitzer am Funk = der Scan stirbt.
        if (gScan && gScan->isScanning()) {
          gScan->stop();
        }
        esp_wifi_set_promiscuous(true);
        esp_wifi_set_promiscuous_rx_cb(djiWifiSniffer);
        gDjiWindows++;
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
      restartBleScan("nach DJI-Fenster (seriell)");
    }
  }
}

// ================== Adaptive BLE Scanning =================
// AUFGERAEUMT (18.12.26): die ganze Modus-Maschine war tot — shouldBeHigh
// war immer true ('IMMER HIGH - wir wollen alles sehen!'), und jeder
// Neustart-Pfad setzte den Marker inzwischen selbst. Uebrig blieb nur die
// Gefahr: ein Moduswechsel mitten im laufenden Scan (stop/delay/start) war
// einer der Doppelgriffe, die BLE still toeteten. Wir laufen IMMER HIGH;
// der Wechsel passiert nur ueber restartBleScan().
void adjustBleScanParams() {
  // leer auf Absicht: siehe Kommentar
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
          !gAlarmActive && !gAlarmCooling(now)) {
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
static String truncateDeviceName(const String& name, int maxLen = 27) {  // 27 = echte Pixelbreite (Peters Rechnung 17.12.26)
  String result = name;
  if (result.startsWith("\x02")) result = result.substring(1);  // Umbruch-Merkmal (17.12.26)
  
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

      // 16.12.26 (Peters "seltsam gekuerzt"): der NAME ist die Identitaet,
      // die MAC wird sauber an der Oktett-Grenze gekuerzt ("Samsung
      // 70:b1:3d:8f:59") — kein haengender Doppelpunkt, kein Fragment.
      if (prefix.length() == 0) {
        result = mac;
      } else if ((int)prefix.length() + 1 + 17 <= maxLen) {
        result = prefix + " " + mac;
      } else {
        // MAC in ganzen Oktetten kuerzen (5, 4, 3 Oktette)
        bool placed = false;
        for (int oct = 5; oct >= 3 && !placed; oct--) {
          int macLen = oct * 3 - 1;  // "70:b1:3d:8f:59" = 14
          if ((int)prefix.length() + 1 + macLen <= maxLen) {
            result = prefix + " " + mac.substring(0, macLen);
            placed = true;
          }
        }
        if (!placed) {
          // Notfall: altes Verhalten (Name kuerzen, MAC ganz)
          int prefixMax = maxLen - 1 - mac.length();
          if (prefixMax <= 2) {
            result = mac;
          } else {
            result = prefix.substring(0, prefixMax - 1) + ". " + mac;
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
// ZWEI-ZEILEN-REGEL (Peters Regel 17.12.26): MAC-Adressen werden NIE
// gekuerzt — die MAC ist die Identitaet. Passt 'Name MAC' nicht auf eine
// Zeile (mehr als 25 Zeichen), faechert der Eintrag zu ZWEI Zeilen auf:
// oben der Name (mit Gruppen-Zahl), unten die MAC komplett. Die Liste
// zaehlt dann ZEILEN statt Geraete, darum rechnen Hoehe/Platz/Zeilen-
// budget automatisch richtig. Zeile B traegt ein LEERZEICHEN hinten als
// Merkmal (laenge 18) — sonst wuerde translateMacAddressIfNeeded() die
// nackte MAC wieder zum 'Hersteller MAC' ausbauen und den Umbruch
// rueckgaengig machen.
static int expandWrappedLabels(DeviceEntry* devs, int n, int maxOut) {
  static DeviceEntry tmp[27];
  int o = 0;
  for (int i = 0; i < n && o < maxOut; i++) {
    String translated = translateMacAddressIfNeeded(devs[i].name);
    int macStart = -1;
    if (translated.length() > 27) {  // >27 = erst dann zwei Zeilen (17.12.26)
      for (int p = 0; p + 17 <= (int)translated.length(); p++) {
        char c0 = translated.charAt(p);
        char c2 = (p + 2 < (int)translated.length()) ? translated.charAt(p + 2) : 0;
        if (((c0 >= '0' && c0 <= '9') || (c0 >= 'A' && c0 <= 'F') || (c0 >= 'a' && c0 <= 'f')) && c2 == ':') {
          bool ok = true;
          for (int j = 0; j < 17 && ok; j++) {
            char c = translated.charAt(p + j);
            if (j % 3 == 2) ok = (c == ':');
            else ok = ((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f'));
          }
          if (ok) { macStart = p; break; }
        }
      }
    }
    if (macStart >= 0) {
      String mac = translated.substring(macStart, macStart + 17);
      String prefix = translated.substring(0, macStart); prefix.trim();
      String suffix = translated.substring(macStart + 17); suffix.trim();
      String lineA = prefix;
      if (suffix.length()) lineA = lineA.length() ? (lineA + " " + suffix) : suffix;
      bool fallbackOnly = (lineA.length() == 0);
      if (fallbackOnly) lineA = mac;
      DeviceEntry a = devs[i];
      a.name = lineA;
      tmp[o++] = a;
      if (o < maxOut && !fallbackOnly) {
        DeviceEntry b = devs[i];
        // Merkmal \x02 VORN: ueberlebt trim() in translateMacAddressIfNeeded
        // (laenge 18 statt 17), wird in truncateDeviceName wieder entfernt.
        b.name = String("\x02") + mac;
        tmp[o++] = b;
      }
    } else {
      tmp[o++] = devs[i];
    }
  }
  for (int i = 0; i < o; i++) devs[i] = tmp[i];
  return o;
}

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
  if (gAlarmActive != lastAlarmState || gMode != lastMode) {
    Serial.println("[STATE] alarm=" + String(gAlarmActive ? 1 : 0) + " md=" + String((int)gMode) +
                   " src='" + gLastAlarmInfo + "' mac='" + gLastAlarmMac +
                   "' rssi=" + String(gLastAlarmRssi));
  }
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

  static DeviceEntry devices[27];  // statisch: Bremse braucht den Bestand (16.12.26)
  int deviceCount = 0;
  // VOLLE Liste holen (bis 27) — die HOEHE entscheidet spaeter, wieviele
  // Zeilen sichtbar sind. FRUEHER wurde hier schon auf 11px-Basis gekappt,
  // wodurch die Zeilenreduktion (11->10->9) nie ausloesen KONNTE: die
  // Schalt-Bedingung 'deviceCount*11 > avail' war nach dem Kappen unerreichbar.
  // (Peters Bug-Report: 3-zeiliger Alarmkopf kappte die Liste 'unnötig'.)
  {
    // BREMSE (16.12.26): die Neuberechnung zerstueckelt den Speicher
    // (maxblock 28K->17K in 90s) und frisst 70ms pro Lauf. Sie laeuft ab
    // jetzt 1x/s — gemalt wird weiter alle 500ms (mit den letzten Daten),
    // das Zucken bleibt, das Zappeln halbiert sich.
    static uint32_t lastDataBuild = 0;
    static int cachedCount = 0;
    if ((int32_t)(now - lastDataBuild) >= 1000 || cachedCount == 0) {
      uint32_t tD = millis();
      getNearestBleDevices(devices, 27, &cachedCount);
      gLastDataMs = millis() - tD;
      gBuildGet = cachedCount;
      gBuildTicks++;  // 18.12.: laeuft die Bremse ueberhaupt?
      // Zwei-Zeilen-Faecherung (17.12.26): zu lange Name+MAC-Eintraege
      // werden zu zwei Zeilen — die Liste zaehlt danach Zeilen.
      static int lastExpanded = -1;
      cachedCount = expandWrappedLabels(devices, cachedCount, 27);
      gBuildExp = cachedCount;
      // Sortier-Signatur: erste drei RSSI — bewegen sie sich?
      gTopSig = "";
      for (int s = 0; s < 3 && s < cachedCount; s++) {
        gTopSig += String(devices[s].rssi) + ",";
      }
      if (cachedCount != lastExpanded) {
        needsFullRedraw = true;  // Zeilenversatz: sonst Geister an alten Plaetzen
        gFullRedraws++;
        lastExpanded = cachedCount;
      }
      lastDataBuild = now;
    }
    deviceCount = cachedCount;
  }
  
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
      // RSSI-Schwelle 3->1 dB (18.12.26, Peters 'in realitaet ist da immer
      // etwas movement'): die echte Bewegung ist +/-1-2dB, die 3dB-Regel
      // schluckte sie = die Liste wirkte 'eingefroren'. Digitale Haptik:
      // die Liste soll atmen.
      if (abs(devices[i].rssi - lastDevices[i].rssi) > 1) {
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
      gFullRedraws++;
      lastLineHeight = lineHeight;
    }
    maxRows = avail / lineHeight;
    if (maxRows < 1) maxRows = 1;
    if (maxRows > 27) maxRows = 27;
    gDrawStartY = startY; gDrawMaxRows = maxRows;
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
        gDrawRows++;
        if (displayName.length() == 0) gDrawEmpty++;
        if (gDrawFirst.length() == 0 && displayName.length() > 0) gDrawFirst = displayName;
        gDrawYMin = (gDrawYMin < 0) ? yPos : (yPos < gDrawYMin ? yPos : gDrawYMin);
        gDrawYMax = yPos > gDrawYMax ? yPos : gDrawYMax;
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
              abs(currentRssi - lastRssi) > 1) {  // 1dB (18.12.): die Liste soll atmen
            // Zeile hat sich geändert - lösche und neu zeichnen
            tft.fillRect(0, yPos, 170, lineHeight, bgColor);
            needsUpdate = true;
          }
        }
        
        // Zeichne Zeile neu wenn nötig
        if (needsUpdate && i < deviceCount && i < maxRows) {
          gPartRows++;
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
          // DRAHT-REPARATUR (17.12.26): das ESP-NOW-Paket traegt 'Name' mit
          // max. 24 Bytes — Sniffys Ersatzname 'Hersteller MAC' wird dabei auf
          // 23 Zeichen gestutzt ('Espressif 1C:DB:D4:2E:7'). Ein Name mit
          // Doppelpunkt ist IMMER ein solcher Ersatzname (echte GAP-Namen
          // enthalten keine ':') — dann bauen wir das Label aus der MAC des
          // Pakets neu auf (gleicher Algorithmus = identisches Ergebnis, aber
          // vollstaendig). Abstrich: GAP-Namen mit ':' wuerden ersetzt.
          if (take && !gEspNowOff) {  // Solo-Modus (18.12.26)
            String lbl = (name && *name) ? String(name) : String(mac);
            if (lbl.indexOf(':') >= 0) {
              String mu = toUpperMac(String(mac));
              String manu = lookupMacOui(mu);
              lbl = manu.length() ? (manu + " " + mu) : mu;
            }
            // Kryptische GAP-Namen ebenfalls uebersetzen (17.12.26): sonst
            // ueberschreibt jedes Paket den Klarnamen mit 'LE_BWHP' & co.
            String sp = specialDeviceLabel(lbl);
            if (sp.length() > 0) lbl = sp;
            upsertDevice(k, lbl, "BLE", rssi, /*alarmRelevant*/false);
          }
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
  Serial.println(String("RESET-GRUND: ") + resetReasonName());  // immer sichtbar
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
    Serial.println("WARNUNG: Reset durch Software (SW_CPU_RESET)!");  // immer sichtbar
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

// RADIO-REINIT (20.12.26, Leiter-Stufe 3): der Zombie sitzt UNTER NimBLE —
// ein Scan-Neustart ist sauber (stop() raeumt sogar die Wartekette) und heilt
// TROTZDEM nicht: der Controller liefert danach 2 Pakete und schweigt wieder.
// Also nimmt diese Stufe den ganzen Funk-Controller neu vom Strom (NimBLE
// deinit/init), ohne das Geraet zu rebooten. Reboot bleibt die letzte Stufe.
void bleRadioReinit() {
  Serial.println("CBZ-REINIT: Funk-KOMPLETT neu - BT+WiFi+ESP-NOW (Stufe 3, ohne Reboot)");
  if (gScan) { gScan->stop(); }
  NimBLEDevice::deinit(true);
  // AUCH DIE WIFI-SEITE (21.12.26): Stufe-3-Beweis aus dem Log — der Zombie
  // ueberlebt den kompletten NimBLE-Neuaufbau, nur ein ganzer Reboot heilt.
  // Also sitzt er in der GETEILTEN Funkschicht (WiFi/ESP-NOW/Koexistenz).
  // Diese Stufe waescht jetzt ALLES: BT + WiFi-Stack + ESP-NOW, wie im Setup.
  esp_now_deinit();
  esp_wifi_stop();
  delay(250);
  esp_wifi_start();          // STA-Modus bleibt gesetzt
  esp_wifi_disconnect();     // analog zu WiFi.disconnect() im Setup
  if (esp_now_init() == ESP_OK) {
    esp_now_register_recv_cb(onEspNowRecv);
  }
  delay(150);
  NimBLEDevice::init("");
  gScan = NimBLEDevice::getScan();
  if (gScan) {
    gScan->setInterval(BLE_SCAN_INTERVAL_HIGH);
    gScan->setWindow(BLE_SCAN_WINDOW_HIGH);
    gScan->setActiveScan(BLE_ACTIVE_SCAN);
    gScan->setDuplicateFilter(!BLE_WANT_DUPES);
    if (!gBleSnapMutex) gBleSnapMutex = xSemaphoreCreateMutex();
    gScan->setScanCallbacks(&gBleSnapCb, true);
    gScan->setMaxResults(0);
    gScan->start(0, false);
  }
  gBleScanMode = BLE_MODE_HIGH;
  gRadioLastOpMs = millis();
  gLastBleSeenMs = millis();
}

// SCAN-KEEPER (18.12.26, Code-Aufraeumen): EINE Stelle fuer 'BLE-Scan neu'.
// Vorher steckte die Sequenz (stop/set/start + Marker + Sperren) dreimal im
// Code, und jeder Pfad vergass etwas anderes (der Waechter den Marker, das
// Stille-Schild die Sperre...) — genau daraus wurden die Doppelgriffe, die
// BLE still toeteten. Hier ist alles IMMER zusammen.
void restartBleScan(const String& reason) {
  addLogLine(String("BLE-SCAN-NEUSTART ") + reason);
  if (gScan) {
    gScan->stop();
    gScan->setInterval(BLE_SCAN_INTERVAL_HIGH);
    gScan->setWindow(BLE_SCAN_WINDOW_HIGH);
    gScan->start(0, false);
  }
  gBleScanMode = BLE_MODE_HIGH;   // Marker-Sync: sonst startet adjust() doppelt
  gRadioLastOpMs = millis();      // Radio-Sperre: kein zweiter Griff in 2s
  gLastBleSeenMs = millis();      // Anti-Flut fuer die Stille-Uhr
}

// ================== Main Loop ==================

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
    // AUFGERAEUMT (18.12.26): frueher stand hier 'gBleScanMode = BLE_MODE_LOW'
    // + 'BLE LOW, DJI/WiFi pausiert' — beides stimmte nicht (der Marker wurde
    // nie umgesetzt, pausiert wurde nichts). Ehrlich: nur die Anzeige faerbt
    // sich mit (getBgColor -> THERMAL_GRAY_WARN).
    addLogLine("THERMAL: ueber 60°C (" + String(temp, 1) + ") — Anzeige waermt sich mit");
    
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
  // ZOMBIELAND-AUSNAHME (16.12.26): ist auch WLAN still (gGridCount == 0),
  // ist die Funkstille ECHT — dann ist das Radio nicht kaputt, sondern die
  // Welt leer. Kein Eingriff, kein Reboot: der Walker regiert dort.
  // RADIO-REGEL 2 (17.12.26, Peters Einfrier-Serie): auch das DJI-
  // Promiscuous-Fenster haelt das Radio besetzt. Ein Wächter-Neustart
  // mitten im Fenster = zwei Protokolle zerren an der Antenne = der
  // Stack verkeilt sich (Liste friert ein, dann Watchdog-Reset).
  // SOFORT-NEUSTART (18.12.26, Peters 'Liste schlaft ein'): zwei Ausloeser.
  // (1) die Suche meldet ihr Ende (DISC_COMPLETE), (2) sie SCHWEIGT >20s —
  // in einem Raum mit ~60 Sendern ist das der sichere Tod (Radio-Anfassungen
  // wie WiFi-Scan/DJI-Fenster toeten BLE still, ohne DISC_COMPLETE).
  // 'die Liste kann sich hoechstens kurz schlafen legen'.
  // 7s (18.12.26, Peters 'Bild haengt dann kommt ein Redraw'): 20s Frieren
  // fuehlte sich wie 'haengt' an. In einem Raum mit ~60 Sendern ist 7s
  // Stille der sichere Tod — der Anti-Flut-Ruecksetzer begrenzt die Neustarts.
  bool bleSilentTooLong = (gLastBleSeenMs != 0 && (millis() - gLastBleSeenMs) > 7000);
  // CB-ZOMBIE-Waechter (18.12.26, 'nur noch 5 / nach Reset dreimal so lange'):
  // die Suche laeuft, liefert aber keine Pakete mehr (disc/res eingefroren).
  // gLastBleSeenMs war der FALSCHER Sensor: Sniffys ESP-NOW zieht dieselbe Uhr
  // auf — der Waechter sah 'gesund' waehrend der eigene Scan tot war. WIRKLICHE
  // Augen: der disc-Zaehler. Steht er 10s still, ist der Scan ein Zombie.
  {
    static uint32_t sLastDisc = 0, sDiscStillMs = 0;
    uint32_t dNow = gCbDiscovered;
    if (dNow != sLastDisc) {
      sLastDisc = dNow;
      sDiscStillMs = millis();
    } else if (sDiscStillMs != 0 && (millis() - sDiscStillMs) > 10000 && gCbDiscovered > 0) {
      // NICHT gGridCount: der Zombie LEERT die Liste, und eine leere Liste
      // wuerde den Waechter abschalten (Fressfeind schaltet seine Wache aus).
      // Es reicht: seit Boot gab es JE Paket — dann ist Stille = Zombie.
      //
      // LEITER (20.12.26, Peters Reset-Nacht): ein Scan-Neustart reicht NICHT —
      // der Zombie steckt tiefer (NimBLE/Controller), nur Strom hilft wirklich.
      // Also: Neustart -> zweiter Versuch -> kontrollierter Reboot. SICHTBAR
      // (direktes Serial, addLogLine ist stumm): sonst denkt man 'Wache 0 Feuer'.
      static uint32_t sZombieFires = 0;
      sZombieFires++;
      gCbzFires = sZombieFires;
      if (sZombieFires <= 2) {
        gCbzLevel = sZombieFires;
        restartBleScan("CB-ZOMBIE (disc still 10s) #" + String(sZombieFires));
        sDiscStillMs = millis();
      } else if (sZombieFires == 3) {
        // Stufe 3 (20.12.): Funk-Controller neu — heilt hoffentlich ohne Reboot
        gCbzLevel = 3;
        bleRadioReinit();
        sDiscStillMs = millis();
      } else {
        gCbzLevel = 4;
        // TODESANZEIGE (20.12.26): was war gerade los? Ohne das raten wir ewig.
        Serial.println("CBZ-REBOOT: Scan tot trotz 2 Neustarten + Reinit (disc still 10s) — kontrollierter Reboot");
        Serial.println("CBZ-CTX up=" + String(millis() / 1000) + "s wfLast=" +
                       String(gLastWifiScanMs ? (int)((millis() - gLastWifiScanMs) / 1000) : -1) +
                       "s djiLast=" + String(gDjiLastActivationMs ? (int)((millis() - gDjiLastActivationMs) / 1000) : -1) +
                       "s djiAct=" + String(gDjiPromiscuousActive ? 1 : 0) +
                       " djiN=" + String(gDjiWindows) +
                       " libev=" + String(gScan ? gScan->getGapEvts() : 0) +
                       " liveev=" + String(NimBLEDevice::getScan() ? NimBLEDevice::getScan()->getGapEvts() : 0) +
                       " gScan=" + String((unsigned)(uintptr_t)gScan, HEX) +
                       " disc=" + String(gCbDiscovered) +
                       " iv=" + String(gScan ? gScan->getInterval() : 0) +
                       " win=" + String(gScan ? gScan->getWindow() : 0) +
                       " scan=" + String(gScan && gScan->isScanning() ? 1 : 0) +
                       " heap=" + String(ESP.getFreeHeap()) + " map=" + String((int)gGridCount) +
                       " ble=" + String(gLastBleSeenMs ? (int)(millis() - gLastBleSeenMs) : -1));
        delay(300);
        esp_restart();
      }
    }
  }
  if ((gScanEndPendingMs != 0 || bleSilentTooLong) &&
      WiFi.scanComplete() != WIFI_SCAN_RUNNING && !gDjiPromiscuousActive &&
      gGridCount > 0 &&
      (int32_t)(millis() - gRadioLastOpMs) > (int32_t)RADIO_COOLDOWN_MS) {
    bool due = (gScanEndPendingMs != 0);
    gScanEndPendingMs = 0;
    restartBleScan(due ? ("nach DISC_COMPLETE (reason=" + String(gScanEndReason) + ")")
                       : String("nach Stille >7s"));
  }
  if (gLastBleSeenMs != 0 && (millis() - gLastBleSeenMs) > 120000 &&
      WiFi.scanComplete() != WIFI_SCAN_RUNNING && gGridCount > 0 &&
      !gDjiPromiscuousActive) {
    gLastBleSeenMs = millis();
    if (gBleWatchdogStage == 0) {
      // Stufe 1: Scan-Neustart (billig, hilft bei leichten Ausfaellen)
      gBleWatchdogStage = 1;
      restartBleScan("nach 120s Stille (Waechter Stufe 1)");
    } else {
      // Stufe 2 (16.12.26): der Neustart weckt ihn nicht (Peters 'Liste
      // schlaeft ein'). Ein kontrollierter Reboot heilt es IMMER (jedes
      // manuelle Flashen bewies es). Abstriche-Regel: dokumentiert.
      addLogLine("BLE-WACHHUND: Scan bleibt tot nach Neustart — kontrollierter Reboot");
      delay(300);
      esp_restart();
    }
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
      bool swapped = false;
      if (gBleSnapMutex &&
          xSemaphoreTake(gBleSnapMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        localSnap.swap(gBleSnapshot);
        xSemaphoreGive(gBleSnapMutex);
        swapped = true;
      } else {
        gSwapFails++;  // 18.12.: Sonde
      }
      // ZAehler NUR beim echten Tausch mitnehmen (18.12.): vorher wurde er auch
      // ohne Tausch zurueckgesetzt — die Pakete des nicht-getauschten Snapshots
      // waren dann ZAEHLERLOS und gingen verloren.
      int count = 0;
      if (swapped) {
        count = (int)gBleSnapCount;
        gBleSnapCount = 0;
      }
      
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
    gAlarmCooldownUntilMs = now + 60000;  // Ruhe-Phase: 60s kein neuer Ausloeser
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
    // LUECKEN-FALLE (18.12.26): die echte Zeit zwischen zwei Takt-Flanken.
    // Ein Hänger von Sekunden laesst update= klein aussehen — die LUECKE
    // sieht ihn (Peters 'Serial haengt fuer Sekunden, Pre-Koma').
    static uint32_t maxGapMs = 0;
    uint32_t gap = (lastDisplayUpdate == 0) ? 0 : (now - lastDisplayUpdate);
    if (gap > maxGapMs) maxGapMs = gap;
    // STOPPUHR (16.12.26): macht das Display kriechen, sieht man hier.
    uint32_t t0 = millis();
    updateDisplay();
    uint32_t dt = millis() - t0;
    static uint32_t lastTimingLog = 0;
    if (millis() - lastTimingLog > 10000) {
      lastTimingLog = millis();
      // Herzschlag: IMMER sichtbar (Pacemaker-Monitor), auch bei gLogOn=false
      Serial.println("[TIMING] update=" + String(dt) + "ms cbz=" + String(gCbzFires) +
                     " esc=" + String(gCbzLevel) + " data=" + String(gLastDataMs) +
                 "ms gap=" + String(maxGapMs) + "ms ble=" + String((uint32_t)(millis() - gLastBleSeenMs)) +
                 "ms full=" + String(gFullRedraws) + " wf=" + String(WiFi.scanComplete()) + " map=" +
                 String(gActiveDevices.size()) + " heap=" + String(ESP.getFreeHeap()) +
                 " maxblock=" + String(ESP.getMaxAllocHeap()));
      // Freeze-Forschung 18.12.: disc = jedes Paket, res = nach Wartekette.
      // Freeze mit steigendem disc = Kette verliert; mit stehendem disc =
      // Funkstille. wf = WiFi-Scan-Zustand (festsitzend = BLE verhungert).
      Serial.println("[BLECB] disc=" + String(gCbDiscovered) + " res=" + String(gCbResult));
      Serial.println("[DRAW] rows=" + String(gDrawRows) + " empty=" + String(gDrawEmpty) +
                     " first='" + gDrawFirst + "' y=" + String(gDrawYMin) + ".." + String(gDrawYMax) +
                     " startY=" + String(gDrawStartY) + " maxRows=" + String(gDrawMaxRows) +
                     " get=" + String(gBuildGet) + " exp=" + String(gBuildExp) +
                     " al=" + String(gAlarmActive ? 1 : 0) + " md=" + String((int)gMode) +
                     " part=" + String(gPartRows) + " top=" + gTopSig +
                     " drops=" + String(gSnapDrops) + " swapfail=" + String(gSwapFails) +
                     " build=" + String(gBuildTicks));
      gPartRows = 0;
      gDrawRows = 0; gDrawEmpty = 0; gDrawFirst = "";
      gDrawYMin = -1; gDrawYMax = 0;
      maxGapMs = 0;
      gFullRedraws = 0;
    }
    lastDisplayUpdate = now;
  }
  
  delay(50);  // Kurze Verzögerung
}

