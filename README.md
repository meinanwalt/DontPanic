# 🛡️ DontPanic

> **"DontPanic — otherwise I call you."**

![DontPanik Live-Liste](assets/dontpanik_liste.jpg)

*Live-Liste in Farbe: die Apfelwelt **lila**, offene WLANs beruhigend **grün**, Tracker **türkis** — und alles Unbekannte ehrlich in grau. Alarm-Header orange/rot, Hintergrund immer schwarz.*

![Die drei Bildschirme: Suche, DontPanic, Alarm](assets/dontpanik_drei_screens.jpg)

*Die drei Bildschirme: **Searchin** (der Satz erklärt das Gerät), **Don't Panic..** (Betrieb mit Personen-Zahlen 4/18) und der **Alarm** (orange: Apple FindMy auf 5,0m — MAC ohne Doppelpunkte, Distanz rechts).*

A standalone ESP32-based situational awareness device that detects nearby Bluetooth, WiFi, drone, and surveillance signals — and tells you about them on a crisp color display before you even notice.

Built for hikers, runners, and anyone who wants to know *what's around them* — without pulling out their phone.

**"Gotta catch 'em all"** — Tracker, Polizei, Militär, Drohnen, IMSI Catcher.

---

## 🎨 Design-Prinzip: Orange auf Schwarz

> **Orange ist keine Farbe — Orange ist die STIMME des Geräts.**

Drei Zustände, eine Farbe, null Ablenkung:

| Zustand | Hintergrund | Text | Bedeutung |
|---------|-------------|------|-----------|
| **Searchin** | Schwarz | Weiss | Ruhe — nichts kann passieren |
| **DontPanik** | Schwarz | Weiss + **Orange** (klein) | "Alles gut" — flüstert |
| **Alarm** | **Orange** (flächig) | **Schwarz** (gross, pro Wort eine Zeile) | "Achtung" — schreit |

**Regeln:**
- Orange auf Schwarz — alles andere ist Rauschen auf dem Display
- Alarm-Header: Gerätename **jedes Wort auf eigene Zeile**, Textsize 2, **linksbündig** — lesbar aus 1–2 m
- MAC-Adresse klein, Distanz gross darunter — alles linksbündig
- DontPanic-Modus-Text: "Don't" / "Panic" — je eigene Zeile, linksbündig, TextSize 3
- Farbe = Information, nicht Dekoration. Entweder spricht sie (Orange) oder sie schweigt (Schwarz)

---

## 🔊 Piezo-Piepser (optional)

> Aus der Schublade: ein Piezo gibt akustische Rückmeldung — kurze Töne, nie Dauerton.

**Verdrahtung:** Piezo `+` → **GPIO 25**, Piezo `−` → **GND**. (GPIO 25 ist frei und sicher, kein Strapping-Pin.)
**Lage am Board (Peters Board, USB-C unten, linke Reihe):** 2. Pin von unten = `GND`, 8. Pin von unten = `GPIO 25`. (Board-Varianten weichen ab — im Zweifel aufs Silkscreen schauen.)

**Verhalten:**
- 🔴 **Rot-Alarm** (Stingray/Hytera/APX/…): **3 kurze Piepser** (880 Hz, 90 ms)
- 🟠 **Orangener Alarm** (DJI/Radar/normal): **1 Piepser**
- Danach **Stille** — kein Dauerton, keine endlosen Serien

**Design-Regel (Jogging):** Das Gerät muss beim Laufen im Dunkeln funktionieren und nicht nerven. Deshalb piept es nur beim *Start* eines neuen Alarms — genau wie der rote Screen, nur für die Ohren.

Passive Piezos werden über `tone()` angesteuert (hörbarer Ton), aktive Brummer ignorieren die Frequenz und brummen trotzdem — beides funktioniert. Die Ansteuerung ist nicht blockierend (`piezoUpdate()` im `loop()`), der Scan läuft also ungestört weiter.

---

## 🛸 Design-DNA: LCARS meets the Guide

> *"Don't Panic"* — laut Douglas Adams die zwei beruhigendsten Wörter der Galaxis, gedruckt auf dem Cover des *Per Anhalter durch die Galaxis*. Dieses Gerät ist der Guide: schwarzes Cover, beruhigende Worte, und darin Einträge über die Wesen die um einen herum leben.

Das Farbsystem ist aus Logik entstanden — **lila** = die ganze Apfelwelt, **orange** = die Stimme des Geräts, **türkis** = Tracker, **grün** = beruhigend, **rot** = belegte Behördentechnik — und dabei versehentlich zum **LCARS-Konsolenlook** aus *Star Trek: The Next Generation* geraten (Michael Okudas Lavendel-Blöcke auf Schwarz).

Dazu **intuitive brain power**: das Gerät denkt (Geräte-Typen, Person-Indizien, Alarmregeln, automatische Stummschaltung), aber die Oberfläche fragt dich nie zum Denken auf. Ein Blick genügt. Kein Menü, keine App, kein Handbuch — der Bildschirm selbst ist die Anleitung.

---

## ⚠️ Bekannte Limits

**Classic Bluetooth (BR/EDR) wird NICHT erkannt.**
- Der NimBLE-Stack ist BLE-only. Classic BT ist ein anderes Protokoll (79-Kanal-Frequenzsprung) und bräuchte den Bluedroid-Stack — das würde NimBLE opfern.
- Praktischer Gewinn wäre klein: Classic-Geräte senden nur im Pairing-Modus, sonst sind sie stumm. Man sähe vor allem, wenn jemand gerade ein Gerät koppelt.
- **Hardware-Warning:** Der ESP32-S3 hat KEIN Classic-BT-Radio — nur BLE. Wer Classic will, braucht den klassischen ESP32 (WROOM). Nicht vorschnell auf S3 upgraden.

---

## ✨ Features

| Feature | Status |
|---------|--------|
| **BLE Scanning** (NimBLE) | ✅ Adaptive duty cycle (LOW/HIGH) |
| **WiFi Scanning** | ✅ SSID + Signal strength |
| **DJI Remote-ID Detection** | ✅ WiFi promiscuous mode (Channel 6) |
| **Apple AirTag / iBeacon Detection** | ✅ Manufacturer data parsing |
| **Device Identification** | ✅ 8,280-entry OUI database (IEEE, binary search) |
| **BLE GATT Resolution** | ✅ Async FreeRTOS task (non-blocking) |
| **LD1020 Radar/Light Sensor** | ✅ Motion trigger (optional module) |
| **Thermal Throttling** | ✅ Automatic at >55°C (sonnenfest) |
| **ST7789 Color Display** | ✅ Real-time device list |
| **Alarm System** | ✅ Learn/Arm modes with auto-reset |
| **Temperature Monitoring** | ✅ Real-time (Display + Heartbeat) |
| **Heap Integrity Checks** | ✅ Corruption detection |

---

## 🎯 Was wird erkannt?

### 📍 Tracker (BLE Byte-Pattern Erkennung)

| Gerät | Erkennung | Methode |
|-------|-----------|---------|
| **Apple AirTag** | ✅ | Company ID `0x004C` + Type `0x12` + Offline Finding Signatur |
| **Apple FindMy Zubehör** | ✅ | Company ID `0x004C` + Type `0x12/0x13` |
| **Samsung SmartTag** | ✅ | Company ID `0x0075` + Type `0x01` |
| **Samsung SmartTag+** | ✅ | Company ID `0x0075` + Type `0x02` |
| **Tile Tracker** | ✅ | Company ID `0x028D` + Type `0x03` |
| **Chipolo** | ✅ | Company ID `0x0338` |
| **Eufy Tracker** | ✅ | Company ID `0x02A1` |
| **Pebblebee** | ✅ | Company ID `0x02A0` |

### 📡 Polizei / Militär (BLE)

| Gerät | Erkennung | Methode | Anzeige |
|-------|-----------|---------|---------|
| **Motorola APX** | ✅ | Company ID `0x000F`, `0x01D3`, Name | `POL-RADIO?` (orange) |
| **Motorola Solutions** | ✅ | Company ID `0x01D3` | `POL-RADIO?` (orange) |
| **L3Harris** | ✅ | Company ID `0x0427`, Name | `POL-RADIO?` (orange) |
| **IMSI Catcher** | ✅ | Name: StingRay, Hailstorm, Kingfish | `ABHÖRGERÄT!` (orange) |

### 🛸 Drohnen (WiFi / BLE)

| Gerät | Erkennung | Methode | Anzeige |
|-------|-----------|---------|---------|
| **DJI Drohnen** | ✅ | OUI `60:60:1F`, `E0:25:5F` + OcuSync/Lightbridge | `DJI` (orange) |
| **Parrot** | ✅ | OUI `90:03:B7` | `Parrot` |
| **Autel** | ✅ | OUI `A4:DA:32` | `Autel` |
| **Drone Remote ID** | ✅ | Service UUID `0xFFFA` + Manufacturer ID `0x0E` (ASTM F3411) | `DRONE REMOTE ID` |

### 📶 WiFi Erkennung

| Feature | Status |
|---------|--------|
| **WiFi Probe Requests** | ✅ |
| **Offene WLANs** | ✅ (OPEN/WEP Markierung) |
| **MAC OUI Lookup** | ✅ (8,280 Hersteller — IEEE) |

### 🍎 Apple Continuity (Deep BLE Parsing)

| Feature | Erkennung | Methode | Anzeige |
|---------|-----------|---------|---------|
| **AirDrop** | ✅ | Continuity Subtype `0x0C` | `AirDrop` |
| **Handoff** | ✅ | Continuity Subtype `0x07` | `Apple Handoff` |
| **Instant Hotspot** | ✅ | Continuity Subtype `0x0E` | `Instant Hotspot` |
| **Apple Pairing** | ✅ | Continuity Subtype `0x0F` | `Apple Pairing` |
| **Apple Nearby** | ✅ | Continuity Subtype `0x10` | `Apple Nearby` |

### 🌐 Eddystone Beacons (Klartext!)

| Frame Type | Erkennung | Anzeige |
|------------|-----------|---------|
| **URL Frame** | ✅ | `URL: https://...` (Klartext!) |
| **UID Frame** | ✅ | `Eddystone UID` |
| **TLM Frame** | ✅ | `Eddystone TLM` |
| **EID Frame** | ✅ | `Eddystone EID` |

### 📱 Hersteller-Erkennung (8,280 OUIs — IEEE Datenbank)

#### 📱 Smartphones (~793 OUIs)
| Hersteller | OUIs | Anzeige |
|------------|------|---------|
| **Apple** | 322 | `Apple` (violett) |
| **Samsung** | 230+54 | `Samsung` |
| **Huawei** | 200+200+4+1 | `Huawei` |
| **Google** | 104 | `Google` |
| **Xiaomi** | 40 | `Xiaomi` |
| **Sony** | 6 | `Sony` |
| **LG** | 4 | `LG` |
| **OnePlus** | 2 | `OnePlus` |
| **Android** | 1 | `Android` |

#### ⌚ Smartwatches (7 OUIs)
| Hersteller | OUIs | Anzeige |
|------------|------|---------|
| **Garmin** | 3 | `Garmin` |
| **Fitbit** | 3 | `Fitbit` |
| **Fossil Watch** | 1 | `Fossil Watch` |

#### 📍 Tracker (2+ OUIs + Byte-Patterns)
| Hersteller | OUIs | Anzeige |
|------------|------|---------|
| **Tile** | 2 | `Tile` |
| **Apple AirTag** | (Byte-Pattern) | `AirTag` (türkis) |
| **Samsung SmartTag** | (Byte-Pattern) | `Samsung SmartTag+` |

#### 🎧 Audio (8 OUIs)
| Hersteller | OUIs | Anzeige |
|------------|------|---------|
| **Jabra** | 3 | `Jabra` |
| **Bose** | 2 | `Bose` |
| **Sony** | (WH-Series) | `Sony` |

#### 🔊 Smart Home (4 OUIs)
| Hersteller | OUIs | Anzeige |
|------------|------|---------|
| **Amazon Echo** | 3 | `Amazon Echo` |
| **Philips Hue** | 1 | `Philips Hue` |

#### 🛸 Drohnen (5 OUIs)
| Hersteller | OUIs | Anzeige |
|------------|------|---------|
| **DJI** | 2 | `DJI` (orange) |
| **Parrot** | 1 | `Parrot` |
| **Autel** | 1 | `Autel` |

#### 🚗 Fahrzeuge (2 OUIs)
| Hersteller | OUIs | Anzeige |
|------------|------|---------|
| **Tesla** | 2 | `Tesla` |

#### 💻 Computer / Chips (15 OUIs)
| Hersteller | OUIs | Anzeige |
|------------|------|---------|
| **Intel** | 5 | `Intel` |
| **Qualcomm** | 3 | `Qualcomm` |
| **Realtek** | 3 | `Realtek` |
| **Microsoft** | 3 | `Microsoft` |
| **Raspberry Pi** | 1 | `Raspberry Pi` |

---

## 🧠 How It Works

```
┌─────────────────────────────────────────┐
│           DontPanik Display             │
│  ┌─────────────────────────────────┐    │
│  │  DontPanik  v1.4.0             │    │
│  │  Apple (14)                     │    │
│  │  AirTag (7)                     │    │
│  │  Samsung SmartTag+ (2)          │    │
│  │  POL-RADIO?                     │    │
│  │  ABHÖRGERÄT!                    │    │
│  │  DJI Mini 4 Pro                 │    │
│  │  ...                            │    │
│  │  Radar: AUS     Temp 46.1C      │    │
│  └─────────────────────────────────┘    │
└─────────────────────────────────────────┘
```

The device continuously scans for:

- **BLE devices** — phones, watches, headphones, trackers, police radios
- **WiFi networks** — SSIDs, probe requests, open networks
- **Drone signals** — DJI Remote-ID, OcuSync, Lightbridge
- **Surveillance tech** — IMSI Catcher signatures

Each device is identified via:
1. **BLE GAP name** (if advertised)
2. **OUI lookup** (MAC prefix → manufacturer)
3. **Manufacturer data parsing** (Apple iBeacon, Tracker Byte-Patterns)
4. **GATT Device Information Service** (async, for unnamed devices)
5. **Byte-Pattern Signatures** (Tracker, Polizei, Militär)

---

## 🔧 Hardware

| Component | Details |
|-----------|---------|
| **MCU** | ESP32 (any DevKit) |
| **Display** | ST7789 240×320 SPI (or 170×320) |
| **Radar** | LD1020 (optional, GPIO 13) |
| **Battery** | LiPo (any capacity) |
| **Flash Speed** | 115200 baud |
| **Partition** | "No OTA" (2MB app) |

**Total cost: ~14€** (ESP32 + display)

---

## 🌡️ Thermal Protection

Aggressive radio scanning + battery = overheating. DontPanik has built-in thermal management:

| Temperature | Action |
|-------------|--------|
| **< 45°C** | Normal operation |
| **> 50°C** | BLE forced to LOW mode, WiFi/DJI scanning paused |
| **> 60°C** | Emergency mode (critical warning in log) |
| **< 45°C** | Automatic resume |

The ESP32 internal temperature sensor is checked every 5 seconds.

---

## 📊 Display-Features

- **Echtzeit-Scanning** mit Geräte-Liste
- **Farbcodierung:**
  - 🟣 **Violett** = Apple
  - 🔵 **Türkis** = AirTag
  - 🟠 **Orange** = DJI / Polizei / IMSI
  - 🔴 **Rot** = Warnung
  - ⚪ **Weiß** = Normal
  - ⚫ **Grau** = MAC-Adressen
- **Temperatur-Anzeige** (unten rechts)
- **Radar-Status** (unten links)
- **Version-Info** (5 Sekunden beim Start)

---

## 🏗️ Architecture

```
┌──────────────────────────────────────┐
│           Main Loop (Core 1)         │
│  ├── Thermal check                   │
│  ├── BLE scan (adaptive duty cycle)  │
│  ├── WiFi scan                       │
│  ├── DJI promiscuous mode            │
│  ├── Tracker Byte-Pattern matching   │
│  ├── Display update                  │
│  └── Cache cleanup                   │
│                                      │
│         ┌──────────────┐             │
│         │ GATT Queue   │             │
│         │ (5 slots)    │             │
│         └──────┬───────┘             │
│                │                     │
│  ┌─────────────▼─────────────┐       │
│  │   GATT Task (Core 0)      │       │
│  │   • Async BLE connect     │       │
│  │   • Device Info Service   │       │
│  │   • Cache update          │       │
│  └───────────────────────────┘       │
└──────────────────────────────────────┘
```

- **BLE scanning** runs on Core 1 (main loop)
- **GATT connections** run on Core 0 (separate FreeRTOS task)
- **No blocking calls** in the main loop — everything is async

---

## 📈 Performance Optimizations

| Optimization | Before | After |
|-------------|--------|-------|
| OUI lookup | O(n) linear — 1,238 comparisons | O(log n) binary — ~11 comparisons |
| GATT connection | Blocks main loop 2s | Async FreeRTOS task (Core 0) |
| BLE duty cycle | 50% (HIGH) always | 20% (LOW) default, adaptive |
| DJI scan interval | Every 5s | Every 10s |
| Cache size | Unbounded | Max 50 entries (LRU eviction) |
| Cache cleanup | No-op (bug!) | Actually erases old entries |

---

## 🚀 Getting Started

1. **Install Arduino IDE** + ESP32 board support
2. **Install libraries:**
   - NimBLE-Arduino
   - Adafruit GFX
   - Adafruit ST7789
3. **Select board:** ESP32 Dev Module
4. **Select partition:** "No OTA (2MB APP)"
5. **Flash speed:** 115200 baud
6. **Upload** `alarm_main.ino`
7. **Power on** and watch the display

---

## 🎯 Use Cases

- 🏃 **Running at night** — know who's nearby before you see them
- 🥾 **Hiking** — spot drones and trackers
- 🛡️ **Privacy** — detect AirTags, SmartTags, Tiles, unwanted BLE tracking
- 🏠 **Home network audit** — see what WiFi/BLE devices are around
- 🎓 **Learning** — understand how BLE/WiFi scanning works
- 🔍 **Surveillance detection** — police radios, IMSI catchers

---

## 🔍 "Gotta catch 'em all" — Die Philosophie

> *"Wir machen Inventur und schauen was Qwendolin uns noch finden kann."*

DontPanik erkennt nicht nur die offensichtlichen Tracker — es sucht nach dem, was sich verstecken will. Mit Hilfe von **Qwendolin** (einem uncensored AI-Modell) analysieren wir kontinuierlich blinde Flecken und erweitern die Erkennung.

**Ziel:** Den digitalen Footprint des anderen erkennen — bevor wir erkannt werden. Das ist ein digitales Grundrecht.

---

## 📈 Roadmap

- [x] AirTag, SmartTag, Tile, Chipolo, Eufy, Pebblebee
- [x] Motorola APX, L3Harris, IMSI Catcher
- [x] DJI Drohnen
- [x] Temperatur-Monitoring
- [ ] ESP32-S3 Upgrade (WiFi 6, schneller)
- [ ] Sub-GHz Erkennung (CC1101)
- [ ] Qwendolin: Kontinuierliche Gap-Analyse
- [ ] Log-Export via SD-Karte

---

## 📝 Version History

| Version | Date | Changes |
|---------|------|---------|
| **v1.4.1** | 2026-12-08 | Deep BLE Parsing: Apple Continuity Subtypes, Eddystone URL, 8,280 IEEE OUIs, Thermal 55°C |
| **v1.4.0** | 2026-12-08 | Gotta catch 'em all: Tracker + Polizei/Militär + IMSI + Remote ID |
| **v1.3.1** | 2026-12-08 | Heap-Integrität, Version-Anzeige, Serial-Monitor Fixes |
| **v1.2.0** | 2026-12-02 | Thermal throttle, FreeRTOS GATT task, binary search, versioning |
| **v1.0.0** | — | Initial release: BLE + WiFi + DJI + Radar + Display |

---

## 🤝 Credits

**Built by Peter & Pille** 🦅

> *"Wer sehen kann was unsichtbar ist hat nicht nur ein Gerät — er hat einen sechsten Sinn."*

---

## 📜 License

MIT — feel free to use, modify, and share.

**DontPanik — otherwise I call you.** 🛡️
