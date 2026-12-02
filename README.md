# 🛡️ DontPanik

> **"DontPanik — otherwise I call you."**

![DontPanik Display](assets/dontpanik_display.jpg)

A standalone ESP32-based situational awareness device that detects nearby Bluetooth, WiFi, and drone signals — and tells you about them on a crisp color display before you even notice.

Built for hikers, runners, and anyone who wants to know *what's around them* — without pulling out their phone.

---

## ✨ Features

| Feature | Status |
|---------|--------|
| **BLE Scanning** (NimBLE) | ✅ Adaptive duty cycle (LOW/HIGH) |
| **WiFi Scanning** | ✅ SSID + Signal strength |
| **DJI Remote-ID Detection** | ✅ WiFi promiscuous mode (Channel 6) |
| **Apple AirTag / iBeacon Detection** | ✅ Manufacturer data parsing |
| **Device Identification** | ✅ 1,238-entry OUI database (binary search) |
| **BLE GATT Resolution** | ✅ Async FreeRTOS task (non-blocking) |
| **LD1020 Radar/Light Sensor** | ✅ Motion trigger (optional module) |
| **Thermal Throttling** | ✅ Automatic at >50°C |
| **ST7789 Color Display** | ✅ Real-time device list |
| **Alarm System** | ✅ Learn/Arm modes with auto-reset |

---

## 🧠 How It Works

```
┌─────────────────────────────────────────┐
│           DontPanik Display             │
│  ┌─────────────────────────────────┐    │
│  │  DontPanik  v1.2.0             │    │
│  │  Apple (14)                     │    │
│  │  AirTag (7)                     │    │
│  │  Microsoft 18:F3:47:29:56:AF   │    │
│  │  Vodafone Hotspot               │    │
│  │  Samsung F4:DD:06:16:3B:41     │    │
│  │  ...                            │    │
│  │  Radar: AUS                     │    │
│  └─────────────────────────────────┘    │
└─────────────────────────────────────────┘
```

The device continuously scans for:

- **BLE devices** — phones, watches, headphones, trackers
- **WiFi networks** — hotspots, printers, smart home devices
- **DJI drones** — Remote-ID broadcast detection
- **Apple AirTags** — unwanted tracking detection
- **Radar motion** — LD1020 module (optional)

Each device is identified via:
1. **BLE GAP name** (if advertised)
2. **OUI lookup** (MAC prefix → manufacturer)
3. **Manufacturer data parsing** (Apple iBeacon, etc.)
4. **GATT Device Information Service** (async, for unnamed devices)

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

## 🏗️ Architecture

```
┌──────────────────────────────────────┐
│           Main Loop (Core 1)         │
│  ├── Thermal check                   │
│  ├── BLE scan (adaptive duty cycle)  │
│  ├── WiFi scan                       │
│  ├── DJI promiscuous mode            │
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

## 📊 Performance Optimizations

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
- 🛡️ **Privacy** — detect AirTags and unwanted BLE tracking
- 🏠 **Home network audit** — see what WiFi/BLE devices are around
- 🎓 **Learning** — understand how BLE/WiFi scanning works

---

## 📝 Version History

| Version | Date | Changes |
|---------|------|---------|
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
