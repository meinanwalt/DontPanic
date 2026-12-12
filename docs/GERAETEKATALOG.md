# Gerätekatalog — BLE-Identifikation (Quellen-basiert, 2026-12-11)

Quellen: netspooky/acble.lua (Wireshark-Dissector), furiousMAC/continuity,
hexway/apple_bleee, Bluetooth SIG Assigned Numbers. NICHT aus Gedächtnis —
Qwendolin scheiterte zweimal an diesen Tabellen.

## Apple Continuity Subtypen (Manufacturer 0x004C, TLV: Typ|Len|Wert)

| Typ  | Bedeutung              | Bemerkung |
|------|------------------------|-----------|
| 0x02 | iBeacon                | UUID/Major/Minor |
| 0x03 | AirPrint               | |
| 0x05 | AirDrop                | |
| 0x06 | HomeKit                | |
| 0x07 | Proximity Pairing      | AirPods/Beats — GOLDBERG: siehe unten |
| 0x08 | Hey Siri               | |
| 0x09 | AirPlay Target         | |
| 0x0A | AirPlay Source         | |
| 0x0B | MagicSwitch            | Apple Pencil |
| 0x0C | Handoff                | Clipboard-Status + Seq + Auth + verschlüsselt |
| 0x0D | Tethering Target       | WiFi Settings |
| 0x0E | Tethering Source       | Instant Hotspot |
| 0x0F | Nearby Action          | Action-Typ + Geräteklasse! |
| 0x10 | Nearby Info            | AKTIVITÄTS-STATE! siehe unten |
| 0x12 | Find My                | Offline Finding |

## 0x10 Nearby Info — was der Mensch GERADE TUT (Passiv!)
Action Code (unteres Nibble von Byte 0):
- 0x00 Aktivität unbekannt
- 0x01 Aktivitäts-Reporting aus
- 0x03 User ruhig (idle)
- 0x05 Audio läuft, Bildschirm aus
- 0x07 Bildschirm AN (aktiver User)
- 0x09 Bildschirm an + Video
- 0x0A Uhr am Handgelenk, entriegelt
- 0x0B frische User-Interaktion
- 0x0D USER FAHRT AUTO
- 0x0E Telefonat / FaceTime

Status Flags (oberes Nibble Byte 0 / Byte 1): primäres iCloud-Gerät (0x01),
AirDrop-Empfang an (0x04), WiFi an (0x04 in Byte1), AirPods verbunden+Screen
an (0x01 Byte1), Watch gesperrt (0x20), Auto Unlock (0x40/0x80).

## 0x07 Proximity Pairing — AirPods/Beats im Klartext
Offset (ab Payload-Start): +2 Modell (uint16 LE), +5 Status, +6/+7 Akku
(Nibbles!), +8 Deckel-Status, +9 Farbe.
Modelle: 0x2002 AirPods, 0x2003 Powerbeats 3, 0x2005 BeatsX, 0x2006 Solo 3,
0x2007/0x2009 Studio 3, 0x200A AirPods Max, 0x200B Powerbeats Pro,
0x200C Solo Pro, 0x200D Powerbeats 4, 0x200E AirPods Pro, 0x200F AirPods 2,
0x2010 Beats Flex, 0x2011 Studio Buds, 0x2012 Fit Pro, 0x2013 AirPods 3,
0x2014 AirPods Pro 2.
Status: 0x01 beide aus Case (nicht im Ohr), 0x0B beide im Ohr, 0x21 beide
raus, Audio pausiert, 0x71/0x73/0x75 Case-States...
Farben: 0x00 Weiss ... 0x05 Grau, 0x07 Gold, 0x09 Space Gray...
Akku: Byte+6/Byte+7 als Nibbles (L/R/Case je nach Status).

## 0x0F Nearby Action — Geräteklasse + Handlung
Device Class (Byte): 0x2=iPhone, 0x4=iPod, 0x6=iPad, 0x8=HomePod,
0xA=Mac, 0xC=AppleTV, 0xE=Watch.
Action-Typen: 0x01 Apple TV Setup, 0x05 Watch Setup, 0x08 WiFi-Passwort-
Teilung, 0x09 iOS Setup, 0x0C Apple Pay!, 0x0F Anruf angenommen,
0x10 Anruf beendet, 0x13 Remote Auto Fill, 0x15 Remote Management.

## Service-UUIDs -> Geraeteklasse (Bluetooth SIG)
- 0x1800/0x1801 Generic Access/Attribute (fast jedes Gerät)
- 0x1802/0x1803 Immediate Alert / Link Loss -> Tracker (Tile-Style!)
- 0x1805 Current Time -> Uhr/Smartwatch
- 0x1808 Glucose, 0x1809 Health Thermometer, 0x1810 Blood Pressure ->
  Medizin-/Health-Sensor
- 0x180D Heart Rate -> Pulsuhr/Brustgurt/Sportuhr
- 0x180E Phone Alert Status -> Smartphone-Zubehör
- 0x180F Battery -> batteriebetriebenes Kleingerät (Wearable/Sensor/Tracker)
- 0x1811 Alert Notification -> Smartwatch/Benachrichtigungs-Gerät
- 0x1812 HID -> TASTATUR/MAUS/Joystick/Gamepad
- 0x1814 Running Speed and Cadence -> Laufsensor
- 0x1815 Automation IO -> Sensor/Aktor (Smart Home)
- 0x1816 Weight Scale -> Smarte Waage
- 0x183B Binary Sensor -> binärer Sensor (Tür/Fenster/Bewegung)
- 0x1843/0x184E/0x1851 Audio Input Control / Audio Stream Control /
  Basic Audio Announcement -> LE-Audio-Kopfhörer/Lautsprecher
- 0x1854 Hearing Access -> Hörgerät
- Service Data (AD Type 0x16): 0xFEAA Eddystone (Beacon),
  0xFCD2 BTHome (Smart Home), 0xFD6F Exposure Notification

## Klassen-Merkmale im Paket (Kurzregeln)
- Kopfhörer: Proximity Pairing 0x07 (Apple) oder 0x184E/0x1843 (LE Audio)
  oder Name mit Jabra/Bose/Sony/Anker
- Smartwatch: 0x1805 + 0x180D + 0x1811, oder Nearby Info 0x10 mit 0x0A
- Tracker: 0x1802/0x1803 (Tile), AirTag=OfflineFinding 0x12, SmartTag/Chipolo
  an Namensmustern
- Tastatur/Maus: 0x1812 HID
- Auto-Key: oft nur Name+OUI (Tesla 0x0153), Keyless-Fobs kein BLE-Standard
- Smart Home: 0x1815 Automation IO, 0xFCD2 BTHome, HomeKit 0x06
- Medizin: 0x1808/0x1809/0x1810

## Aufgeloeste Company-IDs aus eigener Feldarbeit (Karlsruhe, 2026-12-11)
- 0x00C4 = LG Electronics (DS80QY(185) = Soundbar/TV der Nachbarn)
- 0x0969 = Woan Technology (Shenzhen) — Smart-Home; sendet EIGENE MAC im
  Manufacturer-Data + Service-UUID 0xFD3D -> Erkennung trotz RandomMAC!
- 0x06D0 = Etekcity Corporation (CAF-DC111S Bremslicht, Core200s Speaker;
  gleicher Modul-Lieferant)

## Umsetzungsideen für DontPanik
1. Nearby-Info-Aktivität in Log/Display: "iPhone (fährt Auto)" — der
   digitale Footprint im Klartext. RSSI-Verlauf + Aktivität = Person sieht
   gerade aufs Display, etc.
2. AirPods-Status: "AirPods Pro 2 — beide im Ohr, Akku 84%" = Person ist
   DA und hört zu.
3. HID erkennen: "Tastatur in der Nähe" = jemand arbeitet.
4. Nearby Action 0x0C (Apple Pay) = Person bezahlt gerade (Nähe!).

## Nachtrag 12.12.26 (Sniffy-Auswertung, 2.564 Datensätze)

| CID | Hersteller | Gerät | Quelle |
|---|---|---|---|
| 0x8802 | Govee | LED-Lampe/-Strip (H6076) | Balkon-Dump |
| 0x0310 | (bekannt) | "LE-Revolve Johanna" = Bose SoundLink Revolve, nach Besitzerin benannt | Balkon-Dump |

- **BeamO 3E**: vermutlich Withings BeamO (Gesundheits-4-in-1) — unsicher, beobachten.
- **111582_9C139E3C0658**: IoT mit Seriennummer im Namen — ungeklärt.
- Namen sind Menschen-Spuren: private Lautsprechernamen zeigen Besitzer.
