# Wiring

Two boxes connected by one 10-conductor ribbon under the door gasket (hinge side):

- **Relay box, inside the cabinet** (in or near the old control housing): 5 V supply, both relays, current sensor, and the stock harness connectors. All 120 V stays here.
- **Door box, outside**: ESP32, display, and a few resistors. Only 5 V and signals.

> ⚠ The relay box carries mains. Unplug the freezer before working on it, keep every 120 V terminal inside a closed box, use 16–18 AWG wire for mains runs, and strain-relieve the cables.

## Ribbon map (10 conductors)

| # | Signal | Relay box end | Door box end |
|---|--------|---------------|--------------|
| 1 | +5 V | HLK-5M05 +Vo | ESP32 **VIN** |
| 2 | +5 V | HLK-5M05 +Vo | ESP32 **VIN** |
| 3 | GND | HLK-5M05 −Vo | ESP32 **GND** |
| 4 | GND | HLK-5M05 −Vo | ESP32 **GND** |
| 5 | Heater relay | Heater relay **IN** | GPIO **26** |
| 6 | Compressor relay | Comp relay **IN** | GPIO **27** |
| 7 | Cabinet thermistor | CN2 pin 2 | GPIO **34** (+ divider) |
| 8 | Evap thermistor | CN2 pin 4 | GPIO **35** (+ divider) |
| 9 | Current sensor | ACS712 **OUT** | GPIO **32** (+ divider) |
| 10 | Backup sensor (optional) | DS18B20 data | GPIO **25** (+ pull-up) |

5 V and GND are doubled up to cut voltage drop. A 14-conductor ribbon gives you spares if you want them.

## Relay box (inside the cabinet)

**Stock harness, CN1 (spade terminals)**: you only need four of the six wires:

| Wire | What it is | Connect to |
|------|-----------|------------|
| **BK** (CN1-4) | 120 V line in | ACS712 **IP+** |
| **WH** (CN1-1) | Neutral | Neutral bus: HLK-5M05 **AC** (other pin), nothing else needed |
| **RD** (CN1-3) | Compressor + evap fan + condenser fan | Comp relay **NO** |
| **PK** (CN1-5) | Defrost heater (through its thermal fuse) | Heater relay **NO** |
| YL/BK (CN1-6) | Light switch sense | Not used. Cap/insulate it |

Then:
- ACS712 **IP−** → line bus: comp relay **COM**, heater relay **COM**, HLK-5M05 **AC** (one pin).
- So everything the controller switches is measured, and the door light (wired separately in the cabinet) isn't, which keeps the current readings clean.
- Optional but recommended: a 10 A fuse between BK and the ACS712.

**Low-voltage side**:
- HLK-5M05 +Vo / −Vo → relay modules **DC+ / DC−**, ACS712 **VCC / GND**, DS18B20 **VDD / GND**, and ribbon 1–4.
- Relay modules: jumper on **H** (high-level trigger). Leave the DC+/JD+ and DC−/JD− jumpers on.
- **CN2 (thermistors)**, 4-pin: pins 1 and 3 → GND; pin 2 (cabinet) → ribbon 7; pin 4 (evap) → ribbon 8. Thermistors have no polarity.
- DS18B20 (optional): VDD 5 V, GND, data → ribbon 10. Mount it near the stock cabinet sensor.

## Door box (ESP32 + display)

| Part | Connection |
|------|-----------|
| Cabinet thermistor divider | **22 kΩ** from 3V3 to GPIO 34, plus 0.1 µF from GPIO 34 to GND |
| Evap thermistor divider | **22 kΩ** from 3V3 to GPIO 35, plus 0.1 µF from GPIO 35 to GND |
| Current sensor divider | ribbon 9 → **10 kΩ** → GPIO 32; GPIO 32 → **20 kΩ** → GND |
| DS18B20 pull-up | **4.7 kΩ** from 3V3 to GPIO 25 |
| TFT VCC / GND | 3V3 / GND |
| TFT SCL / SDA | GPIO **18** / GPIO **23** (it's SPI despite the labels) |
| TFT RES / DC / CS / BLK | GPIO **4** / **17** / **5** / **21** |
| Push button (optional) | GPIO **13** to GND. Tap: details on screen for 10 s. Hold 5 s: opens the setup WiFi, or leaves safe mode. The board's BOOT button does the same |
| 49E hall sensor (door, optional) | Pin 1 → **3V3**, pin 2 → GND, pin 3 (out) → GPIO **33**, plus 0.1 µF from GPIO 33 to GND |
| 5 V rail monitor (optional) | 5 V → **10 kΩ** → GPIO **36**; GPIO 36 → **10 kΩ** → GND. On the DevKit GPIO 36 is labelled **VP** (or SVP), next to EN |

**Divider resistor**: 22 kΩ centers the readings on freezer temperatures. 10 kΩ works too, just set *Settings → Advanced → Thermistor divider resistor* to 10000.

**Other resistor values**: every divider's resistors are settings (*Settings → Advanced*): thermistor divider, current sensor top/bottom, 5 V monitor top/bottom. Use whatever you have close to the values above and enter what you actually fitted. For the current sensor, keep the bottom resistor at least about twice the top one so the pin stays under 3.3 V even if the sensor output maxes out.

**Door sensor**: run the 49E from 3V3, not 5 V (at 5 V its output can swing past what the ESP32 pin tolerates). Mount it on the door edge near the door box, with a small magnet on the cabinet frame so it sits within about 10 mm when the door is closed. Either magnet pole works. Mount it on the **handle side** (near the hinge a door that's open 5 mm at the handle moves about 1 mm). Then in *Settings → Sensors installed*, tick *Door sensor*, save, and tap the two calibration buttons: door closed, then door held *barely ajar* (the smallest gap you want caught). It trips halfway between them. Keep the closed reading off the rails, around 2.5–2.9 V (or 0.4–0.8 V with the magnet flipped): too close and the 49E saturates and stops seeing small gaps. The app warns you if it's saturated. The live reading is shown under the buttons.

**5 V monitor**: two equal resistors halve the rail so GPIO 36 sees about 2.5 V. Take the 5 V from the door box end of the ribbon, so it also catches voltage drop along the ribbon. Tick *5 V rail monitor* in settings. It alerts below 4.6 V by default, and the reading goes into the crash black box.

**Never** put 5 V on the 3V3 pin or on any GPIO.

**USB and the 5 V supply together**: the ESP32 DevKit's VIN is fed from both the ribbon (HLK-5M05) and USB. Most DevKits have a diode between USB 5 V and VIN, so plugging USB in while the HLK is powered is fine; check yours has one (a small diode near the USB socket / VIN) before doing it. With the freezer unplugged, USB alone powers everything on the low-voltage side, relays included.

## Mating connectors (to keep the stock board as a plug-in backup)

- CN1 harness side uses female spade terminals. Use matching **male** quick-connect tabs on your relay box (check the size: likely 0.187" or 0.250").
- CN2 is a small 4-pin plug. Match it, or make a short pigtail.
- Swapping back = unplug two connectors from your box, plug them into the stock board.
