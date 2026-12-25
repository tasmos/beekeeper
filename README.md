# Beekeeper Honey Vending Machine — Firmware Guide

## Hardware (existing machine)
| GPIO | Connected To | Function |
|------|-------------|----------|
| GPIO21 | SDA | LCD 2004 (0x27) + MCP23017 buttons (0x20), shared I²C |
| GPIO22 | SCL | LCD 2004 (0x27) + MCP23017 buttons (0x20), shared I²C |
| GPIO23 | SER/DS | 74HC595 data |
| GPIO18 | SRCLK | 74HC595 clock |
| GPIO5  | RCLK | 74HC595 latch |
| GPIO27 | Digital IN | Coin acceptor pulses |
| GPIO14 | PWM OUT | DS3218 coin servo signal |

The new 12-channel board uses other pins, see the next section.

---

## 12-channel board (vending-machine-12ch-2027)

![Circuit of the 12-channel board](docs/circuit-12ch.svg)

| Plug | Pin 1 | Pin 2 | Pin 3 | Pin 4 |
|------|-------|-------|-------|-------|
| J1 – 12 V power in | GND | +12 V | | |
| SW1–SW12 – switches | LED + | GND | Switch | |
| LOCK1–LOCK12 – locks | Lock − | +12 V | | |
| LIGHT1–LIGHT12 – lights | Light − | Light + | | |
| J8 – Cancel button | LED + | GND | Switch | |
| J4 – coin acceptor | Pulse | GND | +12 V | |
| J5 – coin servo | Signal | +5 V | GND | |
| J6 – LCD | GND | +5 V | SDA | SCL |

- Jumper **JP1** sets the button LEDs to 12 V or 5 V, jumper **JP2** does the same for the lights.
- When a box has honey, its button LED and its light are on. When it is empty, both are off.
- Only one lock opens at a time.
- Set the number of boxes (1–12) in the Tasmota console: `VendingBoxCount 8`

PCB files (160 × 89 mm) in [`pcb/vending-machine-12ch-2027`](pcb/vending-machine-12ch-2027):

| File | Use |
|------|-----|
| `honey12ch-gerber.zip` | Board production (upload to JLCPCB) |
| `honey12ch-bom.csv` | Parts list for assembly |
| `honey12ch-cpl.csv` | Part positions for assembly |
| `12ch-pin-map.json` | Which chip output and input belongs to which box |

Build the firmware for this board (do not use it on the older machine, the pins are different):

```bash
platformio run --environment tasmota32-beekeeper-12ch
```

---

## Building the Firmware

```bash
platformio run --environment tasmota32-beekeeper
```

Output files are in `.pio/build/tasmota32-beekeeper/`:

| File | Use |
|------|-----|
| `firmware.factory.bin` | First time USB flash only |
| `firmware.bin` | OTA upgrades only |

---

## 🔌 First Time Flash (USB)

Use this when flashing a brand new / blank ESP32.

### Option 1 — Tasmota Web Installer (Easiest, no install needed)

1. Open [https://tasmota.github.io/install/](https://tasmota.github.io/install/) in **Chrome or Edge**
2. Connect ESP32 via USB
3. Click **CONNECT** → select your USB port
4. Drag & drop `firmware.factory.bin` onto the dashed area **or** click **"Upload factory.bin"**
5. Wait for flash to complete
6. ESP32 reboots automatically ✅

### Option 2 — ESP Web Flasher (esp.huhn.me)

1. Open [https://esp.huhn.me](https://esp.huhn.me) in **Chrome or Edge**
2. Click **CONNECT** → select your USB port
3. Set offset to `0x0` and select `firmware.factory.bin`
4. Click **Flash** ✅

### Option 3 — esptool (Command Line)

```bash
esptool.py --chip esp32 --port /dev/cu.usbserial-XXXX \
  --baud 460800 write_flash \
  0x0 .pio/build/tasmota32-beekeeper/firmware.factory.bin
```

> Find your port with: `ls /dev/cu.*` (Mac) or `ls /dev/ttyUSB*` (Linux)

### Option 4 — PlatformIO Upload

Add to `platformio_override.ini` under `[env:tasmota32-beekeeper]`:
```ini
upload_port  = /dev/cu.usbserial-XXXX
upload_speed = 460800
```
Then run:
```bash
platformio run --environment tasmota32-beekeeper --target upload
```

---

## 🌐 OTA Upgrades (Wi-Fi, no USB needed)

Use this for all upgrades after first flash.

### Option 1 — Tasmota Web UI (Easiest)

1. Open `http://<ESP32-IP>` in browser
2. Go to **Firmware Upgrade**
3. Select **Upgrade by file upload**
4. Choose `firmware.bin`
5. Click **Start Upgrade** → wait ~30 seconds ✅

### Option 2 — PlatformIO OTA

Add to `platformio_override.ini` under `[env:tasmota32-beekeeper]`:
```ini
upload_protocol = espota
upload_port     = <ESP32-IP>
```
Then run:
```bash
platformio run --environment tasmota32-beekeeper --target upload
```

---

## 📶 First Boot — WiFi Setup

After first flash the ESP32 broadcasts its own WiFi access point:

1. Connect your phone/laptop to WiFi: **`tasmota-XXXXXX`**
2. Open browser → go to **`192.168.4.1`**
3. Enter your home WiFi SSID and password
4. ESP32 reboots and connects to your network
5. Find the ESP32 IP from your router → open in browser
6. Your Honey Vending UI is ready ✅

---

## ⚠️ Important Notes

- `firmware.factory.bin` → **USB first flash only** (contains bootloader + partitions + firmware)
- `firmware.bin` → **OTA upgrades only** (firmware only, no bootloader)
- Web flasher requires **Chrome or Edge** — Firefox and Safari do not support Web Serial API
- The coin input (GPIO27) uses the internal pull-up (`INPUT_PULLUP`)