# ESPHome for VENTS TwinFresh Atmo Wi-Fi

Native **ESPHome** firmware for the internal **`ESP-WROOM-02D`** (ESP8266EX, 2 MB flash) module inside the **VENTS TwinFresh Atmo Wi-Fi** heat-recovery ventilator.

Replaces the stock Espressif NONOS AT `v1.7.4` Wi-Fi firmware (notorious for silent Wi-Fi drops requiring power-cycles) with a rock-solid, **100% local, cloud-free** ESPHome node that speaks directly to the unit's **`STM32F072C8T6`** main controller over UART and exposes **24 native Home Assistant entities** plus encrypted wireless OTA updates.

---

## Why This Exists

Inside the VENTS TwinFresh Atmo (and related Blauberg / VENTS / Siku units), all ventilation logic and the `FD FD` UDP protocol run on the **`STM32F072C8T6`** MCU. The onboard **`ESP-WROOM-02D`** only runs vanilla Espressif **ESP8266 NONOS AT `v1.7.4`** (`SDK 3.0.4`, May 2020) as a Wi-Fi-to-UART AT modem.

Instead of polling UDP port `4000` over an unreliable stock AT stack, this firmware:
1. Emulates the exact AT command handshake the STM32 expects on boot at **`115200` baud**, then switches the UART to **`345600` baud** when the STM32 sends `AT+UART_CUR=345600,8,1,0,0`.
2. Emulates the cloud socket (`AT+CIPSTART=4,"TCP","blauberg-group-cloud.com",1336`) locally so the STM32 watchdog stays happy while keeping the unit **100% cloud-free**.
3. **Auto-learns** your unit's `device_id` and `password` directly from the STM32's 500 ms `FD FD` sync broadcasts — no manual ID or password configuration required.
4. Decodes passive broadcasts and injects synthetic `+IPD` frames over UART to read live telemetry and send control writes (`0x01` read / `0x03` write-return) with strict 16-bit LE checksum validation.

---

## Confirmed Hardware

- **Unit**: VENTS TwinFresh Atmo Wi-Fi (`unit_type 0x1B00`, STM32 firmware `1.4 (2024-08-07)`)
- **Main MCU**: `STM32F072C8T6` (LQFP48)
- **Wi-Fi Module**: `ESP-WROOM-02D` (ESP8266EX, 2 MB flash, 26 MHz crystal)
- **Power Supply**: Isolated `Mean Well IRM-10-12` (12 VDC)

> Other Blauberg / VENTS / Siku units with the same `STM32F072` + `ESP-WROOM-02D` + `FD FD` protocol (e.g., TwinFresh Atmo Mini `0x1A00`, Vento Expert V.2) should work with little or no modification.

---

## Exposed Home Assistant Entities (24)

| Category | Entities |
|---|---|
| **Fan** | `Fan` (On/Off, 3 speeds: Low / Medium / High, presets: `ventilation` / `heat_recovery` / `air_supply`) |
| **Controls** | `Speed` (`standby`, `low`, `medium`, `high`, `manual`), `Airflow` (`ventilation`, `heat_recovery`, `air_supply`), `Manual Speed` (`1–100%`) |
| **Sensors** | `Humidity` (`%`), `Fan 1 RPM`, `Operating Hours` (`h`), `Filter Time Left`, `Alarm`, `STM32 Firmware`, `WiFi Signal` (`dBm`) |
| **Binary Sensors** | `Boost`, `Filter Replacement`, `Relay Status`, `Alarm Active` |
| **Config Switches** | `Humidity Sensor`, `Relay Sensor`, `Analog V Sensor` |
| **Config Thresholds** | `Humidity Threshold` (`40–80%`), `Boost Duration` (`0–60 min`), `Analog V Threshold` (`5–100%`) |
| **Buttons** | `Reset Filter Timer`, `Reset Alarms`, `Restart ESP` |

---

## Quick Start

### 1. Prepare ESPHome Configuration

Copy `twinfresh-atmo.yaml`, `twinfresh_atmo_uart.h`, and `secrets.yaml.example` (renamed to `secrets.yaml`) into your ESPHome config directory, fill in your secrets, and compile a factory binary:

```bash
esphome compile twinfresh-atmo.yaml
```

The factory binary is generated at `.esphome/build/twinfresh-atmo/.pioenvs/twinfresh-atmo/firmware.factory.bin`.

### 2. Hardware Flashing Guide

> **⚠️ MAINS VOLTAGE WARNING**
> The PCB is powered from 230 V AC mains via the onboard Mean Well IRM-10-12 supply. Keep the unit powered off while soldering/probing, or isolate the mains terminals carefully. Use a **3.3 V** USB-to-UART adapter only (never 5 V).

#### Pinout & Entering Flash Mode

The `ESP-WROOM-02D` UART lines connect to the `STM32F072` through `100 Ω` series resistors (`R35`/`R36`), so a standard 3.3 V USB-to-UART adapter can communicate with the ESP bootloader **without** holding the STM32 in reset. (In fact, holding `STM32 NRST` to `GND` can interrupt flashing on this board—leave `NRST` untouched.)

| Chip | Pin / Pad | Connection | Notes |
|---|---|---|---|
| **ESP-WROOM-02D** | `TXD` (Pin 12) | Adapter `RX` | Yellow wire in wiring photo |
| **ESP-WROOM-02D** | `RXD` (Pin 11) | Adapter `TX` | Orange wire in wiring photo |
| **ESP-WROOM-02D** | `GND` (Pins 9, 13, 18) | Adapter `GND` | Blue wire in wiring photo |
| **ESP-WROOM-02D** | `IO0` (Pin 8) | `GND` during reset | Enters ESP8266 ROM bootloader |
| **ESP-WROOM-02D** | `EN` (Pin 2) | Brief tap to `GND` | Resets ESP into flash mode while `IO0` is low |

![ESP-WROOM-02D Pinout](images/esp-wroom-02d-pinout.jpg)

> **Tip:** While the unit is powered, the STM32 periodically retries `AT` commands at `115200` baud and resets the ESP if it gets no reply. If `esptool` fails to sync on the first try, hold `IO0` to `GND`, tap `EN` to `GND`, release `EN` (keep `IO0` low until `esptool` connects), and start `esptool` immediately.

<details>
<summary>PCB Overview, USB-UART Wiring &amp; STM32 Close-up Photos</summary>

**Full PCB Overview** (`Mean Well IRM-10-12`, `ESP-WROOM-02D`, `STM32F072C8T6`):
![Full PCB Overview](images/pcb-overview.jpg)

**USB-to-TTL Adapter Wired to `RXD` / `TXD` / `GND`**:
![USB-UART Wiring](images/uart-wiring.jpg)

**Main MCU (`STM32F072C8T6`)**:
![STM32F072C8T6](images/stm32f072c8t6.jpg)

</details>

#### Back Up Stock Firmware First (Recommended)

With the `ESP-WROOM-02D` booted into flash mode (`IO0` → `GND`, tap `EN` → `GND`):

```bash
# Back up the bootloader + user1 firmware (512 KB covers the full ~408 KB stock image)
esptool --chip esp8266 --port COM4 --baud 115200 read-flash 0x000000 0x080000 twinfresh_stock_backup.bin
```

#### Flash ESPHome

```bash
esptool --chip esp8266 --port COM4 --baud 230400 write-flash 0x000000 firmware.factory.bin
```

Release `IO0`, power-cycle the unit, and it will join your Wi-Fi network, lock onto the STM32 at `345600` baud, and appear in Home Assistant via the native ESPHome API.

#### Future Updates (Wireless OTA)

Once ESPHome is running, you never need to open the unit again:

```bash
esphome run twinfresh-atmo.yaml --device <unit-ip>
```

Encrypted OTA v2 updates complete in ~7 seconds.

---

## Protocol Notes

- **Boot timing**: `on_boot:` runs at `priority: 700` (immediately after UART setup) so the ESP answers the STM32's initial `115200`-baud `ATE0` / `AT+CWMODE_CUR=1` / `AT+CWJAP_CUR` burst before the STM32's reset watchdog fires.
- **Baud switch**: On `AT+UART_CUR=345600,8,1,0,0`, the ESP replies `OK` and switches UART0 to `345600` baud.
- **Broadcast vs. direct reads**: The STM32's 500 ms `func 0x02` Master/Slave sync broadcast can report `0x0001 = 0` even while the unit is running, so power state (`0x0001`) is read exclusively from direct `func 0x06` responses.
- **Protocol reference**: Parameter IDs and TLV decoding are based on the Blauberg/VENTS `pyEcoventV2` / [Twinfresh-atmo](https://github.com/JernejHren/Twinfresh-atmo) protocol.

---

## License

[MIT](LICENSE)
