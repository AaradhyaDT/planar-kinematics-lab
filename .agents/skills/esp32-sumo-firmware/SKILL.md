---
name: esp32-sumo-firmware
description: Safe firmware, pinout, sensor interfacing, and radio-compliance rules for our ESP32-S3 (N16R8) autonomous sumo robot. Use whenever editing firmware/, wiring, or sensor/motor drivers.
---

# ESP32-S3 (N16R8) Sumo Firmware Rules

## 1. Forbidden & Reserved GPIOs (N16R8 Octal PSRAM)
- **DO NOT USE** `GPIO 33–37` (internal octal PSRAM/Flash lines on N16R8; `26–32` flash).
- **Avoid for motor/sensor outputs:** Strapping pins `0, 3, 45, 46`, USB `19, 20`, UART0 `43, 44`, RGB LED `38/48` (check DevKitC-1 silkscreen revision `v1.0 = 48`, `v1.1 = 38`).
- **Keep all 6× TCRT5000 analog `AO` lines on ADC1 (`GPIO 1–10`)** — never ADC2.
- Canonical pinout lives in `docs/elec-bom-audit.md`.

## 2. Electrical Interface Safety
- **TCRT5000 at `3.3 V`:** Power breakouts from `3.3 V` (prevents `5 V` damaging ESP32 GPIOs). Verify black-vs-white ADC contrast under spotlights; lower IR LED series resistor (`100–150 Ω`) if dim.
- **BTS7960 3.3 V Logic Buffer:** Onboard `74HC244` is marginal for `3.3 V` HIGH at `5 V` supply. Buffer `RPWM/LPWM/R_EN/L_EN` through a **`74HCT244`** (or 4-ch TTL shifter).
- **Active Braking:** On white-line triggers, drive `R_EN=HIGH, L_EN=HIGH, RPWM=0, LPWM=0` (short-brake). Never coast on edge hits.
- **PWM Rate & Ramp:** Use `20 kHz` LEDC PWM. Asymmetric slew ramp: accelerate max `+12% / 5 ms` (prevents wheelspin), brake/reverse instant (`0` ramp).
- **Watchdog:** Feed `esp_task_wdt` (`500 ms`) from the `200 Hz` Core 1 FSM task.

## 3. Sensor & I2C Rules
- **5× VL53L0X (`0x29` conflict):** Pull all 5 `XSHUT` pins LOW `10 ms` at boot, then release one-by-one and call `setAddress(0x30 + i)`. Recess sensors `20–25 mm` inside matte black baffles (clears ST `30 mm` min range saturation).
- **Range Gating:** `R_max = 120 cm` normally (`85 cm` for `600 ms` after edge escape) so edge spectators never trigger charges. Map min-range saturation after close target to `0 mm` (contact), never "no target".
- **PCF8574 Clock Limit:** Standard `PCF8574` is rated **`100 kHz` max**. Run shared I2C (`GPIO 9/10`) at `100 kHz` (~`10 ms` for 5× ToF, still fits `20 ms` cycle) OR replace with `MCP23008`/`TCA9534` (`400 kHz`).
- **Runtime I2C Hang Recovery:** Toggle SCL 9 clocks + `XSHUT` re-init on NACK/`> 80 ms` timeout without stalling Core 1 `EDGE_ESCAPE`.

## 4. Zero-Wireless Rule Compliance (Sec 5.3.4)
- Set `CONFIG_BT_ENABLED=n` in `sdkconfig.defaults`.
- **Never** `#include` `WiFi.h`, `esp_wifi.h`, `esp_now.h`, `BLEDevice.h`, or call `esp_wifi_stop()` (calling it links the Wi-Fi driver!).
- Verify build output before committing firmware:
  ```bash
  nm firmware.elf | grep -E "esp_wifi|esp_bt|ble_"
  ```
  Must return **empty**. Save that proof for the Sec 13 Tech Doc.
