# Firmware — ESP32-S3 (N16R8)

Target PlatformIO / ESP-IDF autonomous sumo firmware (`200 Hz` Core 1 FSM, `1 kHz` TCRT5000 ADC1, `50 Hz` VL53L0X `XSHUT` + `PCF8574`).
- Read `.agents/skills/esp32-sumo-firmware/SKILL.md` and `docs/elec-bom-audit.md` before writing code.
- **Compliance gate:** `CONFIG_BT_ENABLED=n`, zero Wi-Fi/BLE headers, and `nm firmware.elf | grep -E "esp_wifi|esp_bt|ble_"` must return empty.
