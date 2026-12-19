# Efergy CT Clamp Capture (ESP32 + CC1101 for ESPHome)

[🇪🇸 Leer en español](README.es.md)

Local replacement for legacy **Efergy Engage / E2** energy monitors after the shutdown of Efergy's cloud servers, using an **ESP32** and a **CC1101 433 MHz** RF transceiver integrated directly into **Home Assistant** via **ESPHome**.

---

## Why this decoder is reliable
The custom external component `efergy_cc1101` (`esphome/components/efergy_cc1101/`) is tuned to minimize dropped frames in noisy 433 MHz environments:
- **Multi-path frame recovery:** combines `decode_sync_windows_`, `decode_sliding_windows_` (for imperfect sync/preambles), automatic bit-inversion detection, and `decode_elite_` with internal checksum verification (`elite_check_ok_`).
- **Transmitter lock (`preferred_tx_id`):** locks onto your specific transmitter ID (e.g. `0x2869`, or auto-locks if left unset) and rejects random 433 MHz RF noise.
- **Exact Elite/H2 scaling:** uses `(1 << (b[6] >> 1))` exponent scaling for accurate current and power calculation.
- **2-second burst debounce:** publishes the first valid frame of each 10 s transmission burst cleanly without duplicates.

---

## Hardware & Wiring (ESP32 ↔ CC1101)

> [!WARNING]
> **Electrical Safety:** Always turn off the main breaker before opening your electrical panel or installing/adjusting the CT clamp. Never work on live mains wiring unless qualified. You perform all hardware installation at your own risk.

![Efergy CC1101 ESP32 Wiring Diagram](docs/images/wiring-diagram.jpg)

| CC1101 Pin | ESP32 GPIO |
|---|---|
| `SCK` | `GPIO18` |
| `MISO` | `GPIO19` |
| `MOSI` | `GPIO23` |
| `CSN` | `GPIO5` |
| `GDO0` | `GPIO4` |
| `VCC` | `3.3V` |
| `GND` | `GND` |

---

## Provided Home Assistant Entities
- `Efergy Corriente` (`A`)
- `Efergy Potencia` (`W`)
- `Efergy Energía` (`kWh`, Riemann integration)
- `Efergy Intervalo` (`s`)
- `Efergy TX ID`
- `Efergy Batería` (`OK` / `LOW`)
- `Efergy Reset Energía` & `Efergy Reiniciar` (buttons)

---

## Quick Setup (ESPHome)
1. Copy `esphome/secrets.yaml.example` to `esphome/secrets.yaml` and fill in your Wi-Fi credentials.
2. Copy `esphome/components/efergy_cc1101` to your ESPHome `components` (or `custom_components`) directory and ensure `external_components` in `esphome/efergy-monitor.yaml` points to that folder.
3. Set `preferred_tx_id` in `esphome/efergy-monitor.yaml` (or set `"0"` initially to discover your transmitter's hex ID from the ESPHome logs).
4. Compile and flash via ESPHome.

---

## Credits & References
Part of the initial idea, Home Assistant entity structure, and starting point for capturing Efergy 433 MHz transmissions with ESPHome + CC1101 comes from:
- **[91JJ/Efergy-CT-Clamp-Capture-for-ESP-Home](https://github.com/91JJ/Efergy-CT-Clamp-Capture-for-ESP-Home)**

---

## License & Disclaimer
- **License:** [CC BY-NC-SA 4.0](LICENSE) — Free for personal and non-commercial use. **Commercial use is strictly prohibited.**
- **Disclaimer:** This project is provided **"as is"** without any warranty. Building or installing this project (especially near an electrical panel or mains wiring) is **entirely at your own risk**; the author assumes no liability for any damages or injuries.
- **Trademarks:** *Efergy* is a trademark of its respective owner. This is an independent community project with no official affiliation.
