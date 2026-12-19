# Captura Local Pinza Efergy (ESP32 + CC1101 para ESPHome)

[🇬🇧 Read in English](README.md)

Solución 100% local para seguir utilizando las pinzas inalámbricas **Efergy Engage / E2** tras el cierre de los servidores en la nube de Efergy, usando un **ESP32** y un módulo transceptor **CC1101 (433 MHz)** integrado directamente en **Home Assistant** mediante **ESPHome**.

---

## Por qué este decodificador no pierde paquetes
El componente externo `efergy_cc1101` (`esphome/components/efergy_cc1101/`) está optimizado para entornos `433 MHz` con interferencias:
- **Triple decodificación tolerante a fallos:** combina `decode_sync_windows_`, `decode_sliding_windows_` (cuando el preámbulo o pulso `sync` llega deformado), detección automática de polaridad invertida y `decode_elite_` con validación interna (`elite_check_ok_`).
- **Fijado por transmisor (`preferred_tx_id`):** bloquea la escucha a tu ID real (p. ej. `0x2869`, o auto-bloqueo si se deja sin fijar) descartando ruido aleatorio de radiofrecuencia.
- **Escalado exacto Elite/H2:** utiliza la fórmula `(1 << (b[6] >> 1))` para calcular corriente y potencia con precisión.
- **Antirrebote de 2 segundos:** publica la primera trama válida de cada ráfaga de 10 s sin duplicados.

---

## Hardware y cableado (ESP32 ↔ CC1101)

> [!WARNING]
> **Seguridad eléctrica:** Corta siempre el interruptor general antes de abrir el cuadro eléctrico o colocar/mover la pinza amperimétrica. No manipules cables con tensión sin la cualificación adecuada. Realizas cualquier instalación bajo tu exclusiva responsabilidad.

![Diagrama de Conexiones Efergy CC1101 ESP32](docs/images/wiring-diagram.jpg)

| Pin CC1101 | GPIO ESP32 |
|---|---|
| `SCK` | `GPIO18` |
| `MISO` | `GPIO19` |
| `MOSI` | `GPIO23` |
| `CSN` | `GPIO5` |
| `GDO0` | `GPIO4` |
| `VCC` | `3.3V` |
| `GND` | `GND` |

---

## Entidades en Home Assistant
- `Efergy Corriente` (`A`)
- `Efergy Potencia` (`W`)
- `Efergy Energía` (`kWh`, integración de Riemann)
- `Efergy Intervalo` (`s`)
- `Efergy TX ID`
- `Efergy Batería` (`OK` / `LOW`)
- `Efergy Reset Energía` y `Efergy Reiniciar` (botones)

---

## Instalación rápida (ESPHome)
1. Copia `esphome/secrets.yaml.example` como `esphome/secrets.yaml` y pon los datos de tu Wi-Fi.
2. Copia `esphome/components/efergy_cc1101` dentro de la carpeta `components` (o `custom_components`) de tu ESPHome y comprueba que `external_components` en `esphome/efergy-monitor.yaml` apunta a esa ruta.
3. Indica tu `preferred_tx_id` en `esphome/efergy-monitor.yaml` (o pon `"0"` al principio para ver el ID hexadecimal de tu pinza en los logs).
4. Compila y flashea desde ESPHome.

---

## Créditos y referencias
Parte de la idea inicial, la estructura de entidades en Home Assistant y el punto de partida para capturar las tramas de Efergy a 433 MHz con ESPHome + CC1101 provienen de:
- **[91JJ/Efergy-CT-Clamp-Capture-for-ESP-Home](https://github.com/91JJ/Efergy-CT-Clamp-Capture-for-ESP-Home)**

---

## Licencia y exención de responsabilidad
- **Licencia:** [CC BY-NC-SA 4.0](LICENSE) — Uso libre únicamente para fines personales y no comerciales. **Queda prohibida cualquier comercialización.**
- **Responsabilidad:** Este proyecto se ofrece **"tal cual"**, sin garantías de ningún tipo. Su montaje y uso (especialmente cerca del cuadro eléctrico) se realizan **bajo tu propia responsabilidad**, quedando el autor exento de cualquier reclamación por daños.
- **Marcas registradas:** *Efergy* es una marca comercial de su respectivo propietario. Este es un proyecto independiente de la comunidad sin afiliación oficial.
