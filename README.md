# NH-04 Radar

**Radar de aviones en tiempo real para la M5Stack Tab5**, una app de [NANOHUMANO LABS](https://www.youtube.com/@Nanohumano).

Muestra los aviones que vuelan a tu alrededor sobre un radar, con las costas de Mallorca, Menorca e Ibiza dibujadas. Cada avión apunta hacia donde vuela, con su estela y coloreado según la altitud, y se mueve entre actualizaciones según su velocidad. Toca un avión (en el radar o en la lista) para ver sus datos: vuelo, matrícula, tipo, altitud, velocidad, rumbo y código squawk.

Los datos vienen de [adsb.lol](https://adsb.lol) (datos abiertos de ADS-B, **sin API key**), y se actualizan cada 6 segundos.

- 📺 **Vídeo:** https://youtube.com/shorts/jH03zOtzAVM
- 🛩️ **Datos:** [adsb.lol](https://adsb.lol)

![Radar en la Tab5](icon.png)

## Qué necesitas

- Una **M5Stack Tab5** (ESP32-P4, pantalla 1280x720).
- El firmware **[ESP32_P4_Launcher](https://github.com/giltal/ESP32_P4_Launcher)** instalado en la Tab5. Esta app no es un programa Arduino independiente: es una app PAPP que corre dentro del launcher.
- Conexión WiFi (se configura desde el launcher).

> ⚠️ La app está compilada para la Tab5 (1280x720). En otra placa con distinta resolución el radar no se verá centrado.

## Instalación (rápida, con el binario ya compilado)

1. Copia estos dos archivos a la tarjeta SD de la Tab5:
   - `radar.papp` → `/sd/apps/Radar/radar.papp`
   - `icon.png` → `/sd/apps/Radar/icon.png`
2. Mete la SD en la Tab5 y enciéndela. El radar aparece en la pantalla de inicio del launcher.
3. La primera vez, configura el WiFi desde los ajustes del launcher.

## Uso

- Abre **Radar** desde la pantalla de inicio.
- Botones de rango: **50 / 100 / 200 / 400 km**.
- Toca un avión en el radar o en la lista de la derecha para ver su ficha.
- Por defecto el centro es **Andratx (Mallorca)**. Para otro sitio, puedes pasar coordenadas como argumentos: `<lat> <lon> <nombre>` (por ejemplo `39.57 2.42 Andratx`).

## Compilar desde el código

El código está en `main.c`. Se compila con las herramientas del [ESP32_P4_Launcher](https://github.com/giltal/ESP32_P4_Launcher) (SDK de apps PAPP v2). Usa la cabecera común `nh.h` del proyecto de apps de NANOHUMANO LABS y las interfaces del launcher (pantalla, red, táctil). No lleva librerías externas: todo el dibujo del radar, las costas y el cálculo de posiciones están en `main.c`.

## Archivos

| Archivo | Qué es |
|---|---|
| `main.c` | Código fuente de la app (C). |
| `radar.papp` | Binario ya compilado, listo para copiar a la SD. |
| `icon.png` | Icono de la app (88x88). |
| `version.txt` | Versión de la app. |
| `LICENSE` | Licencia MIT. |

## Licencia

MIT © NANOHUMANO LABS. Ver [LICENSE](LICENSE).
