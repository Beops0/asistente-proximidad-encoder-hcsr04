# Asistente Automotriz de Proximidad con Umbral Ajustable (Encoder Rotatorio + HC-SR04)

Proyecto práctico de **Autotrónica** — Carrera de Ingeniería Automotriz, Universidad Politécnica Salesiana (Sede Quito – Campus Sur, Período 69).

- **Autor:** Alexander Benito Ordoñez Torres
- **Docente:** Ing. Carlos Carranco
- **Sensores asignados:** Encoder Rotatorio Incremental (KY-040) y Sensor Ultrasónico HC-SR04
- **Plataforma:** Arduino UNO (ATmega328P) y simulación en Proteus 8 Professional

---

## Descripción General

El sistema implementa un **asistente automotriz de estacionamiento y proximidad con umbral configurable en tiempo real**:

1. **Encoder rotatorio incremental (KY-040):** Permite regular la distancia umbral de alerta entre $10\ \mathrm{cm}$ y $200\ \mathrm{cm}$ en incrementos de $5\ \mathrm{cm}$, contabiliza pasos y desplazamiento angular acumulado ($18^\circ/\text{paso}$ para $20\ \mathrm{pasos/vuelta}$), y selecciona el modo operativo mediante su pulsador integrado (`SW`).
2. **Sensor ultrasónico HC-SR04:** Mide la distancia real hacia el obstáculo ($2\ \mathrm{cm}$ a $400\ \mathrm{cm}$) por tiempo de vuelo acústico a $40\ \mathrm{kHz}$ utilizando un filtro de mediana sobre muestras consecutivas para suprimir lecturas espurias.
3. **Pantalla LCD $16 \times 2$ con interfaz I2C (`PCF8574`, dirección `0x27`):** Despliega la distancia medida, el umbral activo, el modo de operación, el conteo/ángulo del encoder y la zona de proximidad.
4. **Semaforización visual y alerta acústica no bloqueante:** Tres LEDs indicadores (Verde, Amarillo y Rojo) junto a un buzzer modulado mediante temporización con `millis()`.
5. **Telemetría UART (`9600 bps`):** Envío periódico por Virtual Terminal en formato CSV (`MODO,DIST_CM,UMBRAL_CM,ZONA,PASOS_ENC,ANGULO_DEG`).

---

## Video Demostrativo

[![Video demostrativo en YouTube](Video/Miniatura_YouTube_Autotronica_UPS.png)](https://youtu.be/Z4yfqVkhA24)

Ver video en YouTube: https://youtu.be/Z4yfqVkhA24

---

## Estructura del Repositorio

```text
PROYECTO PUNTOS EXTRAS/
├── Arduino/
│   └── Asistente_Proximidad_Encoder_HCSR04/
│       ├── Asistente_Proximidad_Encoder_HCSR04.ino
│       └── build/
│           └── Asistente_Proximidad_Encoder_HCSR04.ino.hex
├── Proteus/
│   ├── Simulacion_Encoder_HCSR04.pdsprj
│   └── GUIA_CONEXIONES_Y_LIBRERIAS.md
├── Imagenes/
│   ├── 01_diagrama_bloques_flujo.png
│   ├── 02_diagrama_conexiones_pines.png
│   ├── 03_esquematico_proteus.png
│   ├── 04_sim_zona_segura.png
│   ├── 05_sim_zona_precaucion.png
│   ├── 06_sim_zona_peligro_serial.png
│   ├── 07_codigo_arduino_isr_config.png
│   └── 08_codigo_arduino_hcsr04_loop.png
├── Informe/
│   ├── Alexander_Ordoñez_Proyecto_Encoder_HCSR04.docx
│   └── Alexander_Ordoñez_Proyecto_Encoder_HCSR04.pdf
├── Video/
│   └── Miniatura_YouTube_Autotronica_UPS.png
├── .gitignore
└── README.md
```

---

## Asignación de Pines (Arduino UNO)

| Componente | Pin del módulo | Pin Arduino UNO | Función |
| :--- | :---: | :---: | :--- |
| **Encoder Rotatorio KY-040** | `CLK` (A) | `D2` (`INT0`) | Interrupción externa en flanco de cambio |
| **Encoder Rotatorio KY-040** | `DT` (B) | `D3` (`INT1`) | Detección de cuadratura y sentido (`CW`/`CCW`) |
| **Encoder Rotatorio KY-040** | `SW` | `D4` (`INPUT_PULLUP`) | Cambio de modo con antirrebote por software |
| **Sensor Ultrasónico HC-SR04** | `TRIG` | `D5` (`OUTPUT`) | Pulso de disparo ultrasónico de $10\ \mu\mathrm{s}$ |
| **Sensor Ultrasónico HC-SR04** | `ECHO` | `D6` (`INPUT`) | Lectura de tiempo de eco mediante `pulseIn()` |
| **LED Verde** | Ánodo (+ $220\ \Omega$) | `D7` (`OUTPUT`) | Zona segura ($d > U + 20\ \mathrm{cm}$) |
| **LED Amarillo** | Ánodo (+ $220\ \Omega$) | `D8` (`OUTPUT`) | Zona de precaución ($U < d \le U + 20\ \mathrm{cm}$) |
| **LED Rojo** | Ánodo (+ $220\ \Omega$) | `D9` (`OUTPUT`) | Zona de peligro ($d \le U$) |
| **Buzzer Activo** | `+` | `D10` (`OUTPUT`) | Señal acústica modulada sin bloqueos (`millis()`) |
| **LCD $16 \times 2$ I2C** | `SDA` / `SCL` | `A4` / `A5` | Bus I2C (`PCF8574`, dirección `0x27`) |
| **Virtual Terminal** | `TXD` / `RXD` | `D0` (`RX`) / `D1` (`TX`) | Telemetría serial a $9600\ \mathrm{bps}$ |

---

## Compilación y Simulación

1. Compilar el sketch `Arduino/Asistente_Proximidad_Encoder_HCSR04/Asistente_Proximidad_Encoder_HCSR04.ino` para la placa **Arduino UNO** (`arduino:avr:uno`) utilizando Arduino IDE o `arduino-cli`, generando el binario `build/Asistente_Proximidad_Encoder_HCSR04.ino.hex`.
2. Instalar las librerías de Proteus 8 indicadas en `Proteus/GUIA_CONEXIONES_Y_LIBRERIAS.md`.
3. Abrir `Proteus/Simulacion_Encoder_HCSR04.pdsprj`, vincular el archivo `.ino.hex` al microcontrolador Arduino UNO y ejecutar la simulación interactiva.
