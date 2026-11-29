/*
 * ============================================================================
 * PROYECTO: Asistente Automotriz de Proximidad con Umbral Ajustable
 * SENSORES: Encoder Rotatorio Incremental (KY-040) + Sensor Ultrasónico HC-SR04
 * PLACA:    Arduino UNO (ATmega328P) — Simulación en Proteus 8 Professional
 * AUTOR:    Alexander Benito Ordoñez Torres
 * DOCENTE:  Ing. Carlos Carranco
 * MATERIA:  Autotrónica — Carrera de Ingeniería Automotriz (UPS, Quito)
 * FECHA:    Noviembre 2026 (Período 69)
 * ============================================================================
 */

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <stdlib.h>

constexpr uint8_t PIN_ENC_CLK      = 2;
constexpr uint8_t PIN_ENC_DT       = 3;
constexpr uint8_t PIN_ENC_SW       = 4;
constexpr uint8_t PIN_TRIG         = 5;
constexpr uint8_t PIN_ECHO         = 6;
constexpr uint8_t PIN_LED_VERDE    = 7;
constexpr uint8_t PIN_LED_AMARILLO = 8;
constexpr uint8_t PIN_LED_ROJO     = 9;
constexpr uint8_t PIN_BUZZER       = 10;

constexpr uint8_t LCD_ADDR = 0x27;
constexpr int16_t UMBRAL_MIN_CM = 10, UMBRAL_MAX_CM = 200, UMBRAL_INICIAL_CM = 50, PASO_UMBRAL_CM = 5;
constexpr int16_t GRADOS_POR_PASO = 18;
constexpr float   MARGEN_PRECAUCION_CM = 20.0f, FACTOR_CM_POR_US = 0.01715f;
constexpr float   DISTANCIA_MIN_CM = 2.0f, DISTANCIA_MAX_CM = 400.0f;

constexpr unsigned long TIMEOUT_ECO_US        = 25000UL;
constexpr unsigned long DEBOUNCE_ENC_US       = 3000UL;
constexpr unsigned long DEBOUNCE_SW_MS        = 60UL;
constexpr unsigned long INTERVALO_MEDICION_MS = 80UL;
constexpr unsigned long INTERVALO_LCD_MS      = 200UL;
constexpr unsigned long INTERVALO_SERIAL_MS   = 500UL;
constexpr unsigned long PERIODO_BUZZER_PRE_MS = 500UL;
constexpr unsigned long PERIODO_BUZZER_PEL_MS = 150UL;

constexpr uint8_t N_MUESTRAS_MEDIANA = 5, MAX_FALLOS_ECO = 3;

enum ModoOperacion : uint8_t { MODO_MONITOREO = 0, MODO_AJUSTE = 1, MODO_DIAGNOSTICO = 2 };
enum ZonaProximidad : uint8_t { ZONA_SIN_ECO = 0, ZONA_SEGURA = 1, ZONA_PRECAUCION = 2, ZONA_PELIGRO = 3 };

const char *const ZONA_LCD[] = {"SINECO", "SEGURA", "PRECAU", "PELIGR"};
const char *const ZONA_SER[] = {"SIN_ECO", "SEGURA", "PRECAUCION", "PELIGRO"};
const char *const MODO_SER[] = {"MON", "AJUSTE", "DIAG"};

LiquidCrystal_I2C lcd(LCD_ADDR, 16, 2);

volatile int32_t       gPasosEncoder      = 0;
volatile int16_t       gDeltaPendiente    = 0;
volatile uint8_t       gEstadoClkAnterior = HIGH;
volatile unsigned long gUltimoPulsoEncUs  = 0;

ModoOperacion  gModoActual      = MODO_MONITOREO;
ZonaProximidad gZonaActual      = ZONA_SIN_ECO;
int16_t        gUmbralCm        = UMBRAL_INICIAL_CM;
float          gDistanciaCm     = -1.0f;
bool           gDistanciaValida = false;

float   gBufferDist[N_MUESTRAS_MEDIANA] = {0.0f};
uint8_t gIndiceBuffer = 0, gCantidadMuestras = 0, gFallosEcoConsec = 0;

unsigned long gUltimaMedicionMs = 0, gUltimoLcdMs = 0, gUltimoSerialMs = 0, gUltimoBuzzerMs = 0;
bool          gEstadoBuzzer = false, gForzarActualizacion = true;

uint8_t       gLecturaSwAnterior = HIGH, gEstadoSwEstable = HIGH;
unsigned long gUltimoCambioSwMs  = 0;

void isrEncoderCLK() {
  uint8_t clkActual = static_cast<uint8_t>(digitalRead(PIN_ENC_CLK));
  unsigned long ahoraUs = micros();
  if (clkActual == LOW && gEstadoClkAnterior == HIGH && (ahoraUs - gUltimoPulsoEncUs) >= DEBOUNCE_ENC_US) {
    int8_t dir = (digitalRead(PIN_ENC_DT) == HIGH) ? 1 : -1;
    gPasosEncoder += dir;
    gDeltaPendiente += dir;
    gUltimoPulsoEncUs = ahoraUs;
  }
  gEstadoClkAnterior = clkActual;
}

float medirDistanciaCrudaCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  unsigned long duracionUs = pulseIn(PIN_ECHO, HIGH, TIMEOUT_ECO_US);
  if (duracionUs == 0UL) return -1.0f;
  float distCm = static_cast<float>(duracionUs) * FACTOR_CM_POR_US;
  return (distCm < DISTANCIA_MIN_CM || distCm > DISTANCIA_MAX_CM) ? -1.0f : distCm;
}

float calcularMediana(const float *muestras, uint8_t cantidad) {
  float copia[N_MUESTRAS_MEDIANA];
  for (uint8_t i = 0; i < cantidad; i++) copia[i] = muestras[i];
  for (uint8_t i = 1; i < cantidad; i++) {
    float clave = copia[i];
    int8_t j = static_cast<int8_t>(i) - 1;
    while (j >= 0 && copia[j] > clave) {
      copia[j + 1] = copia[j];
      j--;
    }
    copia[j + 1] = clave;
  }
  uint8_t m = cantidad / 2;
  return (cantidad % 2 == 1) ? copia[m] : 0.5f * (copia[m - 1] + copia[m]);
}

void actualizarMedicionUltrasonica() {
  float lectura = medirDistanciaCrudaCm();
  if (lectura > 0.0f) {
    gFallosEcoConsec = 0;
    gBufferDist[gIndiceBuffer] = lectura;
    gIndiceBuffer = static_cast<uint8_t>((gIndiceBuffer + 1) % N_MUESTRAS_MEDIANA);
    if (gCantidadMuestras < N_MUESTRAS_MEDIANA) gCantidadMuestras++;
    gDistanciaCm = calcularMediana(gBufferDist, gCantidadMuestras);
    gDistanciaValida = true;
  } else if (++gFallosEcoConsec >= MAX_FALLOS_ECO) {
    gFallosEcoConsec = MAX_FALLOS_ECO;
    gDistanciaValida = false;
    gDistanciaCm = -1.0f;
    gCantidadMuestras = 0;
    gIndiceBuffer = 0;
  }
}

void procesarEncoder() {
  noInterrupts();
  int16_t delta = gDeltaPendiente;
  gDeltaPendiente = 0;
  interrupts();
  if (delta != 0) {
    gUmbralCm = constrain(gUmbralCm + delta * PASO_UMBRAL_CM, UMBRAL_MIN_CM, UMBRAL_MAX_CM);
    gForzarActualizacion = true;
  }
}

void procesarPulsadorModo(unsigned long ahoraMs) {
  uint8_t lectura = static_cast<uint8_t>(digitalRead(PIN_ENC_SW));
  if (lectura != gLecturaSwAnterior) {
    gUltimoCambioSwMs = ahoraMs;
    gLecturaSwAnterior = lectura;
  }
  if ((ahoraMs - gUltimoCambioSwMs) >= DEBOUNCE_SW_MS && lectura != gEstadoSwEstable) {
    gEstadoSwEstable = lectura;
    if (gEstadoSwEstable == LOW) {
      gModoActual = static_cast<ModoOperacion>((static_cast<uint8_t>(gModoActual) + 1) % 3);
      gForzarActualizacion = true;
    }
  }
}

ZonaProximidad evaluarZonaProximidad() {
  if (!gDistanciaValida) return ZONA_SIN_ECO;
  if (gDistanciaCm > (static_cast<float>(gUmbralCm) + MARGEN_PRECAUCION_CM)) return ZONA_SEGURA;
  if (gDistanciaCm > static_cast<float>(gUmbralCm)) return ZONA_PRECAUCION;
  return ZONA_PELIGRO;
}

void actualizarSalidas(unsigned long ahoraMs) {
  gZonaActual = evaluarZonaProximidad();
  digitalWrite(PIN_LED_VERDE,    (gZonaActual == ZONA_SEGURA)     ? HIGH : LOW);
  digitalWrite(PIN_LED_AMARILLO, (gZonaActual == ZONA_PRECAUCION) ? HIGH : LOW);
  digitalWrite(PIN_LED_ROJO,     (gZonaActual == ZONA_PELIGRO)    ? HIGH : LOW);

  if (gModoActual == MODO_DIAGNOSTICO || gZonaActual == ZONA_SEGURA || gZonaActual == ZONA_SIN_ECO) {
    gEstadoBuzzer = false;
    digitalWrite(PIN_BUZZER, LOW);
    return;
  }
  unsigned long periodoMs = (gZonaActual == ZONA_PELIGRO) ? PERIODO_BUZZER_PEL_MS : PERIODO_BUZZER_PRE_MS;
  if ((ahoraMs - gUltimoBuzzerMs) >= periodoMs) {
    gUltimoBuzzerMs = ahoraMs;
    gEstadoBuzzer = !gEstadoBuzzer;
    digitalWrite(PIN_BUZZER, gEstadoBuzzer ? HIGH : LOW);
  }
}

int32_t leerPasosAtomico() {
  noInterrupts();
  int32_t pasos = gPasosEncoder;
  interrupts();
  return pasos;
}

void actualizarPantallaLcd() {
  char fila0[17], fila1[17], bufDist[8];
  if (gDistanciaValida) dtostrf(gDistanciaCm, 5, 1, bufDist);
  else snprintf(bufDist, sizeof(bufDist), "---.-");

  int32_t pasos = leerPasosAtomico();
  int32_t angulo = pasos * static_cast<int32_t>(GRADOS_POR_PASO);

  if (gModoActual == MODO_MONITOREO) {
    snprintf(fila0, sizeof(fila0), "D:%scm U:%3d ", bufDist, gUmbralCm);
    snprintf(fila1, sizeof(fila1), "M0:MON  Z:%s", ZONA_LCD[gZonaActual]);
  } else if (gModoActual == MODO_AJUSTE) {
    snprintf(fila0, sizeof(fila0), "U:%3dcm D:%s ", gUmbralCm, bufDist);
    snprintf(fila1, sizeof(fila1), "P:%+4ld A:%+5ld%c ", static_cast<long>(pasos), static_cast<long>(angulo), static_cast<char>(0xDF));
  } else {
    snprintf(fila0, sizeof(fila0), "M2:SIL D:%scm", bufDist);
    snprintf(fila1, sizeof(fila1), "U:%3dcm Z:%s", gUmbralCm, ZONA_LCD[gZonaActual]);
  }
  lcd.setCursor(0, 0); lcd.print(fila0);
  lcd.setCursor(0, 1); lcd.print(fila1);
}

void enviarTelemetriaSerial() {
  int32_t pasos = leerPasosAtomico();
  Serial.print(MODO_SER[gModoActual]); Serial.print(',');
  if (gDistanciaValida) Serial.print(gDistanciaCm, 1);
  else Serial.print(F("SIN_ECO"));
  Serial.print(','); Serial.print(gUmbralCm);
  Serial.print(','); Serial.print(ZONA_SER[gZonaActual]);
  Serial.print(','); Serial.print(pasos);
  Serial.print(','); Serial.println(pasos * static_cast<int32_t>(GRADOS_POR_PASO));
}

void setup() {
  pinMode(PIN_ENC_CLK, INPUT_PULLUP);
  pinMode(PIN_ENC_DT,  INPUT_PULLUP);
  pinMode(PIN_ENC_SW,  INPUT_PULLUP);
  gEstadoClkAnterior = static_cast<uint8_t>(digitalRead(PIN_ENC_CLK));

  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  digitalWrite(PIN_TRIG, LOW);

  const uint8_t salidas[] = {PIN_LED_VERDE, PIN_LED_AMARILLO, PIN_LED_ROJO, PIN_BUZZER};
  for (uint8_t p : salidas) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_CLK), isrEncoderCLK, CHANGE);

  Serial.begin(9600);
  Serial.println(F("MODO,DIST_CM,UMBRAL_CM,ZONA,PASOS_ENC,ANGULO_DEG"));

  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0); lcd.print(F("ASISTENTE PROX. "));
  lcd.setCursor(0, 1); lcd.print(F("UPS AUTOTRONICA "));
  delay(800);
  lcd.clear();
}

void loop() {
  unsigned long ahoraMs = millis();
  procesarEncoder();
  procesarPulsadorModo(ahoraMs);

  if ((ahoraMs - gUltimaMedicionMs) >= INTERVALO_MEDICION_MS) {
    gUltimaMedicionMs = ahoraMs;
    actualizarMedicionUltrasonica();
  }
  actualizarSalidas(ahoraMs);

  if (gForzarActualizacion || (ahoraMs - gUltimoLcdMs) >= INTERVALO_LCD_MS) {
    gUltimoLcdMs = ahoraMs;
    actualizarPantallaLcd();
    gForzarActualizacion = false;
  }
  if ((ahoraMs - gUltimoSerialMs) >= INTERVALO_SERIAL_MS) {
    gUltimoSerialMs = ahoraMs;
    enviarTelemetriaSerial();
  }
}
