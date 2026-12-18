/*
  ===========================================================================
   ANALIZADOR DE ESPECTRO DE AUDIO DE 8 BANDAS
   Materia: Procesador Digital de Señales
   Autor:   Josué Pacheco
  ---------------------------------------------------------------------------
   Hardware:
     - ESP32 DevKit (ESP-WROOM-32, 38 pines)
     - Matriz LED 8x8 roja 1088BS (ánodo común en filas)
     - Micrófono analógico MAX9814 (OUT -> GPIO34)
     - Generador de tonos de prueba: bocina en GPIO15 (con transistor)
       y potenciómetro en GPIO35 para variar la frecuencia
   Procesamiento (tiempo real):
     ADC (fs = 8 kHz) -> quitar DC -> 8 filtros IIR de 4º orden
       (1 pasa bajas, 6 pasa banda, 1 pasa altas) -> RMS por banda
       -> dB -> ganancia automática -> barras en la matriz
   Cada filtro de 4º orden son 2 biquads en cascada. Cada biquad usa
   su ecuación en diferencias:
     y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2] - a1*y[n-1] - a2*y[n-2]
   (forma directa II transpuesta).
  ===========================================================================
*/
#include <Arduino.h>
#include <math.h>
#include "esp_timer.h"

// ============================ CONFIGURACIÓN ================================
#define MODO_PC          1   // 1 = envía datos al visor de PC (herramientas/visor_pc.py) en tiempo real
#define DEBUG_SERIAL     0   // 1 = imprime niveles en texto (solo si MODO_PC = 0)
#define FILAS_SON_ANODO  1   // 1088BS: filas = ánodo (+). Si nada enciende, prueba con 0.
#define GENERADOR_TONOS  1   // 1 = bocina + potenciómetro activos; 0 = solo analizador

const int      PIN_AUDIO  = 34;        // ADC1_CH6 (solo entrada)
const float    FS         = 8000.0f;   // Frecuencia de muestreo [Hz] -> Nyquist 4 kHz
                                       // (125 us por muestra: deja margen para ADC + 16 biquads + envío a la PC)
const int      N_BLOQUE   = 256;       // Muestras por bloque (32 ms -> ~31 cuadros/s)
const uint32_t PERIODO_US = (uint32_t)(1000000.0f / FS);

// Generador de tonos de prueba
const int   PIN_BOCINA  = 15;       // PWM -> base del transistor (1 kOhm)
const int   PIN_POT     = 35;       // Cursor del potenciómetro (solo entrada, ADC1)
const float F_MIN_TONO  = 100.0f;   // Frecuencia con el potenciómetro casi al mínimo [Hz]
const float F_MAX_TONO  = 4000.0f;  // Frecuencia con el potenciómetro al máximo [Hz]
const int   POT_APAGADO = 60;       // Debajo de este valor (perilla al mínimo) la bocina se apaga

// Visualización
const float RANGO_DB    = 30.0f;  // Rango dinámico que cubren las 8 filas
const float PICO_MIN_DB = 48.0f;  // Evita que el ruido de fondo encienda LEDs en silencio
const float CAIDA_BARRA = 0.35f;  // Filas que baja la barra por bloque
const float CAIDA_PICO  = 0.12f;  // Filas que baja el punto de pico por bloque
const int   RETEN_PICO  = 15;     // Bloques que se sostiene el pico antes de caer

// Matriz 1088BS -> ESP32
// Filas de ARRIBA hacia ABAJO  (pines de la matriz: 9, 14, 8, 12, 1, 7, 2, 5)
const uint8_t PIN_FILA[8] = {23, 22, 21, 19, 18, 5, 17, 16};
// Columnas de IZQUIERDA a DERECHA (pines de la matriz: 13, 3, 4, 10, 6, 11, 15, 16)
const uint8_t PIN_COL[8]  = {32, 33, 25, 26, 27, 14, 13, 4};

// ============================ BANCO DE FILTROS =============================
enum TipoFiltro { PASA_BAJAS, PASA_BANDA, PASA_ALTAS };

struct DisenoBanda {
  TipoFiltro tipo;
  float f0;          // Frecuencia de corte o central [Hz]
  float Q1, Q2;      // Factor de calidad de cada etapa (2 biquads = 4º orden)
  float gananciaDb;  // Compensación (la música tiene menos energía en agudos)
};

// Bandas espaciadas logarítmicamente (razón ~1.64 entre centrales).
// Pasa bajas / pasa altas: Butterworth de 4º orden (Q = 0.5412 y 1.3066).
// Pasa banda: 2 etapas iguales con Q = 1.4 -> las bandas vecinas se cruzan
// a ~-3.6 dB y cada banda atenúa ~10 dB a su vecina y ~22 dB a la siguiente.
const DisenoBanda BANDAS[8] = {
  {PASA_BAJAS,  150.0f, 0.5412f, 1.3066f, 0.0f},  // B1: graves (< 150 Hz)
  {PASA_BANDA,  200.0f, 1.4f,    1.4f,    0.0f},  // B2
  {PASA_BANDA,  320.0f, 1.4f,    1.4f,    0.0f},  // B3
  {PASA_BANDA,  530.0f, 1.4f,    1.4f,    1.0f},  // B4
  {PASA_BANDA,  870.0f, 1.4f,    1.4f,    2.0f},  // B5
  {PASA_BANDA, 1400.0f, 1.4f,    1.4f,    3.0f},  // B6
  {PASA_BANDA, 2300.0f, 1.4f,    1.4f,    4.0f},  // B7
  {PASA_ALTAS, 2900.0f, 0.5412f, 1.3066f, 6.0f},  // B8: agudos (> 2.9 kHz)
};

struct Biquad {
  float b0, b1, b2, a1, a2;  // Coeficientes normalizados (a0 = 1)
  float z1, z2;              // Estados

  // Diseño por transformada bilineal (fórmulas de R. Bristow-Johnson)
  void disenar(TipoFiltro tipo, float f0, float Q, float fs) {
    float w0 = 2.0f * PI * f0 / fs;
    float c = cosf(w0), s = sinf(w0);
    float alpha = s / (2.0f * Q);
    float a0 = 1.0f + alpha;
    switch (tipo) {
      case PASA_BAJAS:
        b0 = (1.0f - c) / 2.0f; b1 = 1.0f - c;     b2 = (1.0f - c) / 2.0f; break;
      case PASA_ALTAS:
        b0 = (1.0f + c) / 2.0f; b1 = -(1.0f + c);  b2 = (1.0f + c) / 2.0f; break;
      case PASA_BANDA:  // Ganancia unitaria en f0
        b0 = alpha;             b1 = 0.0f;         b2 = -alpha;            break;
    }
    a1 = -2.0f * c;
    a2 = 1.0f - alpha;
    b0 /= a0; b1 /= a0; b2 /= a0; a1 /= a0; a2 /= a0;
    z1 = z2 = 0.0f;
  }

  inline float procesar(float x) {
    float y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
};

Biquad filtro[8][2];   // 8 bandas x 2 etapas en cascada (4º orden)

// ============================ MATRIZ LED ===================================
// pantalla[c] = bits de la columna c (bit 0 = fila de arriba, bit 7 = abajo)
volatile uint8_t pantalla[8] = {0};

const uint8_t FILA_ON  = FILAS_SON_ANODO ? HIGH : LOW;
const uint8_t FILA_OFF = FILAS_SON_ANODO ? LOW  : HIGH;
const uint8_t COL_ON   = FILAS_SON_ANODO ? LOW  : HIGH;
const uint8_t COL_OFF  = FILAS_SON_ANODO ? HIGH : LOW;

// Multiplexado: cada 1 ms se enciende una columna -> 125 cuadros/s sin parpadeo
static void refrescarMatriz(void*) {
  static uint8_t c = 0;
  digitalWrite(PIN_COL[c], COL_OFF);
  c = (c + 1) & 7;
  uint8_t bits = pantalla[c];
  for (uint8_t r = 0; r < 8; r++) {
    digitalWrite(PIN_FILA[r], (bits >> r) & 1 ? FILA_ON : FILA_OFF);
  }
  digitalWrite(PIN_COL[c], COL_ON);
}

void iniciarMatriz() {
  for (int i = 0; i < 8; i++) {
    pinMode(PIN_FILA[i], OUTPUT); digitalWrite(PIN_FILA[i], FILA_OFF);
    pinMode(PIN_COL[i],  OUTPUT); digitalWrite(PIN_COL[i],  COL_OFF);
  }
  esp_timer_create_args_t args = {};
  args.callback = &refrescarMatriz;
  args.name = "matriz";
  esp_timer_handle_t timer;
  esp_timer_create(&args, &timer);
  esp_timer_start_periodic(timer, 1000);  // 1000 us por columna
}

// ============================ GENERADOR DE TONOS ===========================
// La ESP32 saca una onda cuadrada por PWM (LEDC). Una onda cuadrada contiene
// la fundamental f y sus armónicos impares (3f, 5f, 7f...) -> serie de Fourier.
float potSuave = 0;      // Lectura filtrada del potenciómetro
float fTono    = 0;      // Frecuencia que suena ahora (0 = apagada)

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  // Arduino-ESP32 3.x: la API de LEDC trabaja por pin
  void iniciarBocina()         { ledcAttach(PIN_BOCINA, 1000, 8); ledcWriteTone(PIN_BOCINA, 0); }
  void sonar(float f)          { ledcWriteTone(PIN_BOCINA, (uint32_t)f); }
#else
  // Arduino-ESP32 2.x: la API de LEDC trabaja por canal
  const int CANAL_BOCINA = 0;
  void iniciarBocina()         { ledcSetup(CANAL_BOCINA, 1000, 8); ledcAttachPin(PIN_BOCINA, CANAL_BOCINA); ledcWriteTone(CANAL_BOCINA, 0); }
  void sonar(float f)          { ledcWriteTone(CANAL_BOCINA, (uint32_t)f); }
#endif

// Lee el potenciómetro y ajusta la frecuencia (escala logarítmica, como las bandas)
void actualizarTono() {
  potSuave += 0.3f * ((float)analogRead(PIN_POT) - potSuave);   // Suaviza el ruido
  float fNueva = 0;
  if (potSuave > POT_APAGADO) {
    float t = (potSuave - POT_APAGADO) / (4095.0f - POT_APAGADO);   // 0..1
    fNueva = F_MIN_TONO * powf(F_MAX_TONO / F_MIN_TONO, t);
  }
  // Solo reprograma el PWM si el cambio es notable (> 1 %), evita "temblor"
  if ((fNueva == 0) != (fTono == 0) || fabsf(fNueva - fTono) > 0.01f * fTono) {
    fTono = fNueva;
    sonar(fTono);
  }
}

// ============================ ESTADO =======================================
float dc = 2048.0f;             // Nivel de DC (offset del micrófono)
float nivel[8] = {0};           // Altura mostrada (0..8, con decimales)
float pico[8]  = {0};           // Punto de pico
int   reten[8] = {0};
float picoGlobal = PICO_MIN_DB; // Para la ganancia automática
float fsReal = 0;
float rmsBanda[8] = {0};
float dbBanda[8]  = {0};           // Nivel de cada banda en dB (para el visor)
int16_t bloqueAudio[N_BLOQUE];      // Último bloque de audio sin DC (para el visor)

// ============================ SETUP ========================================
void setup() {
  Serial.setTxBufferSize(8192);       // Buffer grande: enviar datos no frena el muestreo
  Serial.begin(921600);
  delay(300);
  Serial.println("\nAnalizador de espectro - 8 bandas");

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_AUDIO, ADC_11db);  // Rango ~0 - 3.1 V

  for (int b = 0; b < 8; b++) {
    filtro[b][0].disenar(BANDAS[b].tipo, BANDAS[b].f0, BANDAS[b].Q1, FS);
    filtro[b][1].disenar(BANDAS[b].tipo, BANDAS[b].f0, BANDAS[b].Q2, FS);
    for (int e = 0; e < 2; e++) {
      Serial.printf("B%d.%d  %s  f=%.0f Hz  Q=%.4f | b0=%.6f b1=%.6f b2=%.6f a1=%.6f a2=%.6f\n",
                    b + 1, e + 1,
                    BANDAS[b].tipo == PASA_BAJAS ? "PB " : BANDAS[b].tipo == PASA_ALTAS ? "PA " : "PBd",
                    BANDAS[b].f0, e == 0 ? BANDAS[b].Q1 : BANDAS[b].Q2,
                    filtro[b][e].b0, filtro[b][e].b1, filtro[b][e].b2, filtro[b][e].a1, filtro[b][e].a2);
    }
  }

  // Estimar el nivel de DC inicial
  long suma = 0;
  for (int i = 0; i < 512; i++) { suma += analogRead(PIN_AUDIO); delayMicroseconds(100); }
  dc = suma / 512.0f;
  Serial.printf("DC inicial: %.1f cuentas (MAX9814 ~1550 = 1.25 V)\n", dc);

  iniciarMatriz();

#if GENERADOR_TONOS
  analogSetPinAttenuation(PIN_POT, ADC_11db);
  iniciarBocina();
  Serial.println("Generador de tonos: gira el potenciometro (al minimo = apagado)");
#endif
}

// ============================ PROCESAMIENTO ================================
void adquirirYFiltrar() {
  float suma2[8] = {0};
  uint32_t t0 = micros();
  uint32_t t = t0;

  for (int n = 0; n < N_BLOQUE; n++) {
    while ((uint32_t)(micros() - t) < PERIODO_US) { }  // Muestreo uniforme
    t += PERIODO_US;

    float x = (float)analogRead(PIN_AUDIO);
    dc += 0.0005f * (x - dc);   // Pasa altas de 1 polo: elimina el offset
    x -= dc;
    bloqueAudio[n] = (int16_t)x;

    for (int b = 0; b < 8; b++) {
      float y = filtro[b][1].procesar(filtro[b][0].procesar(x));  // 2 etapas
      suma2[b] += y * y;
    }
  }
  fsReal = N_BLOQUE * 1e6f / (float)(micros() - t0);

  for (int b = 0; b < 8; b++) rmsBanda[b] = sqrtf(suma2[b] / N_BLOQUE);  // Valor RMS
}

void actualizarBarras() {
  float db[8];
  float maxDb = 0;
  for (int b = 0; b < 8; b++) {
    db[b] = 20.0f * log10f(rmsBanda[b] + 1e-3f) + BANDAS[b].gananciaDb;
    dbBanda[b] = db[b];
    if (db[b] > maxDb) maxDb = db[b];
  }

  // Ganancia automática: sigue al pico y lo deja caer lentamente (~2 dB/s)
  picoGlobal = fmaxf(maxDb, picoGlobal - 0.05f);
  picoGlobal = fmaxf(picoGlobal, PICO_MIN_DB);
  float piso = picoGlobal - RANGO_DB;

  for (int b = 0; b < 8; b++) {
    float objetivo = (db[b] - piso) / RANGO_DB * 8.0f;
    objetivo = constrain(objetivo, 0.0f, 8.0f);

    // Subida instantánea, bajada suave
    if (objetivo > nivel[b]) nivel[b] = objetivo;
    else nivel[b] = fmaxf(objetivo, nivel[b] - CAIDA_BARRA);

    // Punto de pico
    if (nivel[b] >= pico[b]) { pico[b] = nivel[b]; reten[b] = RETEN_PICO; }
    else if (reten[b] > 0)   { reten[b]--; }
    else                     { pico[b] = fmaxf(0.0f, pico[b] - CAIDA_PICO); }
  }

  // Dibujar: columna = banda, barra crece de abajo (fila 8) hacia arriba
  for (int b = 0; b < 8; b++) {
    int h = (int)(nivel[b] + 0.5f);
    int p = (int)(pico[b] + 0.5f);
    uint8_t bits = 0;
    for (int k = 0; k < h; k++) bits |= 1 << (7 - k);
    if (p > h && p <= 8) bits |= 1 << (8 - p);
    pantalla[b] = bits;
  }
}

// ============================ VISOR DE PC ==================================
// Protocolo de texto (una línea por mensaje):
//   B,fs,banda,etapa,tipo,f0,Q,b0,b1,b2,a1,a2  -> coeficientes reales de cada biquad
//   L,fsReal,tono,piso,dB1..dB8,h1..h8        -> niveles de cada bloque (~31 por segundo)
//   S,x0,x1,...,x255                          -> muestras del bloque (para señal y FFT)
void enviarCoeficientes() {
  for (int b = 0; b < 8; b++)
    for (int e = 0; e < 2; e++)
      Serial.printf("B,%.0f,%d,%d,%d,%.0f,%.4f,%.8f,%.8f,%.8f,%.8f,%.8f\n", FS, b, e,
                    (int)BANDAS[b].tipo, BANDAS[b].f0, e == 0 ? BANDAS[b].Q1 : BANDAS[b].Q2,
                    filtro[b][e].b0, filtro[b][e].b1, filtro[b][e].b2, filtro[b][e].a1, filtro[b][e].a2);
}

void enviarPC() {
#if MODO_PC
  static uint32_t cuenta = 0;
  cuenta++;
  while (Serial.available()) { if (Serial.read() == 'i') enviarCoeficientes(); }
  if (cuenta % 160 == 1) enviarCoeficientes();      // Cada ~5 s, por si el visor se abre después

  Serial.printf("L,%.0f,%.0f,%.1f", fsReal, fTono, picoGlobal - RANGO_DB);
  for (int b = 0; b < 8; b++) Serial.printf(",%.1f", dbBanda[b]);
  for (int b = 0; b < 8; b++) Serial.printf(",%.2f", nivel[b]);
  Serial.print('\n');

  if (cuenta % 3 == 0) {                            // Señal ~10 veces por segundo
    static char linea[N_BLOQUE * 7 + 8];
    int k = snprintf(linea, sizeof(linea), "S");
    for (int n = 0; n < N_BLOQUE; n++) k += snprintf(linea + k, sizeof(linea) - k, ",%d", bloqueAudio[n]);
    linea[k++] = '\n';
    Serial.write((const uint8_t*)linea, k);
  }
#endif
}

void imprimirDebug() {
#if DEBUG_SERIAL && !MODO_PC
  static uint32_t cuenta = 0;
  if (++cuenta % 4) return;  // ~10 veces por segundo
  // Formato compatible con Serial Plotter
  for (int b = 0; b < 8; b++) {
    Serial.printf("B%d:%.2f", b + 1, nivel[b]);
    Serial.print(b < 7 ? "," : "\n");
  }
  if (cuenta % 160 == 0) {
    Serial.printf("# fs real = %.0f Hz | DC = %.0f | pico = %.1f dB | tono = %.0f Hz | RMS:",
                  fsReal, dc, picoGlobal, fTono);
    for (int b = 0; b < 8; b++) Serial.printf(" %.1f", rmsBanda[b]);
    Serial.println();
  }
#endif
}

// ============================ LOOP =========================================
void loop() {
  adquirirYFiltrar();
  actualizarBarras();
#if GENERADOR_TONOS
  actualizarTono();     // Se lee entre bloques para no alterar el muestreo del audio
#endif
  enviarPC();
  imprimirDebug();
}
