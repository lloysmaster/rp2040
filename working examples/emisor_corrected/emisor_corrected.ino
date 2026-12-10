#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <Preferences.h>
#include <math.h>
#include "BluetoothSerial.h"

// Verificar si Bluetooth está habilitado en el ESP32
#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled! Run make menuconfig to and enable it
#endif

BluetoothSerial SerialBT;
Preferences prefs;

// --- Pines ---
const int joyXPin = 34;   // CH0: Roll
const int joyYPin = 35;   // CH1: Pitch
const int joy2XPin = 32;  // CH3: Yaw
const int joy2YPin = 33;  // CH2: Throttle

const int armSwitchPinRight = 26;

// =========================================================================
// CALIBRACIÓN DE EXTREMOS (Tope físico)
// =========================================================================
const int CH0_MIN = 495;
const int CH0_MAX = 3515;
const int CH1_MIN = 926;
const int CH1_MAX = 4006;
const int CH2_MIN = 3345;   // throttle abajo (raw alto)
const int CH2_MAX = 521;    // throttle arriba (raw bajo)
const int CH3_MIN = 551;
const int CH3_MAX = 3566;

// Centros dinámicos
int CH0_CENTER = 2048;
int CH1_CENTER = 2048;
int CH3_CENTER = 2048;
// =========================================================================

// Deadband en cuentas ADC (configurable por comando set_db:N, se guarda en flash)
int deadband = 25;

// Centros de referencia guardados en flash (-1 = no hay)
int refCenter[3] = {-1, -1, -1};

// Variables para el Filtro Exponencial (EMA)
float filteredCh[4] = {0, 0, 0, 0};
const float alpha = 0.3f;

String currentLatitude = "-34.603722";
String currentLongitude = "-58.381592";

uint8_t broadcastAddress[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

typedef struct __attribute__((packed)) {
  uint8_t type;         // 0x01 = canales RC
  uint16_t ch[16];
} rc_packet_t;

typedef struct __attribute__((packed)) {
  uint8_t type;   // 0x03
  uint8_t seq;
  uint8_t axis;   // 0 roll, 1 pitch, 2 yaw
    float kp, ki, kd, kff;
} pid_packet_t;

typedef struct __attribute__((packed)) {
  uint8_t type;         // 0x02 = telemetria
  float batteryVoltage;
  float batteryCurrent;
  uint32_t batteryCapacity;
  uint8_t batteryRemaining;
  float gpsLat;
  float gpsLon;
  float gpsSpeed;
  float gpsHeading;
  int16_t gpsAltitude;
  uint8_t gpsSatellites;
  float attitudePitch;
  float attitudeRoll;
  float attitudeYaw;
  uint8_t linkRSSI1;
  uint8_t linkRSSI2;
  uint8_t linkQuality;
  int8_t  linkSNR;
  uint8_t linkTXPower;
  char flightMode[16];
  uint8_t pidAckSeq;
  uint8_t pidAckAxis;
  uint8_t pidAckStatus;
} telemetry_packet_t;

telemetry_packet_t telemetry = {0x02};
volatile bool telemetryValid = false;
unsigned long lastTelemetryRxMillis = 0;

struct PidJob { uint8_t axis; float kp, ki, kd, kff; };
PidJob  pidQueue[4];
uint8_t pidQHead = 0, pidQCount = 0;
uint8_t pidSeq = 0;
bool    pidInFlight = false;
uint8_t pidTries = 0;
uint32_t pidLastTx = 0;
float   pidCache[3][4] = {{38.0f,0.11f,0.004f,0.05f},
                          {38.0f,0.11f,0.004f,0.05f},
                          {38.0f,0.10f,0.000f,0.05f}};

#define PID_MAX_TRIES 10
#define PID_RETRY_MS  100

void OnDataRecv(const esp_now_recv_info_t * info, const uint8_t *incoming_data, int len) {
  if (len < 1) return;
  if (incoming_data[0] == 0x02 && len == sizeof(telemetry_packet_t)) {
    memcpy(&telemetry, incoming_data, sizeof(telemetry));
    telemetryValid = true;
    lastTelemetryRxMillis = millis();
  }
}

// Lectura con sobremuestreo x4: baja el ruido del ADC del ESP32 casi a la mitad
int readAdc(int pin) {
  int s = 0;
  for (int i = 0; i < 4; i++) s += analogRead(pin);
  return s >> 2;
}

// Mapeo con deadband CONTINUA: el tramo activo arranca en (centro ± deadband),
// asi no hay salto de salida al salir de la zona muerta.
uint16_t map_rc_channel_advanced(int raw, int minRaw, int maxRaw, int centerRaw) {
  int lo = min(minRaw, maxRaw);
  int hi = max(minRaw, maxRaw);
  int out = 992;

  int lowEdge  = centerRaw - deadband;
  int highEdge = centerRaw + deadband;

  if (raw < lowEdge && lowEdge > lo) {
    out = map(raw, lo, lowEdge, 172, 992);
  } else if (raw > highEdge && hi > highEdge) {
    out = map(raw, highEdge, hi, 992, 1811);
  }
  return (uint16_t)constrain(out, 172, 1811);
}

uint16_t map_throttle_channel(int raw, int minRaw, int maxRaw) {
  if (minRaw < maxRaw) {
    raw = constrain(raw, minRaw, maxRaw);
  } else {
    raw = constrain(raw, maxRaw, minRaw);
  }
  return (uint16_t)map(raw, minRaw, maxRaw, 172, 1811);
}

bool isArmed() {
  return digitalRead(armSwitchPinRight) == LOW;
}

uint16_t read_arm_switch_channel() {
  return isArmed() ? 1811 : 992;
}

// =========================================================================
// RUTINAS DE CHEQUEO DE CENTROS / THROTTLE
// Son NO bloqueantes: corren dentro del loop a 50 Hz y el link RC sigue
// enviandose todo el tiempo (no se dispara failsafe en el receptor).
// Se rechazan si el switch de armado esta activo.
//
// Comandos (por Bluetooth o USB):
//   chk_center    -> medir centros de roll/pitch/yaw (soltar los sticks)
//   chk_thr       -> recorrer throttle de minimo a maximo durante 10 s
//   chk_cancel    -> cancelar chequeo en curso
//   apply_center  -> usar como centros los promedios de la ultima medicion
//   save_ref      -> guardar ultima medicion como referencia (flash)
//   set_db:N      -> fijar deadband en cuentas ADC (0..80), se guarda
//   get_db        -> ver deadband actual
// =========================================================================
struct Stats {
  uint32_t n;
  int64_t sum, sumsq;
  int mn, mx;
  void reset() { n = 0; sum = 0; sumsq = 0; mn = 4095; mx = 0; }
  void add(int v) {
    n++; sum += v; sumsq += (int64_t)v * v;
    if (v < mn) mn = v;
    if (v > mx) mx = v;
  }
  float mean() const { return n ? (float)((double)sum / n) : 0.0f; }
  float stddev() const {
    if (n < 2) return 0.0f;
    double m = (double)sum / n;
    double var = (double)sumsq / n - m * m;
    return var > 0 ? (float)sqrt(var) : 0.0f;
  }
};

enum CheckMode { CHK_NONE, CHK_CENTER, CHK_THR, CHK_RANGE };

const uint32_t CHK_CENTER_SAMPLES = 150;    // 150 muestras a 50 Hz = 3 s
const uint32_t CHK_THR_MS = 10000;          // 10 s para recorrer el throttle
const int      CHK_MOVED_PP = 120;          // si pico-pico supera esto, el stick se movio

CheckMode chkMode = CHK_NONE;
Stats chkStats[3];          // 0 roll, 1 pitch, 2 yaw
Stats thrStats;

// Chequeo de recorrido completo (min/max de los 4 canales)
const uint32_t CHK_RANGE_MS = 15000;   // 15 s para llevar cada stick a todos sus topes
const int      RANGE_MARGIN = 15;      // margen interno (cuentas) para que los extremos 172/1811 se alcancen siempre
Stats rangeStats[4];                   // 0 roll, 1 pitch, 2 throttle, 3 yaw (numero de canal)
int   sugMin[4] = {0, 0, 0, 0};        // valor sugerido de CHx_MIN
int   sugMax[4] = {0, 0, 0, 0};        // valor sugerido de CHx_MAX
bool  lastRangeValid = false;

// Buffer de muestras crudas para calcular extremos robustos (15 s a 50 Hz = 750 muestras)
#define RANGE_MAX_SAMPLES 800
uint16_t rangeBuf[4][RANGE_MAX_SAMPLES];
uint16_t rangeN = 0;
const int RANGE_NEAR = 30;             // "junto al tope" = a menos de 30 cuentas del extremo
const int RANGE_MIN_HITS = 5;          // menos muestras que esto = tope tocado de pasada
uint32_t chkStartMs = 0;
uint32_t chkLastTick = 0;
Stream *chkOut = &Serial;

float lastMean[3] = {0, 0, 0};
bool  lastMeanValid = false;

void startCenterCheck(Stream &s) {
  if (isArmed())            { s.println("chk_err:armado"); return; }
  if (chkMode != CHK_NONE)  { s.println("chk_err:ocupado"); return; }
  for (int i = 0; i < 3; i++) chkStats[i].reset();
  chkOut = &s;
  chkMode = CHK_CENTER;
  s.println("chk_center:iniciado - soltar roll/pitch/yaw en el centro y no tocar (3 s)");
}

void startThrottleCheck(Stream &s) {
  if (isArmed())            { s.println("chk_err:armado"); return; }
  if (chkMode != CHK_NONE)  { s.println("chk_err:ocupado"); return; }
  thrStats.reset();
  chkOut = &s;
  chkMode = CHK_THR;
  chkStartMs = millis();
  chkLastTick = chkStartMs;
  s.println("chk_thr:iniciado - llevar throttle al minimo, al maximo y volver (10 s)");
}

void finishCenterCheck() {
  Stream &s = *chkOut;
  int *centers[3] = {&CH0_CENTER, &CH1_CENTER, &CH3_CENTER};
  const int mins[3] = {CH0_MIN, CH1_MIN, CH3_MIN};
  const int maxs[3] = {CH0_MAX, CH1_MAX, CH3_MAX};
  const char *names[3] = {"roll", "pitch", "yaw"};

  // El EMA reduce el ruido: sigma_filtrado = sigma * sqrt(alpha / (2 - alpha))
  const float sigmaK = sqrtf(alpha / (2.0f - alpha));

  int  worstRec = 0;
  bool moved = false;
  bool shifted = false;
  bool refDrift = false;

  s.println("=== chequeo de centros ===");
  for (int i = 0; i < 3; i++) {
    float mean = chkStats[i].mean();
    float sd = chkStats[i].stddev();
    int pp = chkStats[i].mx - chkStats[i].mn;
    float off = mean - (float)(*centers[i]);
    float half = (off >= 0) ? (float)(maxs[i] - *centers[i]) : (float)(*centers[i] - mins[i]);
    float rcOff = (half > 0) ? off * 819.0f / half : 0.0f;
    int rec = (int)ceilf(fabsf(off) + 3.0f * sd * sigmaK);

    lastMean[i] = mean;
    if (pp > CHK_MOVED_PP) moved = true;
    if (fabsf(off) > 25.0f) shifted = true;
    if (rec > worstRec) worstRec = rec;

    s.printf("%-5s prom=%.1f centro_en_uso=%d desvio=%+.1f cuentas (%+.1f us RC) ruido pp=%d sigma=%.2f dband_min=%d\n",
             names[i], mean, *centers[i], off, rcOff, pp, sd, rec);

    if (refCenter[i] >= 0) {
      float d = mean - (float)refCenter[i];
      s.printf("      ref_guardada=%d deriva=%+.1f cuentas\n", refCenter[i], d);
      if (fabsf(d) > 25.0f) refDrift = true;
    }
  }

  if (moved) {
    lastMeanValid = false;
    s.println("RESULTADO: el stick se movio durante la medicion. Repetir con chk_center.");
    return;
  }
  lastMeanValid = true;

  s.printf("deadband actual=%d, minimo recomendado=%d\n", deadband, worstRec);

  if (shifted) {
    s.println("RESULTADO: centro DESPLAZADO (>25 cuentas). Conviene re-centrar (apply_center) en vez de ampliar el deadband.");
  } else if (worstRec <= 4) {
    s.println("RESULTADO: centros OK. El ruido es minimo, el deadband casi no hace falta (2-5 alcanza).");
  } else if (worstRec <= deadband) {
    s.printf("RESULTADO: OK. El deadband actual (%d) cubre el ruido y el desvio. Podrias bajarlo a ~%d.\n", deadband, worstRec + 2);
  } else if (worstRec <= 60) {
    s.printf("RESULTADO: deadband INSUFICIENTE. Sugerido: set_db:%d\n", worstRec + 2);
  } else {
    s.println("RESULTADO: ruido/desvio muy alto (>60 cuentas). Revisar potenciometro, alimentacion 3.3V o conexiones; un deadband enorme no lo arregla.");
  }
  if (refDrift) {
    s.println("AVISO: deriva >25 cuentas respecto de la referencia guardada (desgaste, temperatura o ajuste mecanico).");
  }
}

void finishThrottleCheck() {
  Stream &s = *chkOut;
  int obsLow  = thrStats.mx;   // raw alto = throttle abajo
  int obsHigh = thrStats.mn;   // raw bajo = throttle arriba

  int lowErr  = obsLow  - CH2_MIN;
  int highErr = obsHigh - CH2_MAX;
  int spanObs = obsLow - obsHigh;
  int spanCal = CH2_MIN - CH2_MAX;
  int midObs  = (obsLow + obsHigh) / 2;
  int midCal  = (CH2_MIN + CH2_MAX) / 2;

  s.println("=== chequeo de throttle ===");
  s.printf("minimo observado (stick abajo): raw=%d  calibrado=%d  dif=%+d -> salida RC=%d (ideal 172)\n",
           obsLow, CH2_MIN, lowErr, map_throttle_channel(obsLow, CH2_MIN, CH2_MAX));
  s.printf("maximo observado (stick arriba): raw=%d  calibrado=%d  dif=%+d -> salida RC=%d (ideal 1811)\n",
           obsHigh, CH2_MAX, highErr, map_throttle_channel(obsHigh, CH2_MIN, CH2_MAX));
  s.printf("recorrido observado=%d  calibrado=%d  (%.1f%%)\n", spanObs, spanCal, 100.0f * spanObs / spanCal);
  s.printf("centro observado=%d  calibrado=%d  desvio=%+d cuentas\n", midObs, midCal, midObs - midCal);

  if (spanObs < (int)(0.8f * spanCal)) {
    s.println("RESULTADO: no se recorrio todo el rango. Repetir con chk_thr moviendo el stick a los dos topes.");
    return;
  }

  bool ok = true;
  if (lowErr < -15) {
    ok = false;
    s.printf("MINIMO: el stick no llega al tope calibrado (%d cuentas). La salida no baja a 172: puede impedir armar. Sugerido CH2_MIN=%d\n", -lowErr, obsLow);
  } else if (lowErr > 15) {
    s.println("MINIMO: el stick pasa del valor calibrado (se recorta, no es problema). Si crece con el tiempo, recalibrar.");
  }
  if (highErr > 15) {
    ok = false;
    s.printf("MAXIMO: el stick no llega al tope calibrado (%d cuentas). Nunca llegas a 1811. Sugerido CH2_MAX=%d\n", highErr, obsHigh);
  } else if (highErr < -15) {
    s.println("MAXIMO: el stick pasa del valor calibrado (se recorta, no es problema). Si crece con el tiempo, recalibrar.");
  }
  if (abs(midObs - midCal) > 40) {
    ok = false;
    s.println("CENTRO: el punto medio del recorrido se desplazo >40 cuentas. Posible desgaste/ajuste de la palanca: recalibrar extremos.");
  }
  if (ok) s.println("RESULTADO: throttle OK, extremos y punto medio dentro de tolerancia.");
  s.printf("Valores sugeridos (con margen %d): CH2_MIN = %d;  CH2_MAX = %d;\n",
           RANGE_MARGIN, obsLow - RANGE_MARGIN, obsHigh + RANGE_MARGIN);
}

void startRangeCheck(Stream &s) {
  if (isArmed())            { s.println("chk_err:armado"); return; }
  if (chkMode != CHK_NONE)  { s.println("chk_err:ocupado"); return; }
  for (int i = 0; i < 4; i++) rangeStats[i].reset();
  rangeN = 0;
  chkOut = &s;
  chkMode = CHK_RANGE;
  chkStartMs = millis();
  chkLastTick = chkStartMs;
  s.println("chk_range:iniciado - mover TODOS los sticks a todos sus topes (esquinas y circulos completos) durante 15 s");
}

// Imprime la lista de constantes lista para pegar en el codigo
void printRangeList(Stream &s) {
  s.println("--- lista para recalibrar (pegar en el codigo) ---");
  s.printf("const int CH0_MIN = %d;\n", sugMin[0]);
  s.printf("const int CH0_MAX = %d;\n", sugMax[0]);
  s.printf("const int CH1_MIN = %d;\n", sugMin[1]);
  s.printf("const int CH1_MAX = %d;\n", sugMax[1]);
  s.printf("const int CH2_MIN = %d;   // throttle abajo (raw alto)\n", sugMin[2]);
  s.printf("const int CH2_MAX = %d;    // throttle arriba (raw bajo)\n", sugMax[2]);
  s.printf("const int CH3_MIN = %d;\n", sugMin[3]);
  s.printf("const int CH3_MAX = %d;\n", sugMax[3]);
  s.printf("(incluyen un margen interno de %d cuentas por extremo)\n", RANGE_MARGIN);
}

// Extremos robustos: se toma la 3ra muestra mas alta / mas baja (descarta 2 picos
// aislados, o sea el tope debe sostenerse >= 60 ms) y se cuenta cuantas muestras
// quedaron junto a ese extremo, para saber si el tope se toco de verdad o de pasada.
void robustExtremes(int ch, int *lo, int *hi, int *nLo, int *nHi) {
  if (rangeN < 3) {
    *lo = rangeStats[ch].mn; *hi = rangeStats[ch].mx; *nLo = 0; *nHi = 0;
    return;
  }
  int hiv[3] = {-1, -1, -1};          // 3 mas altas, orden descendente
  int lov[3] = {5000, 5000, 5000};    // 3 mas bajas, orden ascendente
  for (uint16_t k = 0; k < rangeN; k++) {
    int v = rangeBuf[ch][k];
    if (v > hiv[2]) {
      hiv[2] = v;
      if (hiv[2] > hiv[1]) { int t = hiv[1]; hiv[1] = hiv[2]; hiv[2] = t; }
      if (hiv[1] > hiv[0]) { int t = hiv[0]; hiv[0] = hiv[1]; hiv[1] = t; }
    }
    if (v < lov[2]) {
      lov[2] = v;
      if (lov[2] < lov[1]) { int t = lov[1]; lov[1] = lov[2]; lov[2] = t; }
      if (lov[1] < lov[0]) { int t = lov[0]; lov[0] = lov[1]; lov[1] = t; }
    }
  }
  *hi = hiv[2];
  *lo = lov[2];
  int cHi = 0, cLo = 0;
  for (uint16_t k = 0; k < rangeN; k++) {
    int v = rangeBuf[ch][k];
    if (v >= *hi - RANGE_NEAR) cHi++;
    if (v <= *lo + RANGE_NEAR) cLo++;
  }
  *nHi = cHi;
  *nLo = cLo;
}

void finishRangeCheck() {
  Stream &s = *chkOut;
  const int calMin[4] = {CH0_MIN, CH1_MIN, CH2_MIN, CH3_MIN};
  const int calMax[4] = {CH0_MAX, CH1_MAX, CH2_MAX, CH3_MAX};
  const int centers[4] = {CH0_CENTER, CH1_CENTER, -1, CH3_CENTER};
  const char *names[4] = {"roll", "pitch", "throttle", "yaw"};
  bool incomplete = false;

  s.println("=== chequeo de recorrido (min/max) ===");
  for (int i = 0; i < 4; i++) {
    int absLo = rangeStats[i].mn;
    int absHi = rangeStats[i].mx;
    int lo, hi, nLo, nHi;
    robustExtremes(i, &lo, &hi, &nLo, &nHi);
    if (i == 2) {                     // throttle: el calibrado esta invertido
      sugMin[i] = hi - RANGE_MARGIN;
      sugMax[i] = lo + RANGE_MARGIN;
    } else {
      sugMin[i] = lo + RANGE_MARGIN;
      sugMax[i] = hi - RANGE_MARGIN;
    }
    int spanObs = hi - lo;
    int spanCal = abs(calMax[i] - calMin[i]);
    bool short_ = spanObs < (int)(0.6f * spanCal);
    if (short_) incomplete = true;

    s.printf("%-8s raw min=%d max=%d | recorrido=%d (calibrado=%d, %.0f%%) | dif MIN=%+d MAX=%+d%s\n",
             names[i], lo, hi, spanObs, spanCal, 100.0f * spanObs / spanCal,
             sugMin[i] - calMin[i], sugMax[i] - calMax[i],
             short_ ? "  <-- recorrido incompleto" : "");
    s.printf("         extremo absoluto min=%d max=%d | muestras junto al tope: min=%d max=%d%s\n",
             absLo, absHi, nLo, nHi,
             (nLo < RANGE_MIN_HITS || nHi < RANGE_MIN_HITS) ? "  <-- tope tocado de pasada, medicion poco confiable" : "");
    if (absHi - hi > 60 || lo - absLo > 60) {
      s.println("         AVISO: hay picos aislados muy por fuera del extremo robusto (se descartaron)");
    }

    if (i != 2 && !short_ && (centers[i] <= sugMin[i] || centers[i] >= sugMax[i])) {
      s.printf("         AVISO: el centro en uso (%d) queda fuera del rango medido de %s\n", centers[i], names[i]);
    }
  }

  if (incomplete) {
    lastRangeValid = false;
    s.println("RESULTADO: algun stick no recorrio su rango completo. Repetir con chk_range.");
    return;
  }
  lastRangeValid = true;
  printRangeList(s);
  s.println("Luego de recalibrar: chk_center para verificar centros y deadband.");
}

// Se llama en cada ciclo de 20 ms con las lecturas crudas (sin EMA)
void feedCheck(int rawX, int rawY, int raw2Y, int raw2X) {
  if (chkMode == CHK_NONE) return;

  if (isArmed()) {
    chkOut->println("chk_err:armado - chequeo abortado");
    chkMode = CHK_NONE;
    return;
  }

  if (chkMode == CHK_CENTER) {
    chkStats[0].add(rawX);
    chkStats[1].add(rawY);
    chkStats[2].add(raw2X);
    if (chkStats[0].n >= CHK_CENTER_SAMPLES) {
      chkMode = CHK_NONE;
      finishCenterCheck();
    }
  } else if (chkMode == CHK_THR) {
    thrStats.add(raw2Y);
    uint32_t now = millis();
    uint32_t elapsed = now - chkStartMs;
    if (elapsed >= CHK_THR_MS) {
      chkMode = CHK_NONE;
      finishThrottleCheck();
    } else if (now - chkLastTick >= 2000) {
      chkLastTick = now;
      chkOut->printf("chk_thr:restan %lu s (min raw=%d max raw=%d)\n",
                     (unsigned long)((CHK_THR_MS - elapsed) / 1000), thrStats.mn, thrStats.mx);
    }
  } else if (chkMode == CHK_RANGE) {
    rangeStats[0].add(rawX);
    rangeStats[1].add(rawY);
    rangeStats[2].add(raw2Y);
    rangeStats[3].add(raw2X);
    if (rangeN < RANGE_MAX_SAMPLES) {
      rangeBuf[0][rangeN] = rawX;
      rangeBuf[1][rangeN] = rawY;
      rangeBuf[2][rangeN] = raw2Y;
      rangeBuf[3][rangeN] = raw2X;
      rangeN++;
    }
    uint32_t now = millis();
    uint32_t elapsed = now - chkStartMs;
    if (elapsed >= CHK_RANGE_MS) {
      chkMode = CHK_NONE;
      finishRangeCheck();
    } else if (now - chkLastTick >= 3000) {
      chkLastTick = now;
      chkOut->printf("chk_range:restan %lu s\n",
                     (unsigned long)((CHK_RANGE_MS - elapsed) / 1000));
    }
  }
}

// Devuelve true si el comando fue de chequeo/deadband
bool handleCheckCommand(Stream &s, const String &cmd) {
  if (cmd == "chk_center") { startCenterCheck(s); return true; }
  if (cmd == "chk_thr")    { startThrottleCheck(s); return true; }
  if (cmd == "chk_range")  { startRangeCheck(s); return true; }

  if (cmd == "get_range") {
    if (!lastRangeValid) s.println("range_err:sin_medicion_valida");
    else printRangeList(s);
    return true;
  }

  if (cmd == "chk_cancel") {
    if (chkMode != CHK_NONE) { chkMode = CHK_NONE; s.println("chk_cancel:ok"); }
    else s.println("chk_cancel:nada_en_curso");
    return true;
  }

  if (cmd == "apply_center") {
    if (!lastMeanValid) { s.println("apply_err:sin_medicion_valida"); return true; }
    CH0_CENTER = (int)lroundf(lastMean[0]);
    CH1_CENTER = (int)lroundf(lastMean[1]);
    CH3_CENTER = (int)lroundf(lastMean[2]);
    filteredCh[0] = CH0_CENTER;
    filteredCh[1] = CH1_CENTER;
    filteredCh[3] = CH3_CENTER;
    s.printf("center_applied:%d,%d,%d\n", CH0_CENTER, CH1_CENTER, CH3_CENTER);
    return true;
  }

  if (cmd == "save_ref") {
    if (!lastMeanValid) { s.println("ref_err:sin_medicion_valida"); return true; }
    for (int i = 0; i < 3; i++) refCenter[i] = (int)lroundf(lastMean[i]);
    prefs.putInt("ref0", refCenter[0]);
    prefs.putInt("ref1", refCenter[1]);
    prefs.putInt("ref2", refCenter[2]);
    s.printf("ref_saved:%d,%d,%d\n", refCenter[0], refCenter[1], refCenter[2]);
    return true;
  }

  if (cmd == "get_db") { s.printf("db:%d\n", deadband); return true; }

  if (cmd.startsWith("set_db:")) {
    int v = cmd.substring(7).toInt();
    if (v < 0 || v > 80) { s.println("db_err:rango_0_80"); return true; }
    deadband = v;
    prefs.putInt("db", deadband);
    s.printf("db_ok:%d\n", deadband);
    return true;
  }

  if (cmd == "chk_help") {
    s.println("chk_center | chk_thr | chk_range | get_range | chk_cancel | apply_center | save_ref | set_db:N | get_db");
    return true;
  }
  return false;
}
// =========================================================================

void processCommand(Stream &s, String command) {
  command.trim();

  if (handleCheckCommand(s, command)) return;

  if (command == "get_home" || command == "get_position") {
    s.print("pos:");
    s.print(currentLatitude);
    s.print(",");
    s.println(currentLongitude);
  }
    else if (command.startsWith("set_pid:")) {
    int c1 = command.indexOf(',', 8);
    int c2 = (c1 != -1) ? command.indexOf(',', c1 + 1) : -1;
    int c3 = (c2 != -1) ? command.indexOf(',', c2 + 1) : -1;
    if (c3 == -1) {
      s.println("pid_err:formato");
    } else {
      int c4 = command.indexOf(',', c3 + 1);   // -1 si no viene kff
      int axis = command.substring(8, c1).toInt();
      if (axis < 0 || axis > 2) {
        s.println("pid_err:eje");
      } else if (pidQCount >= 4) {
        s.println("pid_err:ocupado");
      } else {
        PidJob &j = pidQueue[(pidQHead + pidQCount) % 4];
        j.axis = axis;
        j.kp = command.substring(c1 + 1, c2).toFloat();
        j.ki = command.substring(c2 + 1, c3).toFloat();
        if (c4 != -1) {
          j.kd  = command.substring(c3 + 1, c4).toFloat();
          j.kff = command.substring(c4 + 1).toFloat();
        } else {
          j.kd  = command.substring(c3 + 1).toFloat();
          j.kff = pidCache[axis][3];            // sin kff: se conserva el actual
        }
        pidQCount++;
        s.print("pid_queued:"); s.println(axis);
      }
    }
  }
  else if (command.startsWith("get_pid:")) {
    int a = command.substring(8).toInt();
    if (a >= 0 && a <= 2) {
      s.print("pid:"); s.print(a); s.print(",");
      s.print(pidCache[a][0], 4); s.print(",");
      s.print(pidCache[a][1], 4); s.print(",");
      s.print(pidCache[a][2], 4); s.print(",");
      s.println(pidCache[a][3], 4);

    }
  }
  else if (command == "get_telemetry") {
    if (!telemetryValid) {
      s.println("telemetry:sin_datos");
    } else {
      s.print("telemetry:");
      s.print(telemetry.batteryVoltage);  s.print(",");
      s.print(telemetry.batteryCurrent);  s.print(",");
      s.print(telemetry.batteryRemaining); s.print(",");
      s.print(telemetry.gpsLat, 7);  s.print(",");
      s.print(telemetry.gpsLon, 7);  s.print(",");
      s.print(telemetry.gpsSatellites); s.print(",");
      s.print(telemetry.linkQuality); s.print(",");
      s.print(telemetry.linkRSSI1); s.print(",");
      s.println(telemetry.flightMode);
    }
  }
}

void servicePid() {
  if (pidQCount == 0) return;
  PidJob &j = pidQueue[pidQHead];

  if (!pidInFlight) {
    uint8_t lastAck = telemetry.pidAckSeq;
    do { pidSeq++; } while (pidSeq == 0 || pidSeq == lastAck);
    pidInFlight = true;
    pidTries = 0;
  }

  if (telemetry.pidAckSeq == pidSeq) {
    uint8_t st = telemetry.pidAckStatus;
    if (st == 0) {
      pidCache[j.axis][0] = j.kp; pidCache[j.axis][1] = j.ki;
      pidCache[j.axis][2] = j.kd; pidCache[j.axis][3] = j.kff;
      SerialBT.print("pid_ok:"); SerialBT.print(j.axis); SerialBT.print(",");
      SerialBT.print(j.kp, 4); SerialBT.print(","); SerialBT.print(j.ki, 4);
      SerialBT.print(","); SerialBT.print(j.kd, 4);
      SerialBT.print(","); SerialBT.println(j.kff, 4);

    } else {
      SerialBT.print("pid_err:"); SerialBT.print(j.axis);
      SerialBT.println(st == 1 ? ",armado" : st == 2 ? ",rango" : ",eje");
    }
    pidQHead = (pidQHead + 1) % 4; pidQCount--; pidInFlight = false;
    return;
  }

  if (pidTries >= PID_MAX_TRIES) {
    SerialBT.print("pid_err:"); SerialBT.print(j.axis); SerialBT.println(",timeout");
    pidQHead = (pidQHead + 1) % 4; pidQCount--; pidInFlight = false;
    return;
  }

  if (pidTries == 0 || millis() - pidLastTx >= PID_RETRY_MS) {
    pid_packet_t p = {0x03, pidSeq, j.axis, j.kp, j.ki, j.kd, j.kff};
    esp_now_send(broadcastAddress, (uint8_t*)&p, sizeof(p));
    pidTries++;
    pidLastTx = millis();
  }
}
void handleCommands() {
  // 1. Revisar comandos por Bluetooth
  if (SerialBT.available()) {
    String cmd = SerialBT.readStringUntil('\n');
    processCommand(SerialBT, cmd);
  }

  // 2. Revisar comandos idénticos por USB (Serial)
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    processCommand(Serial, cmd);
  }
}
void setup() {
  Serial.begin(115200);

  pinMode(armSwitchPinRight, INPUT_PULLUP);
  analogSetAttenuation(ADC_11db);

  // Parametros persistentes (deadband y centros de referencia)
  prefs.begin("rc", false);
  deadband     = prefs.getInt("db", 18);
  refCenter[0] = prefs.getInt("ref0", -1);
  refCenter[1] = prefs.getInt("ref1", -1);
  refCenter[2] = prefs.getInt("ref2", -1);

  // 1. Inicializar WiFi y ESP-NOW primero
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);

  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    Serial.println("Error inicializando ESP-NOW");
    return;
  }

  esp_now_register_recv_cb(OnDataRecv);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = 1;
  peerInfo.encrypt = false;
  esp_now_add_peer(&peerInfo);

  // 2. Calibración de centros al iniciar. No se acepta si algún stick se mueve
  // o está lejos de donde debería. Tras 5 intentos se usa la referencia guardada
  // (o 2048) para no dejar el emisor trabado sin Bluetooth.
  const int pins[3] = {joyXPin, joyYPin, joy2XPin};
  int centers[3];
  bool centersOk = false;
  for (int intento = 0; intento < 5 && !centersOk; intento++) {
    long sum[3] = {0, 0, 0};
    int lo[3] = {4095, 4095, 4095};
    int hi[3] = {0, 0, 0};
    const int muestras = 200;   // ~1 s
    for (int i = 0; i < muestras; i++) {
      for (int k = 0; k < 3; k++) {
        int v = readAdc(pins[k]);
        sum[k] += v;
        lo[k] = min(lo[k], v);
        hi[k] = max(hi[k], v);
      }
      delay(5);
    }
    centersOk = true;
    for (int k = 0; k < 3; k++) {
      centers[k] = sum[k] / muestras;
      // Con referencia guardada (calibración hecha a mano) se exige estar cerca
      int expected = refCenter[k] >= 0 ? refCenter[k] : 2048;
      int tolerance = refCenter[k] >= 0 ? 120 : 600;
      if (hi[k] - lo[k] > 120 || abs(centers[k] - expected) > tolerance) {
        centersOk = false;
        Serial.printf("Centro %d rechazado: prom=%d pp=%d esperado=%d. Soltar los sticks.\n",
                      k, centers[k], hi[k] - lo[k], expected);
      }
    }
  }

  if (!centersOk) {
    Serial.println("AVISO: centros sin validar, se usa la referencia. Revisar con chk_center.");
    for (int k = 0; k < 3; k++) centers[k] = refCenter[k] >= 0 ? refCenter[k] : 2048;
  }

  CH0_CENTER = centers[0];
  CH1_CENTER = centers[1];
  CH3_CENTER = centers[2];

  filteredCh[0] = CH0_CENTER;
  filteredCh[1] = CH1_CENTER;
  filteredCh[2] = readAdc(joy2YPin);
  filteredCh[3] = CH3_CENTER;

  // Chequeo de sanidad del centro tomado al encender
  const char *names[3] = {"roll", "pitch", "yaw"};
  int bootC[3] = {CH0_CENTER, CH1_CENTER, CH3_CENTER};
  Serial.printf("Centros al inicio: roll=%d pitch=%d yaw=%d | deadband=%d\n", bootC[0], bootC[1], bootC[2], deadband);
  for (int i = 0; i < 3; i++) {
    if (abs(bootC[i] - 2048) > 500) {
      Serial.printf("AVISO: centro %s=%d muy lejos de 2048. Sticks sueltos al encender?\n", names[i], bootC[i]);
    }
    if (refCenter[i] >= 0 && abs(bootC[i] - refCenter[i]) > 25) {
      Serial.printf("AVISO: centro %s deriva %+d cuentas respecto a la referencia (%d)\n", names[i], bootC[i] - refCenter[i], refCenter[i]);
    }
  }

  // 3. Inicializar Bluetooth al final del setup para evitar bloqueos de Bluedroid
  SerialBT.begin("PicoDrone-Control");
  Serial.println("Bluetooth iniciado correctamente como 'PicoDrone-Control' (chk_help para comandos)");
}

unsigned long lastSendTime = 0;

void loop() {
  handleCommands();
  servicePid();

  if (millis() - lastSendTime >= 20) {
    rc_packet_t packet;
    packet.type = 0x01;

    int rawX  = readAdc(joyXPin);
    int rawY  = readAdc(joyYPin);
    int raw2Y = readAdc(joy2YPin);
    int raw2X = readAdc(joy2XPin);

    // Rutinas de chequeo (usan lecturas crudas, sin filtrar)
    feedCheck(rawX, rawY, raw2Y, raw2X);

    filteredCh[0] = (alpha * rawX)  + ((1.0f - alpha) * filteredCh[0]);
    filteredCh[1] = (alpha * rawY)  + ((1.0f - alpha) * filteredCh[1]);
    filteredCh[2] = (alpha * raw2Y) + ((1.0f - alpha) * filteredCh[2]);
    filteredCh[3] = (alpha * raw2X) + ((1.0f - alpha) * filteredCh[3]);

    packet.ch[0] = map_rc_channel_advanced((int)filteredCh[0], CH0_MIN, CH0_MAX, CH0_CENTER);
    packet.ch[1] = map_rc_channel_advanced((int)filteredCh[1], CH1_MIN, CH1_MAX, CH1_CENTER);
    packet.ch[2] = map_throttle_channel((int)filteredCh[2], CH2_MIN, CH2_MAX);
    packet.ch[3] = map_rc_channel_advanced((int)filteredCh[3], CH3_MIN, CH3_MAX, CH3_CENTER);
    packet.ch[4] = read_arm_switch_channel();

    for (int i = 5; i < 16; i++) {
      packet.ch[i] = 992;
    }

    esp_now_send(broadcastAddress, (uint8_t*)&packet, sizeof(packet));
    lastSendTime = millis();
  }
}
