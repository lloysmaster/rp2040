// PicoDrone-Control: version USB serial (sin Bluetooth)
//
// Trama binaria de 11 bytes, little-endian, enviada por Serial a 921600 baud:
//   [0]     0xAA          cabecera / sincronismo
//   [1..2]  Roll          int16  (-32767..32767)
//   [3..4]  Pitch         int16
//   [5..6]  Yaw           int16
//   [7..8]  Throttle      int16
//   [9]     Botones       bit0 = switch de armado
//   [10]    CRC8          poly 0x07 sobre bytes [1..9]
//
// IMPORTANTE: no se imprime texto por Serial, para no corromper la trama.

#include <Arduino.h>

// --- Pines ---
const int joyXPin  = 34;  // CH0: Roll
const int joyYPin  = 35;  // CH1: Pitch
const int joy2XPin = 32;  // CH3: Yaw
const int joy2YPin = 33;  // CH2: Throttle
const int armSwitchPinRight = 26;

// --- Serial / trama ---
const unsigned long SERIAL_BAUD = 921600;
const uint8_t  FRAME_HEADER = 0xAA;
const uint8_t  FRAME_LEN    = 11;
const unsigned long SEND_PERIOD_US = 4000;  // 250 Hz (el ADC del ESP32 limita el resto)

// =========================================================================
// CALIBRACION DE EXTREMOS
// =========================================================================
const int CH0_MIN = 3515;
const int CH0_MAX = 495;
const int CH1_MIN = 926;
const int CH1_MAX = 4006;
const int CH2_MIN = 3345;   // throttle abajo (raw alto)
const int CH2_MAX = 521;    // throttle arriba (raw bajo)
const int CH3_MIN = 551;
const int CH3_MAX = 3566;

int CH0_CENTER = 2048;
int CH1_CENTER = 2048;
int CH3_CENTER = 2048;

// Filtro EMA
float filteredCh[4] = {0, 0, 0, 0};
const float alpha = 0.3f;

// --- CRC8 (poly 0x07) ---
uint8_t crc8(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0;
  while (len--) {
    crc ^= *data++;
    for (uint8_t i = 0; i < 8; i++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

// --- Mapeos (-32767..32767) ---
int16_t map_axis_advanced(int raw, int minRaw, int maxRaw, int centerRaw) {
  const int deadzone = 18;
  if (abs(raw - centerRaw) <= deadzone) raw = centerRaw;

  long out = 0;
  if (raw < centerRaw) {
    out = map(raw, minRaw < centerRaw ? minRaw : maxRaw, centerRaw, -32767, 0);
  } else if (raw > centerRaw) {
    out = map(raw, centerRaw, maxRaw > centerRaw ? maxRaw : minRaw, 0, 32767);
  }
  return (int16_t)constrain(out, -32767, 32767);
}

int16_t map_throttle(int raw, int minRaw, int maxRaw) {
  if (minRaw < maxRaw) raw = constrain(raw, minRaw, maxRaw);
  else                 raw = constrain(raw, maxRaw, minRaw);
  return (int16_t)constrain((long)map(raw, minRaw, maxRaw, -32767, 32767), -32767, 32767);
}

inline void putI16(uint8_t *p, int16_t v) {
  p[0] = (uint8_t)(v & 0xFF);
  p[1] = (uint8_t)((uint16_t)v >> 8);
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  pinMode(armSwitchPinRight, INPUT_PULLUP);
  analogSetAttenuation(ADC_11db);

  // Calibracion automatica de centro (Roll, Pitch, Yaw): sticks libres al encender
  long sumX = 0, sumY = 0, sum2X = 0;
  const int muestras = 50;
  for (int i = 0; i < muestras; i++) {
    sumX  += analogRead(joyXPin);
    sumY  += analogRead(joyYPin);
    sum2X += analogRead(joy2XPin);
    delay(5);
  }
  CH0_CENTER = sumX / muestras;
  CH1_CENTER = sumY / muestras;
  CH3_CENTER = sum2X / muestras;

  filteredCh[0] = CH0_CENTER;
  filteredCh[1] = CH1_CENTER;
  filteredCh[2] = analogRead(joy2YPin);
  filteredCh[3] = CH3_CENTER;
}

unsigned long lastSendUs = 0;

void loop() {
  unsigned long now = micros();
  if (now - lastSendUs < SEND_PERIOD_US) return;
  lastSendUs = now;

  int rawX  = analogRead(joyXPin);   // Roll
  int rawY  = analogRead(joyYPin);   // Pitch
  int raw2Y = analogRead(joy2YPin);  // Throttle
  int raw2X = analogRead(joy2XPin);  // Yaw

  filteredCh[0] = alpha * rawX  + (1.0f - alpha) * filteredCh[0];
  filteredCh[1] = alpha * rawY  + (1.0f - alpha) * filteredCh[1];
  filteredCh[2] = alpha * raw2Y + (1.0f - alpha) * filteredCh[2];
  filteredCh[3] = alpha * raw2X + (1.0f - alpha) * filteredCh[3];

  int16_t roll     = -map_axis_advanced((int)filteredCh[0], CH0_MIN, CH0_MAX, CH0_CENTER);
  int16_t pitch    = -map_axis_advanced((int)filteredCh[1], CH1_MIN, CH1_MAX, CH1_CENTER);
  int16_t yaw      =  map_axis_advanced((int)filteredCh[3], CH3_MIN, CH3_MAX, CH3_CENTER);
  int16_t throttle = -map_throttle((int)filteredCh[2], CH2_MIN, CH2_MAX);

  uint8_t buttons = (digitalRead(armSwitchPinRight) == LOW) ? 0x01 : 0x00;

  uint8_t frame[FRAME_LEN];
  frame[0] = FRAME_HEADER;
  putI16(&frame[1], roll);
  putI16(&frame[3], pitch);
  putI16(&frame[5], yaw);
  putI16(&frame[7], throttle);
  frame[9]  = buttons;
  frame[10] = crc8(&frame[1], 9);

  Serial.write(frame, FRAME_LEN);  // un solo write = una sola transferencia
}
