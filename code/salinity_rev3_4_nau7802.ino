/*
 * Salinity Sensing Platform — Rev 3.4 (Noise-Hardened NAU7802 24-Bit Front-End)
 * Author: Vishesh Goyal | Science Olympiad Detector Building (2nd Place State)
 *
 * Reads 0–5000 ppm NaCl, within 10 ppm once calibrated.
 *
 * Hardware Match (Rev 3.4 Schematic):
 *   - Power: 5V_IN -> F1 (500mA PTC) -> D1 (1N5819 Schottky) -> C1/C2 -> +5V_REG
 *   - Probe Excitation (Ratiometric): NAU7802 AVDD (3.0V LDO) -> R_ref (10k 0.1%) -> Probe -> STAR GND
 *   - Protection & Conditioning: D2 (PESD5V0 TVS) -> FB1 (600R@100MHz) -> U1A (MCP6002 buffer) -> RC LPF (10k/1uF, fc=15.9Hz)
 *   - External ADC: U2 Nuvoton NAU7802 (24-bit Delta-Sigma, I2C addr 0x2A, returns signed int32_t)
 *       SDA -> A4, SCL -> A5 (4.7k pull-ups), DRDY -> D2
 *       VIN1P <- RC Filter Out, VIN1N <- STAR GND (Single-ended, PGA=1x bypassed, 10 SPS for -90 dB 50/60 Hz rejection)
 *   - Zone Indicator LEDs (Zero pin conflict with I2C):
 *       D7 = LED_LOW  (Red)
 *       D8 = LED_MID  (Green)
 *       D9 = LED_HIGH (Blue)
 *
 * Calibration (Serial Monitor at 115200, line ending "Newline"):
 *   Put the probe in plain water and send "C 0", then "C 500", "C 1000" ... "C 5000" in each standard.
 *   Keep standards and samples at the same temperature: conductivity changes about 2% per degree C,
 *   which is 100 ppm per degree at 5000 ppm.
 */

#include <Arduino.h>
#include <EEPROM.h>
#include <Wire.h>
#include <Adafruit_NAU7802.h>

// ---- Pin Map (Matches Rev 3.4 Schematic) ----
constexpr uint8_t PIN_NAU_DRDY = 2;
constexpr uint8_t PIN_LED_LOW  = 7;   // Red
constexpr uint8_t PIN_LED_MID  = 8;   // Green
constexpr uint8_t PIN_LED_HIGH = 9;   // Blue

// ---- NAU7802 Full-Scale Conversion Constants ----
// Single-ended input on VIN1P with VIN1N = AVSS (0V), PGA = 1x.
// 24-bit signed two's complement: +2^23 counts = +0.5 * VREF, and VREF = AVDD also drives the probe divider.
// So counts give V_probe / AVDD directly, and AVDD drift cancels.
constexpr float   AVDD_NOMINAL_V   = 3.000f;
constexpr float   ADC_MAX_COUNTS   = 8388608.0f;   // 2^23
constexpr float   RATIO_LIMIT      = 0.4999f;      // Probe above half of AVDD: almost plain water
constexpr uint8_t CAL_ATTEMPTS     = 5;
constexpr uint8_t BURST_SAMPLES    = 16;
constexpr uint8_t TRIM_EACH_SIDE   = 3;            // Discard 3 lowest + 3 highest (trimmed mean)
constexpr uint16_t DRDY_TIMEOUT_MS = 300;

// ---- Zone Thresholds with Hysteresis (Prevents LED Flicker at Boundaries) ----
constexpr int LOW_MAX_PPM  = 1500;
constexpr int MID_MAX_PPM  = 3500;
constexpr int HYST_PPM     = 20;

enum SalinityZone : uint8_t { ZONE_LOW = 0, ZONE_MID = 1, ZONE_HIGH = 2 };
SalinityZone currentZone = ZONE_LOW;

Adafruit_NAU7802 nau;

void sortInt32(int32_t *arr, uint8_t n) {
  for (uint8_t i = 1; i < n; i++) {
    int32_t key = arr[i];
    int8_t j = i - 1;
    while (j >= 0 && arr[j] > key) {
      arr[j + 1] = arr[j];
      j--;
    }
    arr[j + 1] = key;
  }
}

bool readSampleTimeout(int32_t &outRaw) {
  uint32_t t0 = millis();
  while (!nau.available()) {
    if (millis() - t0 > DRDY_TIMEOUT_MS) {
      return false;
    }
    delay(1);
  }
  outRaw = nau.read();
  return true;
}

bool readTrimmedMeanRaw(int32_t &meanRaw) {
  int32_t buf[BURST_SAMPLES];
  for (uint8_t i = 0; i < BURST_SAMPLES; i++) {
    if (!readSampleTimeout(buf[i])) {
      return false;
    }
  }
  sortInt32(buf, BURST_SAMPLES);

  int64_t sum = 0;
  uint8_t kept = 0;
  for (uint8_t i = TRIM_EACH_SIDE; i < (BURST_SAMPLES - TRIM_EACH_SIDE); i++) {
    sum += buf[i];
    kept++;
  }
  meanRaw = static_cast<int32_t>(sum / kept);
  return true;
}

// Probe voltage as a fraction of AVDD
bool readRatio(float &r) {
  int32_t raw;
  if (!readTrimmedMeanRaw(raw)) return false;
  r = 0.5f * static_cast<float>(raw) / ADC_MAX_COUNTS;
  return true;
}

// ---- Calibration ----
// The probe and R_ref form a divider, so r = V_probe / V_excitation gives the conductance ratio
//   G = R_ref / R_probe = (1 - r) / r
// which rises almost in step with ppm. What is left is Kohlrausch's law: ppm / G is nearly a straight
// line against sqrt(G). Interpolating on that line adds only a few ppm of error between standards.
constexpr uint8_t  MAX_STANDARDS = 12;
constexpr uint16_t MAX_PPM       = 5000;
constexpr uint16_t CAL_MAGIC     = 0x5A17;
constexpr uint8_t  CAL_READINGS  = 4;          // Readings averaged for each standard

struct Calibration {
  uint16_t magic;
  uint8_t  count;                              // Standards stored, in rising ppm order
  float    blankG;                             // G of plain water (the "C 0" standard)
  uint16_t ppm[MAX_STANDARDS];
  float    g[MAX_STANDARDS];
  uint8_t  checksum;
};

// Used until you calibrate. Computed from published NaCl conductivity at 25 C for a probe with a cell
// constant of 0.40 /cm. This is NOT measured data: a real probe needs its own standards.
const Calibration DEFAULT_CAL = {
  CAL_MAGIC, 5, 0.0f,
  {500, 1000, 2000, 3500, 5000},
  {25.44f, 49.72f, 96.56f, 164.26f, 230.21f}, 0
};

Calibration cal;                               // Your standards, kept in EEPROM

uint8_t calChecksum(const Calibration &c) {
  const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&c);
  const uint8_t length = reinterpret_cast<const uint8_t *>(&c.checksum) - bytes;
  uint8_t sum = 0xA5;
  for (uint8_t i = 0; i < length; i++) {
    sum = static_cast<uint8_t>((sum << 1) | (sum >> 7)) ^ bytes[i];
  }
  return sum;
}

void clearCalibration() {
  memset(&cal, 0, sizeof(cal));
  cal.magic = CAL_MAGIC;
}

void loadCalibration() {
  EEPROM.get(0, cal);
  if (cal.magic != CAL_MAGIC || cal.count > MAX_STANDARDS || cal.checksum != calChecksum(cal)) {
    clearCalibration();
  }
}

void saveCalibration() {
  cal.checksum = calChecksum(cal);
  EEPROM.put(0, cal);
}

float conductanceRatio(float r) {
  r = constrain(r, 0.0002f, 1.0f);
  return (1.0f - r) / r;
}

float ratioToPpm(float g) {
  const Calibration &t = cal.count > 0 ? cal : DEFAULT_CAL;
  g -= t.blankG;
  if (g <= 0.0f) return 0.0f;

  // Find the two standards around g. Beyond either end, the nearest pair is extended.
  const uint8_t last = t.count - 1;
  uint8_t hi = last > 0 ? 1 : 0;
  while (hi < last && g > t.g[hi] - t.blankG) hi++;
  const uint8_t lo = hi > 0 ? hi - 1 : 0;

  const float gLo = t.g[lo] - t.blankG;
  float ppmPerG = t.ppm[lo] / gLo;
  if (hi > lo) {
    const float gHi = t.g[hi] - t.blankG;
    ppmPerG += (t.ppm[hi] / gHi - ppmPerG) * (sqrt(g) - sqrt(gLo)) / (sqrt(gHi) - sqrt(gLo));
  }
  const float ppm = g * ppmPerG;
  return constrain(ppm, 0.0f, static_cast<float>(MAX_PPM));
}

// Adds or replaces one standard. Refuses it if G would not rise with ppm, which means a mixed-up cup.
bool addStandard(uint16_t ppm, float g) {
  Calibration next = cal;
  if (ppm == 0) {
    next.blankG = g;
  } else {
    uint8_t at = 0;
    while (at < next.count && next.ppm[at] < ppm) at++;
    if (at == next.count || next.ppm[at] != ppm) {
      if (next.count == MAX_STANDARDS) return false;
      for (uint8_t i = next.count; i > at; i--) {
        next.ppm[i] = next.ppm[i - 1];
        next.g[i]   = next.g[i - 1];
      }
      next.count++;
    }
    next.ppm[at] = ppm;
    next.g[at]   = g;
  }
  float previous = next.blankG;
  for (uint8_t i = 0; i < next.count; i++) {
    if (next.g[i] <= previous) return false;
    previous = next.g[i];
  }
  cal = next;
  saveCalibration();
  return true;
}

// ---- Serial Commands ----
//   C <ppm>  store the cup the probe is in as a standard, e.g. "C 0", "C 500" ... "C 5000"
//   P        print the stored standards
//   R        erase them and go back to the default table
void printStandards() {
  if (cal.count == 0) {
    Serial.println(F("# No salt standards stored: using the computed default table. Calibrate before trusting readings."));
    return;
  }
  Serial.print(F("# Standards (ppm=G): 0="));
  Serial.print(cal.blankG, 3);
  for (uint8_t i = 0; i < cal.count; i++) {
    Serial.print(F(", "));
    Serial.print(cal.ppm[i]);
    Serial.print('=');
    Serial.print(cal.g[i], 3);
  }
  Serial.println();
}

void storeStandard(const char *text) {
  char *end;
  const long ppm = strtol(text, &end, 10);
  if (end == text || *end != '\0' || ppm < 0 || ppm > static_cast<long>(MAX_PPM)) {
    Serial.println(F("ERROR: use C <ppm>, from 0 to 5000"));
    return;
  }
  float sum = 0.0f;
  for (uint8_t i = 0; i < CAL_READINGS; i++) {
    float r;
    if (!readRatio(r)) {
      Serial.println(F("ERROR: no reading, standard not stored"));
      return;
    }
    sum += r;
  }
  const float r = sum / CAL_READINGS;
  // Plain water can sit above the ADC's range. That is fine for the blank, but not for a real standard.
  const bool tooWeak = r >= RATIO_LIMIT;
  if (tooWeak && ppm > 0) {
    Serial.println(F("ERROR: reading looks like plain water, not stored. Check the cup and the probe"));
    return;
  }
  if (!addStandard(static_cast<uint16_t>(ppm), tooWeak ? 0.0f : conductanceRatio(r))) {
    Serial.println(F("ERROR: reading does not fit between the other standards, not stored. Check the cup, rinse and retry"));
    return;
  }
  Serial.print(F("# Stored "));
  Serial.print(ppm);
  Serial.println(F(" ppm"));
  printStandards();
}

void runCommand(const char *line) {
  if (line[0] == 'C' && line[1] == ' ') {
    storeStandard(line + 2);
  } else if (strcmp(line, "P") == 0) {
    printStandards();
  } else if (strcmp(line, "R") == 0) {
    clearCalibration();
    saveCalibration();
    printStandards();
  } else {
    Serial.println(F("ERROR: commands are C <ppm>, P and R"));
  }
}

void readCommands() {
  static char line[16];
  static uint8_t length = 0;
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      const bool tooLong = length >= sizeof(line);
      if (!tooLong) line[length] = '\0';
      if (length > 0) runCommand(tooLong ? "" : line);
      length = 0;
    } else if (length < sizeof(line)) {
      line[length++] = c;
    }
  }
}

void updateZoneLeds(int ppm) {
  switch (currentZone) {
    case ZONE_LOW:
      if (ppm > LOW_MAX_PPM + HYST_PPM) currentZone = (ppm > MID_MAX_PPM + HYST_PPM) ? ZONE_HIGH : ZONE_MID;
      break;
    case ZONE_MID:
      if (ppm <= LOW_MAX_PPM - HYST_PPM)      currentZone = ZONE_LOW;
      else if (ppm > MID_MAX_PPM + HYST_PPM)  currentZone = ZONE_HIGH;
      break;
    case ZONE_HIGH:
      if (ppm <= MID_MAX_PPM - HYST_PPM) currentZone = (ppm <= LOW_MAX_PPM - HYST_PPM) ? ZONE_LOW : ZONE_MID;
      break;
  }

  digitalWrite(PIN_LED_LOW,  (currentZone == ZONE_LOW)  ? HIGH : LOW);
  digitalWrite(PIN_LED_MID,  (currentZone == ZONE_MID)  ? HIGH : LOW);
  digitalWrite(PIN_LED_HIGH, (currentZone == ZONE_HIGH) ? HIGH : LOW);
}

void blinkFaultPattern() {
  for (uint8_t k = 0; k < 3; k++) {
    digitalWrite(PIN_LED_LOW, HIGH);
    digitalWrite(PIN_LED_MID, LOW);
    digitalWrite(PIN_LED_HIGH, HIGH);
    delay(150);
    digitalWrite(PIN_LED_LOW, LOW);
    digitalWrite(PIN_LED_HIGH, LOW);
    delay(150);
  }
}

void haltWithFault(const __FlashStringHelper *message) {
  Serial.println(message);
  while (true) { blinkFaultPattern(); }
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(100000);  // Standard 100 kHz I2C for high noise immunity

  pinMode(PIN_NAU_DRDY, INPUT);
  pinMode(PIN_LED_LOW,  OUTPUT);
  pinMode(PIN_LED_MID,  OUTPUT);
  pinMode(PIN_LED_HIGH, OUTPUT);
  loadCalibration();

  if (!nau.begin()) {
    haltWithFault(F("ERROR: NAU7802 not detected on I2C (0x2A). Check wiring/pull-ups."));
  }

  // Ratiometric 3.0V internal LDO, 10 SPS (-90 dB 50/60 Hz rejection), 1x gain. The probe voltage drops to
  // about 10 mV at 5000 ppm. That is below the PGA's input range, so the PGA is bypassed.
  if (!nau.setLDO(NAU7802_3V0) || !nau.setGain(NAU7802_GAIN_1) || !nau.setPGABypass(true) ||
      !nau.setRate(NAU7802_RATE_10SPS)) {
    haltWithFault(F("ERROR: NAU7802 setup failed"));
  }

  // Run internal offset & gain calibration and flush initial settling conversions
  uint8_t attempts = 0;
  while (!nau.calibrate(NAU7802_CALMOD_INTERNAL)) {
    if (++attempts == CAL_ATTEMPTS) {
      haltWithFault(F("ERROR: NAU7802 internal calibration failed"));
    }
    delay(100);
  }
  for (uint8_t i = 0; i < 10; i++) {
    int32_t dummy = 0;
    readSampleTimeout(dummy);
  }

  Serial.println(F("Salinity Detector Rev 3.4 (NAU7802 24-bit I2C) Ready"));
  printStandards();
  Serial.println(F("probe_ratio,voltage_V,salinity_ppm,zone"));
}

void loop() {
  readCommands();

  float r;
  if (!readRatio(r)) {
    Serial.println(F("WARN: NAU7802 conversion timeout"));
    blinkFaultPattern();
    return;
  }

  // Above RATIO_LIMIT the ADC is at full scale, so the water holds between 0 ppm and the value at the
  // limit (about 20 ppm for this probe). The middle of that range is the closest estimate.
  const float salinity = r < RATIO_LIMIT ? ratioToPpm(conductanceRatio(r)) : 0.5f * ratioToPpm(conductanceRatio(RATIO_LIMIT));
  const int ppm = static_cast<int>(salinity + 0.5f);
  updateZoneLeds(ppm);

  // Round displayed ppm to nearest 10 ppm (matches competition calibration spec)
  const int ppmRounded = ((ppm + 5) / 10) * 10;

  Serial.print(r, 6);
  Serial.print(',');
  Serial.print(r * AVDD_NOMINAL_V, 5);
  Serial.print(',');
  Serial.print(ppmRounded);
  Serial.print(',');
  Serial.println(currentZone == ZONE_LOW ? F("LOW") : (currentZone == ZONE_MID ? F("MID") : F("HIGH")));
}
