/*
 * Salinity Sensing Platform — Rev 1.3 (Baseline Prototype)
 * Author: Vishesh Goyal | Science Olympiad Detector Building (2nd Place State)
 *
 * Reads 0–5000 ppm NaCl, within 500 ppm once calibrated.
 *
 * Hardware Match (Rev 1.3 Schematic):
 *   - 2-lead conductivity probe (J1): Lead 1 -> A0 (with 10k pull-up to +5V), Lead 2 -> GND
 *   - Arduino Uno internal 10-bit ADC (A0, unfiltered USB +5V reference)
 *   - Zone Indicator LEDs (220 ohm series resistors):
 *       D7 = LED_LOW  (Red)   : 0    .. 1500 ppm NaCl
 *       D8 = LED_MID  (Green) : 1501 .. 3500 ppm NaCl
 *       D9 = LED_HIGH (Blue)  : 3501 .. 5000 ppm NaCl
 *
 * Calibration (Serial Monitor at 115200, line ending "Newline"):
 *   Put the probe in plain water and send "C 0", then "C 500", "C 1000" ... "C 5000" in each standard.
 *   Keep standards and samples at the same temperature: conductivity changes about 2% per degree C.
 *
 * Known Baseline Limitations Addressed in Rev 3.4:
 *   - One 4.89 mV ADC step is worth several hundred ppm near 5000 ppm, because the probe voltage flattens out
 *   - Unfiltered USB 5V rail adds ripple and quantization noise
 *   - Direct probe connection to A0 lacks ESD/EMI protection and high-Z buffering
 */

#include <Arduino.h>
#include <EEPROM.h>

// ---- Pin Map (Matches Rev 1.3 Schematic) ----
constexpr uint8_t PIN_PROBE_A0 = A0;
constexpr uint8_t PIN_LED_LOW  = 7;   // Red
constexpr uint8_t PIN_LED_MID  = 8;   // Green
constexpr uint8_t PIN_LED_HIGH = 9;   // Blue

// ---- Sampling & Reference Constants ----
constexpr float    VREF_USB_V   = 5.00f;
constexpr uint8_t  NUM_SAMPLES  = 32;   // 32x oversampling per burst
constexpr uint8_t  NUM_BURSTS   = 4;    // Bursts averaged per reading
constexpr uint8_t  SAMPLE_MS    = 5;

// ---- Competition Zone Thresholds (ppm NaCl) ----
constexpr int LOW_MAX_PPM = 1500;
constexpr int MID_MAX_PPM = 3500;

// Probe voltage as a fraction of the 5 V rail. The ADC uses the same rail, so slow rail drift cancels.
bool readRatio(float &r) {
  uint32_t sum = 0;
  // Discard first reading after mux switch to allow S&H cap settling
  (void)analogRead(PIN_PROBE_A0);
  delay(2);
  for (uint8_t i = 0; i < NUM_BURSTS * NUM_SAMPLES; i++) {
    sum += analogRead(PIN_PROBE_A0);
    delay(SAMPLE_MS);
  }
  const float counts = static_cast<float>(sum) / (NUM_BURSTS * NUM_SAMPLES);
  r = (counts + 0.5f) / 1024.0f;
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
  if (!addStandard(static_cast<uint16_t>(ppm), conductanceRatio(r))) {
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
  digitalWrite(PIN_LED_LOW,  (ppm <= LOW_MAX_PPM) ? HIGH : LOW);
  digitalWrite(PIN_LED_MID,  (ppm > LOW_MAX_PPM && ppm <= MID_MAX_PPM) ? HIGH : LOW);
  digitalWrite(PIN_LED_HIGH, (ppm > MID_MAX_PPM) ? HIGH : LOW);
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED_LOW,  OUTPUT);
  pinMode(PIN_LED_MID,  OUTPUT);
  pinMode(PIN_LED_HIGH, OUTPUT);
  loadCalibration();
  Serial.println(F("Salinity Detector Rev 1.3 (Baseline 10-bit ADC) Ready"));
  printStandards();
  Serial.println(F("voltage_V,salinity_ppm"));
}

void loop() {
  readCommands();

  float r;
  readRatio(r);
  const int ppm = static_cast<int>(ratioToPpm(conductanceRatio(r)) + 0.5f);
  updateZoneLeds(ppm);

  Serial.print(r * VREF_USB_V, 4);
  Serial.print(',');
  Serial.println(ppm);
}
