/*
 * Salinity Sensing Platform — Rev 1.3 (Baseline Prototype)
 * Author: Vishesh Goyal | Science Olympiad Detector Building (2nd Place State)
 *
 * Hardware Match (Rev 1.3 Schematic):
 *   - 2-lead conductivity probe (J1): Lead 1 -> A0 (with 10k pull-up to +5V), Lead 2 -> GND
 *   - Arduino Uno internal 10-bit ADC (A0, unfiltered USB +5V reference)
 *   - Zone Indicator LEDs (220 ohm series resistors):
 *       D7 = LED_LOW  (Red)   : 0    .. 1500 ppm NaCl
 *       D8 = LED_MID  (Green) : 1501 .. 3500 ppm NaCl
 *       D9 = LED_HIGH (Blue)  : 3501 .. 5000 ppm NaCl
 *
 * Known Baseline Limitations Addressed in Rev 3.4:
 *   - Unfiltered USB 5V rail causes reference drift and quantization noise (~4.89 mV/LSB)
 *   - Direct probe connection to A0 lacks ESD/EMI protection and high-Z buffering
 */

#include <Arduino.h>

// ---- Pin Map (Matches Rev 1.3 Schematic) ----
constexpr uint8_t PIN_PROBE_A0 = A0;
constexpr uint8_t PIN_LED_LOW  = 7;   // Red
constexpr uint8_t PIN_LED_MID  = 8;   // Green
constexpr uint8_t PIN_LED_HIGH = 9;   // Blue

// ---- Sampling & Reference Constants ----
constexpr float   VREF_USB_V   = 5.00f;
constexpr uint8_t NUM_SAMPLES  = 32;
constexpr uint8_t SAMPLE_MS    = 5;

// ---- Empirical Quadratic Calibration: ppm = A*V^2 + B*V + C ----
// Replace with lab-fitted coefficients from known NaCl standards (0–5000 ppm)
constexpr float CAL_A =  185.0f;
constexpr float CAL_B = -1650.0f;
constexpr float CAL_C =  5450.0f;

// ---- Competition Zone Thresholds (ppm NaCl) ----
constexpr int LOW_MAX_PPM = 1500;
constexpr int MID_MAX_PPM = 3500;

float readProbeVoltageAvg() {
  uint32_t sum = 0;
  // Discard first reading after mux switch to allow S&H cap settling
  (void)analogRead(PIN_PROBE_A0);
  delay(2);

  for (uint8_t i = 0; i < NUM_SAMPLES; i++) {
    sum += analogRead(PIN_PROBE_A0);
    delay(SAMPLE_MS);
  }
  float avgCounts = static_cast<float>(sum) / static_cast<float>(NUM_SAMPLES);
  return (avgCounts / 1023.0f) * VREF_USB_V;
}

int voltageToPpm(float v) {
  float ppm = (CAL_A * v * v) + (CAL_B * v) + CAL_C;
  return static_cast<int>(constrain(round(ppm), 0.0f, 5000.0f));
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
  Serial.println(F("Salinity Detector Rev 1.3 (Baseline 10-bit ADC) Ready"));
  Serial.println(F("voltage_V,salinity_ppm"));
}

void loop() {
  float voltage = readProbeVoltageAvg();
  int   ppm     = voltageToPpm(voltage);

  updateZoneLeds(ppm);

  Serial.print(voltage, 4);
  Serial.print(',');
  Serial.println(ppm);

  delay(500);
}
