// Reconstructed Reference Implementation — Science Olympiad Detector Building (2024–2025 Rules)
// NOTE: Original competition sketch was lost. This is a clean reference implementation
// matching the 2024–2025 rules (0–5000 ppm NaCl, voltage + ppm readout, 3 zone LEDs).

const int PROBE_PIN = A0;       // Analog input from conductivity / ORP probe divider
const int LED_RED   = 9;        // Low concentration zone LED
const int LED_GREEN = 10;       // Mid concentration zone LED
const int LED_BLUE  = 11;       // High concentration zone LED

const float VREF = 5.0;         // Arduino Uno/Nano analog reference (V)
const int   SAMPLES = 32;       // Oversampling count to reduce noise

// Empirical calibration coefficients (replace with your probe's measured fit)
// Model: ppm = a * V^2 + b * V + c   (clamped to 0–5000 ppm)
const float CAL_A = 0.0;
const float CAL_B = 1000.0;
const float CAL_C = 0.0;

// Zone thresholds (ppm) — adjust to match competition-assigned zones
const int LOW_MAX_PPM = 1500;
const int MID_MAX_PPM = 3500;

float readVoltageAveraged() {
  long sum = 0;
  for (int i = 0; i < SAMPLES; i++) {
    sum += analogRead(PROBE_PIN);
    delay(5);
  }
  float rawAvg = (float)sum / SAMPLES;
  return (rawAvg / 1023.0) * VREF;
}

int voltageToPpm(float v) {
  float ppm = (CAL_A * v * v) + (CAL_B * v) + CAL_C;
  if (ppm < 0) ppm = 0;
  if (ppm > 5000) ppm = 5000;
  return (int)(ppm + 0.5);
}

void updateZoneLeds(int ppm) {
  digitalWrite(LED_RED,   ppm <= LOW_MAX_PPM ? HIGH : LOW);
  digitalWrite(LED_GREEN, (ppm > LOW_MAX_PPM && ppm <= MID_MAX_PPM) ? HIGH : LOW);
  digitalWrite(LED_BLUE,  ppm > MID_MAX_PPM ? HIGH : LOW);
}

void setup() {
  Serial.begin(9600);
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
}

void loop() {
  float voltage = readVoltageAveraged();
  int ppm = voltageToPpm(voltage);
  updateZoneLeds(ppm);

  Serial.print("Voltage: ");
  Serial.print(voltage, 3);
  Serial.print(" V  |  NaCl: ");
  Serial.print(ppm);
  Serial.println(" ppm");

  delay(500);
}
