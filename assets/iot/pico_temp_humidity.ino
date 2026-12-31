// Raspberry Pi Pico — Salvaged Temperature & Humidity Sensor Telemetry Node
// Arduino IDE C++ firmware streaming calibrated JSON readings over USB Serial
// to a local Linux server relay for real-time display on a custom tablet app.

const int TEMP_PIN = 26;         // GP26 / ADC0 — salvaged temperature sensor
const int HUM_PIN  = 27;         // GP27 / ADC1 — salvaged humidity sensor

const float VREF   = 3.3;        // RP2040 ADC reference voltage (V)
const int   ADC_MAX = 4095;      // 12-bit ADC resolution on Raspberry Pi Pico
const int   SAMPLES = 24;        // Oversampling count to reduce noise
const unsigned long SAMPLE_INTERVAL_MS = 5000;

// Empirical linear calibration constants (fit against reference room LCD)
const float TEMP_SLOPE_C  = 30.0;
const float TEMP_OFFSET_C = -10.0;
const float HUM_SLOPE_PCT = 33.3;
const float HUM_OFFSET_PCT = 0.0;

float readVoltageAvg(int pin) {
  long sum = 0;
  for (int i = 0; i < SAMPLES; i++) {
    sum += analogRead(pin);
    delay(4);
  }
  return ((float)sum / SAMPLES / ADC_MAX) * VREF;
}

float calibrateTempC(float v) {
  return (TEMP_SLOPE_C * v) + TEMP_OFFSET_C;
}

float calibrateHumidityPct(float v) {
  float rh = (HUM_SLOPE_PCT * v) + HUM_OFFSET_PCT;
  if (rh < 0.0) rh = 0.0;
  if (rh > 100.0) rh = 100.0;
  return rh;
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
}

void loop() {
  float vTemp = readVoltageAvg(TEMP_PIN);
  float vHum  = readVoltageAvg(HUM_PIN);

  float tempC = calibrateTempC(vTemp);
  float tempF = (tempC * 9.0 / 5.0) + 32.0;
  float rhPct = calibrateHumidityPct(vHum);

  // JSON payload consumed by local Linux server relay -> custom tablet app
  Serial.print("{\"temp_c\":");
  Serial.print(tempC, 2);
  Serial.print(",\"temp_f\":");
  Serial.print(tempF, 2);
  Serial.print(",\"rh\":");
  Serial.print(rhPct, 1);
  Serial.print(",\"v_temp\":");
  Serial.print(vTemp, 3);
  Serial.print(",\"v_hum\":");
  Serial.print(vHum, 3);
  Serial.println("}");

  delay(SAMPLE_INTERVAL_MS);
}
