#define IN1 7
#define IN2 8
#define ENA 5
#define encA 2
#define encB 3
#define button 12

float target = 18900;
float time = 1200;

bool started = false;
volatile long counter = 0;

//            +102cm
// 7.00m  = 7.23 = 254   = 16000 = 7.80  ✓
// 7.25m  = 6.77 = 258   = 13690 = 8.05
// 7.50m  = 6.71 = 263   = 14200 = 8.30  ✓
// 7.75m  = 6.66 = 273   = 14530 = 8.52
// 8.00m  = 6.80 = 285   = 18920 = 8.70  ✓
// 8.25m  = 6.50 = 300   = 15360 = 8.95
// 8.50m  = 6.40 = 315   = 15860 = 9.20  ✓
// 8.75m  = 6.32 = 330   = 16300 = 9.38
// 9.00m  = 6.23 = 345   = 16680 = 9.50  ✓
// 9.25m  = 6.15 = 360   = 17090 = 9.62
// 9.50m  = 6.10 = 375   = 17540 = 9.75
// 9.75m  = 6.07 = 392   = 18010 = 9.88
// 10.00m = 6.06 = 408   = 18500 = 10.00

void handleEncoderA() {
  counter++;
}

void handleEncoderB() {
  counter++;
}

void moveForward() {
  for (int x = 130; x < 215; x++) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, x);
    delay(10);
  }
}

void moveBack() {
  for (int x = 215; x > 50; x--) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, x);
    delay(7);
  }
}

void moveStop() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, 0);
}

void setup() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(button, INPUT_PULLUP);
  pinMode(encA, INPUT_PULLUP);
  pinMode(encB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(encA), handleEncoderA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encB), handleEncoderB, CHANGE);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, 0);
}

void loop() {

  if (digitalRead(button) == LOW & !started) {
    counter = 0;
    started = true;
    delay(time);
    moveForward();
  }
  if (!started) {
    moveStop();
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, 0);
    return;
  }

  if (counter > target - 40) {
    moveBack();
  }

  if (counter > target) {
    moveStop();
    started = false;
  }
}
