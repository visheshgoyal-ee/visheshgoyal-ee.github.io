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
