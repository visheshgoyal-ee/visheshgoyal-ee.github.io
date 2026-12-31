#define IN1 7
#define IN2 8
#define ENA 5
#define encA 2
#define encB 3
#define button 12

float target = 14200;
float time = 0;

bool started = false;
volatile long counter = 0;

//            +102cm
//7.00m  = 6.83 = 254   = 13250 = 7.8
//7.25m  = 6.76 = 258   = 13710 = 8.05
//7.50m  = 6.70 = 263   = 14200 = 8.3
//7.75m  = 6.64 = 270   = 14510 = 8.5
//8.00m  = 6.58 = 285   = 14920 = 8.7
//8.25m  = 6.51 = 300   = 15390 = 8.9
//8.50m  = 6.43 = 315   = 15860 = 9.2
//8.75m  = 6.36 = 333   = 16280 = 9.3
//9.00m  = 6.30 = 345   = 16680 = 9.5
//9.25m  = 6.24 = 360   = 17100 = 9.65
//9.50m  = 6.18 = 375   = 17540 = 9.8
//9.75m  = 6.12 = 392   = 18000 = 10.0
//10.00m = 6.06 = 408   = 18500 = 10.0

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
  for (int x = 215; x > 0; x--) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, x);
    delay(5);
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

  if (counter > target - 80) {
    moveBack();
  }

  if (counter > target) {
    moveStop();
    started = false;
  }
}
