int ledPin = 2;
char myData = 0;
String inputString = "";

int motor1Pin1 = 27;
int motor1Pin2 = 26;
int enable1Pin = 12;

// PWM setup
const int freq = 30000;
const int pwmChannel = 0;
const int resolution = 8;
int dutyCycle = 0;

const byte pin_rpm = 13;
volatile int rev = 0;
unsigned long lastTime = 0;
int rpm = 0;

void IRAM_ATTR isr() {
  rev++;
}

void setup() {
  pinMode(ledPin, OUTPUT);
  pinMode(motor1Pin1, OUTPUT);
  pinMode(motor1Pin2, OUTPUT);
  pinMode(enable1Pin, OUTPUT);
  pinMode(pin_rpm, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(pin_rpm), isr, RISING);

  ledcSetup(pwmChannel, freq, resolution);
  ledcAttachPin(enable1Pin, pwmChannel);

  Serial.begin(115200);
  Serial.println("System ready...");
}

void loop() {
  // --- Baca input serial ---
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      if (inputString.startsWith("PWM:")) {
        int value = inputString.substring(4).toInt();
        dutyCycle = constrain(value, 0, 255);
        ledcWrite(pwmChannel, dutyCycle);
        Serial.print("PWM set to: ");
        Serial.println(dutyCycle);
      } else if (inputString == "ON") {
        digitalWrite(ledPin, HIGH);
        digitalWrite(motor1Pin1, HIGH);
        digitalWrite(motor1Pin2, LOW);
        Serial.println("Motor ON");
      } else if (inputString == "OFF") {
        digitalWrite(ledPin, LOW);
        digitalWrite(motor1Pin1, LOW);
        digitalWrite(motor1Pin2, LOW);
        Serial.println("Motor OFF");
      }
      inputString = "";
    } else {
      inputString += c;
    }
  }

  // --- Hitung RPM setiap 1 detik ---
  if (millis() - lastTime >= 1000) {
    detachInterrupt(digitalPinToInterrupt(pin_rpm));
    rpm = rev * 60; // sesuaikan jika sensor punya lebih dari 1 pulsa per putaran
    rev = 0;
    lastTime = millis();
    attachInterrupt(digitalPinToInterrupt(pin_rpm), isr, RISING);

    Serial.print("RPM:");
    Serial.println(rpm);
  }
}
