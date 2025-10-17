#include <WiFi.h>
#include <PubSubClient.h>
#include <Arduino.h>

// ===================== PIN SETUP =====================
int ledPin = 2;  
int motor1Pin1 = 27;
int motor1Pin2 = 26;
int enable1Pin = 12;
const byte pin_rpm = 13;

// ===================== PWM CONFIG =====================
const int freq = 30000;
const int pwmChannel = 0;
const int resolution = 8;
int dutyCycle = 0;

// ===================== RPM CONFIG =====================
volatile int rev = 0;
unsigned long lastTime = 0;
int rpm = 0;

// ===================== WIFI & MQTT =====================
const char* ssid = "KOST PAK NYOTO LT2";
const char* password = "ayuputri";

#define mqttServer "broker.emqx.io"
#define mqttPort 1883

WiFiClient espClient;
PubSubClient client(espClient);

// ===================== MQTT TOPICS =====================
#define TOPIC_CONTROL "motor/control"
#define TOPIC_PWM "motor/pwm"
#define TOPIC_RPM "motor/rpm"
#define TOPIC_STATUS "motor/status"

// ===================== INTERRUPT RPM =====================
void IRAM_ATTR isr() {
  rev++;
}

// ===================== MOTOR CONTROL =====================
void MotorOn() {
  // boost awal agar motor pasti berputar
  digitalWrite(motor1Pin1, HIGH);
  digitalWrite(motor1Pin2, LOW);
  ledcWrite(pwmChannel, 255);
  delay(300);
  ledcWrite(pwmChannel, dutyCycle);
}

void MotorOff() {
  dutyCycle = 0;
  digitalWrite(motor1Pin1, LOW);
  digitalWrite(motor1Pin2, LOW);
  ledcWrite(pwmChannel, 0);
}

// ===================== MQTT CALLBACK =====================
void receivedCallback(char* topic, byte* payload, unsigned int length) {
  String message;
  for (int i = 0; i < length; i++) message += (char)payload[i];
  message.trim();

  Serial.printf("Pesan diterima [%s]: %s\n", topic, message.c_str());

  // --- kontrol ON/OFF ---
  if (String(topic) == TOPIC_CONTROL) {
    if (message == "ON") {
      digitalWrite(ledPin, HIGH);
      MotorOn();
      client.publish(TOPIC_STATUS, "Motor ON");
    } 
    else if (message == "OFF") {
      digitalWrite(ledPin, LOW);
      MotorOff();
      client.publish(TOPIC_STATUS, "Motor OFF");
    }
  }

  // --- kontrol PWM dari slider ---
  if (String(topic) == TOPIC_PWM) {
    int pwmValue = message.toInt();
    pwmValue = constrain(pwmValue, 0, 255);
    dutyCycle = pwmValue;
    ledcWrite(pwmChannel, dutyCycle);
    Serial.printf("PWM diatur ke: %d\n", dutyCycle);
  }
}

// ===================== WIFI SETUP =====================
void setup_wifi() {
  Serial.print("Connecting to ");
  Serial.println(ssid);
  WiFi.begin(ssid, password);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connected!");
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());
}

// ===================== RECONNECT MQTT =====================
void reconnect() {
  while (!client.connected()) {
    Serial.print("Menghubungkan ke broker MQTT...");
    if (client.connect("ESP32_MotorController")) {
      Serial.println("Tersambung!");
      client.subscribe(TOPIC_CONTROL);
      client.subscribe(TOPIC_PWM);
      client.publish(TOPIC_STATUS, "ESP32 Online");
    } else {
      Serial.print("Gagal, rc=");
      Serial.print(client.state());
      Serial.println(" coba lagi dalam 5 detik...");
      delay(5000);
    }
  }
}

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);

  pinMode(ledPin, OUTPUT);
  pinMode(motor1Pin1, OUTPUT);
  pinMode(motor1Pin2, OUTPUT);
  pinMode(enable1Pin, OUTPUT);
  pinMode(pin_rpm, INPUT_PULLUP);

  ledcSetup(pwmChannel, freq, resolution);
  ledcAttachPin(enable1Pin, pwmChannel);

  attachInterrupt(digitalPinToInterrupt(pin_rpm), isr, RISING);

  setup_wifi();
  client.setServer(mqttServer, mqttPort);
  client.setCallback(receivedCallback);
  Serial.println("System siap MQTT...");
}

// ===================== LOOP =====================
void loop() {
  if (!client.connected()) reconnect();
  client.loop();

  // Hitung RPM setiap 1 detik
  if (millis() - lastTime >= 1000) {
    detachInterrupt(digitalPinToInterrupt(pin_rpm));
    rpm = rev * 60;  // jika 1 pulsa = 1 putaran
    rev = 0;
    lastTime = millis();
    attachInterrupt(digitalPinToInterrupt(pin_rpm), isr, RISING);

    // kirim data RPM ke MQTT
    String rpm_str = String(rpm);
    client.publish(TOPIC_RPM, rpm_str.c_str());
    Serial.printf("RPM: %d\n", rpm);
  }

  // Tambahan: serial manual kontrol (opsional)
  if (Serial.available()) {
    char myData = Serial.read();
    if (myData == '1') {
      digitalWrite(ledPin, HIGH);
      MotorOn();
    } else if (myData == '0') {
      digitalWrite(ledPin, LOW);
      MotorOff();
    }
  }
}
