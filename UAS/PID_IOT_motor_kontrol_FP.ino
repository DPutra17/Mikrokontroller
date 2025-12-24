/*
  ESP32 PID Motor Control - BRIDGE MODE (V3 - FEEDFORWARD SUPPORT)
  Fitur Baru: Feedforward Control untuk respon super cepat
*/

#include <WiFi.h>
#include <PubSubClient.h>

const int ledPin = 2;
const int motor1Pin1 = 27;
const int motor1Pin2 = 26;
const int enable1Pin = 12;
const int pin_rpm = 13;

const int freq = 30000;
const int pwmChannel = 0;
const int resolution = 8;

volatile unsigned long rev = 0;
unsigned long last_rev_count = 0;
unsigned long last_rpm_time = 0;
float rpm_raw = 0;
float rpm_filtered = 0;
const int rpm_holes = 2; 

const char* ssid = "Portable Hotspot";
const char* password = "Qwerty45";
const char* mqttServer = "broker.emqx.io";
const int mqttPort = 1883;

WiFiClient espClient;
PubSubClient client(espClient);

#define TOPIC_CONTROL "motor/control"
#define TOPIC_RPM_FILTERED "motor/rpm/filtered"
#define TOPIC_SETPOINT "motor/setpoint"
#define TOPIC_KP "motor/pid/kp"
#define TOPIC_KI "motor/pid/ki"
#define TOPIC_KD "motor/pid/kd"
// TOPIK BARU
#define TOPIC_KFF "motor/pid/kff" 
#define TOPIC_AI_SWITCH "motor/ai/switch"
#define TOPIC_PWM "motor/pwm"
#define TOPIC_ERROR "motor/error"

// PID + Feedforward Variables
float Setpoint = 0.0;
float Input = 0.0;
float Output = 0.0;
float Kp = 0.5;
float Ki = 0.1;
float Kd = 0.05;
float Kff = 0.0; // Variable Feedforward

float error = 0.0;
float lastError = 0.0;
float integral = 0.0;
float derivative = 0.0;
unsigned long lastPIDTime = 0;
unsigned long pidSampleTime = 100;
const float outMin = 0.0;
const float outMax = 255.0;

bool motorRunning = false;
bool useExternalAI = false;

void IRAM_ATTR isr() {
  rev++;
}

void calculateRPM() {
  unsigned long current_time = millis();
  if (current_time - last_rpm_time >= 100) {
    noInterrupts();
    unsigned long current_rev = rev;
    interrupts();
    
    unsigned long pulses = current_rev - last_rev_count;
    float rotations = (float)pulses / (float)rpm_holes;
    rpm_raw = (rotations * 60000.0) / (float)(current_time - last_rpm_time);
    rpm_filtered = 0.3 * rpm_raw + 0.7 * rpm_filtered;
    
    last_rev_count = current_rev;
    last_rpm_time = current_time;
  }
}

void computePID() {
  if (!motorRunning) { 
    ledcWrite(pwmChannel, 0); 
    return; 
  }
  
  unsigned long now = millis();
  if (now - lastPIDTime >= pidSampleTime) {
    Input = rpm_filtered;
    error = Setpoint - Input; 
    float dt = (now - lastPIDTime) / 1000.0;
    
    integral += error * dt;
    float integralMax = outMax / (Ki + 0.001);
    if (integral > integralMax) integral = integralMax;
    else if (integral < -integralMax) integral = -integralMax;
    
    derivative = -(Input - lastError) / dt;
    
    // RUMUS BARU: PID + Feedforward
    float Feedforward = Kff * Setpoint;
    Output = (Kp * error) + (Ki * integral) + (Kd * derivative) + Feedforward;
    
    if (Output > outMax) Output = outMax;
    else if (Output < outMin) Output = outMin;
    
    ledcWrite(pwmChannel, (int)Output);
    lastError = Input;
    lastPIDTime = now;
  }
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String message = "";
  for (unsigned int i = 0; i < length; i++) message += (char)payload[i];
  
  if (String(topic) == TOPIC_CONTROL) {
    if (message == "ON") {
      motorRunning = true;
      digitalWrite(motor1Pin1, HIGH);
      integral = 0; 
    } else if (message == "OFF") {
      motorRunning = false;
      digitalWrite(motor1Pin1, LOW);
      ledcWrite(pwmChannel, 0);
    }
  }
  else if (String(topic) == TOPIC_SETPOINT) Setpoint = message.toFloat();
  else if (String(topic) == TOPIC_KP) Kp = message.toFloat();
  else if (String(topic) == TOPIC_KI) Ki = message.toFloat();
  else if (String(topic) == TOPIC_KD) Kd = message.toFloat();
  else if (String(topic) == TOPIC_KFF) Kff = message.toFloat(); // Terima KFF
  else if (String(topic) == TOPIC_AI_SWITCH) useExternalAI = (message == "ON");
}

void reconnect() {
  while (!client.connected()) {
    String clientId = "ESP32_Bridge_" + String(random(0xffff), HEX);
    if (client.connect(clientId.c_str())) {
      client.subscribe(TOPIC_CONTROL);
      client.subscribe(TOPIC_SETPOINT);
      client.subscribe(TOPIC_KP);
      client.subscribe(TOPIC_KI);
      client.subscribe(TOPIC_KD);
      client.subscribe(TOPIC_KFF); // Subscribe topik baru
      client.subscribe(TOPIC_AI_SWITCH);
      client.publish(TOPIC_SETPOINT, String(Setpoint).c_str()); 
    } else {
      delay(2000);
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(ledPin, OUTPUT);
  pinMode(motor1Pin1, OUTPUT);
  pinMode(motor1Pin2, OUTPUT);
  pinMode(pin_rpm, INPUT_PULLUP);
  
  ledcSetup(pwmChannel, freq, resolution);
  ledcAttachPin(enable1Pin, pwmChannel);
  attachInterrupt(digitalPinToInterrupt(pin_rpm), isr, RISING);
  
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) delay(500);
  
  client.setServer(mqttServer, mqttPort);
  client.setCallback(mqttCallback);
}

unsigned long lastPub = 0;

void loop() {
  if (!client.connected()) reconnect();
  client.loop();
  
  calculateRPM();
  computePID();
  
  unsigned long now = millis();
  if (now - lastPub > 200) {
    lastPub = now;
    client.publish(TOPIC_RPM_FILTERED, String((int)rpm_filtered).c_str());
    client.publish(TOPIC_PWM, String((int)Output).c_str());
    client.publish(TOPIC_ERROR, String((int)error).c_str());
  }
}