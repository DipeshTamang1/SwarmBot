#include <WiFi.h>
#include <WiFiUdp.h>

// =====================================================================
// 1. SELECT WHICH BOT YOU ARE FLASHING (10, 11, or 12)
// =====================================================================
const int BOT_ID = 10;  // <-- ONLY CHANGE THIS NUMBER PER BOT!

// =====================================================================
// 2. PER-BOT CALIBRATION & IP TABLE (6 wheel scale factors total)
// =====================================================================
struct BotProfile {
  int id;
  IPAddress ip;
  float scaleA;
  float scaleB;
  float dividerRatio;
};

BotProfile profiles[3] = {
  // ID,   Static IP,                 SCALE_A, SCALE_B, VOLT_RATIO
  { 10, IPAddress(192, 168, 1, 101),  0.9596,  1.0000,  5.5370 }, // Bot 10
  { 11, IPAddress(192, 168, 1, 102),  1.0000,  1.0000,  5.5370 }, // Bot 11
  { 12, IPAddress(192, 168, 1, 103),  1.0000,  1.0000,  5.5370 }  // Bot 12
};

IPAddress local_IP;
float SCALE_A = 1.0000;
float SCALE_B = 1.0000;
float DIVIDER_RATIO = 5.5370;

// =====================================================================
// 3. NETWORK CONFIGURATION
// =====================================================================
const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";

IPAddress gateway(192, 168, 1, 1);
IPAddress subnet(255, 255, 255, 0);

const unsigned int LOCAL_UDP_PORT = 8888;
const unsigned int TELEM_UDP_PORT = 8889;
IPAddress pythonHostIP(192, 168, 1, 100);

// =====================================================================
// 4. HARDWARE PINS & SAFETY LIMITS
// =====================================================================
const int PWMA = 25;
const int AIN2 = 26;
const int AIN1 = 27;
const int STBY = 23;
const int BIN1 = 14;
const int BIN2 = 16;
const int PWMB = 13;

const int VOLT_PIN = 34;
const float HARD_CUTOFF_V = 6.20;
const unsigned long WATCHDOG_TIMEOUT_MS = 250;
const int MAX_SLEW_STEP = 20;

WiFiUDP udp;
char packetBuffer[64];

int targetPwmL = 0, targetPwmR = 0;
int currentPwmL = 0, currentPwmR = 0;
unsigned long lastCmdMillis = 0;
unsigned long lastTelemMillis = 0;
unsigned long lastRampMillis = 0;

float smoothedVoltage = 8.00;
bool lowVoltCutoff = false;

void loadBotProfile() {
  for (int i = 0; i < 3; i++) {
    if (profiles[i].id == BOT_ID) {
      local_IP = profiles[i].ip;
      SCALE_A = profiles[i].scaleA;
      SCALE_B = profiles[i].scaleB;
      DIVIDER_RATIO = profiles[i].dividerRatio;
      return;
    }
  }
}

float updateBatteryVoltage() {
  unsigned long sumMv = 0;
  for (int i = 0; i < 16; i++) {
    sumMv += analogReadMilliVolts(VOLT_PIN);
  }
  float instantV = ((sumMv / 16.0) / 1000.0) * DIVIDER_RATIO;
  smoothedVoltage = (0.85 * smoothedVoltage) + (0.15 * instantV);

  if (smoothedVoltage > 3.0 && smoothedVoltage < HARD_CUTOFF_V) {
    lowVoltCutoff = true;
  }
  return smoothedVoltage;
}

void driveMotorA(int signedPwm) {
  if (signedPwm == 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, HIGH);
    analogWrite(PWMA, 0);
    return;
  }
  int mag = constrain((int)round(abs(signedPwm) * SCALE_A), 0, 255);
  if (signedPwm > 0) {
    digitalWrite(AIN2, HIGH);
    digitalWrite(AIN1, LOW);
  } else {
    digitalWrite(AIN2, LOW);
    digitalWrite(AIN1, HIGH);
  }
  analogWrite(PWMA, mag);
}

void driveMotorB(int signedPwm) {
  if (signedPwm == 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, HIGH);
    analogWrite(PWMB, 0);
    return;
  }
  int mag = constrain((int)round(abs(signedPwm) * SCALE_B), 0, 255);
  if (signedPwm > 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
  } else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
  }
  analogWrite(PWMB, mag);
}

void brakeAll() {
  targetPwmL = 0;
  targetPwmR = 0;
  currentPwmL = 0;
  currentPwmR = 0;
  driveMotorA(0);
  driveMotorB(0);
}

int slewToward(int current, int target, int step) {
  if (current < target) return min(current + step, target);
  if (current > target) return max(current - step, target);
  return target;
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);

  loadBotProfile();

  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);

  digitalWrite(STBY, HIGH);
  brakeAll();

  for (int i = 0; i < 20; i++) updateBatteryVoltage();

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.config(local_IP, gateway, subnet);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  Serial.print("Booting Bot ");
  Serial.print(BOT_ID);
  Serial.print(" | Scale A/B: ");
  Serial.print(SCALE_A, 4);
  Serial.print(" / ");
  Serial.println(SCALE_B, 4);

  while (WiFi.status() != WL_CONNECTED) {
    delay(250);
    Serial.print(".");
  }
  Serial.print("\nConnected! IP: ");
  Serial.println(WiFi.localIP());

  udp.begin(LOCAL_UDP_PORT);
}

void loop() {
  unsigned long now = millis();

  int packetSize = udp.parsePacket();
  if (packetSize > 0) {
    int len = udp.read(packetBuffer, sizeof(packetBuffer) - 1);
    if (len > 0) packetBuffer[len] = '\0';

    pythonHostIP = udp.remoteIP();

    int cmdL = 0, cmdR = 0;
    if (sscanf(packetBuffer, "CMD,%d,%d", &cmdL, &cmdR) == 2) {
      targetPwmL = constrain(cmdL, -255, 255);
      targetPwmR = constrain(cmdR, -255, 255);
      lastCmdMillis = now;
    }
  }

  if (lowVoltCutoff || (now - lastCmdMillis > WATCHDOG_TIMEOUT_MS)) {
    brakeAll();
  }

  if (now - lastRampMillis >= 20) {
    lastRampMillis = now;
    if (!lowVoltCutoff && (now - lastCmdMillis <= WATCHDOG_TIMEOUT_MS)) {
      currentPwmL = slewToward(currentPwmL, targetPwmL, MAX_SLEW_STEP);
      currentPwmR = slewToward(currentPwmR, targetPwmR, MAX_SLEW_STEP);
      driveMotorA(currentPwmL);
      driveMotorB(currentPwmR);
    }
  }

  if (now - lastTelemMillis >= 200) {
    lastTelemMillis = now;
    float v = updateBatteryVoltage();

    char telemMsg[32];
    snprintf(telemMsg, sizeof(telemMsg), "TEL,%d,%.2f", BOT_ID, v);

    udp.beginPacket(pythonHostIP, TELEM_UDP_PORT);
    udp.write((uint8_t*)telemMsg, strlen(telemMsg));
    udp.endPacket();
  }
}
