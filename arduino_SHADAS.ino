/* 
  UNO: Accident detector -> GPS (NEO6M) + HC-05 + SIM800L notifier
  Libraries: I2Cdev, MPU6050 (Jeff Rowberg), TinyGPSPlus, SoftwareSerial
  Pins (UNO):
    MPU6050: I2C A4(SDA), A5(SCL)
    GPS Serial: gpsSerial(4,3)  -> RX=4, TX=3
    SIM Serial: sim800(7,8)    -> RX=7, TX=8
    BT  Serial: btSerial(10,11)-> RX=10, TX=11
    GPS power control: D2 (drive MOSFET)
    LED: D13
*/
#include <Wire.h>
#include "I2Cdev.h"
#include "MPU6050.h"
#include <TinyGPSPlus.h>
#include <SoftwareSerial.h>
#include <math.h>

// -------- CONFIG --------
const char EMERGENCY_NUMBER[] = "+919766741974"; // change to your emergency contact
const unsigned long GPS_FIX_TIMEOUT_MS = 30000;  // 30s GPS wait
const unsigned long AFTER_EVENT_COOLDOWN_MS = 120000; // 2 minutes cooldown

// pins (UNO)
const uint8_t GPS_PWR_PIN = 2;    // set HIGH to power GPS (via MOSFET)
const uint8_t LED_PIN = 13;

// SoftwareSerial ports (UNO)
SoftwareSerial gpsSerial(4, 3);    // RX=4 (from GPS TX), TX=3 (to GPS RX)
SoftwareSerial sim800(7, 8);       // RX=7 (from SIM TX), TX=8 (to SIM RX)
SoftwareSerial btSerial(10, 11);   // RX=10 (from BT TX), TX=11 (to BT RX)

// GPS and MPU objects
TinyGPSPlus gps;
MPU6050 mpu;

// conversion scales (MPU6050 default FS)
const float ACCEL_SCALE = 16384.0; // raw -> g for ±2g
const float GYRO_SCALE  = 131.0;   // raw -> deg/s for ±250 dps

// detection thresholds (tweak)
const float THRESH_ACCEL_G  = 3.0;   // g
const float THRESH_JERK_G   = 2.0;   // g
const float THRESH_GYRO_DPS = 250.0; // deg/s

// state
bool accidentDetected = false;
float lastAccelMag = 0.0;
unsigned long lastTriggerTime = 0;

// forward decls
void initMPU();
void initSIM800();
void sendATSIM(const char *cmd);
void sendSMS_SIM800(const char* number, const String &message);
void callNumber_SIM800(const char* number);
void sendBT(const String &msg);
bool getGPSfix(float &lat, float &lng, String &timestamp);
void emergencyRoutine();

void setup() {
  pinMode(GPS_PWR_PIN, OUTPUT);
  digitalWrite(GPS_PWR_PIN, LOW); // GPS off initially
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Serial.begin(115200);
  delay(200);
  Serial.println(F("UNO Accident -> GPS+HC05+SIM800 emergency demo"));

  Wire.begin();
  initMPU();

  // init software serials
  gpsSerial.begin(9600);
  sim800.begin(9600);
  btSerial.begin(9600);
  delay(200);

  initSIM800();

  Serial.println(F("Setup complete. Monitoring MPU6050..."));
}

void loop() {
  if (accidentDetected) { delay(100); return; }

  int16_t ax_raw=0, ay_raw=0, az_raw=0;
  int16_t gx_raw=0, gy_raw=0, gz_raw=0;
  mpu.getAcceleration(&ax_raw, &ay_raw, &az_raw);
  mpu.getRotation(&gx_raw, &gy_raw, &gz_raw);

  float ax_g = (float)ax_raw / ACCEL_SCALE;
  float ay_g = (float)ay_raw / ACCEL_SCALE;
  float az_g = (float)az_raw / ACCEL_SCALE;

  float accelMag = sqrt(ax_g*ax_g + ay_g*ay_g + az_g*az_g);
  float jerk = fabs(accelMag - lastAccelMag);

  float gx_dps = fabs((float)gx_raw / GYRO_SCALE);
  float gy_dps = fabs((float)gy_raw / GYRO_SCALE);
  float gz_dps = fabs((float)gz_raw / GYRO_SCALE);

  static unsigned long lastDebug = 0;
  if (millis() - lastDebug > 1000) {
    lastDebug = millis();
    Serial.print("accel_g="); Serial.print(accelMag,2);
    Serial.print(" jerk="); Serial.print(jerk,2);
    Serial.print(" gyro_dps="); Serial.print(gx_dps,1); Serial.print(",");
    Serial.print(gy_dps,1); Serial.print(","); Serial.println(gz_dps,1);
  }

  bool condAccel = accelMag >= THRESH_ACCEL_G;
  bool condJerk  = jerk >= THRESH_JERK_G;
  bool condGyro  = (gx_dps > THRESH_GYRO_DPS) || (gy_dps > THRESH_GYRO_DPS) || (gz_dps > THRESH_GYRO_DPS);

  if ((condAccel || condJerk || condGyro) && (millis() - lastTriggerTime > AFTER_EVENT_COOLDOWN_MS)) {
    accidentDetected = true;
    lastTriggerTime = millis();
    Serial.println(F("**** ACCIDENT DETECTED ****"));
    digitalWrite(LED_PIN, HIGH);
    emergencyRoutine();
  }

  lastAccelMag = accelMag;
  delay(50); // ~20Hz sample rate
}

void initMPU() {
  mpu.initialize();
  if (!mpu.testConnection()) {
    Serial.println(F("MPU6050 connection failed!"));
  } else {
    Serial.println(F("MPU6050 connected."));
  }
  // optionally set ranges:
  // mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);
  // mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
}

void initSIM800() {
  sendATSIM("ATE0"); delay(200);
  sendATSIM("AT+CMGF=1"); delay(200);
  sendATSIM("AT+CNMI=2,2,0,0,0"); delay(200);
  sendATSIM("AT+CLIP=1"); delay(200);
  Serial.println(F("SIM800 init commands sent."));
}

void sendATSIM(const char *cmd) {
  Serial.print("->SIM AT: "); Serial.println(cmd);
  sim800.print(cmd);
  sim800.print("\r\n");
  delay(200);
  unsigned long s = millis();
  while (millis() - s < 300) {
    while (sim800.available()) Serial.write(sim800.read());
  }
}

void sendSMS_SIM800(const char* number, const String &message) {
  Serial.println(F("[SIM] Sending SMS..."));
  sim800.listen();
  sendATSIM("AT+CMGF=1");
  String cmd = String("AT+CMGS=\"") + number + "\"";
  sim800.print(cmd); sim800.print("\r\n");
  delay(300);
  unsigned long start = millis();
  bool sawPrompt = false;
  while (millis() - start < 3000) {
    if (sim800.available()) {
      String p="";
      while (sim800.available()) p += (char)sim800.read();
      Serial.print(p);
      if (p.indexOf('>') >= 0) { sawPrompt=true; break; }
    }
  }
  if (!sawPrompt) { Serial.println(F("[SIM] No '>' prompt - abort SMS.")); return; }
  sim800.print(message);
  delay(100);
  sim800.write(26); // Ctrl+Z
  Serial.println(F("[SIM] SMS command sent."));
  delay(2000);
}

void callNumber_SIM800(const char* number) {
  Serial.println(F("[SIM] Placing call..."));
  sim800.listen();
  String at = String("ATD") + number + ";";
  sim800.print(at); sim800.print("\r\n");
  delay(7000); // ring a bit
  sendATSIM("ATH");
  Serial.println(F("[SIM] Call hangup sent."));
}

void sendBT(const String &msg) {
  Serial.println(F("[BT] Sending via HC-05:"));
  Serial.println(msg);
  btSerial.listen();
  btSerial.println(msg);
}

bool getGPSfix(float &lat, float &lng, String &timeStamp) {
  unsigned long start = millis();
  Serial.println(F("[GPS] Waiting for fix..."));
  while (gpsSerial.available()) gpsSerial.read();
  while (millis() - start < GPS_FIX_TIMEOUT_MS) {
    while (gpsSerial.available()) gps.encode((char)gpsSerial.read());
    if (gps.location.isValid() && gps.location.age() < 5000) {
      lat = gps.location.lat();
      lng = gps.location.lng();
      if (gps.time.isValid()) {
        char buf[16];
        sprintf(buf, "%02d:%02d:%02d", gps.time.hour(), gps.time.minute(), gps.time.second());
        timeStamp = String(buf);
      } else timeStamp = String("no-time");
      Serial.print(F("[GPS] Fix: ")); Serial.print(lat,6); Serial.print(", "); Serial.println(lng,6);
      return true;
    }
    delay(200);
  }
  if (gps.location.isValid()) {
    lat = gps.location.lat();
    lng = gps.location.lng();
    timeStamp = String("last-known");
    Serial.println(F("[GPS] Timeout - using last known."));
    return true;
  }
  timeStamp = String("no-fix");
  Serial.println(F("[GPS] No fix."));
  return false;
}

void emergencyRoutine() {
  Serial.println(F("[EM] Starting emergency routine..."));
  // Power ON GPS
  digitalWrite(GPS_PWR_PIN, HIGH);
  delay(1200);

  float lat=0.0, lng=0.0;
  String ts;
  bool gotFix = getGPSfix(lat, lng, ts);

  String locMsg;
  if (gotFix) {
    locMsg = String("ACCIDENT at lat: ") + String(lat,6) + ", lon: " + String(lng,6) + " UTC:" + ts;
  } else {
    locMsg = String("ACCIDENT - GPS unavailable. TS: ") + ts;
  }

  sendBT(locMsg);
  sendSMS_SIM800(EMERGENCY_NUMBER, locMsg);
  callNumber_SIM800(EMERGENCY_NUMBER);

  // Power OFF GPS (if you switched it)
  digitalWrite(GPS_PWR_PIN, LOW);
  delay(500);
  digitalWrite(LED_PIN, LOW);

  Serial.println(F("[EM] Emergency routine finished. Device will not auto-retrigger."));
}
