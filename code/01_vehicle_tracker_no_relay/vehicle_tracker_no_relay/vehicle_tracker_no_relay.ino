/* =====================================================================
   SMART VEHICLE TRACKER  -  single-file ESP32 firmware  [RELAY-FREE BUILD]
   ---------------------------------------------------------------------
   Smart GSM & GPS Based Vehicle Tracking, Accident Detection and
   Safety System  |  CSE402 IoT Lab, UITS, Batch 54(7B)

   WHAT IT DOES
     - NEO-6M GPS   : live location
     - MPU6050      : accident (2.5 g) + theft (movement) detection
     - SIM800L      : 2G/GPRS data + emergency SMS + SMS commands
     - L298N        : motor cut-off (this build has NO relay module)
     - LittleFS     : offline log when there is no network (no SD card)
     - Link ladder  : WiFi -> 2G -> SMS -> LittleFS

   ARDUINO IDE SETUP
     1. Boards Manager  : "esp32 by Espressif"
     2. Library Manager : TinyGSM, PubSubClient, TinyGPSPlus
     3. Board: ESP32 Dev Module | Partition: Default 4MB with spiffs
     4. Edit only section 1) CONFIG: APN, ThingsBoard token, phone numbers
     5. Verify -> Upload -> Serial Monitor 115200

   CONFIG FLOW  (everything else comes from the app)
     1. APN + token are the only bootstrap values in this file
     2. Device joins ThingsBoard over 2G
     3. In the web app: WiFi name / password / phone numbers / home point
        -> saved as shared attributes -> device stores them in NVS
        -> device switches to WiFi by itself
     4. Optional: hold the "I'm Safe" button (GPIO34) for 3 s at power-on
        to open the on-device setup page
        (WiFi VehicleTracker-Setup / pass tracker123 / http://192.168.4.1)
     Remote tuning: shared attributes (geofence_m, acc_threshold_g,
     telemetry_s, alert_phone, owner_phone, wifi_ssid, wifi_pass,
     home_lat, home_lon) or SMS (RADIUS 250 / THRESH 3.0 / PHONE +8801... /
     SETHOME / HOME lat,lon).
     Precedence: values saved in NVS  >  the defaults in section 1.
   ===================================================================== */

#include <WiFi.h>
#include <Wire.h>
#include <PubSubClient.h>
#include <TinyGPSPlus.h>
#include <LittleFS.h>
#define TINY_GSM_MODEM_SIM800
#define TINY_GSM_RX_BUFFER 1024
#include <TinyGsmClient.h>

// Types are hoisted here: Arduino auto-prototypes break when they sit inside a header.
enum UiMode : uint8_t { UI_BOOT, UI_OK, UI_ARMED, UI_ALERT, UI_SILENT };

struct Btn {
  uint8_t pin;
  bool last;
  unsigned long tLast;
};

// =====================================================================
//   1) CONFIG  -  the only lines you normally edit
// =====================================================================

#define FW_VERSION "1.1.3"   // 1.1.3 = alarm never locks the car; Cut motor does

#define WIFI_SSID        "errors"      // the phone hotspot this car uses
#define WIFI_PASS        "345543345#"
#define WIFI_ENABLED     1        // 0 = skip WiFi completely (2G only)

#define GPRS_APN         "internet"
#define GPRS_USER        ""
#define GPRS_PASS        ""
#define GPRS_ENABLED     0

#define TB_HOST          "mqtt.thingsboard.cloud"   // or demo.thingsboard.io
#define TB_PORT          1883
#define TB_TOKEN         "v3kpZ01T2IXl9OsHUq1d"

#define ALERT_PHONE      "+8801568631414"   // accident / theft SMS goes here
#define OWNER_PHONE      "+8801568631414"   // accepts SMS commands (CUTOFF / LOC ...)

#define HOME_LAT         23.8103
#define HOME_LON         90.4125
#define GEOFENCE_RADIUS_M  150.0

#define USE_BUTTONS      0     // 1 = "I'm Safe"(34) + Arm/Disarm(35) installed
#define USE_BATTERY_SENSE 0
#define USE_MOTOR_ENABLE 0     // 1 = ENA/ENB wired to GPIO18/19 (EN jumpers removed)
#define MOTOR_PWM        0     // 1 = drive ENA/ENB with PWM instead of plain HIGH
#define MOTOR_SPEED_PCT  60    // 0-100 % of full speed for every drive command

#define ACC_G_THRESHOLD    2.5     // g  (2.5 g impact)
#define ACC_CONFIRM_MS     400     // two spikes inside this window
#define SOS_COUNTDOWN_MS   15000   // "I'm Safe" window

#define THEFT_G_THRESHOLD  0.45    // g deviation while armed
#define THEFT_SPEED_KMH    3.0     // km/h from GPS (needs a fix)
#define THEFT_HOLD_MS      1500    // movement must last this long (1500 = 1.5 s)

#define TELEMETRY_PERIOD_MS  30000UL   // 6 keys x 2/min  -> ~520k points/month
#define BATTERY_PERIOD_MS    60000UL
#define SMS_POLL_MS          15000UL
#define LINK_RETRY_MS        20000UL

#define VBAT_R_TOP       2200.0
#define VBAT_R_BOTTOM    1000.0

// =====================================================================
//   2) PIN MAP
// =====================================================================

#define PIN_GPS_RX      17      // ESP32 RX <- GPS TX   (found by test 14 scanner)
#define PIN_GPS_TX      16      // ESP32 TX -> GPS RX

#define PIN_GSM_RX      26      // ESP32 RX  <- SIM800L TX
#define PIN_GSM_TX      27      // ESP32 TX  -> SIM800L RX  (1k series + 2.2k to GND)

#define PIN_I2C_SDA     21
#define PIN_I2C_SCL     22

#define PIN_M_IN1       12      // L298N IN1 -> GPIO12  (confirmed wiring)
#define PIN_M_IN2       13      // L298N IN2 -> GPIO13
#define PIN_M_IN3       14      // L298N IN3 -> GPIO14  right motor
#define PIN_M_IN4       25      // L298N IN4 -> GPIO25

#define PIN_M_ENA       18      // only used when USE_MOTOR_ENABLE = 1
#define PIN_M_ENB       19

#define PIN_BUZZER      4       // via 2N2222 + 1k base resistor
#define PIN_LED_GREEN   32      // system OK        220R
#define PIN_LED_RED     2       // alert            220R

#define PIN_BTN_SAFE    34      // "I'm Safe"  (input-only: external 2.2k pull-up)
#define PIN_BTN_ARM     35      // Arm / Disarm(input-only: external 2.2k pull-up)
#define PIN_VBAT        36      // battery divider 2.2k / 1k -> ADC (input only)

// =====================================================================
//   3) MPU6050 driver
// =====================================================================

#include <Wire.h>

#define MPU_ADDR        0x68
#define MPU_REG_PWR     0x6B
#define MPU_REG_CONFIG  0x1A
#define MPU_REG_ACCEL   0x1C   // ACCEL_CONFIG
#define MPU_REG_GYRO    0x1B   // GYRO_CONFIG
#define MPU_REG_DATA    0x3B   // ACCEL_XOUT_H

struct MpuData {
  float ax, ay, az;      // g
  float gx, gy, gz;      // deg/s
  float gTotal;          // magnitude of acceleration vector, 1.0 = still
  float tiltDeg;         // tilt from vertical
  float deviation;       // |gTotal - 1.0|
  bool  ok;
};

static MpuData mpu = {0, 0, 0, 0, 0, 0, 1.0f, 0.0f, 0.0f, false};

static inline bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool mpuProbe() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x75);                       // WHO_AM_I
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1) != 1) return false;
  uint8_t id = Wire.read();
  Serial.printf("[MPU] WHO_AM_I = 0x%02X\n", id);
  return (id == 0x68 || id == 0x70 || id == 0x71 || id == 0x73 ||
          id == 0x98 || id == 0x72);
}

static void i2cScanPrint() {
  Serial.print(F("[I2C] devices found:"));
  uint8_t n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", a); n++; }
  }
  if (!n) Serial.print(F(" none (SDA/SCL swapped? no 3V3?)"));
  Serial.println();
}

bool mpuBegin() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);
  delay(30);

  if (!mpuProbe()) {
    delay(80);
    if (!mpuProbe()) {
      Serial.println(F("[MPU] MPU6050 NOT FOUND - check SDA21/SCL22, 3V3, GND"));
      i2cScanPrint();
      return false;
    }
  }

  mpuWrite(MPU_REG_PWR, 0x80);      // reset
  delay(100);
  mpuWrite(MPU_REG_PWR, 0x01);      // wake, PLL with X gyro
  delay(50);
  mpuWrite(MPU_REG_CONFIG, 0x03);   // DLPF ~44 Hz
  mpuWrite(MPU_REG_ACCEL, 0x08);    // +-4g  -> 8192 LSB/g
  mpuWrite(MPU_REG_GYRO, 0x08);     // +-500 dps -> 65.5 LSB/(deg/s)
  delay(50);

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(MPU_REG_PWR);
  if (Wire.endTransmission(false) == 0 && Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1) == 1) {
    uint8_t pwr = Wire.read();
    if (pwr & 0x40) {
      Serial.printf("[MPU] still asleep (PWR=0x%02X) - clone chip?\n", pwr);
      return false;
    }
  }
  mpu.ok = true;
  return true;
}

void mpuRead() {
  if (!mpu.ok) return;

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(MPU_REG_DATA);
  if (Wire.endTransmission(false) != 0) return;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) return;

  int16_t rax = (Wire.read() << 8) | Wire.read();
  int16_t ray = (Wire.read() << 8) | Wire.read();
  int16_t raz = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();                       // temperature
  int16_t rgx = (Wire.read() << 8) | Wire.read();
  int16_t rgy = (Wire.read() << 8) | Wire.read();
  int16_t rgz = (Wire.read() << 8) | Wire.read();

  mpu.ax = rax / 8192.0f;
  mpu.ay = ray / 8192.0f;
  mpu.az = raz / 8192.0f;
  mpu.gx = rgx / 65.5f;
  mpu.gy = rgy / 65.5f;
  mpu.gz = rgz / 65.5f;

  mpu.gTotal = sqrtf(mpu.ax * mpu.ax + mpu.ay * mpu.ay + mpu.az * mpu.az);
  mpu.deviation = fabsf(mpu.gTotal - 1.0f);
  mpu.tiltDeg = acosf(constrain(mpu.az / max(mpu.gTotal, 0.0001f), -1.0f, 1.0f)) * 180.0f / PI;
}

// =====================================================================
//   4) GPS + battery voltage
// =====================================================================

#include <TinyGPSPlus.h>

static TinyGPSPlus gps;

void gpsBegin() {
  Serial2.begin(9600, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
}

void gpsPump() {
  while (Serial2.available()) gps.encode(Serial2.read());
}

bool gpsHasFix() {
  return gps.location.isValid() && gps.location.age() < 5000;
}

double gpsLat()  { return gpsHasFix() ? gps.location.lat() : 0.0; }
double gpsLon()  { return gpsHasFix() ? gps.location.lng() : 0.0; }
int    gpsSats() { return gps.satellites.isValid() ? (int)gps.satellites.value() : 0; }
float  gpsSpeedKmh() {
  return gps.speed.isValid() ? (float)gps.speed.kmph() : 0.0f;
}

void batteryBegin() {
  analogSetPinAttenuation(PIN_VBAT, ADC_11db);
}

float readBatteryVoltage() {
#if !USE_BATTERY_SENSE
  return 0.0f;                     // no divider fitted -> report nothing
#endif
  uint32_t mv = 0;
  for (int i = 0; i < 16; i++) mv += analogReadMilliVolts(PIN_VBAT);
  float pinVolt = (mv / 16.0f) / 1000.0f;
  return pinVolt * ((VBAT_R_TOP + VBAT_R_BOTTOM) / VBAT_R_BOTTOM);
}

int readGsmCsq() { return 0; }   // real value is filled in by comms.h

// =====================================================================
//   5) LittleFS offline log
// =====================================================================

#include <LittleFS.h>

#define LOG_FILE        "/pending.log"
#define LOG_MAX_BYTES   200000UL
#define LOG_SEND_PER_LOOP 3        // don't block the loop while flushing

static unsigned long logDropped = 0;

bool storageBegin() {
  if (!LittleFS.begin(true)) {         // true = format on first use
    Serial.println(F("[LOG] LittleFS mount failed"));
    return false;
  }
  Serial.printf("[LOG] LittleFS ready, used %u / %u bytes\n",
                (unsigned)LittleFS.usedBytes(), (unsigned)LittleFS.totalBytes());
  return true;
}

void storageAppend(const String &jsonLine) {
  if (LittleFS.exists(LOG_FILE)) {
    File f = LittleFS.open(LOG_FILE, "r");
    size_t sz = f ? f.size() : 0;
    if (f) f.close();
    if (sz > LOG_MAX_BYTES) {          // ring behaviour: drop oldest half
      File src = LittleFS.open(LOG_FILE, "r");
      String keep;
      size_t half = sz / 2;
      if (src) {
        src.seek(half);
        src.readStringUntil('\n');     // skip partial line
        keep = src.readString();
        src.close();
      }
      File out = LittleFS.open(LOG_FILE, "w");
      if (out) { out.print(keep); out.close(); }
      logDropped++;
    }
  }
  File f = LittleFS.open(LOG_FILE, "a");
  if (!f) return;
  f.println(jsonLine);
  f.close();
}

size_t storagePendingBytes() {
  if (!LittleFS.exists(LOG_FILE)) return 0;
  File f = LittleFS.open(LOG_FILE, "r");
  size_t sz = f ? f.size() : 0;
  if (f) f.close();
  return sz;
}

int storageFlush(bool (*publishFn)(const String &)) {
  if (!LittleFS.exists(LOG_FILE)) return 0;
  File in = LittleFS.open(LOG_FILE, "r");
  if (!in) return 0;

  String remaining;
  int sent = 0;
  while (in.available()) {
    String line = in.readStringUntil('\n');
    line.trim();
    if (line.length() == 0) continue;
    if (sent < LOG_SEND_PER_LOOP && publishFn(line)) {
      sent++;
    } else {
      remaining += line;
      remaining += '\n';
    }
  }
  in.close();

  File out = LittleFS.open(LOG_FILE, "w");
  if (out) { out.print(remaining); out.close(); }
  return sent;
}

// =====================================================================
//   6) settings (NVS)
// =====================================================================

#include <Preferences.h>

struct Settings {
  String wifiSsid;
  String wifiPass;
  String apn;
  String tbToken;
  String alertPhone;
  String ownerPhone;
  double homeLat;
  double homeLon;
  float  geoRadiusM;
  float  accThresholdG;
  unsigned long telemetryS;
};

static Settings   S;
static Preferences prefs;

void settingsLoad() {
  prefs.begin("vtcfg", true);                     // read-only
  S.wifiSsid     = prefs.getString("wifi_ssid", WIFI_SSID);
  S.wifiPass     = prefs.getString("wifi_pass", WIFI_PASS);
  S.apn          = prefs.getString("apn",       GPRS_APN);
  S.tbToken      = prefs.getString("tb_token",  TB_TOKEN);
  S.alertPhone   = prefs.getString("alert_ph",  ALERT_PHONE);
  S.ownerPhone   = prefs.getString("owner_ph",  OWNER_PHONE);
  S.homeLat      = prefs.getDouble("home_lat",  HOME_LAT);
  S.homeLon      = prefs.getDouble("home_lon",  HOME_LON);
  S.geoRadiusM   = prefs.getFloat ("geo_m",     GEOFENCE_RADIUS_M);
  S.accThresholdG= prefs.getFloat ("acc_g",     ACC_G_THRESHOLD);
  S.telemetryS   = prefs.getULong ("tele_s",    TELEMETRY_PERIOD_MS / 1000);
  prefs.end();
}

void settingsSave() {
  prefs.begin("vtcfg", false);                    // read-write
  prefs.putString("wifi_ssid", S.wifiSsid);
  prefs.putString("wifi_pass", S.wifiPass);
  prefs.putString("apn",       S.apn);
  prefs.putString("tb_token",  S.tbToken);
  prefs.putString("alert_ph",  S.alertPhone);
  prefs.putString("owner_ph",  S.ownerPhone);
  prefs.putDouble("home_lat",  S.homeLat);
  prefs.putDouble("home_lon",  S.homeLon);
  prefs.putFloat ("geo_m",     S.geoRadiusM);
  prefs.putFloat ("acc_g",     S.accThresholdG);
  prefs.putULong ("tele_s",    S.telemetryS);
  prefs.putBool  ("done",      true);
  prefs.end();
}

bool settingsProvisioned() {
  prefs.begin("vtcfg", true);
  bool done = prefs.getBool("done", false);
  prefs.end();
  return done;
}

void settingsPrint() {
  Serial.println(F("---- settings in use ----"));
  Serial.printf("  WiFi   : %s\n", S.wifiSsid.length() ? S.wifiSsid.c_str() : "(disabled - 2G only)");
  Serial.printf("  APN    : %s\n", S.apn.c_str());
  Serial.printf("  Token  : %s...\n", S.tbToken.substring(0, 8).c_str());
  Serial.printf("  Alert  : %s   Owner: %s\n", S.alertPhone.c_str(), S.ownerPhone.c_str());
  Serial.printf("  Home   : %.6f, %.6f  (geofence centre)\n", S.homeLat, S.homeLon);
  Serial.printf("  Radius : %.0f m  |  Acc: %.2f g  |  Period: %lu s\n",
                S.geoRadiusM, S.accThresholdG, S.telemetryS);
  Serial.println(F("-------------------------"));
}

// =====================================================================
//   7) LEDs + buzzer
// =====================================================================

static UiMode uiMode = UI_BOOT;
static unsigned long uiLast = 0;
static bool uiState = false;

void uiBegin() {
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_LED_GREEN, LOW);
  digitalWrite(PIN_LED_RED, LOW);
  digitalWrite(PIN_BUZZER, LOW);
}

void uiSet(UiMode m) {
  if (uiMode != m) { uiMode = m; uiState = false; uiLast = 0; }
}

void uiBeep(uint16_t ms) {
  digitalWrite(PIN_BUZZER, HIGH);
  delay(ms);
  digitalWrite(PIN_BUZZER, LOW);
}

void uiUpdate() {
  unsigned long now = millis();
  switch (uiMode) {
    case UI_BOOT:
      digitalWrite(PIN_LED_GREEN, (now / 200) % 2);
      break;

    case UI_OK:                       // slow heartbeat green
      digitalWrite(PIN_LED_GREEN, (now / 1000) % 2);
      digitalWrite(PIN_LED_RED, LOW);
      break;

    case UI_ARMED:                    // guard on: SILENT, green double-blink
      digitalWrite(PIN_BUZZER, LOW);
      digitalWrite(PIN_LED_RED, LOW);
      digitalWrite(PIN_LED_GREEN, ((now / 250) % 6) < 2);   // blip-blip ... pause
      break;

    case UI_ALERT: {                  // fast red blink + buzzer pattern
      static unsigned long lastBeep = 0;
      digitalWrite(PIN_LED_RED, (now / 120) % 2);
      digitalWrite(PIN_LED_GREEN, LOW);
      if (now - lastBeep > 600) { lastBeep = now; digitalWrite(PIN_BUZZER, HIGH); }
      if (now - lastBeep > 250) digitalWrite(PIN_BUZZER, LOW);
      break;
    }

    case UI_SILENT:
      digitalWrite(PIN_LED_RED, LOW);
      digitalWrite(PIN_LED_GREEN, (now / 2000) % 2);
      digitalWrite(PIN_BUZZER, LOW);
      break;
  }
}

// =====================================================================
//   8) debounced buttons
// =====================================================================

bool btnEvent(struct Btn &b) {
  bool now = (digitalRead(b.pin) == LOW);
  if (now != b.last && millis() - b.tLast > 60) {
    b.tLast = millis();
    b.last = now;
    if (now) return true;
  }
  return false;
}

// =====================================================================
//   9) WiFi -> 2G -> SMS ladder, MQTT, SMS
// =====================================================================

#ifndef TINY_GSM_MODEM_SIM800
#define TINY_GSM_MODEM_SIM800
#endif
#ifndef TINY_GSM_RX_BUFFER
#define TINY_GSM_RX_BUFFER 1024
#endif

#include <WiFi.h>
#include <PubSubClient.h>
#include <TinyGsmClient.h>

enum Link : uint8_t { LINK_NONE = 0, LINK_WIFI = 1, LINK_GSM = 2 };

static TinyGsm       modem(Serial1);
static TinyGsmClient gsmClient(modem);
static WiFiClient    wifiClient;
static PubSubClient  mqtt(wifiClient);

static Link          activeLink = LINK_NONE;
static bool          gsmReady   = false;
static bool          gprsReady  = false;
static int           gsmCsq     = 0;
static unsigned long lastLinkTry = 0;
static unsigned long lastMqttTry = 0;
static unsigned long lastPublishOk = 0;

static volatile int  rpcMotorCmd = -1;
static volatile bool rpcAlarmReset = false;   // "silence the alarm" request

static char rpcRequestId[24] = {0};

static const char *wifiStatusText(wl_status_t s) {
  switch (s) {
    case WL_IDLE_STATUS:     return "idle";
    case WL_NO_SSID_AVAIL:   return "SSID NOT FOUND - name/2.4GHz?";
    case WL_CONNECT_FAILED:  return "wrong password";
    case WL_CONNECTION_LOST: return "connection lost";
    case WL_DISCONNECTED:    return "disconnected (retrying)";
    default:                 return "unknown";
  }
}

void wifiScanPrint() {
  WiFi.mode(WIFI_STA);
  Serial.println(F("[NET] scanning 2.4 GHz networks ..."));
  int n = WiFi.scanNetworks();
  if (n <= 0) { Serial.println(F("[NET] no network seen (hotspot off?)")); return; }
  for (int i = 0; i < n && i < 12; i++) {
    Serial.printf("[NET]   %-24s  %4d dBm  ch%-3d %s\n",
                  WiFi.SSID(i).c_str(), WiFi.RSSI(i), WiFi.channel(i),
                  WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? "open" : "locked");
  }
  WiFi.scanDelete();
}
static bool wifiTryOne(const String &ssid, const String &pass, uint32_t timeoutMs) {
  if (ssid.length() == 0 || ssid.startsWith("YOUR_")) return false;
  if (WiFi.status() == WL_CONNECTED) return true;

  WiFi.mode(WIFI_STA);
  Serial.printf("[NET] trying WiFi '%s' (pass %u chars) ...\n",
                ssid.c_str(), (unsigned)pass.length());
  WiFi.begin(ssid.c_str(), pass.c_str());

  unsigned long start = millis();
  while (millis() - start < timeoutMs) {
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("[NET] WiFi up: %s  (RSSI %d dBm)\n",
                    WiFi.localIP().toString().c_str(), WiFi.RSSI());
      return true;
    }
    delay(150);
  }
  wl_status_t st = WiFi.status();
  Serial.printf("[NET] WiFi failed, status=%d (%s)\n", (int)st, wifiStatusText(st));
  if (pass.length() == 0)
    Serial.println(F("[NET] saved password is EMPTY - open the app > Settings > WiFi password"));
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  delay(100);
  return false;
}

bool wifiTryConnect(uint32_t timeoutMs = 8000) {
#if WIFI_ENABLED
  String savedSsid = S.wifiSsid;
  String savedPass = S.wifiPass;
  String cfgSsid   = String(WIFI_SSID);
  String cfgPass   = String(WIFI_PASS);

  if (wifiTryOne(savedSsid, savedPass, timeoutMs)) return true;

  if (cfgSsid.length() && cfgSsid != savedSsid) {
    Serial.printf("[NET] saved network '%s' not reachable -> trying config.h '%s'\n",
                  savedSsid.c_str(), cfgSsid.c_str());
    if (wifiTryOne(cfgSsid, cfgPass, timeoutMs)) {
      S.wifiSsid = cfgSsid;              // remember it, so the next boot is fast
      S.wifiPass = cfgPass;
      settingsSave();
      Serial.println(F("[NET] config.h network saved to NVS"));
      return true;
    }
  } else if (cfgSsid == savedSsid && savedPass != cfgPass && cfgPass.length()) {
    Serial.println(F("[NET] saved password failed -> trying the config.h password"));
    if (wifiTryOne(cfgSsid, cfgPass, timeoutMs)) {
      S.wifiPass = cfgPass;
      settingsSave();
      Serial.println(F("[NET] config.h password saved to NVS"));
      return true;
    }
  }
  return false;
#else
  return false;
#endif
}

bool gsmBegin() {
#if GPRS_ENABLED
  Serial1.begin(9600, SERIAL_8N1, PIN_GSM_RX, PIN_GSM_TX);
  delay(300);

  Serial.println(F("[GSM] modem init ..."));
  if (!modem.init()) {
    Serial.println(F("[GSM] init FAILED (power? TX/RX swapped? 4.1V?)"));
    return false;
  }
  Serial.printf("[GSM] %s\n", modem.getModemName().c_str());
  Serial.printf("[GSM] IMEI: %s\n", modem.getIMEI().c_str());

  if (!modem.waitForNetwork(60000L, true)) {
    Serial.println(F("[GSM] no network (2G SIM? antenna?)"));
    return false;
  }
  gsmReady = true;
  gsmCsq = modem.getSignalQuality();
  Serial.printf("[GSM] network OK, CSQ=%d\n", gsmCsq);
  return true;
#else
  return false;
#endif
}

bool gprsConnect() {
#if GPRS_ENABLED
  if (!gsmReady) return false;
  if (modem.isGprsConnected()) { gprsReady = true; return true; }

  Serial.println(F("[GSM] GPRS attach ..."));
  if (!modem.gprsConnect(S.apn.c_str(), GPRS_USER, GPRS_PASS)) {
    Serial.println(F("[GSM] GPRS failed (APN wrong / no data pack?)"));
    gprsReady = false;
    return false;
  }
  gprsReady = true;
  Serial.printf("[GSM] GPRS up: %s\n", modem.getLocalIP().c_str());
  return true;
#else
  return false;
#endif
}

void mqttCallback(char *topic, byte *payload, unsigned int len);

bool mqttConnect() {
  if (mqtt.connected()) return true;
  if (millis() - lastMqttTry < 5000) return false;
  lastMqttTry = millis();

  String clientId = "esp32-veh-";
  clientId += String((uint32_t)ESP.getEfuseMac(), HEX);

  Serial.printf("[MQTT] connecting via %s ...\n",
                activeLink == LINK_WIFI ? "WiFi" : "2G");
  if (mqtt.connect(clientId.c_str(), S.tbToken.c_str(), NULL)) {
    Serial.println(F("[MQTT] connected"));
    mqtt.subscribe("v1/devices/me/rpc/request/+");
    mqtt.subscribe("v1/devices/me/attributes");                 // shared attribute updates
    mqtt.publish("v1/devices/me/attributes/request/1", "{}");    // fetch what is stored now
    mqtt.publish("v1/devices/me/attributes", "{\"fw\":\"" FW_VERSION "\"}");
    return true;
  }
  Serial.printf("[MQTT] failed, rc=%d\n", mqtt.state());
  return false;
}

bool linkEnsure() {
  if (mqtt.connected()) return true;

#if WIFI_ENABLED
  if (activeLink != LINK_WIFI && wifiTryConnect(8000)) {
    activeLink = LINK_WIFI;
    mqtt.setClient(wifiClient);
  }
#endif

  if (activeLink == LINK_NONE ||
      (activeLink == LINK_WIFI && WiFi.status() != WL_CONNECTED)) {
    if (!gsmReady && !gsmBegin()) {
      activeLink = LINK_NONE;
      return false;
    }
    if (gprsConnect()) {
      activeLink = LINK_GSM;
      mqtt.setClient(gsmClient);
    } else {
      activeLink = LINK_NONE;
      return false;
    }
  }

  if (mqttConnect()) {
    lastPublishOk = millis();
    return true;
  }
  return false;
}

bool commsSwitchToWifi() {
#if WIFI_ENABLED
  if (S.wifiSsid.length() == 0) return false;
  if (S.wifiSsid.startsWith("YOUR_")) return false;
  if (WiFi.status() == WL_CONNECTED) return true;

  Serial.printf("[WIFI] connecting to \"%s\" ...\n", S.wifiSsid.c_str());
  WiFi.mode(WIFI_STA);
  WiFi.begin(S.wifiSsid.c_str(), S.wifiPass.c_str());

  unsigned long t0 = millis();
  while (millis() - t0 < 12000) {
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("[WIFI] connected, IP %s -> switching to WiFi link\n",
                    WiFi.localIP().toString().c_str());
      activeLink = LINK_WIFI;
      mqtt.setClient(wifiClient);
      mqtt.disconnect();          // reconnect happens in linkEnsure()
      return true;
    }
    delay(150);
  }
  Serial.println(F("[WIFI] connection failed - staying on 2G"));
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  return false;
#else
  return false;
#endif
}

void commsLoop() {
  static unsigned long lastHealthCheck = 0;

  if (millis() - lastHealthCheck > 5000) {          // do not spam AT commands
    lastHealthCheck = millis();
    if (activeLink == LINK_WIFI && WiFi.status() != WL_CONNECTED) {
      Serial.println(F("[NET] WiFi lost"));
      activeLink = LINK_NONE;
      mqtt.disconnect();
    }
    if (activeLink == LINK_GSM && !modem.isGprsConnected()) {
      Serial.println(F("[GSM] GPRS lost"));
      activeLink = LINK_NONE;
      mqtt.disconnect();
    }
  }
  mqtt.loop();

  if (millis() - lastLinkTry > LINK_RETRY_MS) {
    lastLinkTry = millis();
    linkEnsure();
  }
}

bool publishPayload(const String &json) {
  if (!linkEnsure()) return false;
  if (!mqtt.connected()) return false;
  if (mqtt.publish("v1/devices/me/telemetry", json.c_str())) {
    lastPublishOk = millis();
    return true;
  }
  return false;
}

static bool flushOne(const String &line) {
  if (!mqtt.connected()) return false;
  return mqtt.publish("v1/devices/me/telemetry", line.c_str());
}

void publishOrBuffer(const String &json) {
  if (!publishPayload(json)) {
    storageAppend(json);
    Serial.printf("[LOG] buffered offline (%u bytes pending)\n",
                  (unsigned)storagePendingBytes());
  } else if (storagePendingBytes() > 0) {
    int n = storageFlush(flushOne);          // drain old records slowly
    if (n) Serial.printf("[LOG] flushed %d buffered record(s)\n", n);
  }
}

bool smsSend(const String &number, const String &text) {
#if GPRS_ENABLED
  if (!gsmReady) return false;
  bool ok = modem.sendSMS(number, text);
  Serial.printf("[SMS] -> %s : %s  (%s)\n", number.c_str(), text.c_str(), ok ? "sent" : "FAILED");
  return ok;
#else
  return false;
#endif
}

static String modemLine(uint32_t timeoutMs) {
  String line;
  unsigned long start = millis();
  while (millis() - start < timeoutMs) {
    while (modem.stream.available()) {
      char c = modem.stream.read();
      if (c == '\n') { line.trim(); return line; }
      if (c != '\r') line += c;
    }
    delay(1);
  }
  line.trim();
  return line;
}

int smsPoll(void (*handler)(const String &)) {
#if GPRS_ENABLED
  if (!gsmReady) return 0;

  modem.sendAT(GF("+CMGF=1"));            // text mode
  modem.waitResponse(1000L);

  modem.sendAT(GF("+CMGL=\"REC UNREAD\",1"));   // 1 = mark as read
  int count = 0;
  unsigned long start = millis();
  while (millis() - start < 4000) {
    String line = modemLine(600);
    if (line.length() == 0) continue;
    if (line.startsWith(F("+CMGL:"))) {
      String body = modemLine(1500);
      if (body.length()) {
        Serial.printf("[SMS] in: %s\n", body.c_str());
        if (handler) handler(body);
        count++;
      }
      continue;
    }
    if (line == "OK" || line == "ERROR") break;
  }
  return count;
#else
  return 0;
#endif
}

// =====================================================================
//   10) accident / theft / geofence / motor cut-off / SMS commands
// =====================================================================

enum AlertState : uint8_t { AL_IDLE, AL_COUNTDOWN, AL_ALARM };

static AlertState  alertState   = AL_IDLE;
static unsigned long countdownStart = 0;
static unsigned long lastTheftSms  = 0;
static unsigned long lastGeoAlert  = 0;
static unsigned long lastBatWarn   = 0;
static int  impactHits = 0;
static unsigned long firstImpact = 0;
static unsigned long theftSince = 0;   // first moment of unauthorised movement

static bool armed        = false;
static bool motorEnabled = true;
static bool motorLockedByAlarm = false;   // lock came from an alarm, not the user
static float batteryV    = 0.0f;
static String eventName  = "normal";
static unsigned long eventHoldUntil = 0;   // keep the last event visible to the app
#define EVENT_STICKY_MS 35000UL
static String        alertPhone        = ALERT_PHONE;
static String        ownerPhone        = OWNER_PHONE;
static volatile bool wifiReconnectPending = false;   // set when the app sends new WiFi
static double        homeLat           = HOME_LAT;      // geofence centre (NVS / app / SETHOME)
static double        homeLon           = HOME_LON;
static float         geoRadiusM        = GEOFENCE_RADIUS_M;
static float         accThresholdG     = ACC_G_THRESHOLD;
static unsigned long telemetryPeriodMs = TELEMETRY_PERIOD_MS;
static bool          stateDirty        = true;      // armed/motor changed -> push to ThingsBoard

static volatile int  driveCmd         = 0;
static unsigned long driveLastCmd     = 0;
#define DRIVE_HOLD_MS  4000UL                       // dead-man: stop if no new command

void publishEvent(const String &ev);     // defined further down

#if USE_MOTOR_ENABLE && MOTOR_PWM
static const uint8_t MOTOR_DUTY = (uint8_t)((MOTOR_SPEED_PCT * 255) / 100);
#endif

void motorApply() {
  // no relay module in this build -> the L298N is stopped further down
#if USE_MOTOR_ENABLE && MOTOR_PWM
  ledcWrite(PIN_M_ENA, motorEnabled ? MOTOR_DUTY : 0);   // speed-limited
  ledcWrite(PIN_M_ENB, motorEnabled ? MOTOR_DUTY : 0);
#elif USE_MOTOR_ENABLE
  digitalWrite(PIN_M_ENA, motorEnabled ? HIGH : LOW);    // L298N H-bridge enable
  digitalWrite(PIN_M_ENB, motorEnabled ? HIGH : LOW);
#endif
  if (!motorEnabled) {                       // cut-off wins over every drive command
    digitalWrite(PIN_M_IN1, LOW);
    digitalWrite(PIN_M_IN2, LOW);
    digitalWrite(PIN_M_IN3, LOW);
    digitalWrite(PIN_M_IN4, LOW);
    return;
  }
  switch (driveCmd) {                        // motor live -> follow the last command
    case 1:                                  // forward
      digitalWrite(PIN_M_IN1, HIGH); digitalWrite(PIN_M_IN2, LOW);
      digitalWrite(PIN_M_IN3, HIGH); digitalWrite(PIN_M_IN4, LOW);
      break;
    case 2:                                  // backward
      digitalWrite(PIN_M_IN1, LOW);  digitalWrite(PIN_M_IN2, HIGH);
      digitalWrite(PIN_M_IN3, LOW);  digitalWrite(PIN_M_IN4, HIGH);
      break;
    case 3:                                  // turn left
      digitalWrite(PIN_M_IN1, LOW);  digitalWrite(PIN_M_IN2, HIGH);
      digitalWrite(PIN_M_IN3, HIGH); digitalWrite(PIN_M_IN4, LOW);
      break;
    case 4:                                  // turn right
      digitalWrite(PIN_M_IN1, HIGH); digitalWrite(PIN_M_IN2, LOW);
      digitalWrite(PIN_M_IN3, LOW);  digitalWrite(PIN_M_IN4, HIGH);
      break;
    default:                                 // stop / coast
      digitalWrite(PIN_M_IN1, LOW);  digitalWrite(PIN_M_IN2, LOW);
      digitalWrite(PIN_M_IN3, LOW);  digitalWrite(PIN_M_IN4, LOW);
      break;
  }
}

void driveSet(int cmd) {
  if (cmd != 0 && !motorEnabled) {
    Serial.println(F("[DRIVE] refused - motor is CUT (press Enable motor)"));
    cmd = 0;
  }
  driveCmd = cmd;
  driveLastCmd = millis();
  motorApply();
  Serial.printf("[DRIVE] %s%s\n",
                cmd == 1 ? "FORWARD" : cmd == 2 ? "BACK" :
                cmd == 3 ? "LEFT"    : cmd == 4 ? "RIGHT" : "STOP",
                (cmd != 0 && alertState != AL_IDLE) ? "  (alarm active - still allowed)" : "");
}

void motorSetEnabled(bool en, bool clearAlarm = true) {
  motorEnabled = en;
  driveCmd = 0;                          // never keep a drive command pending
  motorLockedByAlarm = en ? false : !clearAlarm;
  if (!en && clearAlarm) {
    if (alertState != AL_IDLE) {
      alertState = AL_IDLE;
      impactHits = 0;
      uiSet(armed ? UI_ARMED : UI_OK);
      Serial.println(F("[ALARM] cleared by Cut motor"));
    }
  }
  motorApply();
  stateDirty = true;                     // tell the app (ThingsBoard attribute)
  publishEvent(en ? "motor_on" : "motor_cut");   // ...and as a telemetry event
  Serial.printf("[MOTOR] %s\n", en ? "ENABLED" : "CUT OFF");
}

void publishState() {
  if (!mqtt.connected()) return;
  char buf[80];
  snprintf(buf, sizeof(buf), "{\"armed\":%s,\"motor\":%s}",
           armed ? "true" : "false", motorEnabled ? "true" : "false");
  mqtt.publish("v1/devices/me/attributes", buf);
  stateDirty = false;
  Serial.printf("[ATTR] state -> %s\n", buf);
}

void setArmed(bool on) {
  armed = on;
  uiSet(on ? UI_ARMED : UI_OK);
  stateDirty = true;
  publishEvent(on ? "armed" : "disarmed");
  Serial.printf("[ARM] %s\n", on ? "ARMED" : "DISARMED");
}

void resumeMotorIfLocked() {
  if (motorLockedByAlarm) {
    motorSetEnabled(true, false);
    Serial.println(F("[MOTOR] re-enabled by Reset alarm"));
  }
}

void motorPinsInit() {
  pinMode(PIN_M_IN1, OUTPUT); digitalWrite(PIN_M_IN1, LOW);
  pinMode(PIN_M_IN2, OUTPUT); digitalWrite(PIN_M_IN2, LOW);
  pinMode(PIN_M_IN3, OUTPUT); digitalWrite(PIN_M_IN3, LOW);
  pinMode(PIN_M_IN4, OUTPUT); digitalWrite(PIN_M_IN4, LOW);
}

void alertsBegin() {
#if USE_MOTOR_ENABLE && MOTOR_PWM
  ledcAttach(PIN_M_ENA, 5000, 8);      // 5 kHz, 8-bit
  ledcAttach(PIN_M_ENB, 5000, 8);
#elif USE_MOTOR_ENABLE
  pinMode(PIN_M_ENA, OUTPUT);
  pinMode(PIN_M_ENB, OUTPUT);
#endif
  pinMode(PIN_M_IN1, OUTPUT);
  pinMode(PIN_M_IN2, OUTPUT);
  pinMode(PIN_M_IN3, OUTPUT);
  pinMode(PIN_M_IN4, OUTPUT);
#if USE_BUTTONS
  pinMode(PIN_BTN_SAFE, INPUT_PULLUP);
  pinMode(PIN_BTN_ARM, INPUT_PULLUP);
#endif
  motorApply();
}

double distanceMeters(double lat1, double lon1, double lat2, double lon2) {
  const double R = 6371000.0;
  double dLat = (lat2 - lat1) * DEG_TO_RAD;
  double dLon = (lon2 - lon1) * DEG_TO_RAD;
  double a = sin(dLat / 2) * sin(dLat / 2) +
             cos(lat1 * DEG_TO_RAD) * cos(lat2 * DEG_TO_RAD) *
             sin(dLon / 2) * sin(dLon / 2);
  return 2 * R * atan2(sqrt(a), sqrt(1 - a));
}

String mapsLink() {
  if (!gpsHasFix()) return String("(no GPS fix)");
  char buf[96];
  snprintf(buf, sizeof(buf), "https://maps.google.com/?q=%.6f,%.6f", gpsLat(), gpsLon());
  return String(buf);
}

String buildTelemetry() {
  char buf[340];
#if USE_BATTERY_SENSE
  const char *batKey = "\"battery_v\":%.2f,";
#else
  const char *batKey = "";
#endif
  char bat[32];
  snprintf(bat, sizeof(bat), batKey, batteryV);

  if (gpsHasFix()) {
    snprintf(buf, sizeof(buf),
             "{\"fix\":1,\"motor\":%d,\"lat\":%.6f,\"lon\":%.6f,\"speed_kmh\":%.1f,"
             "\"g_total\":%.2f,%s\"sats\":%d,\"event\":\"%s\"}",
             motorEnabled ? 1 : 0, gpsLat(), gpsLon(), gpsSpeedKmh(), mpu.gTotal,
             bat, gpsSats(), eventName.c_str());
  } else {
    snprintf(buf, sizeof(buf),
             "{\"fix\":0,\"motor\":%d,\"speed_kmh\":0.0,\"g_total\":%.2f,%s"
             "\"sats\":%d,\"event\":\"%s\"}",
             motorEnabled ? 1 : 0, mpu.gTotal, bat, gpsSats(), eventName.c_str());
  }
  return String(buf);
}

void publishEvent(const String &ev) {
  eventName = ev;
  eventHoldUntil = millis() + EVENT_STICKY_MS;   // stays visible for 35 s
  publishOrBuffer(buildTelemetry());
}

void accidentFire() {
  alertState = AL_ALARM;
  driveSet(0);                          // stop; driveSet blocks further commands
  uiSet(UI_ALERT);
  String msg = "ACCIDENT DETECTED!\nVehicle: vehicle-01\n";
  msg += "Location: " + mapsLink();
  msg += "\nReply SAFE if this was a false alarm.";
  smsSend(alertPhone, msg);
  publishEvent("accident");
  Serial.println(F("[ALERT] accident SMS + telemetry sent"));
  countdownStart = millis();
}

void accidentCancel() {
  alertState = AL_IDLE;
  impactHits = 0;
  uiSet(armed ? UI_ARMED : UI_OK);
  smsSend(alertPhone, "FALSE ALARM - driver pressed I'm Safe.");
  publishEvent("sos_cancelled");
  Serial.println(F("[ALERT] cancelled by user"));
}

void theftFire() {
  if (millis() - lastTheftSms < 60000UL) return;
  lastTheftSms = millis();
  alertState = AL_ALARM;               // sticky: stays until Cut motor / Reset
  countdownStart = millis();
  uiSet(UI_ALERT);
  String msg = "THEFT ALERT!\nUnauthorized movement of vehicle-01.\n";
  msg += "Location: " + mapsLink();
  msg += "\nReply CUTOFF to stop the motor.";
  smsSend(alertPhone, msg);
  publishEvent("theft");
  Serial.println(F("[ALERT] theft SMS + telemetry sent"));
}

void geofenceFire() {
  if (millis() - lastGeoAlert < 120000UL) return;
  lastGeoAlert = millis();
  alertState = AL_ALARM;
  countdownStart = millis();
  uiSet(UI_ALERT);
  String msg = "GEOFENCE EXIT!\nvehicle-01 left the allowed area.\n";
  msg += "Location: " + mapsLink();
  smsSend(alertPhone, msg);
  publishEvent("geofence_exit");
  Serial.println(F("[ALERT] geofence SMS + telemetry sent"));
}

void updateAlerts() {
  unsigned long now = millis();

  if (driveCmd != 0 && now - driveLastCmd > DRIVE_HOLD_MS) driveSet(0);

  if (stateDirty && mqtt.connected()) publishState();

  if (rpcMotorCmd >= 0) {
    motorSetEnabled(rpcMotorCmd == 1, true);
    rpcMotorCmd = -1;
  }

  if (rpcAlarmReset) {
    rpcAlarmReset = false;
    alertState = AL_IDLE;
    impactHits = 0;
    theftSince = 0;
    driveSet(0);
    uiSet(armed ? UI_ARMED : UI_OK);
    Serial.println(F("[ALARM] cleared by app request"));
  }

  if (alertState == AL_IDLE && mpu.gTotal >= accThresholdG) {
    if (impactHits == 0) firstImpact = now;
    impactHits++;
    if (impactHits >= 2 && (now - firstImpact) <= ACC_CONFIRM_MS) {
      alertState = AL_COUNTDOWN;
      countdownStart = now;
      impactHits = 0;
      uiSet(UI_ALERT);
      Serial.println(F("[ALERT] impact! 15s countdown started"));
    }
  } else if (impactHits > 0 && now - firstImpact > ACC_CONFIRM_MS) {
    impactHits = 0;
  }

  if (alertState == AL_COUNTDOWN && now - countdownStart >= SOS_COUNTDOWN_MS) {
    accidentFire();
  }

  if (armed && alertState == AL_IDLE) {
    bool moving = (driveCmd != 0 && motorEnabled) ||
                  mpu.deviation > THEFT_G_THRESHOLD ||
                  (gpsHasFix() && gpsSpeedKmh() > THEFT_SPEED_KMH);
    if (moving) {
      if (theftSince == 0) {
        theftSince = now;
        Serial.println(F("[ARM] movement detected - watching ..."));
      } else if (now - theftSince >= THEFT_HOLD_MS) {
        theftSince = 0;
        theftFire();
      }
    } else {
      theftSince = 0;
    }
  } else {
    theftSince = 0;
  }

  if (armed && gpsHasFix()) {
    double d = distanceMeters(homeLat, homeLon, gpsLat(), gpsLon());
    if (d > geoRadiusM) geofenceFire();
  }

  if (alertState == AL_ALARM && uiMode != UI_ALERT) uiSet(UI_ALERT);

#if USE_BATTERY_SENSE
  if (batteryV > 0 && batteryV < 7.0f && now - lastBatWarn > 1800000UL) {
    lastBatWarn = now;
    char buf[64];
    snprintf(buf, sizeof(buf), "LOW BATTERY: %.2f V. Please charge.", batteryV);
    smsSend(alertPhone, String(buf));
    publishEvent("low_battery");
  }
#endif

  if (alertState == AL_ALARM && now - countdownStart > 90000UL) {
    alertState = AL_IDLE;
    uiSet(armed ? UI_ARMED : UI_OK);
    Serial.println(F("[ALARM] auto-cleared after 90 s (motor untouched)"));
  }
}

void handleSmsCommand(const String &body) {
  String cmd = body;
  cmd.trim();
  cmd.toUpperCase();

  if (cmd.startsWith("CUTOFF")) {
    motorSetEnabled(false);
    smsSend(ownerPhone, "Motor DISABLED. Reply RESUME to enable.");
  } else if (cmd.startsWith("RESUME")) {
    motorSetEnabled(true);
    smsSend(ownerPhone, "Motor ENABLED.");
  } else if (cmd.startsWith("FWD") || cmd.startsWith("FORWARD")) {
    driveSet(1);
    smsSend(ownerPhone, "Moving FORWARD for 4 s (send STOP to stop now).");
  } else if (cmd.startsWith("BACK")) {
    driveSet(2);
    smsSend(ownerPhone, "Moving BACKWARD for 4 s.");
  } else if (cmd.startsWith("LEFT")) {
    driveSet(3);
    smsSend(ownerPhone, "Turning LEFT for 4 s.");
  } else if (cmd.startsWith("RIGHT")) {
    driveSet(4);
    smsSend(ownerPhone, "Turning RIGHT for 4 s.");
  } else if (cmd.startsWith("STOP")) {
    driveSet(0);
    smsSend(ownerPhone, "Motors stopped (power still on).");
  } else if (cmd.startsWith("LOC")) {
    smsSend(ownerPhone, "Location: " + mapsLink());
  } else if (cmd.startsWith("SAFE")) {
    accidentCancel();
  } else if (cmd.startsWith("ARM")) {
    setArmed(true);
    smsSend(ownerPhone, "System ARMED (theft + geofence active).");
  } else if (cmd.startsWith("DISARM")) {
    setArmed(false);
    smsSend(ownerPhone, "System DISARMED.");
  } else if (cmd.startsWith("STATUS")) {
    char buf[220];
    snprintf(buf, sizeof(buf),
             "STATUS\nLink:%s\nGPS:%s\nSats:%d\nBattery:%.2fV\nCSQ:%d\nArmed:%s\nMotor:%s",
             activeLink == LINK_WIFI ? "WiFi" : (activeLink == LINK_GSM ? "2G" : "NONE"),
             gpsHasFix() ? "FIX" : "NO FIX", gpsSats(), batteryV, gsmCsq,
             armed ? "YES" : "NO", motorEnabled ? "ON" : "OFF");
    smsSend(ownerPhone, String(buf));
  } else if (cmd.startsWith("RADIUS")) {           // RADIUS 250
    float v = cmd.substring(6).toFloat();
    if (v >= 20 && v <= 5000) {
      geoRadiusM = v;
      S.geoRadiusM = v; settingsSave();
      smsSend(ownerPhone, "Geofence radius = " + String(geoRadiusM, 0) + " m");
    } else {
      smsSend(ownerPhone, "Use: RADIUS 20-5000");
    }
  } else if (cmd.startsWith("THRESH")) {           // THRESH 3.0
    float v = cmd.substring(6).toFloat();
    if (v >= 1.2 && v <= 8.0) {
      accThresholdG = v;
      S.accThresholdG = v; settingsSave();
      smsSend(ownerPhone, "Accident threshold = " + String(accThresholdG, 2) + " g");
    } else {
      smsSend(ownerPhone, "Use: THRESH 1.2-8.0");
    }
  } else if (cmd.startsWith("SETHOME")) {          // SETHOME -> current GPS position becomes home
    if (gpsHasFix()) {
      homeLat = gpsLat();  homeLon = gpsLon();
      S.homeLat = homeLat; S.homeLon = homeLon; settingsSave();
      smsSend(ownerPhone, "Home point saved: " + String(homeLat, 6) + ", " + String(homeLon, 6));
      publishEvent("home_set");
    } else {
      smsSend(ownerPhone, "No GPS fix yet - go outside, wait 1-2 min, then send SETHOME again.");
    }
  } else if (cmd.startsWith("HOME")) {             // HOME 23.746466,90.376015
    String a = body; a.trim(); a = a.substring(4); a.trim();
    int comma = a.indexOf(',');
    if (comma > 0) {
      double la = a.substring(0, comma).toDouble();
      double lo = a.substring(comma + 1).toDouble();
      if (la > -90 && la < 90 && lo > -180 && lo < 180 && !(la == 0 && lo == 0)) {
        homeLat = la; homeLon = lo;
        S.homeLat = la; S.homeLon = lo; settingsSave();
        smsSend(ownerPhone, "Home point = " + String(homeLat, 6) + ", " + String(homeLon, 6));
        publishEvent("home_set");
      } else {
        smsSend(ownerPhone, "Bad coordinates. Use: HOME 23.746466,90.376015");
      }
    } else {
      smsSend(ownerPhone, "Use: HOME 23.746466,90.376015  (or SETHOME to use the current position)");
    }
  } else if (cmd.startsWith("PHONE")) {            // PHONE +8801...
    String num = body;
    num.trim();
    num = num.substring(5);
    num.trim();
    if (num.length() >= 10) {
      alertPhone = num;
      smsSend(ownerPhone, "Alert phone set to " + alertPhone);
    } else {
      smsSend(ownerPhone, "Use: PHONE +8801XXXXXXXXX");
    }
  } else {
    smsSend(ownerPhone, "Unknown. Try: LOC / FWD / BACK / LEFT / RIGHT / STOP / CUTOFF / RESUME / ARM / DISARM / SAFE / STATUS / RADIUS / THRESH / PHONE / SETHOME / HOME");
  }
}

static float jsonNum(const String &s, const char *key, float dflt) {
  int i = s.indexOf(String("\"") + key + "\"");
  if (i < 0) return dflt;
  int c = s.indexOf(':', i);
  if (c < 0) return dflt;
  String v = s.substring(c + 1);
  v.trim();
  if (!v.length()) return dflt;
  if (!isDigit(v[0]) && v[0] != '-' && v[0] != '+') return dflt;
  return v.toFloat();
}

static double jsonDouble(const String &s, const char *key, double dflt) {
  int i = s.indexOf(String("\"") + key + "\"");
  if (i < 0) return dflt;
  int c = s.indexOf(':', i);
  if (c < 0) return dflt;
  String v = s.substring(c + 1);
  v.trim();
  if (!v.length()) return dflt;
  if (!isDigit(v[0]) && v[0] != '-' && v[0] != '+') return dflt;
  return v.toDouble();
}

static String jsonStr(const String &s, const char *key, const String &dflt) {
  int i = s.indexOf(String("\"") + key + "\"");
  if (i < 0) return dflt;
  int c = s.indexOf(':', i);
  if (c < 0) return dflt;
  int p = c + 1;
  while (p < (int)s.length() && (s[p] == ' ' || s[p] == '\t')) p++;
  if (p >= (int)s.length()) return dflt;
  if (s[p] == 'n') return dflt;                     // null
  if (s[p] == '"') {                                // "quoted text"
    int q2 = s.indexOf('"', p + 1);
    if (q2 < 0) return dflt;
    return s.substring(p + 1, q2);
  }
  int e = p;
  while (e < (int)s.length() && s[e] != ',' && s[e] != '}' && s[e] != ']') e++;
  String v = s.substring(p, e);
  v.trim();
  return v.length() ? v : dflt;
}

static String normalizePhone(const String &in) {
  String d = "";
  for (size_t i = 0; i < in.length(); i++) {
    char ch = in[i];
    if (isDigit(ch) || (ch == '+' && d.length() == 0)) d += ch;
  }
  if (d.length() < 10) return String("");
  if (d.startsWith("+")) return d;
  if (d.length() == 11 && d[0] == '0')  return "+88" + d;      // 01712...
  if (d.length() == 10 && d[0] == '1')  return "+880" + d;     // 1712...
  if (d.length() == 13 && d.startsWith("880")) return "+" + d;
  return (d.length() >= 12) ? ("+" + d) : String("");
}

void applyAttributes(const String &payload) {
  Serial.printf("[ATTR] %s\n", payload.c_str());

  float r = jsonNum(payload, "geofence_m", -1);
  if (r >= 20 && r <= 5000) geoRadiusM = r;

  float t = jsonNum(payload, "acc_threshold_g", -1);
  if (t >= 1.2 && t <= 8.0) accThresholdG = t;

  float p = jsonNum(payload, "telemetry_s", -1);
  if (p >= 5 && p <= 3600) telemetryPeriodMs = (unsigned long)(p * 1000);

  String ph = normalizePhone(jsonStr(payload, "alert_phone", ""));
  if (ph.length() >= 12) {
    if (ph != alertPhone) Serial.printf("[ATTR] alert phone -> %s\n", ph.c_str());
    alertPhone = ph; S.alertPhone = ph; settingsSave();
  } else if (jsonStr(payload, "alert_phone", "").length()) {
    Serial.printf("[ATTR] alert_phone '%s' ignored (need +8801XXXXXXXXX)\n",
                  jsonStr(payload, "alert_phone", "").c_str());
  }

  String op = normalizePhone(jsonStr(payload, "owner_phone", ""));
  if (op.length() >= 12) {
    if (op != ownerPhone) Serial.printf("[ATTR] owner phone -> %s\n", op.c_str());
    ownerPhone = op; S.ownerPhone = op; settingsSave();
  }

  double hla = jsonDouble(payload, "home_lat", -999);
  double hlo = jsonDouble(payload, "home_lon", -999);
  if (hla > -90 && hla < 90 && hlo > -180 && hlo < 180 && !(hla == 0 && hlo == 0)) {
    homeLat = hla;  homeLon = hlo;
    S.homeLat = hla; S.homeLon = hlo;
    settingsSave();
    Serial.printf("[ATTR] home point = %.6f, %.6f (saved to NVS)\n", homeLat, homeLon);
  }

  String ssid = jsonStr(payload, "wifi_ssid", "");
  String wp   = jsonStr(payload, "wifi_pass", "");
  bool ssidNew = (ssid.length() > 0 && ssid != "null");
  bool passNew = (wp.length()   > 0 && wp   != "null");

  if (ssidNew && ssid != S.wifiSsid) {
    S.wifiSsid = ssid;
    if (passNew) S.wifiPass = wp;
    settingsSave();
    wifiReconnectPending = true;
    Serial.printf("[ATTR] new network \"%s\" (pass %s) - reconnecting\n",
                  ssid.c_str(), passNew ? "updated" : "unchanged");
  } else if (ssidNew && passNew && wp != S.wifiPass) {
    S.wifiPass = wp;
    settingsSave();
    wifiReconnectPending = true;
    Serial.println(F("[ATTR] same network, new password - reconnecting"));
  } else if (ssidNew && !passNew && ssid == S.wifiSsid) {
    Serial.println(F("[ATTR] wifi_pass empty - keeping the saved password"));
  }

  Serial.printf("[ATTR] radius=%.0fm thresh=%.2fg period=%lus phone=%s home=%.6f,%.6f\n",
                geoRadiusM, accThresholdG, telemetryPeriodMs / 1000,
                alertPhone.c_str(), homeLat, homeLon);
}

// =====================================================================
//   11) on-device setup page (hotspot + web form)
// =====================================================================

#include <WiFi.h>
#include <WebServer.h>

static WebServer provServer(80);
static bool      provSaved = false;

String provPage() {
  String h;
  h.reserve(3200);
  h += F("<!DOCTYPE html><html><head><meta charset='utf-8'>"
         "<meta name='viewport' content='width=device-width,initial-scale=1'>"
         "<title>Vehicle Tracker Setup</title><style>"
         "body{font-family:system-ui,sans-serif;background:#0b1220;color:#e8eefb;margin:0;padding:18px}"
         "h1{font-size:19px;margin:0 0 4px}p.m{color:#93a4bd;font-size:12px;margin:0 0 18px}"
         "label{display:block;font-size:12px;color:#93a4bd;margin:14px 0 6px}"
         "input,select{width:100%;padding:12px;border-radius:10px;border:1px solid #26364f;"
         "background:#0e1726;color:#e8eefb;font-size:15px;box-sizing:border-box}"
         "button{width:100%;margin-top:22px;padding:14px;border:0;border-radius:12px;"
         "background:#38bdf8;color:#04121f;font-size:16px;font-weight:700}"
         ".g{border-top:1px solid #1e2c44;margin-top:22px;padding-top:6px;font-size:11px;"
         "color:#93a4bd;text-transform:uppercase;letter-spacing:.8px}"
         "</style></head><body>"
         "<h1>Vehicle Tracker Setup</h1><p class='m'>ESP32 local setup page - saved values stay after reboot</p>"
         "<form method='POST' action='/save'>");

  h += F("<div class='g'>WiFi (optional - leave empty for 2G only)</div>");
  h += F("<label>WiFi name (SSID)</label><input name='ssid' value='");    h += S.wifiSsid;   h += F("'>");
  h += F("<label>WiFi password</label><input name='pass' value='");      h += S.wifiPass;   h += F("'>");

  h += F("<div class='g'>2G / SIM</div>");
  h += F("<label>APN (Banglalink: blweb | GP: gpinternet | Robi: internet)</label><input name='apn' value='");
  h += S.apn; h += F("'>");

  h += F("<div class='g'>Cloud</div>");
  h += F("<label>ThingsBoard access token</label><input name='token' value='"); h += S.tbToken; h += F("'>");

  h += F("<div class='g'>Phone numbers</div>");
  h += F("<label>Emergency number (alerts go here)</label><input name='alert' value='");
  h += S.alertPhone; h += F("'>");
  h += F("<label>Owner number (SMS commands come from here)</label><input name='owner' value='");
  h += S.ownerPhone; h += F("'>");

  h += F("<div class='g'>Geofence centre (home / parking)</div>");
  h += F("<label>Latitude</label><input name='hlat' type='number' step='any' value='");
  h += String(S.homeLat, 6); h += F("'>");
  h += F("<label>Longitude</label><input name='hlon' type='number' step='any' value='");
  h += String(S.homeLon, 6); h += F("'>");

  h += F("<div class='g'>Behaviour</div>");
  h += F("<label>Geofence radius (m)</label><input name='radius' type='number' value='");
  h += String(S.geoRadiusM, 0); h += F("'>");
  h += F("<label>Accident threshold (g)</label><input name='thresh' type='number' step='0.1' value='");
  h += String(S.accThresholdG, 2); h += F("'>");
  h += F("<label>Telemetry interval (s)</label><input name='period' type='number' value='");
  h += String(S.telemetryS); h += F("'>");

  h += F("<button type='submit'>Save &amp; restart</button></form>"
         "</body></html>");
  return h;
}

void provHandleRoot() {
  provServer.send(200, "text/html; charset=utf-8", provPage());
}

void provHandleSave() {
  S.wifiSsid      = provServer.arg("ssid");   S.wifiSsid.trim();
  S.wifiPass      = provServer.arg("pass");
  S.apn           = provServer.arg("apn");    S.apn.trim();
  S.tbToken       = provServer.arg("token");  S.tbToken.trim();
  S.alertPhone    = provServer.arg("alert");  S.alertPhone.trim();
  S.ownerPhone    = provServer.arg("owner");  S.ownerPhone.trim();
  double hla      = provServer.arg("hlat").toDouble();
  double hlo      = provServer.arg("hlon").toDouble();
  S.geoRadiusM    = provServer.arg("radius").toFloat();
  S.accThresholdG = provServer.arg("thresh").toFloat();
  S.telemetryS    = provServer.arg("period").toInt();

  if (hla > -90 && hla < 90 && hlo > -180 && hlo < 180 && !(hla == 0 && hlo == 0)) {
    S.homeLat = hla; S.homeLon = hlo;
  }
  if (S.geoRadiusM < 20)     S.geoRadiusM = 150;
  if (S.accThresholdG < 1.2) S.accThresholdG = 2.5;
  if (S.telemetryS < 5)      S.telemetryS = 30;

  settingsSave();
  provSaved = true;

  provServer.send(200, "text/html; charset=utf-8",
    "<body style='font-family:system-ui;background:#0b1220;color:#e8eefb;padding:28px'>"
    "<h2>Saved ✓</h2><p>Device is restarting with the new settings...</p></body>");
  Serial.println(F("[PROV] settings saved to NVS, restarting"));
  delay(1500);
  ESP.restart();
}

bool provisioningRequested() {
#if !USE_BUTTONS
  return false;                              // no button installed -> never auto-open
#endif
  pinMode(PIN_BTN_SAFE, INPUT_PULLUP);
  unsigned long t0 = millis();
  while (millis() - t0 < 3000) {
    if (digitalRead(PIN_BTN_SAFE) == HIGH) return false;   // not pressed
    delay(10);
  }
  return true;
}

void provisioningRun() {
  Serial.println(F("\n[PROV] starting setup hotspot ..."));
  WiFi.mode(WIFI_AP);
  WiFi.softAP("VehicleTracker-Setup", "tracker123");
  delay(300);
  Serial.print(F("[PROV] connect to WiFi 'VehicleTracker-Setup' (pass: tracker123)\n"));
  Serial.print(F("[PROV] then open  http://"));
  Serial.println(WiFi.softAPIP());

  provServer.on("/", HTTP_GET, provHandleRoot);
  provServer.on("/save", HTTP_POST, provHandleSave);
  provServer.onNotFound([]() {
    provServer.send(200, "text/html; charset=utf-8", provPage());
  });
  provServer.begin();

  unsigned long t0 = millis();
  while (!provSaved && millis() - t0 < 300000UL) {
    provServer.handleClient();
    delay(2);
  }
  Serial.println(F("[PROV] timeout / done - restarting"));
  ESP.restart();
}

// =====================================================================
//   12) MAIN  -  setup() / loop()
// =====================================================================

void mqttCallback(char *topic, byte *payload, unsigned int len) {
  String t(topic);
  String p;
  p.reserve(len + 1);
  for (unsigned int i = 0; i < len; i++) p += (char)payload[i];

  Serial.printf("[RPC] %s -> %s\n", topic, p.c_str());

  int slash = t.lastIndexOf('/');
  String id = t.substring(slash + 1);

  if (t.indexOf("attributes") >= 0) {
    applyAttributes(p);
    return;
  }

  String response = "{}";
  if (p.indexOf("drive") >= 0) {
    char key = 0;
    int q1 = p.indexOf("\"params\"");
    if (q1 >= 0) q1 = p.indexOf('"', p.indexOf(':', q1) + 1);
    if (q1 >= 0 && q1 + 1 < (int)p.length()) {
      char c = toupper(p[q1 + 1]);
      if (c == 'F') key = 1; else if (c == 'B') key = 2;
      else if (c == 'L') key = 3; else if (c == 'R') key = 4;
    }
    driveSet(key);
    response = "{\"drive\":\"";
    response += (key == 1 ? "F" : key == 2 ? "B" : key == 3 ? "L" : key == 4 ? "R" : "S");
    response += "\"}";
  } else if (p.indexOf("motor") >= 0) {
    bool wantOn = p.indexOf("true") >= 0;
    rpcMotorCmd = wantOn ? 1 : 0;
    response = wantOn ? "{\"motor\":true}" : "{\"motor\":false}";
  } else if (p.indexOf("setArmed") >= 0 || p.indexOf("\"armed\"") >= 0) {
    bool wantArm = p.indexOf("true") >= 0;
    setArmed(wantArm);
    response = wantArm ? "{\"armed\":true}" : "{\"armed\":false}";
  } else if (p.indexOf("sosReset") >= 0) {
    alertState = AL_IDLE;
    impactHits = 0;
    driveSet(0);                    // stop immediately
    uiSet(armed ? UI_ARMED : UI_OK);
    response = "{\"sosReset\":true}";
  }

  String rt = "v1/devices/me/rpc/response/" + id;
  mqtt.publish(rt.c_str(), response.c_str());
}

static Btn btnSafe = {PIN_BTN_SAFE, false, 0};
static Btn btnArm  = {PIN_BTN_ARM,  false, 0};

static unsigned long tTelemetry = 0;
static unsigned long tBattery   = 0;
static unsigned long tSms       = 0;
static unsigned long tMpu       = 0;
static unsigned long tCsq       = 0;

void setup() {
  motorPinsInit();           // FIRST: brake the motors (kills the boot spin)
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println(F("================================================="));
  Serial.println(F(" Smart Vehicle Tracker  -  ESP32 / SIM800L / NEO-6M"));
  Serial.print(F(" firmware version : "));  Serial.println(F(FW_VERSION));
  Serial.println(F(" alarm cancel     : Cut motor / Reset alarm"));
  Serial.println(F("================================================="));

  settingsLoad();
  if (provisioningRequested()) {
    provisioningRun();          // restarts when the user saves
  }
  if (!settingsProvisioned()) {
    Serial.println(F("[PROV] no saved settings - using config.h defaults."));
    Serial.println(F("[PROV] hold \"I'm Safe\" while powering on to open the setup page."));
  }
  settingsLoad();               // reload whatever the user saved
  settingsPrint();

  alertPhone        = S.alertPhone;
  ownerPhone        = S.ownerPhone;
  homeLat           = S.homeLat;
  homeLon           = S.homeLon;
  geoRadiusM        = S.geoRadiusM;
  accThresholdG     = S.accThresholdG;
  telemetryPeriodMs = S.telemetryS * 1000UL;

  uiBegin();
  uiSet(UI_BOOT);

  alertsBegin();
  batteryBegin();
  storageBegin();

  if (mpuBegin()) Serial.println(F("[MPU] MPU6050 OK"));

  gpsBegin();
  Serial.printf("[GPS] NEO-6M on Serial2 (RX=%d, TX=%d) - first fix 30 s to 5 min\n", PIN_GPS_RX, PIN_GPS_TX);

  mqtt.setBufferSize(512);
  mqtt.setKeepAlive(60);
  mqtt.setServer(TB_HOST, TB_PORT);
  mqtt.setCallback(mqttCallback);

#if WIFI_ENABLED
  wifiScanPrint();     // shows whether the phone hotspot is visible at all
#endif
  gsmBegin();          // may take a while - that is normal
  linkEnsure();

  batteryV = readBatteryVoltage();
  uiSet(UI_OK);
  publishState();          // app buttons reflect the real state from boot
  uiBeep(80);
#if USE_BATTERY_SENSE
  Serial.printf("[SYS] battery %.2f V\n", batteryV);
#else
  Serial.println(F("[SYS] battery sensor off (USE_BATTERY_SENSE 0) - normal"));
#endif
}

void loop() {
  unsigned long now = millis();

  static unsigned long tMotorGuard = 0;
  if (now - tMotorGuard > 250) {
    tMotorGuard = now;
    if (driveCmd == 0) motorApply();
  }

  gpsPump();

  if (now - tMpu > 50) {          // 20 Hz sensor read
    tMpu = now;
    mpuRead();
  }

  uiUpdate();
  commsLoop();
  updateAlerts();

#if USE_BUTTONS
  if (btnEvent(btnSafe)) {
    if (alertState == AL_COUNTDOWN || alertState == AL_ALARM) accidentCancel();
    else { uiBeep(40); publishEvent("i_am_safe"); }
  }

  if (btnEvent(btnArm)) {
    setArmed(!armed);          // announces the change itself
    uiBeep(armed ? 120 : 60);
  }
#endif

  if (wifiReconnectPending) {
    wifiReconnectPending = false;
    if (commsSwitchToWifi()) publishEvent("wifi_connected");
    else                    publishEvent("wifi_failed");
  }

  if (now - tBattery > BATTERY_PERIOD_MS) {
    tBattery = now;
    batteryV = readBatteryVoltage();
  }

  if (now - tCsq > 60000UL && gsmReady) {
    tCsq = now;
    gsmCsq = modem.getSignalQuality();
  }

  if (now - tTelemetry > telemetryPeriodMs) {
    tTelemetry = now;
    if (eventHoldUntil && now > eventHoldUntil) {   // event was visible long enough
      eventName = "normal";
      eventHoldUntil = 0;
    }
    publishOrBuffer(buildTelemetry());
    Serial.printf("[LINK] %s | gps=%s | g=%.2f | bat=%.2f | pending=%u\n",
                  activeLink == LINK_WIFI ? "WiFi" :
                  (activeLink == LINK_GSM ? "2G" : "NONE"),
                  gpsHasFix() ? "FIX" : "NO FIX",
                  mpu.gTotal, batteryV, (unsigned)storagePendingBytes());
  }

  if (now - tSms > SMS_POLL_MS) {
    tSms = now;
    smsPoll(handleSmsCommand);
  }
}
