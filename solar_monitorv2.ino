// ESP32 solar monitor
//  - INA226 @ 0x45: solar panel voltage + current (single R020 shunt)
//  - Voltage sensor module (30k/7.5k divider, 5:1) on GPIO 34: battery voltage only
//  - PZEM-004T on UART2: AC load. Relay on GPIO 23. Buzzer on GPIO 13.
//  - ACS758-100B on GPIO 32: DC current battery -> inverter (cross-check for the PZEM estimate)
//  - Battery state: discharging | full | charging | unknown, posted on the battery_dc row
//    as p_current_a (smoothed net current, + = charging) and p_battery_status.
//    Net current = panel current - inverter DC draw.
//  - Battery estimate: percentage (SOC) and minutes to full / to empty, computed on the ESP32.
//  - Solar energy: running Wh counter posted as p_energy_wh on the solar_panel row.
//  - Networking runs in its own FreeRTOS task (core 0) with a kept-alive HTTPS connection.
//  - Buzzer: over-voltage, over-current, overload, critical battery and low battery alarms
// Libraries: "INA226_WE" (Wolfgang Ewald), "ArduinoJson". The PZEM is read directly.

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <esp_task_wdt.h>
#include <math.h>
#include <Wire.h>
#include <INA226_WE.h>

#define HAS_BATTERY_SENSOR  1     // set to 0 until the battery voltage module is wired

#define WIFI_SSID1 "MaxxWifi"
#define WIFI_PASS1   "Globe@Home0511"
#define WIFI_SSID "realme C67"
#define WIFI_PASS  "123456789"
#define SB_URL "https://nxbftyxdwlxowexwjiwf.supabase.co/rest/v1/rpc/ingest_reading"
#define SB_HEARTBEAT  "https://nxbftyxdwlxowexwjiwf.supabase.co/rest/v1/rpc/ingest_heartbeat"
#define SB_ANON     "eyJhbGciOiJIUzI1NiIsInR5cCI6IkpXVCJ9.eyJpc3MiOiJzdXBhYmFzZSIsInJlZiI6Im54YmZ0eXhkd2x4b3dleHdqaXdmIiwicm9sZSI6ImFub24iLCJpYXQiOjE3OTI0MDgyMjEsImV4cCI6MjEwNzk4NDIyMX0.xRHUCkJeOSaZCDPo4j1gtA9ljCRZNYku-nTgmIK07EU"
#define SB_CHECK_HOST "nxbftyxdwlxowexwjiwf.supabase.co"   // used by the connection test only
#define DEVICE_KEY  "49f05273fa4fbe45013a3792c57b4f660bc797c3855d8f99"

#define SEND_MS           20000   // 3 rows per cycle. If you change this, set settings.data_interval_seconds to match
#define HEARTBEAT_MS      20000
#define WIFI_RETRY_MS     15000
#define RED_LED_PIN       14
#define YELLOW_LED_PIN    26
#define GREEN_LED_PIN     33
#define BUZZER_PIN        13
#define I2C_SDA_PIN       21
#define I2C_SCL_PIN       22
#define PIN_V_BAT         34
#define PIN_I_INV         32
#define RELAY_PIN         23
#define PZEM_RX_PIN       16
#define PZEM_TX_PIN       17

// Many relay boards are active-low. Set LOW/HIGH to match your module.
#define RELAY_ON_LEVEL  LOW
#define RELAY_OFF_LEVEL HIGH

// ---- Solar INA226 ----
#define SOLAR_INA_ADDR    0x45
#define SOLAR_SHUNT_OHMS  0.020f
#define SOLAR_MAX_A       2.0f
#define SOLAR_DEADBAND_A  0.002f
#define SOLAR_AVERAGING   0         // 0 = INA226 default settings (as in your original firmware). 1 = hardware averaging (smoother with PWM controllers)

// ---- Battery voltage module ----
#define BAT_DIV_RATIO   5.0f
#define BAT_GAIN        1.0f      // calibrate: multimeter volts / displayed volts
#define ADC_SAT_MV      3100
#define NOISE_MV        250
#define BAT_MIN_V       5.0f
#define FAULT_SAMPLES   25

// ---- Inverter DC current: ACS758-100B (bidirectional), powered from 3V3 ----
#define INV_ZERO_MV       1690.0f   // output at 0 A. Inverter off, then type "zero" in the Serial Monitor
#define INV_MV_PER_A      13.2f
#define INV_GAIN          1.0f
#define INV_SIGN          1.0f
#define INV_DEADBAND_A    0.5f

// ---- Battery state ----
#define CONTROLLER_MPPT   0         // 0 = PWM (panel current goes to the battery), 1 = MPPT (use panel watts)
#define MPPT_EFF          0.95f
// Hysteresis: a state is entered at the ENTER value and only left at the (smaller) EXIT value.
#define DIS_ENTER_A       0.30f     // smoothed net below -this => discharging
#define DIS_EXIT_A        0.15f     // stays discharging until net rises above -this
#define CHG_ENTER_A       0.02f     // smoothed net above this => charging
#define CHG_EXIT_A        0.01f     // stays charging until net falls below this
#define FULL_BAT_V        13.7f     // full: battery at/above this and net charge current tapered
#define FULL_EXIT_V       13.3f     // leave "full" when the voltage drops below this
#define FULL_TAPER_A      0.5f      // net current into the battery below this counts as tapered
#define STATE_SAMPLES     15        // 15 x 200 ms = 3 s must hold before the state changes
#define NET_ALPHA         0.08f     // net-current smoothing (about 2.5 s)
#define NET_SNAP_A        1.0f      // a jump bigger than this (inverter on/off) is followed at once
#define INV_EFF           0.85f     // inverter DC-to-AC efficiency
#define IDLE_EST_A        1.0f      // smallest load used for the runtime estimate (inverter on, nothing plugged in is about 0.5-1.5 A)
#define EST_END_SOC       20.0f     // runtime is counted down to this percentage, not to 0 % (protects a lead-acid battery)
#define INV_IDLE_A        0.4f      // inverter no-load DC draw while ON. Measure with a DC clamp and adjust.
                                    // The frontend must map: charging | discharging | full | unknown

// ---- Battery estimate (percentage and time) ----
#define BAT_CAPACITY_AH   8.0f      // your 12 V 8 Ah lead-acid battery
#define SOC_LINEAR        0         // 1 = percentage is a straight line between BAT_SOC_EMPTY_V and BAT_SOC_FULL_V (like the dashboard's voltage estimate)
                                    // 0 = resting-voltage table below (your rested full battery reads about 12.8 V = 100 %)
#define BAT_SOC_FULL_V    13.8f     // voltage that counts as 100 %
#define BAT_SOC_EMPTY_V   11.0f     // voltage that counts as 0 %
#define BAT_R_OHM         0.05f     // battery + wiring resistance, used to remove load sag / charge lift
#define SEND_IDLE_STATUS  1         // 1 = post "idle" as "idle" (the database now accepts it). 0 = post it as "unknown".
#define SEND_RUNTIME_MIN  1         // 1 = also post p_battery_runtime_min. Run add_runtime_column.sql in Supabase FIRST.
#define SEND_CHARGE_ETA   1         // 1 = also post p_battery_charge_eta_min (minutes to full). Run add_charge_eta_column.sql FIRST.
#define SEND_BAT_ESTIMATE 1         // 1 = post the battery percentage as p_battery_pct (the database already accepts it)

// ---- Buzzer and alarms ----
#define BUZZER_ON_LEVEL  HIGH     // use LOW if your buzzer module is active-low
#define ALARM_HOLDOFF_MS 5000     // buzzer stays silent and alarms are ignored for the first 5 s after boot
#define OV_BAT_V         14.8f    // over-voltage: above normal charging (14.0-14.4 V absorption)
#define OV_HYST_V        0.3f
#define OC_SOLAR_A       2.0f
#define OC_HYST_A        0.2f
#define ALARM_SAMPLES    3

// Low battery (12 V lead-acid)
#define LOW_BAT_V         11.0f   // warning: single short beep every 10 s
#define CRIT_BAT_V        10.5f   // critical: triple beep every 2 s
#define LOWBAT_HYST_V     0.3f
#define LOWBAT_HOLD_SAMPLES 25    // 25 x 200 ms = must stay low for 5 s (30 s was too slow to notice)
#define USE_SERVER_ALARMS 1       // 1 = the buzzer also follows the alarms the database raises from your dashboard settings
#define LOW_BAT_BEEP      1

#define OVERLOAD_W        800.0f
#define OVERLOAD_SAMPLES  15

INA226_WE solarINA = INA226_WE(SOLAR_INA_ADDR);
HardwareSerial PZEMSerial(2);

bool relayOn = false;
float acVoltage = NAN, acCurrent = NAN, acPower = NAN, acEnergy = NAN;
float acFrequency = NAN, acPowerFactor = NAN;
uint32_t lastPzemRead = 0, lastPzemLog = 0;

struct SolarChan { float v, a; uint8_t bad; const char* status; bool seeded; };
SolarChan solar = {0, 0, 0, "unknown", false};

struct BatChan { float v, mv, spread; uint8_t bad; const char* reason; const char* status; bool seeded; };
BatChan bat = {0, 0, 0, 0, "ok", "unknown", false};

struct InvChan { float a, mv, spread; uint8_t bad; const char* status; bool seeded; };
InvChan inv = {0, 0, 0, 0, "unknown", false};
float invZeroMv = INV_ZERO_MV;
float batGain = BAT_GAIN;          // can be changed with the "cal" command

uint16_t invalidCnt = 0;           // samples the net-current inputs have been invalid
void invalidCntReset() { invalidCnt = 0; }
float batNetA = 0;                 // + charging, - discharging (smoothed)
float batSoc = -1.0f;              // battery percentage estimate, -1 = not known yet
float batEtaMin = NAN;             // minutes to full (charging) or to empty (discharging)
double solarWh = 0;
bool netValid = false;
const char* batState = "unknown";  // charging | discharging | full | idle | unknown (sensor problem)
float invDrawA = 0;                // inverter DC draw used for the net current (A)
float batChargeEtaMin = NAN;       // minutes until full, only while charging
float batRuntimeMin = NAN;         // minutes until empty at the present load, with no solar
volatile uint32_t lastOkMs = 0;      // time of the last fully successful send
volatile uint8_t  srvBat = 0;          // alarm from the database for the battery row: 0 none, 1 low, 2 critical
volatile uint32_t srvBatMs = 0;
volatile bool     srvOverload = false; // overload alarm from the database
volatile uint32_t srvOverMs = 0;
volatile uint8_t  testKind = 0;        // Serial "test ..." command: 1 ov, 2 oc, 3 overload, 4 critical, 5 low
volatile uint32_t testUntil = 0;
volatile bool dropConn = false;        // close the kept-alive connection before the next post (set once per send cycle)
volatile bool sendNow = false;     // set when the battery state changes: post immediately
const char* batWhy = "starting";   // why the state is what it is (printed on the Serial Monitor)

bool solarINAReady = false;
bool ovAlarm = false, ocAlarm = false;
bool lowBatAlarm = false, critBatAlarm = false, overloadAlarm = false;
bool seeded = false, wifiEverConnected = false;
volatile bool sendingData = false, supabaseSucceeded = false, sendFailed = false;

// LEDs: red fast blink = Wi-Fi lost | red double flash = last send failed
//       yellow fast blink = first connect | yellow pulse = connected, no success yet | yellow solid = sending
//       green pulse = last send succeeded
void ledUpdate() {
  uint32_t t = millis();
  bool red = false, yellow = false, green = false;
  bool wifi = WiFi.status() == WL_CONNECTED;
  if (wifi) wifiEverConnected = true;
  if (!wifi) {
    bool b = ((t / 150) % 2) == 0;
    if (wifiEverConnected) red = b; else yellow = b;
  } else if (sendingData) yellow = true;
  else if (sendFailed) {
    uint32_t p = t % 1500;
    red = (p < 120) || (p >= 240 && p < 360);
  } else if (supabaseSucceeded && t - lastOkMs < (uint32_t)SEND_MS * 2 + 5000) green = true;   // solid green = data is reaching the database
  else yellow = (t % 1000) < 120;

  digitalWrite(RED_LED_PIN, red);
  digitalWrite(YELLOW_LED_PIN, yellow);
  digitalWrite(GREEN_LED_PIN, green);
}

// Buzzer patterns, highest priority first:
//   over-voltage: fast continuous | over-current: slow long beeps | overload: double beep every 2 s
//   critical battery: triple beep every 2 s | low battery: one long beep every 4 s | otherwise silent
// Local alarms (measured here) and alarms reported by the database (your dashboard settings) both sound it.
void buzzerUpdate() {
  uint32_t t = millis();
  bool on = false;
  if (t >= ALARM_HOLDOFF_MS) {                 // hard mute during start-up
    uint32_t lim = (uint32_t)SEND_MS * 2 + 5000;
    bool ov = ovAlarm, oc = ocAlarm, ovl = overloadAlarm, crit = critBatAlarm, low = lowBatAlarm;
#if USE_SERVER_ALARMS
    if (srvBat == 2 && t - srvBatMs < lim) crit = true;
    if (srvBat == 1 && t - srvBatMs < lim) low = true;
    if (srvOverload && t - srvOverMs < lim) ovl = true;
#endif
    if (t < testUntil) {                       // Serial "test ..." command
      if (testKind == 1) ov = true;
      if (testKind == 2) oc = true;
      if (testKind == 3) ovl = true;
      if (testKind == 4) crit = true;
      if (testKind == 5) low = true;
    }
    if (ov) on = ((t / 100) % 2) == 0;
    else if (oc) on = (t % 1500) < 500;
    else if (ovl) {
      uint32_t p = t % 2000;
      on = (p < 150) || (p >= 300 && p < 450);
    } else if (crit) {
      uint32_t p = t % 2000;
      on = (p < 150) || (p >= 300 && p < 450) || (p >= 600 && p < 750);
    } else if (low && LOW_BAT_BEEP) {
      on = (t % 4000) < 400;
    }
  }
  digitalWrite(BUZZER_PIN, on ? BUZZER_ON_LEVEL : !BUZZER_ON_LEVEL);
}

// Serial Monitor commands: "relay on", "relay off", "status", "zero".
void handleSerialCommands() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  cmd.toLowerCase();
  if (cmd == "relay on") {
    relayOn = true;
    digitalWrite(RELAY_PIN, RELAY_ON_LEVEL);
    Serial.println("Relay ON: sockets 1 and 2 should be enabled.");
  } else if (cmd == "relay off") {
    relayOn = false;
    digitalWrite(RELAY_PIN, RELAY_OFF_LEVEL);
    Serial.println("Relay OFF: sockets 1 and 2 should be disabled.");
  } else if (cmd == "status") {
    Serial.printf("Relay: %s\n", relayOn ? "ON" : "OFF");
  } else if (cmd.startsWith("test ")) {
    String k = cmd.substring(5);
    uint8_t kind = k == "ov" ? 1 : k == "oc" ? 2 : k == "overload" ? 3 : k == "crit" ? 4 : k == "low" ? 5 : 0;
    if (kind) {
      testKind = kind; testUntil = millis() + 8000;
      Serial.printf("Buzzer test '%s' for 8 s.\n", k.c_str());
    } else {
      Serial.println("Usage: test ov | test oc | test overload | test crit | test low");
    }
  } else if (cmd.startsWith("cal ")) {
    float meter = cmd.substring(4).toFloat();
    if (meter > 5.0f && bat.v > 1.0f && bat.bad == 0) {
      batGain *= meter / bat.v;
      Serial.printf("Battery gain set to %.4f for this session. Put BAT_GAIN %.4ff in the code to keep it.\n", batGain, batGain);
    } else {
      Serial.println("Usage: cal 12.90  (type your multimeter reading in volts; the battery sensor must be working)");
    }
  } else if (cmd == "zero") {
    invZeroMv = inv.mv;
    Serial.printf("Inverter sensor zero = %.0f mV for this session. Put this value in INV_ZERO_MV.\n", invZeroMv);
  } else if (cmd.length()) {
    Serial.println("Commands: relay on | relay off | status | zero | cal <volts> | test ov|oc|overload|crit|low");
  }
}

uint16_t crc16(const uint8_t* d, int n) {
  uint16_t crc = 0xFFFF;
  for (int i = 0; i < n; i++) {
    crc ^= d[i];
    for (int b = 0; b < 8; b++) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : (crc >> 1);
  }
  return crc;
}

// Reads the PZEM-004T directly (Modbus-style frame, 9600 baud). Returns false if no valid reply.
bool pzemRead() {
  uint8_t req[8] = {0xF8, 0x04, 0x00, 0x00, 0x00, 0x0A, 0, 0};
  uint16_t c = crc16(req, 6);
  req[6] = c & 0xFF;
  req[7] = c >> 8;
  while (PZEMSerial.available()) PZEMSerial.read();
  PZEMSerial.write(req, 8);

  uint8_t buf[25];
  int n = 0;
  uint32_t t0 = millis();
  while (n < 25 && millis() - t0 < 350) {
    if (PZEMSerial.available()) buf[n++] = PZEMSerial.read();
    else delay(1);
  }
  if (n != 25 || buf[0] != 0xF8 || buf[1] != 0x04 || buf[2] != 0x14) return false;
  uint16_t rc = crc16(buf, 23);
  if (buf[23] != (rc & 0xFF) || buf[24] != (rc >> 8)) return false;

  auto w = [&](int i) -> uint32_t { return ((uint32_t)buf[i] << 8) | buf[i + 1]; };
  acVoltage     = w(3) / 10.0f;
  acCurrent     = (w(5) | (w(7) << 16)) / 1000.0f;
  acPower       = (w(9) | (w(11) << 16)) / 10.0f;
  acEnergy      = (w(13) | (w(15) << 16)) / 1000.0f;   // kWh
  acFrequency   = w(17) / 10.0f;
  acPowerFactor = w(19) / 100.0f;
  return true;
}

void readPZEM() {
  uint32_t now = millis();
  if (now - lastPzemRead < (isnan(acVoltage) ? 5000 : 2000)) return;
  lastPzemRead = now;

  if (!pzemRead()) {
    acVoltage = acCurrent = acPower = acEnergy = acFrequency = acPowerFactor = NAN;
  }

  if (now - lastPzemLog >= 5000) {
    lastPzemLog = now;
    if (isnan(acVoltage)) {
      Serial.println("[PZEM] No valid reading; check mains power on the PZEM, UART wiring (TX/RX crossed) and signal levels.");
    } else {
      Serial.printf("[PZEM] %.1f V | %.3f A | %.1f W | %.3f kWh | %.1f Hz | PF %.2f\n",
                    acVoltage, acCurrent, acPower, acEnergy, acFrequency, acPowerFactor);
    }
  }
}

void wifiTick() {
  static uint32_t last = 0, downSince = 0;
  static bool wasUp = false;
  bool up = WiFi.status() == WL_CONNECTED;
  uint32_t now = millis();
  if (up != wasUp) {
    wasUp = up;
    if (up) Serial.printf("[WiFi] connected to %s, RSSI %d dBm, IP %s\n", WIFI_SSID, WiFi.RSSI(), WiFi.localIP().toString().c_str());
    else { Serial.printf("[WiFi] LOST (status %d)\n", (int)WiFi.status()); downSince = now; }
  }
  if (up) return;
  if (!downSince) downSince = now;
  if (now - last < WIFI_RETRY_MS) return;
  last = now;
  if (now - downSince > 45000) {          // still down after 45 s: start a clean connection attempt
    Serial.println("[WiFi] still down, restarting the connection");
    WiFi.disconnect(false);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    downSince = now;
  } else {
    WiFi.reconnect();
  }
}

void readAdc(int pin, float& avg, float& spread) {
  uint32_t s = 0, lo = 99999, hi = 0;
  for (int n = 0; n < 32; n++) {
    uint32_t m = analogReadMilliVolts(pin);
    s += m;
    if (m < lo) lo = m;
    if (m > hi) hi = m;
  }
  avg = s / 32.0f;
  spread = (float)(hi - lo);
}

bool initSolarINA() {
  if (!solarINA.init()) return false;
  solarINA.setResistorRange(SOLAR_SHUNT_OHMS, SOLAR_MAX_A);
  // Average 64 conversions (about 140 ms). A PWM charge controller switches the panel current
  // on and off, so un-averaged readings jump between 0 and the peak and make the state flicker.
#if SOLAR_AVERAGING
  solarINA.setAverage(INA226_AVERAGE_64);
  solarINA.setConversionTime(INA226_CONV_TIME_1100);
#endif
  return true;
}

bool inaAlive() {
  for (int i = 0; i < 3; i++) {
    Wire.beginTransmission(SOLAR_INA_ADDR);
    Wire.write(0xFE);
    if (Wire.endTransmission(false) == 0 && Wire.requestFrom((uint8_t)SOLAR_INA_ADDR, (uint8_t)2) == 2) {
      uint16_t id = ((uint16_t)Wire.read() << 8) | Wire.read();
      if (id == 0x5449) return true;
    }
    delay(2);
  }
  return false;
}

void updateSolar(float k) {
  if (solarINAReady && !inaAlive()) solarINAReady = false;

  if (!solarINAReady) {
    solar.seeded = false;
    solar.bad = (solar.bad < 255) ? solar.bad + 1 : solar.bad;
    solar.status = (solar.bad >= FAULT_SAMPLES) ? "fault" : "unknown";
    return;
  }

  float v = solarINA.getBusVoltage_V();
  float a = solarINA.getCurrent_mA() / 1000.0f;
  if (!isfinite(v) || !isfinite(a) || v < 0.0f || v > 36.0f) {
    solar.bad = (solar.bad < 255) ? solar.bad + 1 : solar.bad;
  } else {
    if (fabsf(a) < SOLAR_DEADBAND_A) a = 0.0f;
    if (!solar.seeded) { solar.v = v; solar.a = a; solar.seeded = true; }
    else { solar.v += k * (v - solar.v); solar.a += k * (a - solar.a); }
    solar.bad = 0;
  }
  solar.status = (solar.bad >= FAULT_SAMPLES) ? "fault" : "ok";
}

#if HAS_BATTERY_SENSOR
void updateBat(float k) {
  readAdc(PIN_V_BAT, bat.mv, bat.spread);
  float raw = bat.mv / 1000.0f * BAT_DIV_RATIO * batGain;
  if (!bat.seeded) { bat.v = raw; bat.seeded = true; }
  else bat.v += k * (raw - bat.v);

  const char* why = nullptr;
  if (bat.mv >= ADC_SAT_MV) why = "fault";
  else if (bat.spread > NOISE_MV) why = "fault";
  else if (bat.v < BAT_MIN_V) why = "disconnected";

  if (why) { bat.bad = (bat.bad < 255) ? bat.bad + 1 : bat.bad; bat.reason = why; }
  else { bat.bad = 0; bat.reason = "ok"; }
  bat.status = (bat.bad >= FAULT_SAMPLES) ? bat.reason : "ok";
}
#endif

void updateInv(float k) {
  readAdc(PIN_I_INV, inv.mv, inv.spread);
  float amps = INV_SIGN * INV_GAIN * (inv.mv - invZeroMv) / INV_MV_PER_A;
  if (fabsf(amps) < INV_DEADBAND_A) amps = 0.0f;
  if (!inv.seeded) { inv.a = amps; inv.seeded = true; }
  else inv.a += k * (amps - inv.a);

  static const char* reason = "ok";
  const char* why = nullptr;
  if (inv.mv >= ADC_SAT_MV) why = "fault";
  else if (inv.mv < 200) why = "disconnected";
  if (why) { if (inv.bad < 255) inv.bad++; reason = why; } else inv.bad = 0;
  inv.status = (inv.bad >= FAULT_SAMPLES) ? reason : "ok";
}

// Resting-voltage to percentage for a 12 V lead-acid battery (0 % is set at the 11.0 V low-voltage limit).
float socFromV(float v) {
#if SOC_LINEAR
  return fminf(fmaxf((v - BAT_SOC_EMPTY_V) / (BAT_SOC_FULL_V - BAT_SOC_EMPTY_V) * 100.0f, 0.0f), 100.0f);
#else
  static const float tv[] = {11.00f, 11.50f, 11.70f, 11.90f, 12.05f, 12.20f, 12.35f, 12.48f, 12.60f, 12.70f, 12.80f};
  static const float tp[] = {0, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100};
  const int n = sizeof(tv) / sizeof(tv[0]);
  if (v <= tv[0]) return 0.0f;
  if (v >= tv[n - 1]) return 100.0f;
  for (int i = 1; i < n; i++) {
    if (v <= tv[i]) return tp[i - 1] + (tp[i] - tp[i - 1]) * (v - tv[i - 1]) / (tv[i] - tv[i - 1]);
  }
  return 100.0f;
#endif
}

// Battery percentage: starts from the (current-compensated) voltage, then follows the real net current
// (coulomb counting). Near rest it is nudged back toward the voltage estimate, and it is set to 100 %
// whenever the state is "full", which re-calibrates it every time the battery tops up.
void updateSoc() {
  static uint32_t last = 0;
  uint32_t now = millis();
  float dt = last ? (now - last) / 1000.0f : 0.0f;
  last = now;
  if (dt > 5.0f) dt = 0.0f;
  if (!bat.seeded || bat.bad != 0) return;

  float net = netValid ? batNetA : 0.0f;
  float socV = socFromV(bat.v - net * BAT_R_OHM);   // remove charge lift / load sag

  if (batSoc < 0) batSoc = socV;
  else {
    if (netValid) batSoc += net * dt / (BAT_CAPACITY_AH * 3600.0f) * 100.0f;
    if (fabsf(net) < 0.5f) batSoc += 0.002f * (socV - batSoc);
  }
  if (strcmp(batState, "full") == 0) batSoc = 100.0f;
  else if (batSoc > 99.0f && net > 0.5f) batSoc = 99.0f;   // still charging hard: not full yet
  if (batSoc > 100.0f) batSoc = 100.0f;
  if (batSoc < 0.0f) batSoc = 0.0f;

  // Time estimates. They are always produced when the sensors are healthy, whatever the state is.
  //   batEtaMin     : charging -> minutes to full | discl. -> minutes to empty | idle/full -> runtime on the present load
  //   batRuntimeMin : minutes until empty at the present inverter load with NO solar (the dashboard's definition)
  batEtaMin = NAN;
  batRuntimeMin = NAN;
  batChargeEtaMin = NAN;
  if (netValid) {
    float usableAh = fmaxf(batSoc - EST_END_SOC, 0.0f) / 100.0f * BAT_CAPACITY_AH;
    batRuntimeMin = usableAh / fmaxf(invDrawA, IDLE_EST_A) * 60.0f;   // always available, even when idle
    if (batNetA > 0.1f && batSoc < 100.0f)
      batEtaMin = (100.0f - batSoc) / 100.0f * BAT_CAPACITY_AH / batNetA * 60.0f;
    else if (batNetA < -0.1f)
      batEtaMin = usableAh / (-batNetA) * 60.0f;
    else
      batEtaMin = batRuntimeMin;               // full or idle: how long the battery lasts on this load
    if (batNetA > 0.01f && batSoc < 100.0f)
      batChargeEtaMin = fminf((100.0f - batSoc) / 100.0f * BAT_CAPACITY_AH / batNetA * 60.0f, 9999.0f);
    if (!isnan(batEtaMin) && batEtaMin > 9999.0f) batEtaMin = 9999.0f;
    if (!isnan(batRuntimeMin) && batRuntimeMin > 9999.0f) batRuntimeMin = 9999.0f;
  }
}

// Battery state (with hysteresis so it does not flip on noise):
//   discharging: the inverter draws more than the panel supplies
//   full:        battery voltage >= FULL_BAT_V and the net charge current has tapered
//   charging:    net current into the battery
//   idle:        sensors fine but no charging, discharging or full condition
//   unknown:     only when a sensor is not working (the state cannot be known)
// Inverter DC draw = PZEM AC watts / (battery V x efficiency) + idle draw, but if the ACS758 shows a
// clearly larger current (extra DC loads, higher idle draw) the ACS758 value is used instead.
void updateBatState() {
  static uint8_t cnt = 0;
  static const char* pending = "unknown";
  static bool fullLatched = false;
  static float netF = 0;
  static bool netSeeded = false;

  bool solarOk = solarINAReady && solar.bad == 0;
  bool batOk = (bat.bad == 0);
  netValid = solarOk && batOk;
  if (!netValid) {
    // Ride out short sensor glitches (up to 30 s) instead of dropping straight to "unknown".
    if (invalidCnt < 65535) invalidCnt++;
    batWhy = !batOk ? "battery sensor not ok" : "solar sensor not ok";
    if (batOk && bat.seeded && bat.v >= FULL_BAT_V) {
      // Voltage-only fallback: a healthy battery sensor at full voltage is reported as full,
      // even if the solar sensor is not reading.
      batState = "full"; batWhy = "full by voltage (solar sensor not ok)";
      return;
    }
    if (invalidCnt >= 150) {
      batState = "unknown"; pending = "unknown"; cnt = 0; fullLatched = false; netSeeded = false;
    }
    return;
  }
  invalidCntReset();

  float chargeA = CONTROLLER_MPPT ? (solar.v * solar.a * MPPT_EFF) / fmaxf(bat.v, 1.0f) : solar.a;
  if (chargeA < 0) chargeA = 0;

  bool invOk = strcmp(inv.status, "ok") == 0;
  float invA;
  if (!isnan(acPower)) {
    invA = acPower / (fmaxf(bat.v, 1.0f) * INV_EFF) + INV_IDLE_A;
    if (invOk && inv.a > invA + 1.0f) invA = inv.a;
  } else {
    invA = (invOk && inv.a > 3.0f) ? inv.a : 0.0f;
  }

  invDrawA = invA;
  float rawNet = chargeA - invA;
  if (!netSeeded || fabsf(rawNet - netF) > NET_SNAP_A) { netF = rawNet; netSeeded = true; }
  else netF += NET_ALPHA * (rawNet - netF);
  batNetA = netF;

  // "Full" latch: high voltage and little net current going into the battery
  if (!fullLatched && bat.v >= FULL_BAT_V && batNetA < FULL_TAPER_A && batNetA > -DIS_ENTER_A) fullLatched = true;
  else if (fullLatched && (bat.v < FULL_EXIT_V || batNetA >= FULL_TAPER_A + 0.3f || batNetA <= -DIS_ENTER_A)) fullLatched = false;

  bool wasDis = strcmp(batState, "discharging") == 0;
  bool wasChg = strcmp(batState, "charging") == 0;
  bool dis = wasDis ? (batNetA < -DIS_EXIT_A) : (batNetA < -DIS_ENTER_A);
  bool chg = wasChg ? (batNetA > CHG_EXIT_A)  : (batNetA > CHG_ENTER_A);

  const char* want;
  if (dis)             want = "discharging";
  else if (fullLatched) want = "full";
  else if (chg)        want = "charging";
  else                 want = "idle";      // sensors fine, no charging, no discharging, not full

  if (strcmp(want, pending) == 0) { if (cnt < 255) cnt++; }
  else { pending = want; cnt = 1; }
  if (cnt >= STATE_SAMPLES) batState = pending;
  batWhy = (cnt >= STATE_SAMPLES) ? "ok" : "settling (3 s)";
  if (strcmp(batState, "idle") == 0 && cnt >= STATE_SAMPLES) batWhy = "idle: no charging or discharging";

  // Final rule: voltage at the full level and not discharging means "full", so the status always
  // agrees with a 100 % reading. (While the charger is still in its higher absorption voltage the
  // battery may not be completely topped up yet; the percentage keeps following the real current.)
  if (bat.v >= FULL_BAT_V && batNetA > -DIS_ENTER_A) { batState = "full"; batWhy = "full by voltage"; }
  if (strcmp(batState, "idle") == 0 && batSoc >= 99.5f) { batState = "full"; batWhy = "full: resting at full charge"; }
}

void alarmCheck() {
  static uint8_t ovCnt = 0, ocCnt = 0, olCnt = 0;
  static uint16_t lowCnt = 0, critCnt = 0;
  if (millis() < ALARM_HOLDOFF_MS) return;

#if HAS_BATTERY_SENSOR
  float bv = (bat.bad == 0) ? bat.v : 0.0f;
  float bvLow = (bat.bad == 0) ? bat.v : 99.0f;   // the same voltage the dashboard shows
#else
  float bv = 0.0f;
  float bvLow = 99.0f;
#endif
  if (!ovAlarm) {
    ovCnt = (bv >= OV_BAT_V) ? ovCnt + 1 : 0;
    if (ovCnt >= ALARM_SAMPLES) ovAlarm = true;
  } else if (bv < OV_BAT_V - OV_HYST_V) {
    ovAlarm = false;
    ovCnt = 0;
  }

  float a = (solarINAReady && solar.bad == 0) ? fabsf(solar.a) : 0.0f;
  if (!ocAlarm) {
    ocCnt = (a >= OC_SOLAR_A) ? ocCnt + 1 : 0;
    if (ocCnt >= ALARM_SAMPLES) ocAlarm = true;
  } else if (a < OC_SOLAR_A - OC_HYST_A) {
    ocAlarm = false;
    ocCnt = 0;
  }

  if (!critBatAlarm) {
    if (bvLow < CRIT_BAT_V) { if (critCnt < 65535) critCnt++; } else critCnt = 0;
    if (critCnt >= LOWBAT_HOLD_SAMPLES) critBatAlarm = true;
  } else if (bvLow > CRIT_BAT_V + LOWBAT_HYST_V) {
    critBatAlarm = false;
    critCnt = 0;
  }

  if (!lowBatAlarm) {
    if (bvLow < LOW_BAT_V) { if (lowCnt < 65535) lowCnt++; } else lowCnt = 0;
    if (lowCnt >= LOWBAT_HOLD_SAMPLES) lowBatAlarm = true;
  } else if (bvLow > LOW_BAT_V + LOWBAT_HYST_V) {
    lowBatAlarm = false;
    lowCnt = 0;
  }

  float p = isnan(acPower) ? 0.0f : acPower;
  if (!overloadAlarm) {
    olCnt = (p >= OVERLOAD_W) ? olCnt + 1 : 0;
    if (olCnt >= OVERLOAD_SAMPLES) overloadAlarm = true;
  } else if (p < OVERLOAD_W * 0.9f) {
    overloadAlarm = false;
    olCnt = 0;
  }
}

void sample() {
  static uint32_t lastInit = 0;
  if (!solarINAReady && millis() - lastInit > 5000) {
    lastInit = millis();
    solarINAReady = initSolarINA();
  }

  float k = seeded ? 0.1f : 1.0f;
  seeded = true;
  updateSolar(k);

  static uint32_t lastMs = 0;
  uint32_t nowMs = millis();
  float dt = lastMs ? (nowMs - lastMs) / 1000.0f : 0.0f;
  lastMs = nowMs;
  if (solarINAReady && solar.bad == 0 && solar.a > 0 && dt < 5.0f)
    solarWh += (double)solar.v * solar.a * dt / 3600.0;

#if HAS_BATTERY_SENSOR
  updateBat(k);
#endif
  updateInv(k);
  {
    static char prevState[16] = "";
    updateBatState();
    if (strcmp(prevState, batState) != 0) { strlcpy(prevState, batState, sizeof(prevState)); sendNow = true; }
  }
  updateSoc();
  alarmCheck();
}

// One shared TLS connection, kept alive between posts (only used from the net task).
int postJson(const char* url, const String& body, String* resp = nullptr) {
  static WiFiClientSecure sc;
  static HTTPClient http;
  static bool ready = false;
  if (!ready) {
    sc.setInsecure();            // Testing only; use certificate validation for production.
    http.setReuse(true);
    http.setConnectTimeout(5000);
    http.setTimeout(8000);
    ready = true;
  }
  if (dropConn) { http.end(); sc.stop(); dropConn = false; }   // fresh connection each cycle: a connection idle for 20 s is usually closed by the server
  if (!http.begin(sc, url)) return -100;
  http.addHeader("Content-Type", "application/json");
  http.addHeader("apikey", SB_ANON);
  http.addHeader("Authorization", String("Bearer ") + SB_ANON);
  int code = http.POST(body);
  if (resp) *resp = http.getString();
  http.end();
  if (code < 0) sc.stop();
  return code;
}

// Reads the alarm_state the database returns for each row, so the buzzer follows the thresholds
// set in the dashboard (low / critical battery percentage, overload watts).
void noteServerAlarm(const char* loc, const String& resp) {
#if USE_SERVER_ALARMS
  JsonDocument r;
  if (deserializeJson(r, resp)) return;
  const char* a = r["alarm_state"] | "";
  uint32_t now = millis();
  if (strcmp(loc, "battery_dc") == 0) {
    srvBat = strcmp(a, "critical_battery") == 0 ? 2 : (strcmp(a, "low_battery") == 0 ? 1 : 0);
    srvBatMs = now;
  } else if (strcmp(loc, "inverter_dc") == 0) {
    srvOverload = strcmp(a, "overload") == 0;
    srvOverMs = now;
  }
#else
  (void)loc; (void)resp;
#endif
}

bool sendHeartbeat() {
  JsonDocument d;
  d["p_device_secret"] = DEVICE_KEY;
  String b;
  serializeJson(d, b);
  int code = postJson(SB_HEARTBEAT, b);
  Serial.printf("[Heartbeat] HTTP %d\n", code);
  return code >= 200 && code < 300;
}

// Current is only sent when a valid reading exists (otherwise stored as NULL, not faked as 0).
// energyWh: running counter (solar panel). pct / etaMin: battery estimate (battery_dc row).
bool postReading(float voltage, const char* loc, const char* status,
                 const float* amps = nullptr, const char* batStatus = nullptr,
                 const double* energyWh = nullptr,
                 const float* pct = nullptr, const float* etaMin = nullptr,
                 const float* chgEta = nullptr) {
  JsonDocument d;
  d["p_device_secret"] = DEVICE_KEY;
  d["p_sensor_location"] = loc;
  d["p_voltage_v"] = fmaxf(voltage, 0.0f);
  if (amps) d["p_current_a"] = *amps;
  if (batStatus) d["p_battery_status"] = batStatus;
  if (energyWh) d["p_energy_wh"] = *energyWh;
#if SEND_BAT_ESTIMATE
  if (pct) d["p_battery_pct"] = roundf(*pct * 10.0f) / 10.0f;
#endif
#if SEND_CHARGE_ETA
  if (chgEta) d["p_battery_charge_eta_min"] = roundf(*chgEta * 10.0f) / 10.0f;
#else
  (void)chgEta;
#endif
#if SEND_RUNTIME_MIN
  if (etaMin) d["p_battery_runtime_min"] = roundf(*etaMin * 10.0f) / 10.0f;
#else
  (void)etaMin;
#endif
  d["p_sensor_status"] = status;
  d["p_rssi_dbm"] = WiFi.RSSI();

  String body, resp;
  serializeJson(d, body);
  int code = postJson(SB_URL, body, &resp);
  if (code >= 200 && code < 300) noteServerAlarm(loc, resp);
  if (amps) Serial.printf("[%s] %.2f V %.3f A (%s) state=%s -> HTTP %d %s\n",
                          loc, voltage, *amps, status, batStatus ? batStatus : "-", code, resp.c_str());
  else Serial.printf("[%s] %.2f V (%s) state=%s -> HTTP %d %s\n",
                     loc, voltage, status, batStatus ? batStatus : "-", code, resp.c_str());
  return code >= 200 && code < 300;
}

bool postAcLoad() {
  JsonDocument d;
  d["p_device_secret"] = DEVICE_KEY;
  d["p_sensor_location"] = "inverter_dc";   // the dashboard reads the load from this location
  bool valid = !isnan(acVoltage);
  d["p_voltage_v"] = valid ? acVoltage : 0.0f;
  if (valid && !isnan(acCurrent)) d["p_current_a"] = acCurrent;
  if (valid && !isnan(acPower))   d["p_power_w"] = acPower;
  if (valid && !isnan(acEnergy))  d["p_energy_wh"] = acEnergy * 1000.0f;  // kWh -> Wh
  d["p_sensor_status"] = valid ? "ok" : "disconnected";
  d["p_rssi_dbm"] = WiFi.RSSI();

  String body, resp;
  serializeJson(d, body);
  int code = postJson(SB_URL, body, &resp);
  if (code >= 200 && code < 300) noteServerAlarm("inverter_dc", resp);
  Serial.printf("[load] %.1f V %.3f A %.1f W (%s) -> HTTP %d %s\n",
                valid ? acVoltage : 0.0f, valid && !isnan(acCurrent) ? acCurrent : 0.0f,
                valid && !isnan(acPower) ? acPower : 0.0f,
                valid ? "ok" : "disconnected", code, resp.c_str());
  return code >= 200 && code < 300;
}

bool sendAll() {
  sendingData = true;
  dropConn = true;
  uint32_t t0 = millis();
  bool ok = true;
  bool solarOk = strcmp(solar.status, "ok") == 0;
  double whSnap = solarWh;
  ok &= postReading(solar.v, "solar_panel", solar.status, solarOk ? &solar.a : nullptr,
                    nullptr, solarOk ? &whSnap : nullptr);
#if HAS_BATTERY_SENSOR
  float pctSnap = batSoc, etaSnap = batRuntimeMin;   // runtime = minutes the battery lasts on the present load, no solar
  const float* pctP = (batSoc >= 0 && bat.bad == 0) ? &pctSnap : nullptr;
  const float* etaP = (netValid && !isnan(etaSnap)) ? &etaSnap : nullptr;
  float chgSnap = batChargeEtaMin;
  const float* chgP = (netValid && !isnan(chgSnap)) ? &chgSnap : nullptr;
  const char* stPost = batState;
  if (!SEND_IDLE_STATUS && strcmp(stPost, "idle") == 0) stPost = "unknown";
  ok &= postReading(bat.v, "battery_dc", bat.status, netValid ? &batNetA : nullptr, stPost,
                    nullptr, pctP, etaP, chgP);
#endif
  ok &= postAcLoad();
  sendingData = false;
  sendFailed = !ok;
  if (ok) { supabaseSucceeded = true; lastOkMs = millis(); }
  Serial.printf("[Send] cycle %s in %lu ms | free heap %u B (lowest %u B) | Wi-Fi %d dBm\n",
                ok ? "OK" : "FAILED", (unsigned long)(millis() - t0), (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap(), WiFi.RSSI());
  return ok;
}

// One-time connection test, run each time the Wi-Fi (re)connects. Tells whether the problem is
// the Wi-Fi/internet (DNS fails), the TLS connection (port 443 fails) or the database itself.
void netDiag() {
  IPAddress ip;
  int r = WiFi.hostByName(SB_CHECK_HOST, ip);
  Serial.printf("[Net] DNS %s -> %s\n", SB_CHECK_HOST, r == 1 ? ip.toString().c_str() : "FAILED (Wi-Fi has no internet, or DNS blocked)");
  if (r != 1) return;
  WiFiClientSecure c;
  c.setInsecure();
  c.setTimeout(5);
  uint32_t t0 = millis();
  bool ok = c.connect(SB_CHECK_HOST, 443);
  Serial.printf("[Net] TLS connect on port 443: %s in %lu ms\n", ok ? "OK" : "FAILED", (unsigned long)(millis() - t0));
  c.stop();
}

void netTask(void*) {
  uint32_t lastSend = 0, lastBeat = 0;
  bool wasConn = false;
  uint8_t fails = 0;
  for (;;) {
    uint32_t now = millis();
    bool conn = WiFi.status() == WL_CONNECTED;
    if (conn && (!wasConn || now - lastBeat >= HEARTBEAT_MS)) { lastBeat = now; sendHeartbeat(); }
    if (conn && !wasConn) netDiag();
    wasConn = conn;
    if (conn && (now - lastSend >= SEND_MS || (sendNow && now - lastSend >= 10000))) {
      lastSend = now;
      sendNow = false;
      fails = sendAll() ? 0 : (fails < 255 ? fails + 1 : fails);
      if (fails >= 10) ESP.restart();   // about 3-4 minutes of failed sends; note: the relay returns to OFF after a restart
    }
    vTaskDelay(pdMS_TO_TICKS(200));
  }
}

void setup() {
  // Buzzer and relay first, with the OFF level written BEFORE the pin becomes an output,
  // so the pin never drives the wrong level (this caused the beeps at boot).
  digitalWrite(BUZZER_PIN, !BUZZER_ON_LEVEL);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, !BUZZER_ON_LEVEL);
  digitalWrite(RELAY_PIN, RELAY_OFF_LEVEL);
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, RELAY_OFF_LEVEL);   // safe default: sockets 1 & 2 OFF at boot
  relayOn = false;

  Serial.begin(115200);

  pinMode(RED_LED_PIN, OUTPUT);
  pinMode(YELLOW_LED_PIN, OUTPUT);
  pinMode(GREEN_LED_PIN, OUTPUT);
  {   // LED self-test: red, yellow, green for 0.3 s each, so you can check the wiring
    const int leds[3] = {RED_LED_PIN, YELLOW_LED_PIN, GREEN_LED_PIN};
    for (int i = 0; i < 3; i++) { digitalWrite(leds[i], HIGH); delay(300); digitalWrite(leds[i], LOW); }
  }

#if HAS_BATTERY_SENSOR
  analogSetPinAttenuation(PIN_V_BAT, ADC_11db);
#endif
  analogSetPinAttenuation(PIN_I_INV, ADC_11db);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  PZEMSerial.begin(9600, SERIAL_8N1, PZEM_RX_PIN, PZEM_TX_PIN);
  solarINAReady = initSolarINA();
  Serial.printf("Solar INA226 @ 0x%02X: %s\n",
                SOLAR_INA_ADDR, solarINAReady ? "OK" : "INIT FAILED (will retry)");

  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wc = {.timeout_ms = 60000, .idle_core_mask = 0, .trigger_panic = true};
  esp_task_wdt_reconfigure(&wc);
#else
  esp_task_wdt_init(60, true);
#endif
  esp_task_wdt_add(NULL);

  xTaskCreatePinnedToCore(netTask, "net", 16384, NULL, 1, NULL, 0);
}

void loop() {
  esp_task_wdt_reset();
  uint32_t now = millis();
  static uint32_t lastS = 0, lastDbg = 0;

  handleSerialCommands();
  readPZEM();

  if (now - lastS >= 200) {
    lastS = now;
    sample();
  }

  if (now - lastDbg >= 5000) {
    lastDbg = now;
    Serial.printf("solar %.2f V %.3f A (shunt %.2f mV) %.3f Wh %s | battery pin %.0f mV (+/-%.0f) %.2f V %s | inverter pin %.0f mV %.2f A %s | net %.2f A %s (%s) | SOC %.1f%% ETA %.0f min runtime %.0f min to-full %.0f min | OV:%d OC:%d OL:%d LB:%d CB:%d\n",
      solar.v, solar.a, solarINAReady ? solarINA.getShuntVoltage_mV() : 0.0f, solarWh, solar.status,
      bat.mv, bat.spread, bat.v, bat.status,
      inv.mv, inv.a, inv.status, batNetA, batState, batWhy,
      batSoc, isnan(batEtaMin) ? -1.0f : batEtaMin, isnan(batRuntimeMin) ? -1.0f : batRuntimeMin, isnan(batChargeEtaMin) ? -1.0f : batChargeEtaMin,
      (int)ovAlarm, (int)ocAlarm, (int)overloadAlarm, (int)lowBatAlarm, (int)critBatAlarm);
  }

  {
    static uint8_t prevAl = 0;
    uint8_t al = (ovAlarm ? 1 : 0) | (ocAlarm ? 2 : 0) | (overloadAlarm ? 4 : 0) | (lowBatAlarm ? 8 : 0) | (critBatAlarm ? 16 : 0);
    if (al != prevAl) {
      prevAl = al;
      Serial.printf("[ALARM] OV:%d OC:%d OL:%d LB:%d CB:%d | battery %.2f V, solar %.3f A, load %.0f W\n",
                    (int)ovAlarm, (int)ocAlarm, (int)overloadAlarm, (int)lowBatAlarm, (int)critBatAlarm,
                    bat.v, solar.a, isnan(acPower) ? 0.0f : acPower);
    }
  }

  wifiTick();

  ledUpdate();
  buzzerUpdate();
}
