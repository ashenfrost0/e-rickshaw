/*
 * =============================================================================
 *  rickshaw_ecu_esp32cam.ino  -  L2 planner for the Rs 2,500 e-rickshaw kit
 * =============================================================================
 *  Board      : AI-Thinker ESP32-CAM (OV2640, 4 MB PSRAM)
 *  Core       : arduino-esp32 2.0.17 recommended (3.x handled for the watchdog;
 *               if 3.x aborts at boot with an I2C driver conflict, use 2.0.17)
 *  IDE setup  : Board "AI Thinker ESP32-CAM", PSRAM "Enabled",
 *               Partition "Minimal SPIFFS (1.9MB APP with OTA/190KB SPIFFS)",
 *               Core Debug Level "None"   <-- UART0 is the Nano link
 *  Library    : TinyGPSPlus by Mikal Hart, 1.0.3 or newer (Library Manager)
 *               Everything else ships with the ESP32 core.
 *
 *  ROLE
 *   - Camera free-space detection, GPS + IMU fusion, route following,
 *     STOP / SLOW / GO decision, steering angle, WiFi telemetry, route recording.
 *   - Safety Nano (L1) owns throttle, ultrasonics, hard stop and brake request.
 *   - Steering Nano (L1b) drives the steering and brake actuators. It listens
 *     to the same $C frames on the same wire as the safety Nano.
 *   - AUTOPILOT = 1: the vehicle steers itself; a seated safety operator and a
 *     wireless kill switch are still required (closed course only).
 *
 *  PINS (only those the camera and PSRAM leave free)
 *   GPIO14 I2C SDA -> MPU6050          GPIO15 I2C SCL -> MPU6050
 *   GPIO13 UART2 RX <- NEO-6M TX       GPIO2  UART2 TX -> NEO-6M RX (optional)
 *   GPIO1  UART0 TX -> Nano D8 (1k)    GPIO3  UART0 RX <- Nano D9 (1k/2k divider)
 *   GPIO33 red status LED (active LOW) GPIO4  flash LED (kept OFF)
 *
 *  SAFETY RULE
 *   - Nothing on the web page can make the vehicle move.
 *   - Engagement happens only through the physical ARM switch on the Nano.
 *   - The web page can only STOP.
 *
 *  HOOKS for the user's ideas are marked  [Hook: Idea #N].
 * =============================================================================
 */
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <Wire.h>
#include <esp_camera.h>
#include <img_converters.h>
#include <esp_task_wdt.h>
#include <esp_log.h>
#include <TinyGPS++.h>
#include <math.h>
#include <stdarg.h>

// =============================================================================
// 1. CONFIGURATION  (every tunable lives here)
// =============================================================================
#define VEHICLE_ID      "ERK-001"          // [Hook: Idea #4] fleet identity, sent in telemetry
#define AP_SSID         "ERICKSHAW-001"
#define AP_PASS         "change-me-now"    // WPA2, at least 8 characters. CHANGE IT.
#define OTA_PASS        "change-ota-pass"
#define LINK_ON_UART0   1                  // 1 = vehicle (Nano on GPIO1/3); 0 = bench, Serial = USB debug
#define AUTOPILOT       1                  // 1 = send steering angle to the steering node; 0 = driver steers by the cue

// ---- pins ----
#define PIN_I2C_SDA     14
#define PIN_I2C_SCL     15
#define PIN_GPS_RX      13
#define PIN_GPS_TX       2                 // set -1 if not wired (GPS stays at its 1 Hz default)
#define PIN_LED_STATUS  33
#define PIN_LED_FLASH    4

// ---- speed envelope (m/s) ----
static const float V_GO        = 1.67f;    // 6 km/h autonomy cap
static const float V_SLOW      = 0.83f;    // 3 km/h
static const float V_OVERSPEED = 2.20f;    // above this in AUTO -> STOP + brake

// ---- stopping model:  d_stop = v*T_LAT + v^2/(2*A_BRAKE) + MARGIN, never below HARD_STOP_M
static const float T_LAT        = 0.25f;   // s: sensing + link + controller response
static const float A_BRAKE      = 1.0f;    // m/s^2   >>> MEASURE in test T3 and update <<<
static const float STOP_MARGIN  = 0.5f;    // m
static const float HARD_STOP_M  = 1.0f;    // the brief's <1 m rule, kept as the absolute floor
static const float US_SLOW_M    = 3.5f;    // ultrasonic SLOW zone
static const uint32_t OBST_HOLD_MS = 1500; // path must stay clear this long before resuming

// ---- camera / free-space detector ----
static const bool  REQUIRE_CAMERA     = true;  // refuse to engage when the camera is down
static const bool  CAM_CAN_STOP_ALONE = true;  // false = camera alone only SLOWs
static const float CAM_SLOW_M      = 6.0f;
static const float CAM_STOP_M      = 2.5f;
static const int   CAM_STOP_FRAMES = 3;        // consecutive close frames before a camera STOP
static const float CAM_HEIGHT_M    = 1.20f;    // lens height above the road
static const float CAM_PITCH_DEG   = 12.0f;    // downward tilt of the lens
static const float CAM_FY_PX       = 140.0f;   // vertical focal length at 160x120 (calibrate, test T0)
static const int   VIS_HORIZON_ROW = 40;       // rows above this are ignored (sky, buildings)
static const int   VIS_REF_ROWS    = 8;        // bottom rows used as the road model
static const int   VIS_RUN_LEN     = 3;        // consecutive non-road pixels that mark an object
static const int   VIS_MIN_THR     = 18;       // grey-level deviation floor
static const float VIS_K_MAD       = 2.5f;     // deviation threshold = max(MIN_THR, K * MAD)
static const int   VIS_GRAD_THR    = 40;       // local gradient that marks an object edge
static const int   VIS_MAX_MAD     = 25;       // road patch busier than this -> low confidence
static const bool  CAM_VFLIP = false, CAM_HMIRROR = false;

// ---- navigation ----
static const float WP_ACCEPT_M      = 4.0f;    // waypoint reached radius (NEO-6M CEP is ~2.5 m)
static const float K_STANLEY        = 0.8f;    // cross-track gain
static const float V_SOFT           = 0.5f;    // m/s, keeps atan() finite at standstill
static const float MAX_STEER_DEG    = 30.0f;   // the steering node also clamps to its own lock limit
static const float STEER_DB_DEG     = 6.0f;    // within +/- this the cue is "STRAIGHT"
static const float TURN_SLOW_DEG    = 25.0f;   // upcoming heading change that forces SLOW
static const float TURN_LOOKAHEAD_M = 12.0f;
static const float FINISH_SLOW_M    = 10.0f;
static const float CORRIDOR_MAX_M   = AUTOPILOT ? 5.0f : 8.0f;   // |XTE| beyond this -> FAULT (route geofence)
static const float GEOFENCE_R_M     = 600.0f;  // circle around the route start
static const float RECORD_SPACING_M = 5.0f;
#define MAX_WP 250

// ---- GPS quality gates ----
static const float    GPS_MAX_HDOP   = 2.5f;
static const uint32_t GPS_MIN_SATS   = 6;
static const uint32_t GPS_TIMEOUT_MS = 1500;
static const uint32_t GPS_RECOVER_MS = 3000;   // GPS must be good this long before GO resumes

// ---- fusion ----
static const float KF_Q        = 0.25f;     // accel noise density, (m/s^2)^2 * s
static const float KF_R_GPS    = 0.09f;     // (0.3 m/s)^2
static const float KF_R_HALL   = 0.0025f;   // (0.05 m/s)^2
static const float K_HDG       = 0.15f;     // GPS-course correction gain per fix
static const float HDG_MIN_V   = 1.0f;      // GPS course trusted above this speed
static const float K_POS       = 0.5f;      // GPS position blend gain per fix
static const uint32_t HDG_STALE_MS = 300000;// heading without GPS correction expires after 5 min
static const float IMU_YAW_SIGN   = -1.0f;  // board Z up: CCW gyro is +, compass heading is CW +
static const float IMU_PITCH_SIGN = -1.0f;  // X forward, Y left: nose-up is -gy

// ---- timing ----
static const uint32_t CTRL_PERIOD_MS  = 20;  // 50 Hz control task
static const uint32_t LINK_TX_MS      = 50;  // 20 Hz to the Nano
static const uint32_t NANO_TIMEOUT_MS = 300;
static const uint32_t TEL_PERIOD_MS   = 100;

// =============================================================================
// 2. TYPES AND SHARED STATE
// =============================================================================
static constexpr float D2R = 0.01745329252f, R2D = 57.2957795f, GRAV = 9.80665f;
static float wrap180(float a) { while (a > 180.0f) a -= 360.0f; while (a < -180.0f) a += 360.0f; return a; }
static float wrap360(float a) { while (a >= 360.0f) a -= 360.0f; while (a < 0.0f) a += 360.0f; return a; }

enum Mode : uint8_t { MODE_MANUAL = 0, MODE_AUTO = 1, MODE_FAULT = 2 };
static const char* MODE_NAME[] = {"MANUAL", "AUTO", "FAULT"};

// Nano status flags (must match rickshaw_nano_safety.ino)
#define NF_ESTOP    0x01
#define NF_ARM      0x02
#define NF_OVERRIDE 0x04
#define NF_BRAKEPED 0x08
#define NF_HARDSTOP 0x10
#define NF_LINKLOST 0x20
#define NF_HALLOK   0x40
#define NF_RELAY    0x80

struct NanoStatus { uint32_t lastRxMs = 0; int state = 0, frontCm = -1, rearCm = -1, thrMv = 0, flags = 0, fault = 0; float speed = 0; uint32_t bad = 0; };
struct Waypoint   { int32_t lat_e7, lon_e7; };
struct Route      { uint16_t n = 0; Waypoint wp[MAX_WP]; float x[MAX_WP], y[MAX_WP], remain[MAX_WP]; };
struct Vision     { float obstM = 99, conf = 0, fps = 0; int8_t side = 0; int closeFrames = 0; uint32_t ts = 0; };
struct Command    { char c = 'M'; float target = 0; bool brake = false; const char* reason = "manual"; };

struct SpeedKF {                       // 1D Kalman filter on forward speed
  float v = 0, P = 1;
  void predict(float a, float dt) { v += a * dt; P += KF_Q * dt; if (v < 0) v = 0; }
  void update(float z, float R)   { float K = P / (P + R); v += K * (z - v); P *= (1 - K); if (v < 0) v = 0; }
};
struct ImuState { bool ok = false; float gb[3] = {0, 0, 0}; float pitch = 0, heading = 0, yawRate = 0, aFwd = 0;
                  bool hdgValid = false; uint32_t hdgFixMs = 0; uint8_t err = 0; int seed = 0; uint32_t stillMs = 0; };
struct GpsState { bool alive = false, good = false; uint32_t lastFixMs = 0, goodSinceMs = 0; double lat = 0, lon = 0;
                  float speed = 0, hdop = 99; uint32_t sats = 0; };
struct Pose     { bool init = false; float x = 0, y = 0; };
struct Nav      { int idx = 0; float xte = 0, xteF = 0, steer = 0, pathHdg = 0, distWp = 0, distGoal = 0, nextTurn = 0;
                  int8_t guide = 0; bool finished = false, valid = false; };
struct Telemetry {
  uint8_t mode; char cmd; float target; const char* reason;
  double lat, lon; uint32_t sats; float hdop; bool gpsGood; float vGps;
  float v, vNano, heading, pitch; bool hdgValid;
  float x, y, xte, steer; int8_t guide; int wpIdx, wpN; float distGoal; bool finished;
  int usF, usR; float camM, camConf, camFps; bool camOk;
  bool nAlive; int nState, nFlags, nFault, thrMv; uint32_t linkBad;
  bool recording, remoteStop; uint32_t uptime;
};
struct Evt { uint32_t t; char m[48]; };

static NanoStatus nano;
static Route route;
static Vision vis;                     // written by visionTask under visMux
static Command cmd;
static SpeedKF kf;
static ImuState imu;
static GpsState gst;
static Pose pose;
static Nav nav;
static Telemetry tel;
static Evt evts[16];
static uint8_t evHead = 0;
static volatile Mode mode = MODE_MANUAL;

static bool originSet = false; static double originLat = 0, originLon = 0, cosLat0 = 1;
static volatile bool remoteStop = false;
static bool recording = false, armBlock = false, camOk = false;
static uint32_t obstHoldUntil = 0;
static const char* faultReason  = "none";
static const char* refuseReason = "";

static portMUX_TYPE visMux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE telMux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE evMux  = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t routeMtx, frameMtx;
static QueueHandle_t uiQueue;

static TinyGPSPlus gps;
static HardwareSerial GPSSerial(2);
#define LINK Serial
static WebServer server(80);
static Preferences prefs;

static uint8_t* lastFrame = nullptr;   // PSRAM copy of the latest frame + overlay, for /snap.jpg
static uint8_t* snapBuf   = nullptr;
static int frameW = 160, frameH = 120;
static uint8_t obstRow[80];            // obstacle row per sampled column (every 2nd column)

static void logEvent(const char* fmt, ...) {
  char b[48]; va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof b, fmt, ap); va_end(ap);
  uint32_t t = millis();
  portENTER_CRITICAL(&evMux);
  evts[evHead].t = t; memcpy(evts[evHead].m, b, sizeof b); evHead = (evHead + 1) % 16;
  portEXIT_CRITICAL(&evMux);
#if !LINK_ON_UART0
  Serial.printf("[%lu] %s\n", (unsigned long)t, b);
#endif
}

// =============================================================================
// 3. IMU  (MPU6050, raw registers, no library)
// =============================================================================
#define MPU_ADDR 0x68
static bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
static bool mpuReadRaw(int16_t* a, int16_t* g) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 14) != 14) return false;
  uint8_t b[14]; for (int i = 0; i < 14; i++) b[i] = Wire.read();
  for (int i = 0; i < 3; i++) {
    a[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
    g[i] = (int16_t)((b[8 + 2 * i] << 8) | b[9 + 2 * i]);
  }
  return true;
}
static bool mpuInit() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);   // I2C port 0; the camera SCCB uses port 1
  if (!mpuWrite(0x6B, 0x01)) return false;        // wake, clock from gyro X PLL
  mpuWrite(0x1A, 0x04);                           // DLPF ~21 Hz: suppresses chassis vibration
  mpuWrite(0x19, 0x09);                           // 100 Hz sample rate
  mpuWrite(0x1B, 0x00);                           // gyro +/-250 dps  -> 131 LSB per deg/s
  mpuWrite(0x1C, 0x08);                           // accel +/-4 g     -> 8192 LSB per g
  delay(50);
  return true;
}
static bool imuCalibrate() {                       // rickshaw must be still for ~2 s at power-on
  const int N = 300; double sg[3] = {0, 0, 0}, sa[3] = {0, 0, 0}, sgz2 = 0; int ok = 0;
  for (int k = 0; k < N; k++) {
    int16_t a[3], g[3];
    if (mpuReadRaw(a, g)) {
      for (int i = 0; i < 3; i++) { sg[i] += g[i] / 131.0; sa[i] += a[i] / 8192.0 * GRAV; }
      sgz2 += (g[2] / 131.0) * (g[2] / 131.0); ok++;
    }
    delay(5);
  }
  if (ok < N / 2) return false;
  for (int i = 0; i < 3; i++) imu.gb[i] = sg[i] / ok;
  double var = sgz2 / ok - (double)imu.gb[2] * imu.gb[2];
  double ax = sa[0] / ok, ay = sa[1] / ok, az = sa[2] / ok;
  imu.pitch = atan2f(ax, sqrtf(ay * ay + az * az));
  if (var > 0.25) logEvent("IMU moved during calibration");
  return true;
}

// Called at 50 Hz: pitch (complementary), yaw integration, Kalman predict, dead reckoning.
static void imuStep(float dt) {
  int16_t a[3], g[3];
  if (!mpuReadRaw(a, g)) {
    if (++imu.err > 10 && imu.ok) { imu.ok = false; logEvent("IMU read failures"); }
    kf.predict(0, dt);
    return;
  }
  imu.err = 0;
  float ax = a[0] / 8192.0f * GRAV, ay = a[1] / 8192.0f * GRAV, az = a[2] / 8192.0f * GRAV;
  float gy = g[1] / 131.0f - imu.gb[1], gz = g[2] / 131.0f - imu.gb[2];

  float pitchAcc = atan2f(ax, sqrtf(ay * ay + az * az));
  imu.pitch   = 0.995f * (imu.pitch + IMU_PITCH_SIGN * gy * D2R * dt) + 0.005f * pitchAcc;
  imu.aFwd    = ax - GRAV * sinf(imu.pitch);         // remove the slope component of gravity
  imu.yawRate = IMU_YAW_SIGN * gz;                    // deg/s, clockwise positive
  if (imu.hdgValid) imu.heading = wrap360(imu.heading + imu.yawRate * dt);

  kf.predict(imu.aFwd, dt);

  // Zero-velocity update when there is no Hall speed: quiet gyro, no accel, GPS slow.
  if (!(nano.flags & NF_HALLOK) && fabsf(gz) < 0.6f && fabsf(imu.aFwd) < 0.15f && gst.speed < 0.3f) {
    imu.stillMs += (uint32_t)(dt * 1000);
    if (imu.stillMs > 1000) kf.update(0, 0.01f);
  } else imu.stillMs = 0;

  // Dead reckoning between GPS fixes (x = east, y = north)
  if (pose.init && imu.hdgValid) {
    pose.x += kf.v * sinf(imu.heading * D2R) * dt;
    pose.y += kf.v * cosf(imu.heading * D2R) * dt;
  }
  // [Hook: Idea #1] a different fusion approach (e.g. full 2D EKF) replaces this block.
}

// =============================================================================
// 4. GPS  (TinyGPSPlus + optional UBX configuration)
// =============================================================================
static void ubxSend(uint8_t cls, uint8_t id, const uint8_t* pl, uint16_t len) {
  uint8_t ca = 0, cb = 0;
  uint8_t hdr[4] = {cls, id, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8)};
  GPSSerial.write(0xB5); GPSSerial.write(0x62);
  for (int i = 0; i < 4; i++) { GPSSerial.write(hdr[i]); ca += hdr[i]; cb += ca; }
  for (int i = 0; i < len; i++) { GPSSerial.write(pl[i]); ca += pl[i]; cb += ca; }
  GPSSerial.write(ca); GPSSerial.write(cb);
}
static void gpsConfigure() {
  if (PIN_GPS_TX < 0) return;
  const uint8_t off[4][3] = {{0xF0, 0x01, 0}, {0xF0, 0x02, 0}, {0xF0, 0x03, 0}, {0xF0, 0x05, 0}}; // GLL GSA GSV VTG off
  for (int i = 0; i < 4; i++) { ubxSend(0x06, 0x01, off[i], 3); delay(30); }
  uint8_t nav5[36] = {0}; nav5[0] = 0x01; nav5[2] = 4;           // CFG-NAV5: dynModel only, 4 = automotive
  ubxSend(0x06, 0x24, nav5, 36); delay(30);
  const uint8_t rate[6] = {0xC8, 0x00, 0x01, 0x00, 0x01, 0x00};  // CFG-RATE: 200 ms = 5 Hz
  ubxSend(0x06, 0x08, rate, 6); delay(30);
  // RMC + GGA at 5 Hz is ~750 B/s, inside 9600 baud.
}

static void setOrigin(double lat, double lon) {
  originLat = lat; originLon = lon; cosLat0 = cos(lat * M_PI / 180.0); originSet = true; pose.init = false;
}
static void llToXY(double lat, double lon, float& x, float& y) {   // local east/north, metres
  x = (float)((lon - originLon) * (M_PI / 180.0) * 6371000.0 * cosLat0);
  y = (float)((lat - originLat) * (M_PI / 180.0) * 6371000.0);
}

static void addWaypoint(bool force);

static void gpsPoll(uint32_t now) {
  while (GPSSerial.available()) gps.encode(GPSSerial.read());
  if (gps.speed.isUpdated() && gps.location.isValid()) {           // one RMC sentence = one fix
    gst.lastFixMs = now;
    gst.lat   = gps.location.lat(); gst.lon = gps.location.lng();
    gst.speed = gps.speed.mps();
    gst.sats  = gps.satellites.isValid() ? gps.satellites.value() : 0;
    gst.hdop  = gps.hdop.isValid() ? gps.hdop.hdop() : 99.0f;
    bool good = gst.sats >= GPS_MIN_SATS && gst.hdop <= GPS_MAX_HDOP;
    if (good && !gst.good) gst.goodSinceMs = now;
    gst.good = good;

    if (!originSet) setOrigin(gst.lat, gst.lon);
    float gx, gy; llToXY(gst.lat, gst.lon, gx, gy);
    if (!pose.init) { pose.x = gx; pose.y = gy; pose.init = true; }
    else { pose.x += K_POS * (gx - pose.x); pose.y += K_POS * (gy - pose.y); }   // complementary blend

    if (gst.hdop <= GPS_MAX_HDOP) kf.update(gst.speed, KF_R_GPS);

    if (gps.course.isValid() && gst.speed > HDG_MIN_V) {          // heading: gyro + GPS course
      float crs = gps.course.deg();
      if (!imu.hdgValid) {
        if (++imu.seed >= 3) { imu.heading = crs; imu.hdgValid = true; logEvent("heading acquired %.0f", crs); }
      } else imu.heading = wrap360(imu.heading + K_HDG * wrap180(crs - imu.heading));
      imu.hdgFixMs = now;
    } else imu.seed = 0;

    if (recording) addWaypoint(false);
  }
  gst.alive = gst.lastFixMs != 0 && (now - gst.lastFixMs) < GPS_TIMEOUT_MS;
  if (!gst.alive) gst.good = false;
  if (imu.hdgValid && now - imu.hdgFixMs > HDG_STALE_MS) { imu.hdgValid = false; logEvent("heading stale"); }
}

// =============================================================================
// 5. ROUTE: record, store (NVS), rebuild
// =============================================================================
static void rebuildRouteXY() {                       // caller holds routeMtx (or is in setup)
  if (route.n == 0) return;
  setOrigin(route.wp[0].lat_e7 / 1e7, route.wp[0].lon_e7 / 1e7);
  for (int i = 0; i < route.n; i++) llToXY(route.wp[i].lat_e7 / 1e7, route.wp[i].lon_e7 / 1e7, route.x[i], route.y[i]);
  route.remain[route.n - 1] = 0;
  for (int i = route.n - 2; i >= 0; i--)
    route.remain[i] = route.remain[i + 1] + hypotf(route.x[i + 1] - route.x[i], route.y[i + 1] - route.y[i]);
  nav.idx = 0; nav.finished = false;
}
static void addWaypoint(bool force) {
  if (!gst.good) return;
  int32_t la = (int32_t)llround(gst.lat * 1e7), lo = (int32_t)llround(gst.lon * 1e7);
  xSemaphoreTake(routeMtx, portMAX_DELAY);
  if (route.n >= MAX_WP) { xSemaphoreGive(routeMtx); recording = false; logEvent("route full (%d)", MAX_WP); return; }
  if (route.n == 0) setOrigin(gst.lat, gst.lon);
  float x, y; llToXY(gst.lat, gst.lon, x, y);
  bool far = route.n == 0 || hypotf(x - route.x[route.n - 1], y - route.y[route.n - 1]) >= RECORD_SPACING_M;
  if (force || far) { route.wp[route.n].lat_e7 = la; route.wp[route.n].lon_e7 = lo; route.x[route.n] = x; route.y[route.n] = y; route.n++; }
  xSemaphoreGive(routeMtx);
}
static void saveRoute() {
  xSemaphoreTake(routeMtx, portMAX_DELAY);
  prefs.putUShort("n", route.n);
  if (route.n) prefs.putBytes("wp", route.wp, route.n * sizeof(Waypoint)); else prefs.remove("wp");
  rebuildRouteXY();
  xSemaphoreGive(routeMtx);
}
static void loadRoute() {
  uint16_t n = prefs.getUShort("n", 0);
  if (n > MAX_WP) n = 0;
  if (n && prefs.getBytes("wp", route.wp, n * sizeof(Waypoint)) == n * sizeof(Waypoint)) { route.n = n; rebuildRouteXY(); }
  logEvent("route loaded: %u wp", route.n);
}

// =============================================================================
// 6. NAVIGATION: cross-track error + Stanley steering cue
// =============================================================================
static int nearestSegment() {
  int best = 0; float bd = 1e9f;
  for (int i = 0; i + 1 < route.n; i++) {
    float ax = route.x[i], ay = route.y[i], dx = route.x[i + 1] - ax, dy = route.y[i + 1] - ay;
    float L2 = dx * dx + dy * dy;
    float t = L2 > 0.01f ? ((pose.x - ax) * dx + (pose.y - ay) * dy) / L2 : 0;
    t = constrain(t, 0.0f, 1.0f);
    float d = hypotf(pose.x - (ax + t * dx), pose.y - (ay + t * dy));
    if (d < bd) { bd = d; best = i; }
  }
  return best;
}

static void navUpdate() {
  nav.valid = false;
  if (route.n < 2 || !pose.init || !originSet) return;
  int last = route.n - 2;                            // index of the last segment
  if (nav.idx > last) nav.idx = last;
  while (!nav.finished) {                            // advance through reached waypoints
    int i = nav.idx;
    float sx = route.x[i + 1] - route.x[i], sy = route.y[i + 1] - route.y[i];
    float L = fmaxf(hypotf(sx, sy), 0.1f);
    float s = ((pose.x - route.x[i]) * sx + (pose.y - route.y[i]) * sy) / L;   // along-track
    bool reached = hypotf(route.x[i + 1] - pose.x, route.y[i + 1] - pose.y) < WP_ACCEPT_M || s > L;
    if (!reached) break;
    if (i < last) nav.idx++; else nav.finished = true;
  }
  int i = nav.idx;
  float ax = route.x[i], ay = route.y[i], bx = route.x[i + 1], by = route.y[i + 1];
  float tx = bx - ax, ty = by - ay, L = fmaxf(hypotf(tx, ty), 0.1f); tx /= L; ty /= L;
  float px = pose.x - ax, py = pose.y - ay;

  nav.xte  = tx * py - ty * px;                      // + = vehicle LEFT of the track
  nav.xteF += 0.3f * (nav.xte - nav.xteF);           // low-pass: GPS noise
  nav.pathHdg = wrap360(atan2f(tx, ty) * R2D);       // compass bearing of the segment
  float hdgErr = wrap180(nav.pathHdg - imu.heading); // + = path lies clockwise (to the right)
  float steer  = hdgErr + atanf(K_STANLEY * nav.xteF / (kf.v + V_SOFT)) * R2D;   // + = steer right
  nav.steer = constrain(steer, -MAX_STEER_DEG, MAX_STEER_DEG);

  // three-state cue for the driver, with hysteresis
  if (nav.guide == 0) { if (nav.steer > STEER_DB_DEG) nav.guide = 1; else if (nav.steer < -STEER_DB_DEG) nav.guide = -1; }
  else if (fabsf(nav.steer) < STEER_DB_DEG * 0.5f) nav.guide = 0;
  else nav.guide = nav.steer > 0 ? 1 : -1;
  // AUTOPILOT: nav.steer is sent in every $C frame; the steering node closes the angle loop.

  nav.distWp   = hypotf(bx - pose.x, by - pose.y);
  nav.distGoal = nav.finished ? 0 : nav.distWp + route.remain[i + 1];
  nav.nextTurn = 0;
  if (i + 2 < route.n) {
    float nx = route.x[i + 2] - bx, ny = route.y[i + 2] - by;
    if (hypotf(nx, ny) > 0.5f) nav.nextTurn = fabsf(wrap180(atan2f(nx, ny) * R2D - nav.pathHdg));
  }
  nav.valid = true;
}

// =============================================================================
// 7. CAMERA: free-space ("contour") obstacle detector
// =============================================================================
static bool cameraInit() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0; c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = 5;  c.pin_d1 = 18; c.pin_d2 = 19; c.pin_d3 = 21;
  c.pin_d4 = 36; c.pin_d5 = 39; c.pin_d6 = 34; c.pin_d7 = 35;
  c.pin_xclk = 0; c.pin_pclk = 22; c.pin_vsync = 25; c.pin_href = 23;
  c.pin_sccb_sda = 26; c.pin_sccb_scl = 27; c.pin_pwdn = 32; c.pin_reset = -1;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_GRAYSCALE;               // 1 byte per pixel, no JPEG decode needed
  c.frame_size   = FRAMESIZE_QQVGA;                   // 160 x 120
  c.jpeg_quality = 12; c.fb_count = 2;
  c.fb_location  = CAMERA_FB_IN_PSRAM; c.grab_mode = CAMERA_GRAB_LATEST;
  if (esp_camera_init(&c) != ESP_OK) return false;
  sensor_t* s = esp_camera_sensor_get();
  if (s) { s->set_vflip(s, CAM_VFLIP); s->set_hmirror(s, CAM_HMIRROR); s->set_gain_ctrl(s, 1); s->set_exposure_ctrl(s, 1); }
  return true;
}

// Flat-ground model: image row -> distance along the road.
static float rowToDist(int row, int H) {
  float ang = CAM_PITCH_DEG * D2R + atanf(((float)row - (H * 0.5f - 0.5f)) / CAM_FY_PX);
  if (ang < 0.5f * D2R) return 99.0f;
  return CAM_HEIGHT_M / tanf(ang);
}

// 1) learn road brightness from the strip just ahead of the bumper,
// 2) walk each column upward until the road ends (brightness or edge jump),
// 3) the 3rd-closest column end in each zone gives that zone's obstacle row
//    (needs >= 3 columns to agree, which rejects single-pixel noise).
static void processFrame(const uint8_t* img, int W, int H, float& distC, int8_t& side, float& conf) {
  int x0 = W / 4, x1 = 3 * W / 4;
  uint32_t sum = 0, n = 0;
  for (int y = H - VIS_REF_ROWS; y < H; y++) for (int x = x0; x < x1; x++) { sum += img[y * W + x]; n++; }
  int mean = sum / n;
  uint32_t dev = 0;
  for (int y = H - VIS_REF_ROWS; y < H; y++) for (int x = x0; x < x1; x++) dev += abs((int)img[y * W + x] - mean);
  int mad = dev / n;
  int thr = max(VIS_MIN_THR, (int)(VIS_K_MAD * mad));

  int top3[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};   // [zone L/C/R][3 largest rows]
  for (int x = 0, c = 0; x < W && c < 80; x += 2, c++) {
    int run = 0, row = VIS_HORIZON_ROW;
    for (int y = H - 1; y > VIS_HORIZON_ROW; y--) {
      int p = img[y * W + x];
      int g = abs(p - (int)img[(y - 1) * W + x]) + abs(p - (int)img[y * W + (x + 1 < W ? x + 1 : x)]);
      bool nonRoad = abs(p - mean) > thr || g > VIS_GRAD_THR;
      if (nonRoad) { if (++run >= VIS_RUN_LEN) { row = y + run - 1; break; } }
      else run = 0;
    }
    obstRow[c] = (uint8_t)row;
    int* t = top3[(x < x0) ? 0 : (x < x1 ? 1 : 2)];
    if (row > t[2]) {
      t[2] = row;
      if (t[2] > t[1]) { int s = t[1]; t[1] = t[2]; t[2] = s; }
      if (t[1] > t[0]) { int s = t[0]; t[0] = t[1]; t[1] = s; }
    }
  }
  float dL = rowToDist(top3[0][2], H), dR = rowToDist(top3[2][2], H);
  distC = rowToDist(top3[1][2], H);
  side  = (dL < distC && dL < dR) ? -1 : ((dR < distC && dR < dL) ? 1 : 0);
  conf  = (mean < 20 || mean > 235) ? 0.0f : (mad > VIS_MAX_MAD ? 0.3f : 1.0f);   // night/glare, busy road
}

static void drawOverlay(uint8_t* img, int W, int H) {
  for (int c = 0; c < 80 && 2 * c + 1 < W; c++) {
    int y = obstRow[c];
    if (y > 0 && y < H) { img[y * W + 2 * c] = 255; img[y * W + 2 * c + 1] = 255; }
  }
  for (int y = VIS_HORIZON_ROW; y < H; y += 3) { img[y * W + W / 4] = 255; img[y * W + 3 * W / 4] = 255; }
}

static void visionTask(void*) {
  uint32_t frames = 0, t0 = millis();
  float fps = 0;
  for (;;) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { portENTER_CRITICAL(&visMux); vis.conf = 0; portEXIT_CRITICAL(&visMux); vTaskDelay(pdMS_TO_TICKS(50)); continue; }
    if (fb->len != (size_t)fb->width * fb->height || fb->width > 160 || fb->height > 120) { esp_camera_fb_return(fb); vTaskDelay(1); continue; }
    float d, conf; int8_t side;
    processFrame(fb->buf, fb->width, fb->height, d, side, conf);
    if (xSemaphoreTake(frameMtx, 0) == pdTRUE) {
      frameW = fb->width; frameH = fb->height;
      memcpy(lastFrame, fb->buf, fb->len);
      drawOverlay(lastFrame, frameW, frameH);
      xSemaphoreGive(frameMtx);
    }
    esp_camera_fb_return(fb);
    frames++;
    uint32_t now = millis();
    if (now - t0 >= 1000) { fps = frames * 1000.0f / (now - t0); frames = 0; t0 = now; }
    bool close = conf >= 0.5f && d < CAM_STOP_M;
    portENTER_CRITICAL(&visMux);
    vis.obstM = d; vis.side = side; vis.conf = conf; vis.ts = now; vis.fps = fps;
    vis.closeFrames = close ? vis.closeFrames + 1 : 0;
    portEXIT_CRITICAL(&visMux);
    vTaskDelay(1);                                   // let IDLE0 run (task watchdog)
  }
}

// =============================================================================
// 8. NANO LINK  ($C ... out at 20 Hz, $N ... in at 20 Hz, NMEA-style XOR checksum)
// =============================================================================
//  ESP32 -> Nanos: $C,<seq>,<M|S|L|G>,<target cm/s>,<fused speed cm/s>,<brake 0/1>,<steer deci-deg, + = right>*HH
//  Nano -> ESP32 : $N,<seq>,<state>,<front cm>,<rear cm>,<speed cm/s>,<throttle mV>,<flags>,<fault>*HH
static char lbuf[96]; static uint8_t llen = 0; static uint16_t txSeq = 0;

static bool nmeaOk(const char* s) {
  const char* star = strchr(s, '*');
  if (!star || !star[1] || !star[2]) return false;
  uint8_t cs = 0; for (const char* p = s + 1; p < star; p++) cs ^= (uint8_t)*p;
  return cs == (uint8_t)strtoul(star + 1, nullptr, 16);
}
static void parseNano(const char* s, uint32_t now) {
  if (!nmeaOk(s)) { nano.bad++; return; }
  int seq, st, fc, rc, sp, thr, fl, fa;
  if (sscanf(s, "$N,%d,%d,%d,%d,%d,%d,%d,%d*", &seq, &st, &fc, &rc, &sp, &thr, &fl, &fa) != 8) { nano.bad++; return; }
  nano.state = st; nano.frontCm = fc; nano.rearCm = rc; nano.speed = sp / 100.0f;
  nano.thrMv = thr; nano.flags = fl; nano.fault = fa; nano.lastRxMs = now;
  if (fl & NF_HALLOK) kf.update(nano.speed, KF_R_HALL);   // Hall speed: the best speed sensor we have
}
static void linkPoll(uint32_t now) {
#if LINK_ON_UART0
  while (LINK.available()) {
    char c = (char)LINK.read();
    if (c == '$') { llen = 0; lbuf[llen++] = c; continue; }
    if (!llen) continue;
    if (c == '\n' || c == '\r') { lbuf[llen] = 0; parseNano(lbuf, now); llen = 0; continue; }
    if (llen < sizeof(lbuf) - 1) lbuf[llen++] = c; else llen = 0;
  }
#endif
}
static void linkSend() {
  char body[64];
  float steer = (AUTOPILOT && mode == MODE_AUTO && nav.valid) ? nav.steer : 0.0f;
  int n = snprintf(body, sizeof body, "C,%u,%c,%d,%d,%d,%d", (unsigned)txSeq++, cmd.c,
                   (int)lroundf(cmd.target * 100), (int)lroundf(kf.v * 100), cmd.brake ? 1 : 0,
                   (int)lroundf(steer * 10));
  uint8_t cs = 0; for (int i = 0; i < n; i++) cs ^= (uint8_t)body[i];
  char out[80]; int m = snprintf(out, sizeof out, "$%s*%02X\n", body, cs);
#if LINK_ON_UART0
  LINK.write((const uint8_t*)out, m);
#else
  (void)m;
#endif
}

// =============================================================================
// 9. DECISION: modes, then STOP / SLOW / GO
// =============================================================================
static const char* engageBlocker(bool alive, bool camFresh, float camFps) {
  if (!alive) return "Nano link down";
  if (nano.flags & NF_ESTOP) return "E-stop pressed";
  if (nano.state == 3) return "Nano fault: see fault code";
  if (nano.flags & (NF_OVERRIDE | NF_BRAKEPED)) return "driver on pedal or brake";
  if (remoteStop) return "remote STOP latched";
  if (recording) return "recording in progress";
  if (route.n < 2) return "no route recorded";
  if (!imu.ok) return "IMU fault";
  if (!gst.good) return "GPS poor";
  if (!imu.hdgValid) return "heading unknown: roll a few metres";
  if (REQUIRE_CAMERA && (!camFresh || camFps < 2)) return "camera down";
  if (!nav.valid) return "not localised on route";
  if (fabsf(nav.xte) > CORRIDOR_MAX_M * 0.5f) return "too far from route";
  if (hypotf(pose.x, pose.y) > GEOFENCE_R_M) return "outside geofence";
  if (nav.finished) return "at end of route";
  if (kf.v > 1.5f) return "too fast to engage";
  return nullptr;
}

static void decide(uint32_t now) {
  bool alive  = nano.lastRxMs && (now - nano.lastRxMs) < NANO_TIMEOUT_MS;
  bool armed  = alive && (nano.flags & NF_ARM);
  bool estop  = alive && (nano.flags & NF_ESTOP);
  bool driver = alive && (nano.flags & (NF_OVERRIDE | NF_BRAKEPED));
  float v = kf.v;
  Vision vs; portENTER_CRITICAL(&visMux); vs = vis; portEXIT_CRITICAL(&visMux);
  bool camFresh = camOk && (now - vs.ts) < 500;
  if (!armed) armBlock = false;                    // cycling ARM clears a refusal or an override

  // ---------- mode transitions ----------
  switch (mode) {
    case MODE_FAULT:
      if (!armed && !estop) { mode = MODE_MANUAL; logEvent("fault cleared"); }
      break;
    case MODE_MANUAL:
      if (armed && !armBlock) {
        nav.idx = nearestSegment(); nav.finished = false; navUpdate();
        const char* why = engageBlocker(alive, camFresh, vs.fps);
        if (why) { armBlock = true; refuseReason = why; logEvent("ARM refused: %s", why); }
        else { mode = MODE_AUTO; obstHoldUntil = now + 1000; logEvent("AUTO engaged at wp %d", nav.idx); }
      }
      break;
    case MODE_AUTO: {
      const char* f = nullptr;
      if (!alive) f = "Nano link lost";
      else if (estop) f = "E-stop";
      else if (nano.state == 3) f = (nano.fault == 6) ? "steering/brake actuator fault" : "Nano fault";
      else if (remoteStop) f = "remote STOP";
      else if (!imu.ok) f = "IMU fault";
      else if (nav.valid && fabsf(nav.xteF) > CORRIDOR_MAX_M) f = "left route corridor";
      else if (hypotf(pose.x, pose.y) > GEOFENCE_R_M) f = "outside geofence";
      else if (REQUIRE_CAMERA && !camFresh) f = "camera stalled";
      if (f) { mode = MODE_FAULT; faultReason = f; logEvent("FAULT: %s", f); }
      else if (!armed) { mode = MODE_MANUAL; logEvent("ARM off: MANUAL"); }
      else if (driver) { mode = MODE_MANUAL; armBlock = true; logEvent("driver override: MANUAL"); }
      break;
    }
  }

  if (mode != MODE_AUTO) {
    cmd.c = 'M'; cmd.target = 0; cmd.brake = false;
    cmd.reason = (mode == MODE_FAULT) ? faultReason : (armed && armBlock ? refuseReason : (recording ? "recording" : "manual"));
    return;
  }

  // ---------- AUTO: STOP conditions, highest priority first ----------
  float dStop = fmaxf(HARD_STOP_M, v * T_LAT + v * v / (2.0f * A_BRAKE) + STOP_MARGIN);
  float us = nano.frontCm >= 0 ? nano.frontCm / 100.0f : 0.0f;    // -1 = sensor fault -> treat as blocked
  bool camClose = camFresh && vs.conf >= 0.5f && vs.closeFrames >= CAM_STOP_FRAMES && vs.obstM < CAM_STOP_M;
  bool camStop  = camClose && (CAM_CAN_STOP_ALONE || us < US_SLOW_M);
  bool gpsOk    = gst.alive && gst.good && (now - gst.goodSinceMs) >= GPS_RECOVER_MS;

  const char* stopWhy = nullptr; bool brake = false;
  if (nav.finished)                   stopWhy = "arrived";
  else if (us < dStop)                { stopWhy = "ultrasonic obstacle"; brake = true; }
  else if (camStop)                   { stopWhy = "camera obstacle"; brake = true; }
  else if (v > V_OVERSPEED)           { stopWhy = "overspeed"; brake = true; }
  else if (nano.flags & NF_HARDSTOP)  { stopWhy = "Nano hard stop"; brake = true; }
  else if (!gpsOk)                    stopWhy = "GPS lost or poor";
  else if (!imu.hdgValid)             stopWhy = "heading invalid";
  if (stopWhy && brake) obstHoldUntil = now + OBST_HOLD_MS;
  if (!stopWhy && (int32_t)(obstHoldUntil - now) > 0) stopWhy = "holding: path must stay clear";
  if (stopWhy) { cmd.c = 'S'; cmd.target = 0; cmd.brake = brake || v > 0.3f; cmd.reason = stopWhy; return; }

  // ---------- SLOW conditions ----------
  const char* slowWhy = nullptr;
  if (us < US_SLOW_M)                                                   slowWhy = "ultrasonic: object ahead";
  else if (camFresh && vs.conf >= 0.5f && vs.obstM < CAM_SLOW_M)       slowWhy = "camera: object ahead";
  else if (nav.nextTurn > TURN_SLOW_DEG && nav.distWp < TURN_LOOKAHEAD_M) slowWhy = "turn ahead";
  else if (fabsf(nav.steer) > 20.0f)                                    slowWhy = "large steering correction";
  else if (nav.distGoal < FINISH_SLOW_M)                                slowWhy = "approaching end";
  else if (gst.hdop > 1.8f)                                             slowWhy = "GPS marginal";
  else if (!camFresh)                                                   slowWhy = "camera unavailable";
  // [Hook: Idea #1] extra decision rules (zones, time-of-day limits, passenger load) go here.
  if (slowWhy) { cmd.c = 'L'; cmd.target = V_SLOW; cmd.brake = false; cmd.reason = slowWhy; return; }

  cmd.c = 'G'; cmd.target = V_GO; cmd.brake = false; cmd.reason = "clear";
}

// =============================================================================
// 10. WEB UI COMMANDS (queued, executed in the control task)
// =============================================================================
enum UiCmd : uint8_t { UI_REC_START, UI_REC_STOP, UI_REC_ADD, UI_CLEAR, UI_RSTOP, UI_RCLEAR };

static void handleUi() {
  uint8_t c;
  while (xQueueReceive(uiQueue, &c, 0) == pdTRUE) {
    switch (c) {
      case UI_RSTOP:  remoteStop = true; logEvent("remote STOP"); break;
      case UI_RCLEAR: if (mode != MODE_AUTO) { remoteStop = false; logEvent("remote STOP cleared"); } break;
      case UI_REC_START:
        if (mode == MODE_MANUAL) {
          xSemaphoreTake(routeMtx, portMAX_DELAY); route.n = 0; originSet = false; pose.init = false; xSemaphoreGive(routeMtx);
          recording = true; logEvent("recording started");
        }
        break;
      case UI_REC_ADD:  if (recording) addWaypoint(true); break;
      case UI_REC_STOP:
        if (recording) { recording = false; addWaypoint(true); saveRoute(); logEvent("route saved: %u wp", route.n); }
        break;
      case UI_CLEAR:
        if (mode == MODE_MANUAL && !recording) {
          xSemaphoreTake(routeMtx, portMAX_DELAY); route.n = 0; prefs.putUShort("n", 0); xSemaphoreGive(routeMtx);
          logEvent("route cleared");
        }
        break;
    }
  }
}

// =============================================================================
// 11. TELEMETRY + WEB SERVER
// =============================================================================
static void publishTelemetry(uint32_t now) {
  Telemetry t;
  t.mode = mode; t.cmd = cmd.c; t.target = cmd.target; t.reason = cmd.reason;
  t.lat = gst.lat; t.lon = gst.lon; t.sats = gst.sats; t.hdop = gst.hdop; t.gpsGood = gst.good; t.vGps = gst.speed;
  t.v = kf.v; t.vNano = nano.speed; t.heading = imu.heading; t.pitch = imu.pitch * R2D; t.hdgValid = imu.hdgValid;
  t.x = pose.x; t.y = pose.y; t.xte = nav.xteF; t.steer = nav.steer; t.guide = nav.guide;
  t.wpIdx = nav.idx; t.wpN = route.n; t.distGoal = nav.distGoal; t.finished = nav.finished;
  t.usF = nano.frontCm; t.usR = nano.rearCm;
  portENTER_CRITICAL(&visMux); t.camM = vis.obstM; t.camConf = vis.conf; t.camFps = vis.fps; portEXIT_CRITICAL(&visMux);
  t.camOk = camOk;
  t.nAlive = nano.lastRxMs && (now - nano.lastRxMs) < NANO_TIMEOUT_MS;
  t.nState = nano.state; t.nFlags = nano.flags; t.nFault = nano.fault; t.thrMv = nano.thrMv; t.linkBad = nano.bad;
  t.recording = recording; t.remoteStop = remoteStop; t.uptime = now;
  portENTER_CRITICAL(&telMux); tel = t; portEXIT_CRITICAL(&telMux);
  // [Hook: Idea #2] push the same snapshot to a cloud/MQTT endpoint for remote monitoring.
}

static const char INDEX_HTML[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1"><title>E-rickshaw ECU</title><style>
body{font:15px system-ui,sans-serif;margin:0;padding:10px;background:#111;color:#eee}
.row{display:flex;gap:8px;flex-wrap:wrap;margin-bottom:8px}.c{background:#1e1e1e;border-radius:8px;padding:8px 10px;flex:1 1 140px}
.k{color:#9a9a9a;font-size:12px}.v{font-size:19px}#mode{font-size:26px;font-weight:700}
#guide{font-size:72px;line-height:1;text-align:center}
button{font-size:15px;padding:10px 12px;margin:3px;border:0;border-radius:6px;background:#333;color:#eee}
.stop{background:#c62828;color:#fff;font-weight:700}img{width:100%;max-width:480px;image-rendering:pixelated;border-radius:6px}
pre{font-size:12px;color:#aaa;white-space:pre-wrap}</style></head><body>
<div class=row><div class=c><div id=mode>...</div><div id=reason class=k></div></div>
<div class=c><div id=guide>&middot;</div><div id=steer class=k style="text-align:center"></div></div></div>
<div class=row id=grid></div>
<p><button class=stop onclick="cmd('rstop')">REMOTE STOP</button><button onclick="cmd('rclear')">Clear remote stop</button></p>
<p><button onclick="confirm('Erase the saved route and start recording?')&&cmd('rec_start')">Record route</button>
<button onclick="cmd('rec_add')">Add waypoint</button><button onclick="cmd('rec_stop')">Stop &amp; save</button>
<button onclick="confirm('Delete the route?')&&cmd('clear')">Clear route</button>
<a href="/api/route" download="route.json"><button>Download route</button></a></p>
<img id=cam alt="camera"><pre id=ev></pre>
<script>
const $=id=>document.getElementById(id);
function cmd(c){fetch('/api/cmd?c='+c,{method:'POST'});}
function card(k,v){return '<div class=c><div class=k>'+k+'</div><div class=v>'+v+'</div></div>';}
async function tick(){try{const s=await(await fetch('/api/state')).json();
$('mode').textContent=s.mode+' / '+({M:'MANUAL',S:'STOP',L:'SLOW',G:'GO'})[s.cmd];
$('mode').style.color=s.mode=='FAULT'?'#ef5350':s.cmd=='S'?'#ffb300':s.cmd=='G'?'#66bb6a':'#eee';
$('reason').textContent=s.reason+(s.rstop?' | REMOTE STOP LATCHED':'')+(s.rec?' | RECORDING':'');
$('guide').innerHTML=s.nav.guide<0?'&#9664;':s.nav.guide>0?'&#9654;':'&#9650;';
$('steer').textContent='steer '+s.nav.steer.toFixed(0)+' deg | XTE '+s.nav.xte.toFixed(1)+' m';
$('grid').innerHTML=card('Speed km/h',(s.v*3.6).toFixed(1)+' <span class=k>hall '+(s.vNano*3.6).toFixed(1)+'</span>')
+card('Front / rear cm',s.us.f+' / '+s.us.r)
+card('Camera',s.cam.ok?(s.cam.m>15?'clear':s.cam.m.toFixed(1)+' m')+' <span class=k>'+s.cam.fps.toFixed(0)+' fps</span>':'off')
+card('GPS',s.gps.sats+' sats | HDOP '+s.gps.hdop.toFixed(1)+(s.gps.good?'':' (poor)'))
+card('Heading',s.hdgOk?s.hdg.toFixed(0)+' deg':'unknown')
+card('Route','wp '+s.nav.wp+'/'+s.nav.n+' | '+s.nav.goal.toFixed(0)+' m left')
+card('Nano',s.nano.alive?('state '+s.nano.state+' | fault '+s.nano.fault+' | '+(s.nano.thrMv/1000).toFixed(2)+' V'):'NO LINK');
}catch(e){$('mode').textContent='no connection';}setTimeout(tick,400);}
async function ev(){try{const e=await(await fetch('/api/events')).json();
$('ev').textContent=e.map(x=>(x.t/1000).toFixed(1)+'s  '+x.m).reverse().join('\n');}catch(e){}setTimeout(ev,2000);}
function cam(){const i=$('cam');i.onload=i.onerror=()=>setTimeout(cam,700);i.src='/snap.jpg?'+Date.now();}
tick();ev();cam();
</script></body></html>)HTML";

static void handleState() {
  Telemetry t; portENTER_CRITICAL(&telMux); t = tel; portEXIT_CRITICAL(&telMux);
  static char b[1400];
  snprintf(b, sizeof b,
    "{\"id\":\"%s\",\"up\":%lu,\"mode\":\"%s\",\"cmd\":\"%c\",\"target\":%.2f,\"reason\":\"%s\","
    "\"gps\":{\"lat\":%.7f,\"lon\":%.7f,\"sats\":%lu,\"hdop\":%.1f,\"good\":%d,\"v\":%.2f},"
    "\"v\":%.2f,\"vNano\":%.2f,\"hdg\":%.1f,\"hdgOk\":%d,\"pitch\":%.1f,"
    "\"nav\":{\"x\":%.1f,\"y\":%.1f,\"xte\":%.2f,\"steer\":%.1f,\"guide\":%d,\"wp\":%d,\"n\":%d,\"goal\":%.1f,\"done\":%d},"
    "\"us\":{\"f\":%d,\"r\":%d},\"cam\":{\"ok\":%d,\"m\":%.1f,\"conf\":%.1f,\"fps\":%.1f},"
    "\"nano\":{\"alive\":%d,\"state\":%d,\"flags\":%d,\"fault\":%d,\"thrMv\":%d,\"bad\":%lu},"
    "\"rec\":%d,\"rstop\":%d}",
    VEHICLE_ID, (unsigned long)t.uptime, MODE_NAME[t.mode], t.cmd, t.target, t.reason,
    t.lat, t.lon, (unsigned long)t.sats, t.hdop, (int)t.gpsGood, t.vGps,
    t.v, t.vNano, t.heading, (int)t.hdgValid, t.pitch,
    t.x, t.y, t.xte, t.steer, (int)t.guide, t.wpIdx, t.wpN, t.distGoal, (int)t.finished,
    t.usF, t.usR, (int)t.camOk, t.camM, t.camConf, t.camFps,
    (int)t.nAlive, t.nState, t.nFlags, t.nFault, t.thrMv, (unsigned long)t.linkBad,
    (int)t.recording, (int)t.remoteStop);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", b);
}
static void handleEvents() {
  Evt copy[16]; uint8_t head;
  portENTER_CRITICAL(&evMux); memcpy(copy, evts, sizeof copy); head = evHead; portEXIT_CRITICAL(&evMux);
  String s = "["; bool first = true;
  for (int k = 0; k < 16; k++) {
    const Evt& e = copy[(head + k) % 16];
    if (!e.m[0]) continue;
    char b[80]; snprintf(b, sizeof b, "%s{\"t\":%lu,\"m\":\"%s\"}", first ? "" : ",", (unsigned long)e.t, e.m);
    s += b; first = false;
  }
  s += "]";
  server.send(200, "application/json", s);
}
static void handleRoute() {
  String s; s.reserve(32 + MAX_WP * 28);
  s += "{\"id\":\"" VEHICLE_ID "\",\"wp\":[";
  xSemaphoreTake(routeMtx, portMAX_DELAY);
  for (int i = 0; i < route.n; i++) {
    char b[40]; snprintf(b, sizeof b, "%s[%.7f,%.7f]", i ? "," : "", route.wp[i].lat_e7 / 1e7, route.wp[i].lon_e7 / 1e7);
    s += b;
  }
  xSemaphoreGive(routeMtx);
  s += "]}";
  server.send(200, "application/json", s);
}
static void handleCmd() {
  String c = server.arg("c"); uint8_t u = 255;
  if (c == "rstop") u = UI_RSTOP; else if (c == "rclear") u = UI_RCLEAR; else if (c == "rec_start") u = UI_REC_START;
  else if (c == "rec_add") u = UI_REC_ADD; else if (c == "rec_stop") u = UI_REC_STOP; else if (c == "clear") u = UI_CLEAR;
  if (u == 255) { server.send(400, "text/plain", "unknown command"); return; }
  if (u == UI_RSTOP) remoteStop = true;                 // act at once; the queue only logs it
  xQueueSend(uiQueue, &u, 0);
  server.send(200, "text/plain", "ok");
}
static void handleSnap() {
  if (!camOk) { server.send(503, "text/plain", "camera off"); return; }
  if (xSemaphoreTake(frameMtx, pdMS_TO_TICKS(50)) != pdTRUE) { server.send(503, "text/plain", "busy"); return; }
  int w = frameW, h = frameH;
  memcpy(snapBuf, lastFrame, (size_t)w * h);
  xSemaphoreGive(frameMtx);
  uint8_t* jpg = nullptr; size_t len = 0;
  if (!fmt2jpg(snapBuf, (size_t)w * h, w, h, PIXFORMAT_GRAYSCALE, 70, &jpg, &len)) { server.send(500, "text/plain", "jpeg failed"); return; }
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "image/jpeg", (const char*)jpg, len);
  free(jpg);
}

// =============================================================================
// 12. CONTROL TASK (core 1, 50 Hz) + SETUP + LOOP
// =============================================================================
static void controlTask(void*) {
  esp_task_wdt_add(nullptr);
  TickType_t last = xTaskGetTickCount();
  uint32_t lastTx = 0, lastTel = 0, tPrev = micros();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(CTRL_PERIOD_MS));
    uint32_t nowUs = micros(); float dt = (nowUs - tPrev) * 1e-6f; tPrev = nowUs;
    if (dt <= 0 || dt > 0.2f) dt = CTRL_PERIOD_MS / 1000.0f;
    uint32_t now = millis();
    imuStep(dt);
    gpsPoll(now);
    linkPoll(now);
    handleUi();
    navUpdate();
    decide(now);
    if (now - lastTx >= LINK_TX_MS)     { linkSend(); lastTx = now; }
    if (now - lastTel >= TEL_PERIOD_MS) { publishTelemetry(now); lastTel = now; }
    esp_task_wdt_reset();
  }
}

void setup() {
  esp_log_level_set("*", ESP_LOG_NONE);            // keep UART0 clean for the Nano link
#if LINK_ON_UART0
  LINK.begin(38400);
#else
  Serial.begin(115200);
#endif
  pinMode(PIN_LED_FLASH, OUTPUT);  digitalWrite(PIN_LED_FLASH, LOW);
  pinMode(PIN_LED_STATUS, OUTPUT); digitalWrite(PIN_LED_STATUS, HIGH);

  tel.reason = "starting";
  routeMtx = xSemaphoreCreateMutex();
  frameMtx = xSemaphoreCreateMutex();
  uiQueue  = xQueueCreate(8, 1);
  prefs.begin("rickshaw", false);
  loadRoute();

  imu.ok = mpuInit() && imuCalibrate();
  logEvent(imu.ok ? "IMU ok" : "IMU FAULT");

  GPSSerial.begin(9600, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  gpsConfigure();

  lastFrame = (uint8_t*)ps_malloc(160 * 120);
  snapBuf   = (uint8_t*)ps_malloc(160 * 120);
  camOk = lastFrame && snapBuf && cameraInit();
  logEvent(camOk ? "camera ok" : "camera FAULT");

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);                    // phone joins this; open http://192.168.4.1
  server.on("/", HTTP_GET, [] { server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/api/state",  HTTP_GET,  handleState);
  server.on("/api/events", HTTP_GET,  handleEvents);
  server.on("/api/route",  HTTP_GET,  handleRoute);
  server.on("/api/cmd",    HTTP_POST, handleCmd);
  server.on("/snap.jpg",   HTTP_GET,  handleSnap);
  server.begin();
  ArduinoOTA.setHostname(VEHICLE_ID);
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.begin();

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wcfg = { .timeout_ms = 1000, .idle_core_mask = 0, .trigger_panic = true };
  if (esp_task_wdt_init(&wcfg) != ESP_OK) esp_task_wdt_reconfigure(&wcfg);
#else
  esp_task_wdt_init(1, true);                       // 1 s, reboot on timeout
#endif
  if (camOk) xTaskCreatePinnedToCore(visionTask, "vision", 6144, nullptr, 1, nullptr, 0);
  xTaskCreatePinnedToCore(controlTask, "control", 8192, nullptr, 3, nullptr, 1);
  logEvent("ECU up, AP %s", AP_SSID);
}

void loop() {                                       // web server + OTA + status LED
  server.handleClient();
  if (mode == MODE_MANUAL && kf.v < 0.2f) ArduinoOTA.handle();   // never flash while moving
  static uint32_t tLed = 0; uint32_t now = millis();
  if (mode == MODE_FAULT) digitalWrite(PIN_LED_STATUS, LOW);     // solid = fault
  else if (now - tLed >= (mode == MODE_AUTO ? 150u : 1000u)) { tLed = now; digitalWrite(PIN_LED_STATUS, !digitalRead(PIN_LED_STATUS)); }
  delay(2);
}
