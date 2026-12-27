/*
 * =============================================================================
 *  rickshaw_steer_node.ino  -  L1b steering + brake actuator node
 * =============================================================================
 *  Board   : second Arduino Nano (ATmega328P, Optiboot bootloader)
 *  Library : AltSoftSerial by Paul Stoffregen 1.4.x (RX D8; TX D9 unused)
 *
 *  INPUTS
 *   - $C frames from the ESP32, on the SAME wire that feeds the safety Nano
 *     (ESP32 GPIO1 -> 1k -> this D8). Uses the 7th field: steer, deci-degrees.
 *   - Brake request from the safety Nano D10 (HIGH = release). A 10k pull-down
 *     on this pin means a dead or resetting safety Nano reads as BRAKE.
 *
 *  OUTPUTS
 *   - BTS7960 #1: steering motor (12 V wiper motor -> chain -> slip clutch -> column)
 *   - BTS7960 #2: brake actuator (12 V wiper motor -> crank -> brake cable)
 *   - STEER_OK to the safety Nano A6: LOW on any actuator fault.
 *
 *  BEHAVIOUR
 *   - ESP32 mode M (not in AUTO): steering motor off; operator steers.
 *   - ESP32 mode S/L/G: closes a steering-angle loop at 100 Hz on the
 *     commanded angle, rate-limited; holds the angle when stopped.
 *   - Link silent mid-run, sensor wire off, steering cannot follow, or brake
 *     cannot reach position -> fault: STEER_OK LOW, brake applied.
 *   - Faults clear after 1 s of mode M frames with healthy sensors.
 *
 *  WIRING NOTES
 *   - Tie R_EN and L_EN of both BTS7960 boards to 5 V; add 10k pull-downs on
 *     every RPWM/LPWM line so a resetting Nano cannot twitch a motor.
 *   - Actuator 12 V through a 15 A fuse from the rickshaw's 48->12 V converter.
 *   - Steering angle: AS5600 in analog-output mode (OUT pin) or a 10-turn pot.
 * =============================================================================
 */
#include <AltSoftSerial.h>
#include <avr/wdt.h>

// ---------------- pins ----------------
#define PIN_BRAKE_REL_IN 2   // <- safety Nano D10: HIGH = release; LOW/floating = brake
#define PIN_BRAKE_RPWM   3   // BTS7960 #2 RPWM (Timer2)
#define PIN_STEER_OK     4   // -> safety Nano A6: HIGH = healthy
#define PIN_STEER_RPWM   5   // BTS7960 #1 RPWM: steer right (Timer0)
#define PIN_STEER_LPWM   6   // BTS7960 #1 LPWM: steer left
                             // D8 = AltSoftSerial RX <- ESP32 GPIO1 (1k)
#define PIN_BRAKE_LPWM  11   // BTS7960 #2 LPWM (Timer2)
#define PIN_LED         13   // on while steering is active
#define PIN_STEER_POS   A0   // steering angle sensor
#define PIN_BRAKE_POS   A1   // brake actuator crank pot

#define STEERING_ENABLED 1   // 0 = week-2 mode: brake actuator only, chain off, operator steers

// ---------------- steering calibration (test T1b) ----------------
const int   STEER_ADC_CENTER  = 512;   // reading with the front wheel straight ahead
const float STEER_DEG_PER_ADC = 0.30;  // degrees per ADC count, measured at full lock
const int   STEER_SIGN        = 1;     // +1 if the reading rises when steering right, else -1
const float STEER_MAX_DEG     = 30.0;  // autopilot lock limit (keep inside the mechanical stops)
const float STEER_RATE_DPS    = 25.0;  // commanded angle slew rate
const float KP_S = 14.0, KI_S = 6.0;   // PWM counts per degree, per degree-second
const int   PWM_MIN = 70, PWM_MAX = 200;  // 200/255 caps torque so the slip clutch can be overpowered
const float DB_DEG = 1.0;              // dead band: no motor drive within +/-1 degree
const float TRACK_FAULT_DEG = 10.0;    // error larger than this ...
const uint16_t TRACK_FAULT_MS = 1200;  // ... for this long = steering cannot follow
const float HOLD_SPEED = 0.2;          // m/s: STOP below this -> hold angle, no dry steering

// ---------------- brake actuator calibration (test T1b) ----------------
const int BRAKE_ADC_RELEASED = 250;    // pot reading with the brake fully released
const int BRAKE_ADC_APPLIED  = 750;    // pot reading with the brake firmly applied
const int BRAKE_ADC_BAND     = 25;
const int BRAKE_PWM_APPLY    = 255;    // apply fast
const int BRAKE_PWM_RELEASE  = 160;    // release gently
const uint16_t BRAKE_TIMEOUT_MS = 1500;

// ---------------- link ----------------
const uint16_t LINK_TIMEOUT_MS = 300;
const uint16_t CLEAR_AFTER_MS  = 1000;

AltSoftSerial link;

char  espCmd = 'M'; float steerCmd = 0, estSpeed = 0;
uint32_t lastRxMs = 0, mSince = 0, badFrames = 0;
bool  steerFault = false, brakeFault = false, wasActive = false, brakeWasApply = true;
float tgt = 0, integ = 0, angle = 0;
uint32_t trackBadSince = 0, brakeMoveSince = 0;
int   sAdc = 512, bAdc = 512, steerPwm = 0, brakePwm = 0;

// ---------------- link: "$C,seq,mode,tgt,est,brake,steer*HH" ----------------
char lb[72]; uint8_t ll = 0;
void parseCmd(char* s, uint32_t now) {
  char* star = strchr(s, '*'); if (!star) return;
  uint8_t cs = 0; for (char* p = s + 1; p < star; p++) cs ^= (uint8_t)*p;
  if (cs != (uint8_t)strtol(star + 1, NULL, 16)) { badFrames++; return; }
  *star = 0;
  char* tok[7]; uint8_t n = 0; char* p = s + 1;
  tok[n++] = p;
  while (*p && n < 7) { if (*p == ',') { *p = 0; tok[n++] = p + 1; } p++; }
  if (n < 7 || tok[0][0] != 'C') return;
  char m = tok[2][0];
  if (m != 'M' && m != 'S' && m != 'L' && m != 'G') return;
  espCmd = m; estSpeed = atoi(tok[4]) / 100.0f; steerCmd = atoi(tok[6]) / 10.0f;
  lastRxMs = now;
  if (m == 'M') { if (!mSince) mSince = now; } else mSince = 0;
}
void linkPoll(uint32_t now) {
  while (link.available()) {
    char c = link.read();
    if (c == '$') { ll = 0; lb[ll++] = c; }
    else if (ll == 0) { }
    else if (c == '\n' || c == '\r') { lb[ll] = 0; parseCmd(lb, now); ll = 0; }
    else if (ll < sizeof(lb) - 1) lb[ll++] = c;
    else ll = 0;
  }
}

// ---------------- motor outputs ----------------
void driveSteer(int pwm) {
  steerPwm = pwm;
  if (pwm > 0)      { analogWrite(PIN_STEER_LPWM, 0); analogWrite(PIN_STEER_RPWM, pwm); }
  else if (pwm < 0) { analogWrite(PIN_STEER_RPWM, 0); analogWrite(PIN_STEER_LPWM, -pwm); }
  else              { analogWrite(PIN_STEER_RPWM, 0); analogWrite(PIN_STEER_LPWM, 0); }
}
void driveBrake(int pwm) {   // + = toward APPLIED
  brakePwm = pwm;
  if (pwm > 0)      { analogWrite(PIN_BRAKE_LPWM, 0); analogWrite(PIN_BRAKE_RPWM, pwm); }
  else if (pwm < 0) { analogWrite(PIN_BRAKE_RPWM, 0); analogWrite(PIN_BRAKE_LPWM, -pwm); }
  else              { analogWrite(PIN_BRAKE_RPWM, 0); analogWrite(PIN_BRAKE_LPWM, 0); }
}

// ---------------- 100 Hz control step ----------------
void control(uint32_t now, float dt) {
  sAdc = analogRead(PIN_STEER_POS);
  bAdc = analogRead(PIN_BRAKE_POS);
  angle = (sAdc - STEER_ADC_CENTER) * STEER_DEG_PER_ADC * STEER_SIGN;
  bool linkOk    = lastRxMs != 0 && (now - lastRxMs) < LINK_TIMEOUT_MS;
  bool active    = STEERING_ENABLED && linkOk && espCmd != 'M';
  bool sensorsOk = (!STEERING_ENABLED || (sAdc > 15 && sAdc < 1008)) && bAdc > 15 && bAdc < 1008;   // a loose wire reads a rail

  if (!sensorsOk) steerFault = true;
  if (wasActive && !linkOk) steerFault = true;                             // ESP32 went silent mid-run (steering on)
  if ((steerFault || brakeFault) && sensorsOk && linkOk && espCmd == 'M' && mSince && now - mSince > CLEAR_AFTER_MS)
    steerFault = brakeFault = false;                                       // ESP32 is out of AUTO: clear
  wasActive = active;

  // ---- steering angle loop ----
  int pwm = 0;
  if (active && !steerFault) {
    float want = constrain(steerCmd, -STEER_MAX_DEG, STEER_MAX_DEG);
    if (espCmd == 'S' && estSpeed < HOLD_SPEED) want = tgt;                // stopped: hold, no dry steering
    float step = STEER_RATE_DPS * dt;
    tgt += constrain(want - tgt, -step, step);
    float err = tgt - angle;
    if (fabs(err) < DB_DEG) { integ = 0; }
    else {
      integ = constrain(integ + KI_S * err * dt, -60.0f, 60.0f);
      float u = KP_S * err + integ;
      int mag = constrain((int)fabs(u), PWM_MIN, PWM_MAX);
      pwm = u > 0 ? mag : -mag;
    }
    if (fabs(err) > TRACK_FAULT_DEG) {
      if (!trackBadSince) trackBadSince = now;
      else if (now - trackBadSince > TRACK_FAULT_MS) steerFault = true;    // blocked, clutch slipping, or operator overriding
    } else trackBadSince = 0;
  } else { tgt = angle; integ = 0; trackBadSince = 0; }
  if (steerFault) pwm = 0;
  driveSteer(pwm);

  // ---- brake actuator: two-position loop ----
  bool apply = digitalRead(PIN_BRAKE_REL_IN) == LOW || (steerFault && !linkOk);
  int bTarget = apply ? BRAKE_ADC_APPLIED : BRAKE_ADC_RELEASED;
  int bErr = bTarget - bAdc;
  if (apply != brakeWasApply) { brakeMoveSince = now; brakeWasApply = apply; }
  int bp = 0;
  if (abs(bErr) <= BRAKE_ADC_BAND) brakeMoveSince = now;                  // in position: worm gear holds it
  else if (!brakeFault) {
    if (now - brakeMoveSince > BRAKE_TIMEOUT_MS) brakeFault = true;       // stuck, stalled or cable broken
    else {
      bool towardApplied = (bErr > 0) == (BRAKE_ADC_APPLIED > BRAKE_ADC_RELEASED);
      int mag = apply ? BRAKE_PWM_APPLY : BRAKE_PWM_RELEASE;
      bp = towardApplied ? mag : -mag;
    }
  }
  driveBrake(bp);

  digitalWrite(PIN_STEER_OK, (steerFault || brakeFault) ? LOW : HIGH);
  digitalWrite(PIN_LED, active ? HIGH : LOW);
  // [Hook: Idea #1] a different steering law or actuator (e.g. stepper) replaces this block.
}

void debugPrint(uint32_t now) {
  static uint32_t t = 0;
  if (now - t < 500) return;
  t = now;
  Serial.print(F("cmd=")); Serial.print(espCmd);
  Serial.print(F(" steerAdc=")); Serial.print(sAdc); Serial.print(F(" angle=")); Serial.print(angle, 1);
  Serial.print(F(" tgt=")); Serial.print(tgt, 1); Serial.print(F(" pwm=")); Serial.print(steerPwm);
  Serial.print(F(" brakeAdc=")); Serial.print(bAdc); Serial.print(F(" bpwm=")); Serial.print(brakePwm);
  Serial.print(F(" sf=")); Serial.print(steerFault); Serial.print(F(" bf=")); Serial.print(brakeFault);
  Serial.print(F(" bad=")); Serial.println(badFrames);
}

void setup() {
  pinMode(PIN_STEER_OK, OUTPUT); digitalWrite(PIN_STEER_OK, LOW);       // not healthy until running
  pinMode(PIN_STEER_RPWM, OUTPUT); pinMode(PIN_STEER_LPWM, OUTPUT);
  pinMode(PIN_BRAKE_RPWM, OUTPUT); pinMode(PIN_BRAKE_LPWM, OUTPUT);
  driveSteer(0); driveBrake(0);
  pinMode(PIN_BRAKE_REL_IN, INPUT);                                       // external 10k pull-down
  pinMode(PIN_LED, OUTPUT);
  Serial.begin(115200);                                                   // USB debug / calibration readout
  link.begin(38400);
  brakeMoveSince = millis();
  Serial.println(F("Steering node up. Read steerAdc/brakeAdc here to calibrate."));
  wdt_enable(WDTO_250MS);
}

uint32_t lastCtl = 0;
void loop() {
  wdt_reset();
  uint32_t now = millis();
  linkPoll(now);
  if (now - lastCtl >= 10) {
    float dt = (now - lastCtl) / 1000.0f; if (dt > 0.1f) dt = 0.01f;
    lastCtl = now;
    control(now, dt);
  }
  debugPrint(now);
}
