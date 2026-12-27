/*
 * =============================================================================
 *  rickshaw_nano_safety.ino  -  L1 safety + actuator layer
 * =============================================================================
 *  Board   : Arduino Nano (ATmega328P, 16 MHz)
 *            Select "ATmega328P" (Optiboot), NOT "ATmega328P (Old Bootloader)".
 *            The old clone bootloader can hang in a reset loop after a watchdog
 *            reset. Burn Optiboot once with another Arduino as ISP if needed.
 *  Library : AltSoftSerial by Paul Stoffregen 1.4.x (fixed pins: D8 RX, D9 TX)
 *
 *  OWNS
 *   - Throttle PWM and the speed PID
 *   - Ultrasonic hard stop (works even if the ESP32 is dead)
 *   - Controller brake line (EABS) and the throttle-source relay
 *   - Driver override, link timeout, hardware watchdog
 *
 *  FAIL-SAFE
 *   - The relay rests on the OPERATOR's pedal. Any reset, crash or power loss
 *     here returns the throttle to the operator.
 *   - The mushroom E-stop and the wireless kill relay are both hardwired in
 *     series in the controller key line; this board senses that line (A2).
 *   - AUTOPILOT = 1: the brake actuator is requested on D10 (LOW = brake, and a
 *     dead/reset Nano reads LOW too), and the steering node's health is read
 *     on A6. Link loss mid-run is a FAULT with brakes, not a hand-back.
 *
 *  HOOKS for the user's ideas are marked  [Hook: Idea #N].
 * =============================================================================
 */
#include <AltSoftSerial.h>
#include <avr/wdt.h>

// ---------------- pins ----------------
#define PIN_HALL       2    // INT0  <- motor Hall-A via 4.7k (passive tap)
#define PIN_THROTTLE   3    // OC2B  -> 470R -> 22uF to GND -> relay NO
#define PIN_F_TRIG     4
#define PIN_F_ECHO     5    // PD5 / PCINT21  (add 10k pull-down)
#define PIN_R_TRIG     6
#define PIN_R_ECHO     7    // PD7 / PCINT23  (add 10k pull-down)
                            // D8 = RX <- ESP32 GPIO1, D9 = TX -> ESP32 GPIO3 (AltSoftSerial)
#define PIN_RELAY     11    // relay module IN; relay at rest = driver pedal
#define PIN_BRAKE_REL 10    // -> steering node D2: HIGH = release brake actuator (10k pull-down there)
#define PIN_EABS      12    // -> 1k -> PC817 LED; PC817 C-E shorts controller brake wire to GND
#define PIN_LED       13    // lit while the relay is engaged
#define PIN_PEDAL     A0    // driver pedal signal (tap, before the relay)
#define PIN_THR_FB    A1    // RC filter output (loopback)
#define PIN_ESTOP     A2    // PC817 from controller key line (22k 0.5 W): LOW = key live; HIGH = any E-stop/kill
#define PIN_ARM       A3    // ARM toggle to GND: LOW = armed
#define PIN_BRAKE_PED A4    // PC817 from brake-light 12 V: LOW = driver braking
#define PIN_BUZZER    A5    // active buzzer (NPN if > 20 mA)
#define PIN_STEER_OK  A6    // <- steering node D4 (10k pull-down): HIGH = actuators healthy (analog-only pin)

#define RELAY_ACTIVE_LOW 1  // most cheap relay modules switch on with IN = LOW
#define USE_HALL_SPEED   1  // 0 if you skip the Hall tap (then the ESP32 fused speed is used)
#define AUTOPILOT        1  // 1 = steering node + brake actuator fitted

// ---------------- throttle (volts) ----------------
const float VCC         = 5.00;  // measure your 5 V rail and set this
float       V_IDLE      = 0.85;  // learned from the pedal at boot
const float V_START     = 1.25;  // >>> MEASURE (test T1): voltage where the wheels just turn
const float V_MAX_AUTO  = 2.20;  // hard ceiling on anything autonomy can command
const float SLEW_UP     = 0.60;  // V/s: smooth acceleration only
const float SLEW_DOWN   = 4.00;  // V/s
const float OVERRIDE_DV = 0.40;  // pedal this far above idle = driver override
const float THR_FAULT_V = 0.35;  // commanded vs measured mismatch that counts as a wiring fault

// ---------------- speed PID (volts per m/s) ----------------
const float KP = 0.60, KI = 0.25, KD = 0.00, K_FF = 0.50, I_MAX = 0.60;

// ---------------- speeds (m/s) ----------------
const float V_GO_MAX = 1.67, V_SLOW_MAX = 0.83, V_OVERSPEED = 2.20;

// ---------------- stopping (keep A_BRAKE equal to the ESP32 value) ----------------
const float T_LAT = 0.20, A_BRAKE = 1.0, STOP_MARGIN = 0.5;
const int   HARD_STOP_CM = 100;                // the brief's <1 m rule: absolute floor
const uint16_t HARDSTOP_CLEAR_MS = 1000;
const uint16_t US_CYCLE_MS = 40;               // both sensors ping every 40 ms (25 Hz)
const uint8_t  US_FAULT_CYCLES = 5;            // 200 ms with no echo pulse at all -> sensor dead

// ---------------- Hall speed ----------------
const float    PULSES_PER_M    = 28.0;         // >>> CALIBRATE (test T0)
const uint32_t HALL_TIMEOUT_US = 300000UL;

// ---------------- link ----------------
const uint16_t LINK_TIMEOUT_MS = 300;
const uint16_t EABS_PULSE_MS   = 2000;

enum NState : uint8_t { N_MANUAL = 0, N_AUTO = 1, N_HARDSTOP = 2, N_FAULT = 3 };
enum Fault  : uint8_t { F_NONE = 0, F_ESTOP = 1, F_US_FRONT = 2, F_THROTTLE = 3, F_PEDAL_CAL = 4, F_HALL = 5,
                        F_STEER = 6, F_LINK = 7 };
enum Beep   : uint8_t { BEEP_NONE = 0, BEEP_SHORT = 1, BEEP_TRIPLE = 2 };

#define NF_ESTOP    0x01
#define NF_ARM      0x02
#define NF_OVERRIDE 0x04
#define NF_BRAKEPED 0x08
#define NF_HARDSTOP 0x10
#define NF_LINKLOST 0x20
#define NF_HALLOK   0x40
#define NF_RELAY    0x80

AltSoftSerial link;

// ---------------- state ----------------
NState  state = N_MANUAL;
uint8_t fault = F_NONE;
bool overrideLatch = false, linkLostLatch = false;
bool gEstop = false, gArm = false, gBrakePed = false, gOverride = false, gRelay = false;
char  espCmd = 'M'; float espTarget = 0, espEst = 0; bool espBrake = false; uint32_t lastRxMs = 0;
int   frontCm = 450, rearCm = 450; bool frontFault = false;
float vMeas = 0, uOut = 0.85, integ = 0, vPrev = 0, trim = 0, thrFbV = 0, pedalV = 0;
uint32_t hardStopUntil = 0, eabsUntil = 0, thrBadSince = 0, hallCheckSince = 0, steerBadSince = 0;
uint16_t txSeq = 0; uint32_t badFrames = 0;
uint8_t beepPattern = BEEP_NONE; uint32_t beepStart = 0;

// ---------------- interrupts ----------------
volatile uint32_t hallLastUs = 0, hallPeriodUs = 0;
void hallISR() {
  uint32_t t = micros(), p = t - hallLastUs;
  if (p > 1000) { hallPeriodUs = p; hallLastUs = t; }      // ignore glitches faster than 1 kHz
}

volatile uint32_t eRise[2], eWidth[2];
volatile uint8_t  eDone = 0, eRose = 0;
ISR(PCINT2_vect) {                                         // ECHO edges on D5 and D7
  static uint8_t prev = 0;
  uint8_t now = PIND, ch = now ^ prev; prev = now;
  uint32_t t = micros();
  if (ch & _BV(PD5)) { if (now & _BV(PD5)) { eRise[0] = t; eRose |= 1; } else { eWidth[0] = t - eRise[0]; eDone |= 1; } }
  if (ch & _BV(PD7)) { if (now & _BV(PD7)) { eRise[1] = t; eRose |= 2; } else { eWidth[1] = t - eRise[1]; eDone |= 2; } }
}

// ---------------- helpers ----------------
void beep(uint8_t p) { beepPattern = p; beepStart = millis(); }
int  med3(int a, int b, int c) { return max(min(a, b), min(max(a, b), c)); }
bool after(uint32_t deadline, uint32_t now) { return (int32_t)(now - deadline) >= 0; }

void setRelay(bool on) {
  gRelay = on;
#if RELAY_ACTIVE_LOW
  digitalWrite(PIN_RELAY, on ? LOW : HIGH);
#else
  digitalWrite(PIN_RELAY, on ? HIGH : LOW);
#endif
}

float hallSpeed() {
  noInterrupts(); uint32_t p = hallPeriodUs, last = hallLastUs; interrupts();
  uint32_t since = micros() - last;
  if (p == 0 || since > HALL_TIMEOUT_US) return 0;
  if (since > p) p = since;                 // decelerating: no pulse yet means at most this fast
  return 1e6f / ((float)p * PULSES_PER_M);
}

// Throttle out: PWM -> RC filter, with a slow integral trim from the A1 loopback
// so the controller's input loading does not shift the voltage it actually sees.
void writeThrottle(float v) {
  trim = constrain(trim + 0.05f * (v - thrFbV), -0.4f, 0.4f);
  float vc = constrain(v + trim, 0.0f, VCC);
  analogWrite(PIN_THROTTLE, (int)(vc / VCC * 255.0f + 0.5f));
}

// ---------------- ultrasonics (non-blocking, both sensors fire together) ----------------
int fHist[3] = {450, 450, 450}, rHist[3] = {450, 450, 450};
uint8_t hIdx = 0, fMiss = 0, rMiss = 0, lastFired = 0;
uint32_t usLast = 0;

void usService(uint32_t now) {
  if (now - usLast < US_CYCLE_MS) return;
  usLast = now;
  noInterrupts(); uint8_t done = eDone, rose = eRose; uint32_t wf = eWidth[0], wr = eWidth[1]; eDone = 0; eRose = 0; interrupts();

  // results of the ping fired last cycle; no falling edge yet = nothing within range
  if (lastFired & _BV(PD4)) {
    fMiss = (rose & 1) ? 0 : fMiss + 1;     // an HC-SR04 always raises ECHO after a trigger
    fHist[hIdx] = (done & 1) ? constrain((int)(wf / 58), 2, 450) : 450;
  }
  if (lastFired & _BV(PD6)) {
    rMiss = (rose & 2) ? 0 : rMiss + 1;
    rHist[hIdx] = (done & 2) ? constrain((int)(wr / 58), 2, 450) : 450;
  }
  hIdx = (hIdx + 1) % 3;
  frontCm = med3(fHist[0], fHist[1], fHist[2]);   // median of 3 rejects single spikes
  rearCm  = med3(rHist[0], rHist[1], rHist[2]);
  frontFault = fMiss >= US_FAULT_CYCLES;

  // Fire both: they face opposite ways, so they do not hear each other.
  // A sensor still holding ECHO high from a long timeout is skipped this cycle.
  uint8_t mask = 0;
  if (!(PIND & _BV(PD5))) mask |= _BV(PD4);
  if (!(PIND & _BV(PD7))) mask |= _BV(PD6);
  PORTD |= mask; delayMicroseconds(10); PORTD &= ~mask;
  lastFired = mask;
}

// ---------------- speed PID ----------------
//  u = FF + Kp*e + Ki*integral(e) - Kd*dv/dt, clamped to [V_IDLE, V_MAX_AUTO], slew limited
float pidStep(float tgt, float v, float dt, bool active) {
  if (!active || tgt < 0.05f) { integ = 0; vPrev = v; uOut = V_IDLE; return uOut; }   // STOP = instant cut
  float err = tgt - v;
  float ff  = V_START + K_FF * tgt;                         // feedforward does most of the work
  float d   = -KD * (v - vPrev) / dt; vPrev = v;            // derivative on measurement
  float raw = ff + KP * err + integ + d;
  bool hi = raw >= V_MAX_AUTO, lo = raw <= V_IDLE;
  if (!(hi && err > 0) && !(lo && err < 0))                 // conditional integration = anti-windup
    integ = constrain(integ + KI * err * dt, -I_MAX, I_MAX);
  float u = constrain(ff + KP * err + integ + d, V_IDLE, V_MAX_AUTO);
  if (uOut < V_START - 0.15f && u > uOut) uOut = V_START - 0.15f;   // jump the dead band
  float up = SLEW_UP * dt, dn = SLEW_DOWN * dt;
  if (u > uOut + up) u = uOut + up; else if (u < uOut - dn) u = uOut - dn;
  uOut = u;
  return uOut;
}

// ---------------- link: parse "$C,seq,mode,tgt_cms,est_cms,brake*HH" ----------------
char lb[64]; uint8_t ll = 0;
void parseCmd(char* s, uint32_t now) {
  char* star = strchr(s, '*'); if (!star) return;
  uint8_t cs = 0; for (char* p = s + 1; p < star; p++) cs ^= (uint8_t)*p;
  if (cs != (uint8_t)strtol(star + 1, NULL, 16)) { badFrames++; return; }
  *star = 0;
  char* tok[7]; uint8_t n = 0; char* p = s + 1;            // 7th field (steer) is for the steering node
  tok[n++] = p;
  while (*p && n < 7) { if (*p == ',') { *p = 0; tok[n++] = p + 1; } p++; }
  if (n < 6 || tok[0][0] != 'C') return;
  char m = tok[2][0];
  if (m != 'M' && m != 'S' && m != 'L' && m != 'G') return;
  espCmd = m; espTarget = atoi(tok[3]) / 100.0f; espEst = atoi(tok[4]) / 100.0f; espBrake = atoi(tok[5]) != 0;
  lastRxMs = now;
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
void sendStatus() {
  uint8_t fl = 0;
  if (gEstop) fl |= NF_ESTOP;
  if (gArm) fl |= NF_ARM;
  if (gOverride) fl |= NF_OVERRIDE;
  if (gBrakePed) fl |= NF_BRAKEPED;
  if (state == N_HARDSTOP) fl |= NF_HARDSTOP;
  if (linkLostLatch) fl |= NF_LINKLOST;
  if (USE_HALL_SPEED && fault != F_HALL) fl |= NF_HALLOK;
  if (gRelay) fl |= NF_RELAY;
  char b[72];
  int n = snprintf(b, sizeof b, "N,%u,%u,%d,%d,%d,%d,%u,%u", txSeq++, (unsigned)state,
                   frontFault ? -1 : frontCm, rearCm, (int)(vMeas * 100), (int)(thrFbV * 1000),
                   (unsigned)fl, (unsigned)fault);
  uint8_t cs = 0; for (int i = 0; i < n; i++) cs ^= (uint8_t)b[i];
  link.print('$'); link.print(b); link.print('*');
  if (cs < 0x10) link.print('0');
  link.print(cs, HEX); link.print('\n');
  // [Hook: Idea #2] extra fields (battery voltage on A6/A7, motor temperature) go here.
}

// ---------------- buzzer ----------------
void buzzerService(uint32_t now) {
  uint32_t t = now - beepStart; bool on = false;
  if (beepPattern == BEEP_SHORT)       { on = t < 120; if (t > 200) beepPattern = BEEP_NONE; }
  else if (beepPattern == BEEP_TRIPLE) { on = (t % 250) < 120; if (t > 750) beepPattern = BEEP_NONE; }
  if (state == N_HARDSTOP) on = on || ((now % 300) < 150);   // fast beeping while hard-stopped
  if (state == N_FAULT && fault != F_ESTOP) on = true;         // continuous until ARM is switched off
  digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
}

// ---------------- main control step (50 Hz) ----------------
void control(uint32_t now, float dt) {
  // inputs
  gEstop    = digitalRead(PIN_ESTOP) == HIGH;
  gArm      = digitalRead(PIN_ARM) == LOW;
  gBrakePed = digitalRead(PIN_BRAKE_PED) == LOW;
  pedalV    = analogRead(PIN_PEDAL)  * VCC / 1023.0f;
  thrFbV    = analogRead(PIN_THR_FB) * VCC / 1023.0f;
  gOverride = (pedalV > V_IDLE + OVERRIDE_DV) || gBrakePed;
  bool linkOk = lastRxMs != 0 && (now - lastRxMs) < LINK_TIMEOUT_MS;
  float vh = hallSpeed();
  vMeas = USE_HALL_SPEED ? vh : (linkOk ? espEst : 0.0f);
  bool engaged = (state == N_AUTO || state == N_HARDSTOP);

  // faults and latches (all cleared by switching ARM off)
  if (gEstop) fault = F_ESTOP;
  if (!gArm) { overrideLatch = false; linkLostLatch = false; if (!gEstop && fault != F_PEDAL_CAL) fault = F_NONE; }
  if (engaged && gOverride) { overrideLatch = true; beep(BEEP_TRIPLE); }                     // driver always wins
  if (engaged && !linkOk) {
    if (AUTOPILOT) fault = F_LINK;                         // nobody is steering: stop with brakes
    else { linkLostLatch = true; eabsUntil = now + EABS_PULSE_MS; beep(BEEP_TRIPLE); }
  }
  // Steering node health (only matters while armed)
  if (AUTOPILOT && gArm) {
    if (analogRead(PIN_STEER_OK) < 600) {
      if (!steerBadSince) steerBadSince = now;
      else if (now - steerBadSince > 100) fault = F_STEER;
    } else steerBadSince = 0;
  } else steerBadSince = 0;
  if (engaged && frontFault) fault = F_US_FRONT;

  // Hall plausibility: throttle well above start for 1.5 s and no pulses -> tap is broken
  if (USE_HALL_SPEED && engaged && uOut > V_START + 0.3f && vh == 0) {
    if (!hallCheckSince) hallCheckSince = now;
    else if (now - hallCheckSince > 1500) fault = F_HALL;
  } else hallCheckSince = 0;

  // Throttle wiring check: RC output must follow the command
  if (fabs(uOut - thrFbV) > THR_FAULT_V) {
    if (!thrBadSince) thrBadSince = now;
    else if (now - thrBadSince > 300) fault = F_THROTTLE;
  } else thrBadSince = 0;

  // state
  NState prev = state;
  if (fault) state = N_FAULT;
  else if (!gArm || overrideLatch || linkLostLatch || !linkOk || espCmd == 'M') state = N_MANUAL;
  else {
    float dStop = max(HARD_STOP_CM / 100.0f, vMeas * T_LAT + vMeas * vMeas / (2.0f * A_BRAKE) + STOP_MARGIN);
    if (frontCm < dStop * 100.0f || vMeas > V_OVERSPEED) hardStopUntil = now + HARDSTOP_CLEAR_MS;
    state = after(hardStopUntil, now) ? N_AUTO : N_HARDSTOP;
  }
  if (state == N_FAULT && (prev == N_AUTO || prev == N_HARDSTOP)) eabsUntil = now + EABS_PULSE_MS;
  if (state == N_AUTO && prev == N_MANUAL) beep(BEEP_SHORT);

  // outputs
  bool relayOn = (state == N_AUTO || state == N_HARDSTOP);
  float target = 0;
  if (state == N_AUTO) {
    if (espCmd == 'G')      target = min(espTarget, V_GO_MAX);     // speed cap enforced here too
    else if (espCmd == 'L') target = min(espTarget, V_SLOW_MAX);
  }
  writeThrottle(pidStep(target, vMeas, dt, relayOn));
  setRelay(relayOn);
  bool eabs = !after(eabsUntil, now)
           || (state == N_HARDSTOP && vMeas > 0.05f)
           || (state == N_AUTO && espCmd == 'S' && espBrake && vMeas > 0.05f);
  digitalWrite(PIN_EABS, eabs ? HIGH : LOW);
  // Brake actuator: held on while hard-stopped, while STOPped in AUTO, and after a fault until ARM is off
  bool brakeApply = eabs || state == N_HARDSTOP || (state == N_AUTO && espCmd == 'S') || (state == N_FAULT && gArm);
  digitalWrite(PIN_BRAKE_REL, (AUTOPILOT && brakeApply) ? LOW : HIGH);
  digitalWrite(PIN_LED, relayOn ? HIGH : LOW);
  // [Hook: Idea #1] a different longitudinal law (e.g. jerk-limited profile) replaces pidStep().
  // [Hook: brake actuator] drive a wiper-motor brake from `eabs` and vMeas here.
}

void debugPrint(uint32_t now) {
  static uint32_t t = 0;
  if (now - t < 500) return;
  t = now;
  Serial.print(F("st=")); Serial.print(state); Serial.print(F(" fault=")); Serial.print(fault);
  Serial.print(F(" cmd=")); Serial.print(espCmd); Serial.print(F(" F=")); Serial.print(frontCm);
  Serial.print(F(" R=")); Serial.print(rearCm); Serial.print(F(" v=")); Serial.print(vMeas, 2);
  Serial.print(F(" u=")); Serial.print(uOut, 2); Serial.print(F(" fb=")); Serial.print(thrFbV, 2);
  Serial.print(F(" pedal=")); Serial.print(pedalV, 2); Serial.print(F(" bad=")); Serial.println(badFrames);
}

void setup() {
  // relay OFF before anything else (driver pedal connected)
#if RELAY_ACTIVE_LOW
  digitalWrite(PIN_RELAY, HIGH);
#else
  digitalWrite(PIN_RELAY, LOW);
#endif
  pinMode(PIN_RELAY, OUTPUT);
  pinMode(PIN_EABS, OUTPUT); digitalWrite(PIN_EABS, LOW);
  pinMode(PIN_BRAKE_REL, OUTPUT); digitalWrite(PIN_BRAKE_REL, LOW);   // brake until the first control tick
  pinMode(PIN_LED, OUTPUT); pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_F_TRIG, OUTPUT); pinMode(PIN_R_TRIG, OUTPUT);
  pinMode(PIN_F_ECHO, INPUT);  pinMode(PIN_R_ECHO, INPUT);
  pinMode(PIN_ESTOP, INPUT_PULLUP); pinMode(PIN_ARM, INPUT_PULLUP); pinMode(PIN_BRAKE_PED, INPUT_PULLUP);
  pinMode(PIN_HALL, INPUT);

  TCCR2B = (TCCR2B & 0b11111000) | 0x01;     // Timer2 prescaler 1 -> 31.37 kHz PWM on D3
  pinMode(PIN_THROTTLE, OUTPUT);

  Serial.begin(115200);                      // USB debug
  link.begin(38400);                         // ESP32 link

  // Learn pedal idle. Keep your foot OFF the pedal at power-on.
  long s = 0; for (int i = 0; i < 64; i++) { s += analogRead(PIN_PEDAL); delay(3); }
  V_IDLE = s / 64.0f * VCC / 1023.0f;
  if (V_IDLE < 0.3f || V_IDLE > V_START - 0.2f) { fault = F_PEDAL_CAL; V_IDLE = 0.85f; }
  uOut = V_IDLE;
  analogWrite(PIN_THROTTLE, (int)(V_IDLE / VCC * 255.0f + 0.5f));

  attachInterrupt(digitalPinToInterrupt(PIN_HALL), hallISR, RISING);
  PCICR  |= _BV(PCIE2);
  PCMSK2 |= _BV(PCINT21) | _BV(PCINT23);

  Serial.print(F("Nano safety layer up. Pedal idle = ")); Serial.print(V_IDLE, 2);
  Serial.println(fault == F_PEDAL_CAL ? F(" V  (PEDAL CAL FAULT)") : F(" V"));
  wdt_enable(WDTO_250MS);                    // a hang longer than 250 ms resets -> relay drops
}

uint32_t lastCtl = 0, lastTx = 0;
void loop() {
  wdt_reset();
  uint32_t now = millis();
  linkPoll(now);
  usService(now);
  if (now - lastCtl >= 20) {
    float dt = (now - lastCtl) / 1000.0f; if (dt > 0.1f) dt = 0.02f;
    lastCtl = now;
    control(now, dt);
  }
  if (now - lastTx >= 50) { lastTx = now; sendStatus(); }
  buzzerService(now);
  debugPrint(now);
}
