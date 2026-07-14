#include <Arduino.h>
#include <EEPROM.h>
#include <Servo.h>

// ---------------------------------------------------------------------------
// RoboDog - dual leg (hip + knee, both MG995 servos) firmware, one Mega
//
// Hardware, per leg:
//   - MG995 servo -> hip joint, direct angle control
//   - MG995 servo -> knee joint, direct angle control (previously a
//     28BYJ-48 + ULN2003 string winch - now the same servo type as the hip)
//   - External 5V supply -> powers all four servos (NOT the Mega 5V pin).
//     Tie the supply GND to Mega GND.
//   - Elegoo Mega 2560 -> controller for both legs
//
// Command sources (identical command set on both):
//   - Serial  (USB, 115200)     -> for standalone bench testing from a laptop
//   - Serial1 (pins 18/19, see BLE_LINK_BAUD below) -> commands relayed from
//     whatever Bluetooth bridge is wired in. This firmware doesn't know or
//     care which is attached:
//       (a) ESP32 running controller_esp32/ (Classic Bluetooth SPP - pairs
//           as a normal COM port on a PC). See that project for its wiring.
//       (b) DSD TECH HM-10 BLE module wired directly to the Mega, no extra
//           microcontroller needed. BLE (not Classic SPP) - use a phone BLE
//           terminal app (e.g. "Serial Bluetooth Terminal" on Android,
//           "BLE Terminal HM-10" on iOS), or a Web Bluetooth page in
//           Chrome/Edge on a PC. This is the current default setup.
//
//     Only one of these is plugged into Serial1 at a time. Whichever one you
//     use, BLE_LINK_BAUD below must match its configured baud rate.
//
// Bridge link wiring (Serial1):
//   Mega RX1 (pin 19) <- bridge TX          [direct wire - 3.3V reads as a
//                                             valid HIGH on the Mega's 5V RX]
//   Mega TX1 (pin 18) -> 1k resistor -> node -> bridge RX
//                                        node -> 2k resistor -> GND
//     (a plain 2-resistor divider - NOT a direct wire. The HM-10 (and the
//     ESP32) are 3.3V-only and NOT 5V tolerant; this divider drops the
//     Mega's 5V TX down to ~3.3V. No dedicated level-shifter board needed.)
//   Mega GND -> common GND with the bridge module and the divider
//
// HM-10 specific notes:
//   - Most HM-10 / CC41-A clone firmware defaults to 9600 baud (only newer
//     V700+ firmware defaults to 115200) - hence BLE_LINK_BAUD = 9600 below.
//     If you've reconfigured your module's baud with AT+BAUDx, update
//     BLE_LINK_BAUD to match instead of changing the module.
//   - VCC: most DSD TECH HM-10 breakout boards have an onboard regulator and
//     accept 3.3-6V, so powering from the same external 5V supply as the
//     servos is fine - double check your specific board before assuming this.
//
// Servo pins are runtime-configurable per leg (see "pins" commands below) and
// persisted to EEPROM, so the compiled-in DEFAULT_HIP_PIN / DEFAULT_KNEE_PIN
// below are only a starting point, not a fixed wiring requirement. Pins 0, 1
// (USB) and 18, 19 (Serial1 / bridge link) are rejected if you try to
// reassign a servo onto them.
//
// Command protocol - every command is addressed to a leg:
//   1:<cmd>   -> leg 1 only
//   2:<cmd>   -> leg 2 only
//   a:<cmd>   -> both legs
//   <cmd> is the vocabulary below - see printHelp(), or send "?" (no leg
//   prefix needed) to get the command table.
//
// Tunable config lives per leg in `legs[i].cfg`, each leg with its own
// EEPROM slot. Send "w" to persist a leg's current values, "r" to revert to
// compiled defaults (RAM only, until you "w" again), "p" to print them.
// ---------------------------------------------------------------------------

// Bump LEG_COUNT as you wire more legs (up to MAX_LEGS). The command
// addressing (1:, 2:, 3:, 4:, a:) and the GUI both scale automatically -
// just add the leg's servo pins to the DEFAULT_*_PIN tables below.
const uint8_t MAX_LEGS = 4;
const uint8_t LEG_COUNT = 2;

const uint8_t DEFAULT_HIP_PIN[MAX_LEGS]  = {3, 5, 7, 9};
const uint8_t DEFAULT_KNEE_PIN[MAX_LEGS] = {2, 12, 8, 10};

enum KneeState { KNEE_CLOSED, KNEE_OPENING, KNEE_OPEN, KNEE_CLOSING };

struct Config {
  uint8_t magic;
  uint8_t hipPin;
  uint8_t kneePin;
  int hipMin;                   // degrees
  int hipMax;                   // degrees
  int hipHome;                  // degrees
  int kneeMin;                  // degrees
  int kneeMax;                  // degrees
  int kneeOpenAngle;            // degrees - target for "open knee"
  int kneeCloseAngle;           // degrees - target for "close knee"
  float kneeSpeedDegPerSec;     // knee sweep speed
  unsigned long demoIntervalMs; // time between demo phases
  int demoSwingDeg;             // demo alternates hipHome +/- this
};

const uint8_t CONFIG_MAGIC = 0xB0; // bump this if the Config layout changes

struct Leg {
  Servo hipServo;
  Servo kneeServo;
  Config cfg;
  KneeState kneeState;
  int hipAngle;
  int kneeAngle;
  int kneeTargetAngle;
  bool demoMode;
  unsigned long lastDemoStepTime;
  unsigned long lastKneeStepTime;
  uint8_t demoStep;

  Leg()
    : kneeState(KNEE_CLOSED), hipAngle(90), kneeAngle(0), kneeTargetAngle(0),
      demoMode(true), lastDemoStepTime(0), lastKneeStepTime(0), demoStep(0) {}
};

Leg legs[LEG_COUNT];

const long USB_BAUD = 115200;    // Serial (bench testing over USB)
const long BLE_LINK_BAUD = 9600; // Serial1 (bridge module) - see notes above

bool isReservedPin(uint8_t pin) {
  return pin == 0 || pin == 1 || pin == 18 || pin == 19;
}

void applyDefaults(Config &cfg, uint8_t legIndex) {
  cfg.magic = CONFIG_MAGIC;
  cfg.hipPin = DEFAULT_HIP_PIN[legIndex];
  cfg.kneePin = DEFAULT_KNEE_PIN[legIndex];
  cfg.hipMin = 0;
  cfg.hipMax = 180;
  cfg.hipHome = 90;
  cfg.kneeMin = 0;
  cfg.kneeMax = 180;
  cfg.kneeOpenAngle = 180;
  cfg.kneeCloseAngle = 15;
  cfg.kneeSpeedDegPerSec = 90.0;
  cfg.demoIntervalMs = 3000;
  cfg.demoSwingDeg = 30;
}

int eepromAddrForLeg(uint8_t i) {
  return i * (int) sizeof(Config);
}

void loadConfig(uint8_t i) {
  EEPROM.get(eepromAddrForLeg(i), legs[i].cfg);
  if (legs[i].cfg.magic != CONFIG_MAGIC) {
    applyDefaults(legs[i].cfg, i);
  }
}

void saveConfig(uint8_t i) {
  legs[i].cfg.magic = CONFIG_MAGIC;
  EEPROM.put(eepromAddrForLeg(i), legs[i].cfg);
}

void setHipAngle(Leg &leg, int angle) {
  angle = constrain(angle, leg.cfg.hipMin, leg.cfg.hipMax);
  leg.hipAngle = angle;
  leg.hipServo.write(leg.hipAngle);
}

void openKnee(Leg &leg) {
  leg.kneeTargetAngle = constrain(leg.cfg.kneeOpenAngle, leg.cfg.kneeMin, leg.cfg.kneeMax);
  leg.kneeState = KNEE_OPENING;
  leg.lastKneeStepTime = millis(); // start the sweep clock now, so the first
                                   // step is small instead of a stale jump
}

void closeKnee(Leg &leg) {
  leg.kneeTargetAngle = constrain(leg.cfg.kneeCloseAngle, leg.cfg.kneeMin, leg.cfg.kneeMax);
  leg.kneeState = KNEE_CLOSING;
  leg.lastKneeStepTime = millis();
}

// Move the knee to an arbitrary angle (not just the open/close setpoints),
// still via the same non-blocking kneeSpeedDegPerSec sweep.
void moveKneeTo(Leg &leg, int angle) {
  leg.kneeTargetAngle = constrain(angle, leg.cfg.kneeMin, leg.cfg.kneeMax);
  if (leg.kneeTargetAngle > leg.kneeAngle) leg.kneeState = KNEE_OPENING;
  else if (leg.kneeTargetAngle < leg.kneeAngle) leg.kneeState = KNEE_CLOSING;
  leg.lastKneeStepTime = millis();
}

// Non-blocking constant-speed sweep toward kneeTargetAngle, so the knee
// servo doesn't just snap instantly - kneeSpeedDegPerSec is tunable per leg.
void updateKneeSweep(Leg &leg) {
  if (leg.kneeAngle == leg.kneeTargetAngle) {
    if (leg.kneeState == KNEE_OPENING) leg.kneeState = KNEE_OPEN;
    else if (leg.kneeState == KNEE_CLOSING) leg.kneeState = KNEE_CLOSED;
    return;
  }

  unsigned long now = millis();
  unsigned long elapsed = now - leg.lastKneeStepTime;
  float step = leg.cfg.kneeSpeedDegPerSec * (elapsed / 1000.0f);
  if (step < 1.0f) return; // wait until at least a full degree has accrued

  leg.lastKneeStepTime = now;
  int stepDeg = (int) step;
  if (stepDeg < 1) stepDeg = 1;

  if (leg.kneeAngle < leg.kneeTargetAngle) {
    leg.kneeAngle = min(leg.kneeAngle + stepDeg, leg.kneeTargetAngle);
  } else {
    leg.kneeAngle = max(leg.kneeAngle - stepDeg, leg.kneeTargetAngle);
  }
  leg.kneeServo.write(leg.kneeAngle);
}

void setHipPin(Leg &leg, uint8_t pin) {
  leg.hipServo.detach();
  leg.cfg.hipPin = pin;
  leg.hipServo.attach(leg.cfg.hipPin);
  leg.hipServo.write(leg.hipAngle);
}

void setKneePin(Leg &leg, uint8_t pin) {
  leg.kneeServo.detach();
  leg.cfg.kneePin = pin;
  leg.kneeServo.attach(leg.cfg.kneePin);
  leg.kneeServo.write(leg.kneeAngle);
}

// Replies are routed to whichever channel the current command arrived on
// (set by handleLine). This avoids echoing a reply back onto the OTHER
// channel where it could be re-parsed as input - in particular, echoing an
// error string containing ':' back onto the Serial1/BLE line created an
// infinite "bad command" / "unknown leg id" feedback loop.
Stream *replyTarget = &Serial;

void replyStr(const String &msg) {
  if (replyTarget) replyTarget->println(msg);
}

String legTag(uint8_t i) {
  String tag = "leg";
  tag += (i + 1);
  return tag;
}

void printStatus(uint8_t i, Leg &leg) {
  String msg = legTag(i);
  msg += ": hip="; msg += leg.hipAngle;
  msg += " knee=";
  switch (leg.kneeState) {
    case KNEE_CLOSED:  msg += "closed";  break;
    case KNEE_OPENING: msg += "opening"; break;
    case KNEE_OPEN:    msg += "open";    break;
    case KNEE_CLOSING: msg += "closing"; break;
  }
  msg += " kneeAngle="; msg += leg.kneeAngle;
  replyStr(msg);
}

void printConfig(uint8_t i, Leg &leg) {
  String msg = legTag(i);
  msg += " cfg: hipPin="; msg += leg.cfg.hipPin;
  msg += " kneePin="; msg += leg.cfg.kneePin;
  msg += " hipMin="; msg += leg.cfg.hipMin;
  msg += " hipMax="; msg += leg.cfg.hipMax;
  msg += " hipHome="; msg += leg.cfg.hipHome;
  msg += " kneeMin="; msg += leg.cfg.kneeMin;
  msg += " kneeMax="; msg += leg.cfg.kneeMax;
  msg += " kneeOpen="; msg += leg.cfg.kneeOpenAngle;
  msg += " kneeClose="; msg += leg.cfg.kneeCloseAngle;
  msg += " kneeSpeed="; msg += leg.cfg.kneeSpeedDegPerSec;
  msg += " demoMs="; msg += leg.cfg.demoIntervalMs;
  msg += " demoSwing="; msg += leg.cfg.demoSwingDeg;
  replyStr(msg);
}

void printHelp() {
  replyStr(String(F("address: <n>:<cmd>=leg n (1..")) + LEG_COUNT + F(")  a:<cmd>=all legs"));
  replyStr(String(F("move:    h<angle>=set hip  k<angle>=set knee  o=open knee  c=close knee  d=demo  x=stop/hold  s=status")));
  replyStr(String(F("hip:     hipmin<deg>  hipmax<deg>  hiphome<deg>  hippin<pin>")));
  replyStr(String(F("knee:    kneemin<deg>  kneemax<deg>  kneeopen<deg>  kneeclose<deg>  kneespeed<deg/s>  kneepin<pin>")));
  replyStr(String(F("demo:    demoms<ms>  demoswing<deg>")));
  replyStr(String(F("config:  p=print config  w=save to EEPROM  r=revert to defaults (unsaved)")));
  replyStr(String(F("examples: 1:h90   1:k45   2:o   a:c   1:kneespeed120   2:hippin6   a:p")));
}

void handleLegCommand(uint8_t i, const String &cmd) {
  if (cmd.length() == 0) return;
  Leg &leg = legs[i];

  // Read-only queries (status, print config) must NOT interrupt demo mode -
  // this lets a GUI poll them periodically while the demo runs so it can
  // keep the on-screen angles live. Everything else exits demo for that leg.
  if (!(cmd == "s" || cmd == "p")) leg.demoMode = false;

  if (cmd.startsWith("hipmin")) {
    leg.cfg.hipMin = constrain(cmd.substring(6).toInt(), 0, 180);
    if (leg.cfg.hipMax < leg.cfg.hipMin) leg.cfg.hipMax = leg.cfg.hipMin;
    replyStr(legTag(i) + ": hip min=" + leg.cfg.hipMin);
  } else if (cmd.startsWith("hipmax")) {
    leg.cfg.hipMax = constrain(cmd.substring(6).toInt(), 0, 180);
    if (leg.cfg.hipMin > leg.cfg.hipMax) leg.cfg.hipMin = leg.cfg.hipMax;
    replyStr(legTag(i) + ": hip max=" + leg.cfg.hipMax);
  } else if (cmd.startsWith("hiphome")) {
    leg.cfg.hipHome = constrain(cmd.substring(7).toInt(), 0, 180);
    replyStr(legTag(i) + ": hip home=" + leg.cfg.hipHome);
  } else if (cmd.startsWith("hippin")) {
    int pin = cmd.substring(6).toInt();
    if (pin < 0 || pin > 53 || isReservedPin(pin)) {
      replyStr(legTag(i) + ": invalid hip pin (0,1,18,19 reserved; must be 2-53)");
    } else {
      setHipPin(leg, (uint8_t) pin);
      replyStr(legTag(i) + ": hip pin=" + leg.cfg.hipPin);
    }
  } else if (cmd.startsWith("kneemin")) {
    leg.cfg.kneeMin = constrain(cmd.substring(7).toInt(), 0, 180);
    if (leg.cfg.kneeMax < leg.cfg.kneeMin) leg.cfg.kneeMax = leg.cfg.kneeMin;
    replyStr(legTag(i) + ": knee min=" + leg.cfg.kneeMin);
  } else if (cmd.startsWith("kneemax")) {
    leg.cfg.kneeMax = constrain(cmd.substring(7).toInt(), 0, 180);
    if (leg.cfg.kneeMin > leg.cfg.kneeMax) leg.cfg.kneeMin = leg.cfg.kneeMax;
    replyStr(legTag(i) + ": knee max=" + leg.cfg.kneeMax);
  } else if (cmd.startsWith("kneeopen")) {
    leg.cfg.kneeOpenAngle = constrain(cmd.substring(8).toInt(), 0, 180);
    replyStr(legTag(i) + ": knee open angle=" + leg.cfg.kneeOpenAngle);
  } else if (cmd.startsWith("kneeclose")) {
    leg.cfg.kneeCloseAngle = constrain(cmd.substring(9).toInt(), 0, 180);
    replyStr(legTag(i) + ": knee close angle=" + leg.cfg.kneeCloseAngle);
  } else if (cmd.startsWith("kneespeed")) {
    leg.cfg.kneeSpeedDegPerSec = constrain(cmd.substring(9).toFloat(), 1.0f, 500.0f);
    replyStr(legTag(i) + ": knee speed=" + leg.cfg.kneeSpeedDegPerSec);
  } else if (cmd.startsWith("kneepin")) {
    int pin = cmd.substring(7).toInt();
    if (pin < 0 || pin > 53 || isReservedPin(pin)) {
      replyStr(legTag(i) + ": invalid knee pin (0,1,18,19 reserved; must be 2-53)");
    } else {
      setKneePin(leg, (uint8_t) pin);
      replyStr(legTag(i) + ": knee pin=" + leg.cfg.kneePin);
    }
  } else if (cmd.startsWith("demoms")) {
    leg.cfg.demoIntervalMs = (unsigned long) constrain(cmd.substring(6).toInt(), 200, 60000);
    replyStr(legTag(i) + ": demo interval ms=" + leg.cfg.demoIntervalMs);
  } else if (cmd.startsWith("demoswing")) {
    leg.cfg.demoSwingDeg = constrain(cmd.substring(9).toInt(), 0, 90);
    replyStr(legTag(i) + ": demo swing deg=" + leg.cfg.demoSwingDeg);
  } else {
    char c = cmd.charAt(0);
    String arg = cmd.substring(1);
    arg.trim();

    if (c == 'o') {
      openKnee(leg);
      replyStr(legTag(i) + ": knee opening");
    } else if (c == 'c') {
      closeKnee(leg);
      replyStr(legTag(i) + ": knee closing");
    } else if (c == 'h') {
      setHipAngle(leg, arg.toInt());
      replyStr(legTag(i) + ": hip=" + leg.hipAngle);
    } else if (c == 'k') {
      moveKneeTo(leg, arg.toInt());
      replyStr(legTag(i) + ": knee target=" + leg.kneeTargetAngle);
    } else if (c == 'd') {
      leg.demoMode = true;
      replyStr(legTag(i) + ": demo resumed");
    } else if (c == 'x') {
      // stop/hold: exit demo (already cleared above) and freeze the knee
      // sweep wherever it currently is, so nothing keeps moving
      leg.kneeTargetAngle = leg.kneeAngle;
      leg.kneeState = (leg.kneeAngle <= leg.cfg.kneeCloseAngle) ? KNEE_CLOSED : KNEE_OPEN;
      replyStr(legTag(i) + ": stopped (holding)");
    } else if (c == 's') {
      printStatus(i, leg);
    } else if (c == 'p') {
      printConfig(i, leg);
    } else if (c == 'w') {
      saveConfig(i);
      replyStr(legTag(i) + ": config saved to EEPROM");
    } else if (c == 'r') {
      applyDefaults(leg.cfg, i);
      setHipPin(leg, leg.cfg.hipPin);
      setKneePin(leg, leg.cfg.kneePin);
      replyStr(legTag(i) + ": config reverted to defaults (not saved - send w to persist)");
    } else {
      printHelp();
    }
  }
}

// `source` is the stream the line came from; replies go back only to it.
// `verbose` controls whether malformed input produces an error reply - we
// pass false for the Serial1/BLE channel so connection banners, AT-command
// echoes, or line noise from the module are silently dropped instead of
// spamming (and looping back through) the link.
void handleLine(String line, Stream &source, bool verbose) {
  replyTarget = &source;

  line.trim();
  if (line.length() == 0) return;

  if (line == "?" || line.equalsIgnoreCase("help")) {
    printHelp();
    return;
  }

  int sep = line.indexOf(':');
  if (sep < 0) {
    if (verbose) replyStr(String(F("bad command, expected <leg>:<cmd> e.g. 1:o - send ? for help")));
    return;
  }

  String legId = line.substring(0, sep);
  String cmd = line.substring(sep + 1);
  legId.trim();
  cmd.trim();
  legId.toLowerCase();
  if (cmd.length() == 0) return;

  if (legId == "a") {
    for (uint8_t i = 0; i < LEG_COUNT; i++) handleLegCommand(i, cmd);
  } else if (legId.length() > 0 && isDigit(legId.charAt(0))) {
    int n = legId.toInt();
    if (n >= 1 && n <= LEG_COUNT) {
      handleLegCommand((uint8_t)(n - 1), cmd);
    } else if (verbose) {
      replyStr(String(F("unknown leg id, use 1..")) + LEG_COUNT + F(" or a"));
    }
  } else {
    if (verbose) replyStr(String(F("unknown leg id, use 1..")) + LEG_COUNT + F(" or a"));
  }
}

void runDemo(uint8_t i) {
  Leg &leg = legs[i];
  if (!leg.demoMode) return;

  unsigned long now = millis();
  if (now - leg.lastDemoStepTime < leg.cfg.demoIntervalMs) return;
  if (leg.kneeAngle != leg.kneeTargetAngle) return; // wait for knee move to finish
  leg.lastDemoStepTime = now;

  int low = leg.cfg.hipHome - leg.cfg.demoSwingDeg;
  int high = leg.cfg.hipHome + leg.cfg.demoSwingDeg;

  switch (leg.demoStep) {
    case 0: setHipAngle(leg, low);  openKnee(leg);  break;
    case 1: setHipAngle(leg, high); closeKnee(leg); break;
    default: leg.demoStep = 255; break; // wraps to 0 below
  }
  leg.demoStep = (leg.demoStep + 1) % 2;
}

void setup() {
  Serial.begin(USB_BAUD);       // USB - bench testing
  Serial1.begin(BLE_LINK_BAUD); // pins 18/19 - Bluetooth bridge (ESP32 or HM-10)

  Serial.println(F("RoboDog dual-leg ready. Send '?' for commands."));

  for (uint8_t i = 0; i < LEG_COUNT; i++) {
    loadConfig(i);

    legs[i].hipServo.attach(legs[i].cfg.hipPin);
    setHipAngle(legs[i], legs[i].cfg.hipHome);

    legs[i].kneeServo.attach(legs[i].cfg.kneePin);
    legs[i].kneeAngle = legs[i].cfg.kneeCloseAngle;
    legs[i].kneeTargetAngle = legs[i].kneeAngle;
    legs[i].kneeServo.write(legs[i].kneeAngle);
    legs[i].kneeState = KNEE_CLOSED;
  }
}

void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    handleLine(line, Serial, true);        // USB: a human/GUI, show errors
  }

  if (Serial1.available()) {
    String line = Serial1.readStringUntil('\n');
    handleLine(line, Serial1, false);      // BLE link: drop noise silently
  }

  for (uint8_t i = 0; i < LEG_COUNT; i++) {
    runDemo(i);
    updateKneeSweep(legs[i]);
  }
}
