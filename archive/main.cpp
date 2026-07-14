#include <Arduino.h>
#include <EEPROM.h>
#include <Servo.h>
#include <AccelStepper.h>

// ---------------------------------------------------------------------------
// RoboDog - dual leg (hip servo + knee winch) firmware, one Mega for both legs
//
// Hardware, per leg:
//   - MG995 servo          -> hip joint, direct angle control
//   - 28BYJ-48 + ULN2003    -> knee joint, winds/unwinds a string via a spool
//   - External 5V supply    -> powers both servos + both ULN2003 boards (NOT
//                              the Mega 5V pin). Tie the supply GND to Mega GND.
//   - Elegoo Mega 2560      -> controller for both legs
//
// Command sources (identical command set on both):
//   - Serial  (USB, 115200)     -> for standalone bench testing from a laptop
//   - Serial1 (pins 18/19, see BLE_LINK_BAUD below) -> commands relayed from
//     whatever Bluetooth bridge is wired in. Two options, both transparent
//     UART bridges - this firmware doesn't know or care which is attached:
//       (a) ESP32 running controller_esp32/ (Classic Bluetooth SPP - pairs
//           as a normal COM port on a PC). See that project for its wiring.
//       (b) DSD TECH HM-10 BLE module wired directly to the Mega, no extra
//           microcontroller needed. BLE (not Classic SPP), so it won't show
//           up as a plain Windows COM port the way the ESP32 does - use a
//           phone BLE terminal app (e.g. "Serial Bluetooth Terminal"), or on
//           a PC something like Bluetooth LE Lab or the ble-serial project.
//
//     Only one of these is plugged into Serial1 at a time. Whichever one you
//     use, BLE_LINK_BAUD below must match its configured baud rate.
//
// Bridge link wiring (Serial1), through a bidirectional logic level shifter
// (e.g. Adafruit #757 - both the ESP32 and the HM-10 are 3.3V-only and NOT
// 5V tolerant, so this is required either way):
//   Mega TX1 (pin 18) -> [level shifter] -> bridge RX
//   Mega RX1 (pin 19) <- [level shifter] <- bridge TX
//   Mega GND           <- common GND with the bridge module
//
// HM-10 specific notes:
//   - Most HM-10 / CC41-A clone firmware defaults to 9600 baud (only newer
//     V700+ firmware defaults to 115200) - hence BLE_LINK_BAUD = 9600 below.
//     If you've reconfigured your module's baud with AT+BAUDx, update
//     BLE_LINK_BAUD to match instead of changing the module.
//   - VCC: most DSD TECH HM-10 breakout boards have an onboard regulator and
//     accept 3.3-6V, so powering from the same external 5V supply as the
//     servos/steppers is fine - double check your specific board's silkscreen
//     / datasheet before assuming this.
//
// Wiring to the leg hardware (change to match your build):
//   Leg 1 servo signal   -> pin 2
//   Leg 1 ULN2003 IN1..4 -> pins 4, 5, 6, 7
//   Leg 2 servo signal   -> pin 8
//   Leg 2 ULN2003 IN1..4 -> pins 10, 11, 12, 13
//
// Command protocol - every command is addressed to a leg:
//   1:<cmd>   -> leg 1 only
//   2:<cmd>   -> leg 2 only
//   a:<cmd>   -> both legs
//   <cmd> is the same vocabulary as before - see printHelp() below, or send
//   "?" (no leg prefix needed) to get the command table.
//
// Tunable config (knee travel, speed, accel, hip limits, demo timing) lives
// per leg in `legs[i].cfg`, each leg with its own EEPROM slot. Send "w" to
// persist a leg's current values, "r" to revert to compiled defaults
// (RAM only, until you "w" again), "p" to print them.
// ---------------------------------------------------------------------------

const uint8_t LEG_COUNT = 2;

const uint8_t HIP_SERVO_PIN[LEG_COUNT] = {2, 8};
const uint8_t KNEE_IN1[LEG_COUNT] = {4, 10};
const uint8_t KNEE_IN2[LEG_COUNT] = {5, 11};
const uint8_t KNEE_IN3[LEG_COUNT] = {6, 12};
const uint8_t KNEE_IN4[LEG_COUNT] = {7, 13};

// 28BYJ-48 has a ~64:1 gearbox; AccelStepper's HALF4WIRE driving in half-step
// mode needs ~4096 steps per output-shaft revolution. Physical property of
// the motor/driver, not something to tune, so it stays const.
const long STEPS_PER_REV = 4096;

enum KneeState { KNEE_CLOSED, KNEE_OPENING, KNEE_OPEN, KNEE_CLOSING };

struct Config {
  uint8_t magic;
  float kneeTravelRevs;         // spool revolutions to fully open the knee
  float kneeMaxSpeed;           // steps/sec
  float kneeAccel;              // steps/sec^2
  int hipMin;                   // degrees
  int hipMax;                   // degrees
  int hipHome;                  // degrees
  unsigned long demoIntervalMs; // time between demo phases
  int demoSwingDeg;             // demo alternates hipHome +/- this
};

const uint8_t CONFIG_MAGIC = 0xA7; // bump this if the Config layout changes

struct Leg {
  Servo hipServo;
  AccelStepper kneeStepper;
  Config cfg;
  KneeState kneeState;
  int hipAngle;
  bool demoMode;
  unsigned long lastDemoStepTime;
  uint8_t demoStep;

  Leg(uint8_t in1, uint8_t in3, uint8_t in2, uint8_t in4)
    : kneeStepper(AccelStepper::HALF4WIRE, in1, in3, in2, in4),
      kneeState(KNEE_CLOSED), hipAngle(90), demoMode(true),
      lastDemoStepTime(0), demoStep(0) {}
};

Leg legs[LEG_COUNT] = {
  Leg(KNEE_IN1[0], KNEE_IN3[0], KNEE_IN2[0], KNEE_IN4[0]),
  Leg(KNEE_IN1[1], KNEE_IN3[1], KNEE_IN2[1], KNEE_IN4[1]),
};

const long USB_BAUD = 115200;    // Serial (bench testing over USB)
const long BLE_LINK_BAUD = 9600; // Serial1 (bridge module) - see notes above

void applyDefaults(Config &cfg) {
  cfg.magic = CONFIG_MAGIC;
  cfg.kneeTravelRevs = 8.0;      // start: 8 revolutions of the spool
  cfg.kneeMaxSpeed = 1000.0;     // steps/sec
  cfg.kneeAccel = 500.0;         // steps/sec^2
  cfg.hipMin = 0;
  cfg.hipMax = 180;
  cfg.hipHome = 90;
  cfg.demoIntervalMs = 3000;
  cfg.demoSwingDeg = 30;
}

int eepromAddrForLeg(uint8_t i) {
  return i * (int) sizeof(Config);
}

void applyConfigToHardware(Leg &leg) {
  leg.kneeStepper.setMaxSpeed(leg.cfg.kneeMaxSpeed);
  leg.kneeStepper.setAcceleration(leg.cfg.kneeAccel);
}

void loadConfig(uint8_t i) {
  EEPROM.get(eepromAddrForLeg(i), legs[i].cfg);
  if (legs[i].cfg.magic != CONFIG_MAGIC) {
    applyDefaults(legs[i].cfg);
  }
  applyConfigToHardware(legs[i]);
}

void saveConfig(uint8_t i) {
  legs[i].cfg.magic = CONFIG_MAGIC;
  EEPROM.put(eepromAddrForLeg(i), legs[i].cfg);
}

long kneeTravelSteps(const Leg &leg) {
  return lround(leg.cfg.kneeTravelRevs * STEPS_PER_REV);
}

void openKnee(Leg &leg) {
  leg.kneeStepper.moveTo(kneeTravelSteps(leg));
  leg.kneeState = KNEE_OPENING;
}

void closeKnee(Leg &leg) {
  leg.kneeStepper.moveTo(0);
  leg.kneeState = KNEE_CLOSING;
}

void setHipAngle(Leg &leg, int angle) {
  angle = constrain(angle, leg.cfg.hipMin, leg.cfg.hipMax);
  leg.hipAngle = angle;
  leg.hipServo.write(leg.hipAngle);
}

void updateKneeState(Leg &leg) {
  if (leg.kneeStepper.distanceToGo() != 0) return;
  if (leg.kneeState == KNEE_OPENING) leg.kneeState = KNEE_OPEN;
  else if (leg.kneeState == KNEE_CLOSING) leg.kneeState = KNEE_CLOSED;
}

// Replies go out both the USB serial (bench testing) and Serial1 (so the
// ESP32 / Bluetooth bridge relays them to the phone/laptop).
void replyStr(const String &msg) {
  Serial.println(msg);
  Serial1.println(msg);
}

void printStatus(uint8_t i, Leg &leg) {
  String msg = "leg";
  msg += (i + 1);
  msg += ": hip=";
  msg += leg.hipAngle;
  msg += " knee=";
  switch (leg.kneeState) {
    case KNEE_CLOSED:  msg += "closed";  break;
    case KNEE_OPENING: msg += "opening"; break;
    case KNEE_OPEN:    msg += "open";    break;
    case KNEE_CLOSING: msg += "closing"; break;
  }
  msg += " pos=";
  msg += leg.kneeStepper.currentPosition();
  replyStr(msg);
}

void printConfig(uint8_t i, Leg &leg) {
  String msg = "leg";
  msg += (i + 1);
  msg += " cfg: t(revs)=";
  msg += leg.cfg.kneeTravelRevs;
  msg += " v(speed)=";
  msg += leg.cfg.kneeMaxSpeed;
  msg += " k(accel)=";
  msg += leg.cfg.kneeAccel;
  msg += " n(hipMin)=";
  msg += leg.cfg.hipMin;
  msg += " x(hipMax)=";
  msg += leg.cfg.hipMax;
  msg += " m(hipHome)=";
  msg += leg.cfg.hipHome;
  msg += " i(demoMs)=";
  msg += leg.cfg.demoIntervalMs;
  msg += " e(demoSwing)=";
  msg += leg.cfg.demoSwingDeg;
  replyStr(msg);
}

void printHelp() {
  replyStr(String(F("address:  1:<cmd>=leg1  2:<cmd>=leg2  a:<cmd>=both legs")));
  replyStr(String(F("move:     o=open knee  c=close knee  h<angle>=set hip  d=resume demo  s=status")));
  replyStr(String(F("tune:     t<revs>  v<speed>  k<accel>  n<hipMin>  x<hipMax>  m<hipHome>  i<demoMs>  e<demoSwingDeg>")));
  replyStr(String(F("config:   p=print config  w=save to EEPROM  r=revert to defaults (unsaved)")));
  replyStr(String(F("examples: 1:h90   2:o   a:c   1:t9.5   a:v800   2:p")));
}

void handleLegCommand(uint8_t i, const String &cmd) {
  if (cmd.length() == 0) return;
  Leg &leg = legs[i];

  leg.demoMode = false; // any real command exits this leg's demo loop

  char c = cmd.charAt(0);
  String arg = cmd.substring(1);
  arg.trim();

  if (c == 'o') {
    openKnee(leg);
    String msg = "leg"; msg += (i + 1); msg += ": knee opening";
    replyStr(msg);
  } else if (c == 'c') {
    closeKnee(leg);
    String msg = "leg"; msg += (i + 1); msg += ": knee closing";
    replyStr(msg);
  } else if (c == 'h') {
    setHipAngle(leg, arg.toInt());
    String msg = "leg"; msg += (i + 1); msg += ": hip="; msg += leg.hipAngle;
    replyStr(msg);
  } else if (c == 'd') {
    leg.demoMode = true;
    String msg = "leg"; msg += (i + 1); msg += ": demo resumed";
    replyStr(msg);
  } else if (c == 's') {
    printStatus(i, leg);
  } else if (c == 't') {
    leg.cfg.kneeTravelRevs = constrain(arg.toFloat(), 0.0f, 100.0f);
    String msg = "leg"; msg += (i + 1); msg += ": travel revs="; msg += leg.cfg.kneeTravelRevs;
    replyStr(msg);
  } else if (c == 'v') {
    leg.cfg.kneeMaxSpeed = constrain(arg.toFloat(), 1.0f, 4000.0f);
    leg.kneeStepper.setMaxSpeed(leg.cfg.kneeMaxSpeed);
    String msg = "leg"; msg += (i + 1); msg += ": max speed="; msg += leg.cfg.kneeMaxSpeed;
    replyStr(msg);
  } else if (c == 'k') {
    leg.cfg.kneeAccel = constrain(arg.toFloat(), 1.0f, 4000.0f);
    leg.kneeStepper.setAcceleration(leg.cfg.kneeAccel);
    String msg = "leg"; msg += (i + 1); msg += ": accel="; msg += leg.cfg.kneeAccel;
    replyStr(msg);
  } else if (c == 'n') {
    leg.cfg.hipMin = constrain(arg.toInt(), 0, 180);
    if (leg.cfg.hipMax < leg.cfg.hipMin) leg.cfg.hipMax = leg.cfg.hipMin;
    String msg = "leg"; msg += (i + 1); msg += ": hip min="; msg += leg.cfg.hipMin;
    replyStr(msg);
  } else if (c == 'x') {
    leg.cfg.hipMax = constrain(arg.toInt(), 0, 180);
    if (leg.cfg.hipMin > leg.cfg.hipMax) leg.cfg.hipMin = leg.cfg.hipMax;
    String msg = "leg"; msg += (i + 1); msg += ": hip max="; msg += leg.cfg.hipMax;
    replyStr(msg);
  } else if (c == 'm') {
    leg.cfg.hipHome = constrain(arg.toInt(), 0, 180);
    String msg = "leg"; msg += (i + 1); msg += ": hip home="; msg += leg.cfg.hipHome;
    replyStr(msg);
  } else if (c == 'i') {
    leg.cfg.demoIntervalMs = (unsigned long) constrain(arg.toInt(), 200, 60000);
    String msg = "leg"; msg += (i + 1); msg += ": demo interval ms="; msg += leg.cfg.demoIntervalMs;
    replyStr(msg);
  } else if (c == 'e') {
    leg.cfg.demoSwingDeg = constrain(arg.toInt(), 0, 90);
    String msg = "leg"; msg += (i + 1); msg += ": demo swing deg="; msg += leg.cfg.demoSwingDeg;
    replyStr(msg);
  } else if (c == 'p') {
    printConfig(i, leg);
  } else if (c == 'w') {
    saveConfig(i);
    String msg = "leg"; msg += (i + 1); msg += ": config saved to EEPROM";
    replyStr(msg);
  } else if (c == 'r') {
    applyDefaults(leg.cfg);
    applyConfigToHardware(leg);
    String msg = "leg"; msg += (i + 1); msg += ": config reverted to defaults (not saved - send w to persist)";
    replyStr(msg);
  } else {
    printHelp();
  }
}

void handleLine(String line) {
  line.trim();
  if (line.length() == 0) return;

  if (line == "?" || line.equalsIgnoreCase("help")) {
    printHelp();
    return;
  }

  int sep = line.indexOf(':');
  if (sep < 0) {
    replyStr(String(F("bad command, expected <leg>:<cmd> e.g. 1:o - send ? for help")));
    return;
  }

  String legId = line.substring(0, sep);
  String cmd = line.substring(sep + 1);
  legId.trim();
  cmd.trim();
  legId.toLowerCase();
  if (cmd.length() == 0) return;

  if (legId == "1") {
    handleLegCommand(0, cmd);
  } else if (legId == "2") {
    handleLegCommand(1, cmd);
  } else if (legId == "a") {
    handleLegCommand(0, cmd);
    handleLegCommand(1, cmd);
  } else {
    replyStr(String(F("unknown leg id, use 1, 2, or a")));
  }
}

void runDemo(uint8_t i) {
  Leg &leg = legs[i];
  if (!leg.demoMode) return;

  unsigned long now = millis();
  if (now - leg.lastDemoStepTime < leg.cfg.demoIntervalMs) return;
  if (leg.kneeStepper.distanceToGo() != 0) return; // wait for knee move to finish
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
    legs[i].hipServo.attach(HIP_SERVO_PIN[i]);
    setHipAngle(legs[i], legs[i].cfg.hipHome);
    legs[i].kneeStepper.setCurrentPosition(0); // assume leg starts with knee closed
  }
}

void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    handleLine(line);
  }

  if (Serial1.available()) {
    String line = Serial1.readStringUntil('\n');
    handleLine(line);
  }

  for (uint8_t i = 0; i < LEG_COUNT; i++) {
    runDemo(i);
    legs[i].kneeStepper.run();
    updateKneeState(legs[i]);
  }
}
