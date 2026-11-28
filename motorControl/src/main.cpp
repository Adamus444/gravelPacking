// Documentation in ../doc/general.md

#include <Arduino.h>
#include "config.h"
#include "choreography.h"
#include "sequence_checks.h"   // include from this file ONLY (runs the static_asserts)
#include "stepper.h"

#define COUNT(arr) ((uint8_t)(sizeof(arr) / sizeof((arr)[0])))

// =====================================================================
// 1. MACHINE STATE
// =====================================================================
// Where the machine is, as far as the sequences are concerned.
enum Where : uint8_t { POS_ZERO, POS_BASE, POS_LOST };
static const char* const WHERE_NAME[3] = { "at 0", "at base", "lost after a stop (send C to go to 0)" };
static Where where = POS_ZERO;

// What is running right now. Only one thing at a time.
enum Task : uint8_t { TASK_IDLE, TASK_SEQUENCE, TASK_JOG, TASK_HOME, TASK_GO_ZERO };
static Task task = TASK_IDLE;

// A new command is refused while a task runs or an axis is still moving
// (e.g. ramping down after X).
static bool busy() { return task != TASK_IDLE || anyAxisActive(); }

static bool ready(char cmd) {
  if (!busy()) return true;
  Serial.print(F("IGNORED ")); Serial.print(cmd);
  Serial.print(F(": busy, send ")); Serial.print(STOP_BYTE); Serial.println(F(" to stop"));
  return false;
}

static void ignoredWrongPlace(char cmd, Where need) {
  Serial.print(F("IGNORED ")); Serial.print(cmd);
  Serial.print(F(": machine is ")); Serial.print(WHERE_NAME[where]);
  Serial.print(F(", needs to be ")); Serial.println(WHERE_NAME[need]);
}

// =====================================================================
// 2. HOMING
//    A loop of small jogs towards the switches. Jogs are not remembered
//    by the stepper, so wherever it ends becomes the new zero.
//    Used by the R command and by HOME_DE rows in the sequences.
// =====================================================================
struct HomeAxis { uint8_t axis; int8_t dir; };   // an axis that closes in on the switches, and which way

// The sets of axes that can close in on the switches.
static const HomeAxis SQUARE_DE[] = { { D, HOME_DIR_D }, { E, HOME_DIR_E } };   // R D: both close in
static const HomeAxis CLAMP_E[]   = { { E, HOME_DIR_E } };                      // HOME_DE row: D stays, E closes in

static const uint8_t HOME_PIN[2] = { HOME_E0_PIN, HOME_E1_PIN };

static const HomeAxis *homeAxes;
static uint8_t homeCount;
static uint8_t homeClosed;       // bit s: the switch on side s has closed
static float   homeTravel[2];    // mm each side has advanced so far

enum HomeStatus { HOMING_RUNNING, HOMING_DONE, HOMING_FAILED };

static bool switchClosed(uint8_t side) {
  if (digitalRead(HOME_PIN[side]) != LOW) return false;
  delay(2);                                       // debounce: must still be closed
  return digitalRead(HOME_PIN[side]) == LOW;
}

static void homeStart(const HomeAxis *axes, uint8_t count) {
  homeAxes = axes;
  homeCount = count;
  homeClosed = 0;
  homeTravel[0] = homeTravel[1] = 0;
  Serial.println(F("HOME START"));
}

// Call every loop. Each call does one step of the loop: wait for the last jog
// to finish, check the switches, then jog every side that is still open.
static HomeStatus homeStep() {
  for (uint8_t i = 0; i < homeCount; i++)
    if (axisActive(homeAxes[i].axis)) return HOMING_RUNNING;

  for (uint8_t side = 0; side < 2; side++) {
    if ((homeClosed & (1 << side)) || !switchClosed(side)) continue;
    homeClosed |= (1 << side);
    Serial.print(F("HOME side ")); Serial.print(side); Serial.print(F(": switch closed after "));
    Serial.print(homeTravel[side], 1); Serial.println(F(" mm"));
  }
  if (homeClosed == 3) return HOMING_DONE;

  uint8_t open = ~homeClosed & 3;
  for (uint8_t side = 0; side < 2; side++) {
    if ((open & (1 << side)) && homeTravel[side] >= HOME_MAX_MM) {
      Serial.print(F("HOME ERR: side ")); Serial.print(side);
      Serial.print(F(": no switch within ")); Serial.print(HOME_MAX_MM, 0);
      Serial.println(F(" mm. The axes were jogged, the zero is no longer true"));
      return HOMING_FAILED;
    }
  }

  int32_t steps;
  for (uint8_t i = 0; i < homeCount; i++)
    jogAxis(homeAxes[i].axis, open, homeAxes[i].dir * HOME_STEP_MM, steps);
  for (uint8_t side = 0; side < 2; side++)
    if (open & (1 << side)) homeTravel[side] += HOME_STEP_MM;
  return HOMING_RUNNING;
}

// ---- R command: R<letter> picks what to home. Add new pairs here. ----
struct HomeTarget { char letter; const char *name; const HomeAxis *axes; uint8_t count; };
static const HomeTarget HOME_TARGETS[] = {
  { 'D', "D and E", SQUARE_DE, COUNT(SQUARE_DE) },
  { 'B', "B and C", nullptr,   0 },                // no switches on B and C yet
};

static void homeCommand(const char *p) {
  while (*p == ' ') p++;
  char letter = (char)toupper((unsigned char)*p);

  for (const HomeTarget &t : HOME_TARGETS) {
    if (t.letter != letter) continue;
    if (t.count == 0) {
      Serial.print(F("HOME ")); Serial.print(t.name); Serial.println(F(": nothing to do yet, no switches there"));
      return;
    }
    if (where != POS_ZERO) { ignoredWrongPlace(HOME_BYTE, POS_ZERO); return; }
    Serial.print(F("HOME ")); Serial.println(t.name);
    homeStart(t.axes, t.count);
    task = TASK_HOME;
    return;
  }
  Serial.println(F("HOME ERR: expected R<D|B> and Enter: RD = D and E, RB = B and C"));
}

static void serviceHome() {
  HomeStatus s = homeStep();
  if (s == HOMING_RUNNING) return;
  task = TASK_IDLE;
  if (s == HOMING_DONE) Serial.println(F("HOME DONE - squared, zero set here"));
}

// =====================================================================
// 3. JOG
//    J<axis A-E><motor 0-2><signed mm> and Enter, e.g. JA0 5, JB1-2.5
// =====================================================================
static void jogCommand(const char *p) {
  while (*p == ' ') p++;
  char ax = (char)toupper((unsigned char)*p);
  if (ax < 'A' || ax > 'E') {
    Serial.println(F("JOG ERR: expected J<axis A-E><motor 0-2><mm>, e.g. JA0 5 or JB1-2.5"));
    return;
  }
  p++;
  while (*p == ' ') p++;
  if (*p < '0' || *p > '2') {
    Serial.println(F("JOG ERR: motor must be 0, 1 or 2 (both), e.g. JA0 5"));
    return;
  }
  uint8_t motor = (uint8_t)(*p - '0');
  uint8_t motorMask = (motor == 2) ? 3 : (uint8_t)(1 << motor);   // 0 -> bit0, 1 -> bit1, 2 -> both
  p++;
  char *end;
  float mm = (float)strtod(p, &end);
  if (end == p) {
    Serial.println(F("JOG ERR: missing distance, e.g. JA0 5 or JB1-2.5"));
    return;
  }
  if (!(fabsf(mm) <= JOG_MAX_MM)) {
    Serial.print(F("JOG ERR: |distance| must be <= ")); Serial.print(JOG_MAX_MM, 1); Serial.println(F(" mm"));
    return;
  }

  int32_t steps;
  if (!jogAxis((uint8_t)(ax - 'A'), motorMask, mm, steps)) {
    Serial.print(F("JOG ERR: axis ")); Serial.print(ax); Serial.println(F(" is busy"));
    return;
  }
  Serial.print(F("JOG ")); Serial.print(ax); Serial.print(motor); Serial.print(' ');
  Serial.print(mm, 3); Serial.print(F(" mm ("));
  Serial.print(steps); Serial.println(F(" steps) - zero reference shifted"));
  if (steps != 0) task = TASK_JOG;
}

static void serviceJog() {
  if (anyAxisActive()) return;
  task = TASK_IDLE;
  Serial.println(F("JOG DONE"));
}

// =====================================================================
// 4. GO TO ZERO (C) and INFO (I)
// =====================================================================
// Every axis goes to 0 mm and they all arrive together, at about JOG_SPEED_MM_S
// for the axis with the longest way.
static void goZero() {
  float farthest = 0;
  for (uint8_t a = 0; a < 5; a++) farthest = max(farthest, fabsf(axisPositionMm(a)));
  uint32_t ms = (uint32_t)((farthest / JOG_SPEED_MM_S + 1.0f) * 1000.0f);   // +1 s covers the ramps
  for (uint8_t a = 0; a < 5; a++) startAxisMove(a, 0, ms);
  Serial.print(F("GO ZERO: all axes to 0 mm in ")); Serial.print(ms); Serial.println(F(" ms"));
  task = TASK_GO_ZERO;
}

static void serviceGoZero() {
  if (anyAxisActive()) return;
  task = TASK_IDLE;
  where = POS_ZERO;
  Serial.println(F("DONE ZERO"));
}

static void printInfo() {
  Serial.print(F("POS"));
  for (uint8_t a = 0; a < 5; a++) {
    Serial.print(' '); Serial.print((char)('A' + a)); Serial.print('='); Serial.print(axisPositionMm(a), 2);
  }
  Serial.println(F(" mm"));
}

// =====================================================================
// 5. SEQUENCES (PRE / MAIN / POST from choreography.h)
//    The sequence clock never stops: A, B and C run exactly as the table says.
//    A HOME_DE row only concerns D and E: D/E rows that start at or after it
//    are held until homing is done (then they start at once if their time has
//    already passed). Homing itself starts once D and E have stopped.
// =====================================================================
static const char* const SEQ_NAME[3] = { "PRE", "MAIN", "POST" };
static const Where SEQ_FROM[3] = { POS_ZERO, POS_BASE, POS_BASE };
static const Where SEQ_TO[3]   = { POS_BASE, POS_BASE, POS_ZERO };

static struct {
  int      id;                    // 0 PRE, 1 MAIN, 2 POST
  uint32_t start;                 // millis() at sequence time 0
  bool     homing;                // a HOME row is running
  uint32_t homeAt;                // sequence time of that HOME row
  bool     armed[MAX_LEN];        // row already started
} seq;

static void startSequence(int id, char cmd) {
  if (where != SEQ_FROM[id]) { ignoredWrongPlace(cmd, SEQ_FROM[id]); return; }
  seq.id = id;
  seq.start = millis();
  seq.homing = false;
  for (int i = 0; i < MAX_LEN; i++) seq.armed[i] = false;
  task = TASK_SEQUENCE;
  Serial.print(F("START ")); Serial.println(SEQ_NAME[id]);
}

static bool isDE(AxisId a) { return a == D || a == E; }

static bool startRow(const Move &m) {
  uint32_t duration = m.end_ms - m.start_ms;
  if (!startAxisMove(m.axis, m.pos_mm, duration)) return false;
#ifdef REPORT_MOVES
  Serial.print((char)('A' + m.axis)); Serial.print(F(" -> ")); Serial.print(m.pos_mm, 1);
  Serial.print(F(" mm in ")); Serial.print(duration); Serial.println(F(" ms"));
#endif
  return true;
}

static void serviceSequence() {
  const Move *rows = rowsOf(seq.id);
  const int len = lenOf(seq.id);
  uint32_t t = millis() - seq.start;

  // D and E rows at or after this time wait for the HOME row: the one running
  // now, or else the earliest one not yet run.
  int home = -1;
  uint32_t barrier = 0xFFFFFFFFUL;
  if (seq.homing) {
    barrier = seq.homeAt;
  } else {
    for (int i = 0; i < len; i++)
      if (!seq.armed[i] && rows[i].is_home && rows[i].start_ms < barrier) { home = i; barrier = rows[i].start_ms; }
  }

  bool allArmed = true;
  bool deArmed = true;                             // every D/E row before the barrier has started
  for (int i = 0; i < len; i++) {
    if (seq.armed[i]) continue;
    allArmed = false;
    if (rows[i].is_home) continue;
    if (isDE(rows[i].axis) && rows[i].start_ms >= barrier) continue;
    if (t >= rows[i].start_ms && startRow(rows[i])) seq.armed[i] = true;
    else if (isDE(rows[i].axis)) deArmed = false;
  }

  if (seq.homing) {
    HomeStatus s = homeStep();
    if (s == HOMING_RUNNING) return;
    seq.homing = false;
    if (s == HOMING_FAILED) {                      // never carry on with the show after a failed home
      stopAllAxes();
      task = TASK_IDLE;
      where = POS_LOST;
      Serial.print(F("ABORT ")); Serial.println(SEQ_NAME[seq.id]);
      return;
    }
    Serial.println(F("HOME DONE"));
    return;
  }

  if (home >= 0 && t >= barrier && deArmed && !axisActive(D) && !axisActive(E)) {
    seq.armed[home] = true;
    seq.homing = true;
    seq.homeAt = barrier;
    homeStart(CLAMP_E, COUNT(CLAMP_E));
    return;
  }

  if (allArmed && !anyAxisActive()) {
    task = TASK_IDLE;
    where = SEQ_TO[seq.id];                        // PRE and MAIN leave us at base, POST at 0
    Serial.print(F("DONE ")); Serial.println(SEQ_NAME[seq.id]);
  }
}

// =====================================================================
// 6. SCRAM (X): graceful stop of whatever is running
// =====================================================================
static char lineCmd = 0;        // set while the argument line of J or R is being typed

static void scram() {
  stopAllAxes();
  lineCmd = 0;
  if (task == TASK_SEQUENCE || task == TASK_GO_ZERO) where = POS_LOST;   // got cut off half way
  Serial.println(task == TASK_IDLE ? F("SCRAM: nothing was running") : F("SCRAM: stopping"));
  if (where == POS_LOST) { Serial.print(F("Machine is ")); Serial.println(WHERE_NAME[where]); }
  task = TASK_IDLE;
}

// =====================================================================
// 7. COMMAND INPUT: serial bytes and the start button
// =====================================================================
static char     lineBuf[24];
static uint8_t  lineLen = 0;
static uint32_t lineLastRx = 0;

static void beginLine(char cmd) {
  lineCmd = cmd;
  lineLen = 0;
  lineLastRx = millis();
}

// A byte that belongs to the J or R argument line being typed.
static void lineByte(char c) {
  lineLastRx = millis();
  if (c == CANCEL_BYTE) {
    lineCmd = 0;
    Serial.println(F("CANCELLED: line scrapped, type a new command"));
  } else if (c == '\n' || c == '\r') {
    lineBuf[lineLen] = 0;
    char cmd = lineCmd;
    lineCmd = 0;
    if (cmd == JOG_BYTE) jogCommand(lineBuf);
    else                 homeCommand(lineBuf);
  } else if (lineLen < sizeof(lineBuf) - 1) {
    lineBuf[lineLen++] = c;
  }
}

// A command byte. (STOP_BYTE is handled in pollInput so it works at any time.)
static void command(char c) {
  switch (c) {
    // ---- 1. automatic ----
    case PRE_BYTE:   if (ready(c)) startSequence(0, c); break;
    case START_BYTE: if (ready(c)) startSequence(1, c); break;
    case POST_BYTE:  if (ready(c)) startSequence(2, c); break;

    // ---- 2. manual ----
    case HOME_BYTE:
    case JOG_BYTE:   if (ready(c)) beginLine(c); break;
    case ZERO_BYTE:  if (ready(c)) goZero(); break;
    case INFO_BYTE:  printInfo(); break;
    default: break;                                // newlines etc.
  }
}

// Edge-triggered: one press = one START_BYTE, after a 25 ms debounce.
static bool startButtonPressed() {
  static uint32_t lowSince = 0;
  static bool fired = false;
  if (digitalRead(START_BUTTON_PIN) == LOW) {
    if (lowSince == 0) lowSince = millis();
    else if (!fired && millis() - lowSince > 25) { fired = true; return true; }
  } else {
    lowSince = 0;
    fired = false;
  }
  return false;
}

static void pollInput() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == STOP_BYTE)  scram();
    else if (lineCmd)    lineByte(c);
    else                 command(c);
  }
  if (lineCmd) {
    if (millis() - lineLastRx > JOG_LINE_TIMEOUT_MS) {
      lineCmd = 0;
      Serial.println(F("LINE ERR: not finished in time, dropped"));
    }
  } else if (startButtonPressed()) {
    command(START_BYTE);
  }
}

// =====================================================================
// 8. SETUP / LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);
  pinMode(START_BUTTON_PIN, INPUT_PULLUP);
  pinMode(HOME_E0_PIN, INPUT_PULLUP);
  pinMode(HOME_E1_PIN, INPUT_PULLUP);
  stepperInit();
}

void loop() {
  pollInput();
  switch (task) {
    case TASK_SEQUENCE: serviceSequence(); break;
    case TASK_JOG:      serviceJog();      break;
    case TASK_HOME:     serviceHome();     break;
    case TASK_GO_ZERO:  serviceGoZero();   break;
    default: break;
  }
}
