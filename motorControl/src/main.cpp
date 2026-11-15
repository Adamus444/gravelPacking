// Documentation in ../doc/general.md

#include <Arduino.h>
#include "config.h"
#include "choreography.h"
#include "sequence_checks.h"   // include from this file ONLY (runs the static_asserts)
#include "stepper.h"

// ---------------------------------------------------------------------
// Sequencer state
// ---------------------------------------------------------------------
static bool     moveTriggered[MAX_LEN];
static bool     running = false;     // a sequence is in progress
static int      curId = 0;           // which one: 0 PRE, 1 MAIN, 2 POST
static bool     atBase = false;      // false = at 0 (power-up / after POST), true = at base
static uint32_t sequenceStart = 0;
static const char* const SEQ_NAME[3] = { "PRE", "MAIN", "POST" };

static bool     jogPending = false;  // a jog was started; announce JOG DONE when it ends

// ---------------------------------------------------------------------
// Re-zero / squaring: D stays put. E's two motors advance in small
// increments towards their switches; a motor that hits its switch stops,
// the other keeps going until its own switch closes. The jogs shift the
// E zero, so the final position is the new 0.
// ---------------------------------------------------------------------
static bool    homing = false;
static bool    homeInSeq = false;                  // this homing is a HOME row of a running sequence
static uint32_t homeRowMs = 0;                     // ... whose timeline position was this
static uint8_t homeDone = 0;                       // bit m set = E motor m reached its switch
static float   homeTravel[2];
static const uint8_t HOME_AXIS_E = 4;
static const uint8_t HOME_PIN[2] = { HOME_E0_PIN, HOME_E1_PIN };

static bool homeSwitchHit(uint8_t m) {
  if (digitalRead(HOME_PIN[m]) != LOW) return false;
  delay(2);                                        // crude debounce: must still be closed
  return digitalRead(HOME_PIN[m]) == LOW;
}

static void beginHoming() {
  homing = true;
  homeInSeq = false;
  homeDone = 0;
  homeTravel[0] = homeTravel[1] = 0;
  Serial.println(F("HOME START"));
}

static void abortHoming(uint8_t m, const __FlashStringHelper *why) {
  homing = false;
  Serial.print(F("HOME ERR: E motor ")); Serial.print(m);
  Serial.print(' '); Serial.println(why);
  if (homeInSeq) {                                 // never carry on with a show after a failed home
    homeInSeq = false;
    running = false;
    Serial.print(F("ABORT ")); Serial.print(SEQ_NAME[curId]);
    Serial.println(F(": homing failed, sequence stopped. E has jogged off its tracked position - re-zero by hand"));
  }
}

// Call every loop while homing. Acts only when E is idle, so each
// increment finishes before the switches are read again. Other axes (A-C) may
// still be moving from a running sequence; they don't matter here.
static void serviceHoming() {
  if (axisActive(HOME_AXIS_E)) return;

  for (uint8_t m = 0; m < 2; m++) {
    if (homeDone & (1 << m)) continue;
    if (homeSwitchHit(m)) {
      homeDone |= (1 << m);
      Serial.print(F("HOME E")); Serial.print(m); Serial.println(F(" switch hit"));
    }
  }

  if (homeDone == 3) {
    homing = false;
    Serial.println(F("HOME DONE - E squared, zero set"));
    if (homeInSeq) {                               // resume the timeline where the HOME row sat
      homeInSeq = false;
      sequenceStart = millis() - homeRowMs;
    } else {
      while (Serial.available() > 0) Serial.read();  // drop commands sent mid-homing
    }
    return;
  }

  uint8_t mask = (~homeDone) & 3;                  // motors still travelling
  for (uint8_t m = 0; m < 2; m++) {
    if ((mask & (1 << m)) && homeTravel[m] >= HOME_MAX_MM) {
      abortHoming(m, F("switch not found (max travel reached)"));
      return;
    }
  }
  int32_t steps;
  if (!jogAxis(HOME_AXIS_E, mask, HOME_DIR_E * HOME_STEP_MM, steps)) {
    abortHoming(0, F("axis busy"));
    return;
  }
  for (uint8_t m = 0; m < 2; m++)
    if (mask & (1 << m)) homeTravel[m] += HOME_STEP_MM;
}

// ---------------------------------------------------------------------
// Jog line: parse the text after 'J': "<axis A-E><motor 0-2><signed mm>",
// e.g. "A0 5", "b1-2.5".
// ---------------------------------------------------------------------
static void handleJogLine(const char *p) {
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

  uint8_t axis = (uint8_t)(ax - 'A');
  int32_t steps;
  if (!jogAxis(axis, motorMask, mm, steps)) {
    Serial.print(F("JOG ERR: axis ")); Serial.print(ax); Serial.println(F(" is busy"));
    return;
  }
  Serial.print(F("JOG ")); Serial.print(ax); Serial.print(motor); Serial.print(' ');
  Serial.print(mm, 3); Serial.print(F(" mm ("));
  Serial.print(steps); Serial.println(F(" steps) - zero reference shifted"));
  if (steps != 0) jogPending = true;
}

// ---------------------------------------------------------------------
// Non-blocking command input: next serial byte, or the start button
// (edge-triggered: one START_BYTE per press, after a 25 ms debounce).
// Returns 0 if nothing arrived.
// ---------------------------------------------------------------------
static char readCommand() {
  if (Serial.available() > 0) return (char)Serial.read();

  static uint32_t lowSince = 0;
  static bool fired = false;
  if (digitalRead(START_BUTTON_PIN) == LOW) {
    if (lowSince == 0) lowSince = millis();
    else if (!fired && millis() - lowSince > 25) { fired = true; return START_BYTE; }
  } else {
    lowSince = 0;
    fired = false;
  }
  return 0;
}

static void beginSequence(int id) {
  curId = id;
  for (int i = 0; i < MAX_LEN; i++) moveTriggered[i] = false;
  sequenceStart = millis();
  running = true;
  Serial.print(F("START ")); Serial.println(SEQ_NAME[id]);
}

void setup() {
  Serial.begin(115200);
  pinMode(START_BUTTON_PIN, INPUT_PULLUP);
  pinMode(HOME_E0_PIN, INPUT_PULLUP);
  pinMode(HOME_E1_PIN, INPUT_PULLUP);
  stepperInit();
  for (int i = 0; i < MAX_LEN; i++) moveTriggered[i] = false;
}

void loop() {
  if (homing) { serviceHoming(); return; }

  if (!running) {
    // --- jog line collection (after a 'J'), serial only ---
    static bool     jogCollecting = false;
    static char     jogBuf[24];
    static uint8_t  jogLen = 0;
    static uint32_t jogLastRx = 0;

    if (jogCollecting) {
      while (Serial.available() > 0) {
        char ch = (char)Serial.read();
        jogLastRx = millis();
        if (ch == '\n' || ch == '\r') {
          jogBuf[jogLen] = 0;
          jogCollecting = false;
          handleJogLine(jogBuf);
          break;
        }
        if (jogLen < sizeof(jogBuf) - 1) jogBuf[jogLen++] = ch;
      }
      if (jogCollecting && millis() - jogLastRx > JOG_LINE_TIMEOUT_MS) {
        jogCollecting = false;
        Serial.println(F("JOG ERR: line not finished in time, dropped"));
      }
      return;
    }

    if (jogPending && !anyAxisActive()) {
      jogPending = false;
      Serial.println(F("JOG DONE"));
    }

    char c = readCommand();
    if (c == 'J' || c == 'j') {
      jogCollecting = true;
      jogLen = 0;
      jogLastRx = millis();
      return;
    }
    if (c == HOME_BYTE || c == 'r') {
      if (anyAxisActive())  Serial.println(F("IGNORED R: a jog is still moving"));
      else if (atBase)      Serial.println(F("IGNORED R: at base, send Z first"));
      else                  beginHoming();
      return;
    }
    if ((c == PRE_BYTE || c == START_BYTE || c == POST_BYTE) && anyAxisActive()) {
      Serial.println(F("IGNORED: a jog is still moving"));
      return;
    }
    if (c == PRE_BYTE) {
      if (atBase) Serial.println(F("IGNORED P: already at base, send Z first"));
      else        beginSequence(0);
    } else if (c == START_BYTE) {
      if (!atBase) Serial.println(F("IGNORED S: not at base, send P first"));
      else         beginSequence(1);
    } else if (c == POST_BYTE) {
      if (!atBase) Serial.println(F("IGNORED Z: already at 0"));
      else         beginSequence(2);
    }
    return;
  }

  const Move *rows = rowsOf(curId);
  int len = lenOf(curId);
  uint32_t elapsed = millis() - sequenceStart;

  // The earliest HOME row not yet run is a barrier: rows starting at or after it
  // wait until homing is done. Homing itself waits only for D and E to stop (the
  // compile-time checks guarantee their earlier rows end by then); A-C moves
  // already under way just keep running.
  int homeIdx = -1;
  for (int i = 0; i < len; i++)
    if (!moveTriggered[i] && rows[i].is_home && (homeIdx < 0 || rows[i].start_ms < rows[homeIdx].start_ms))
      homeIdx = i;
  uint32_t holdFrom = (homeIdx >= 0) ? rows[homeIdx].start_ms : 0xFFFFFFFFUL;

  bool allArmed = true;
  bool beforeHomeArmed = true;
  for (int i = 0; i < len; i++) {
    if (moveTriggered[i]) continue;
    allArmed = false;
    if (rows[i].is_home || rows[i].start_ms >= holdFrom) continue;
    if (elapsed >= rows[i].start_ms &&
        startAxisMove(rows[i].axis, rows[i].pos_mm, rows[i].end_ms - rows[i].start_ms)) {
      moveTriggered[i] = true;
    } else {
      beforeHomeArmed = false;
    }
  }

  if (homeIdx >= 0 && elapsed >= holdFrom && beforeHomeArmed &&
      !axisActive(D) && !axisActive(E)) {
    moveTriggered[homeIdx] = true;
    homeRowMs = holdFrom;
    beginHoming();
    homeInSeq = true;                              // after beginHoming(), which clears it
    return;
  }

  // Finished: every move armed and every axis has stopped.
  if (allArmed && !anyAxisActive()) {
    running = false;
    atBase = (curId != 2);                              // PRE and MAIN leave us at base, POST at 0
    while (Serial.available() > 0) Serial.read();       // drop commands sent mid-run
    Serial.print(F("DONE ")); Serial.println(SEQ_NAME[curId]);
  }
}