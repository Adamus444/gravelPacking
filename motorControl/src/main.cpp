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
  stepperInit();
  for (int i = 0; i < MAX_LEN; i++) moveTriggered[i] = false;
}

void loop() {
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
  bool allArmed = true;
  for (int i = 0; i < len; i++) {
    if (moveTriggered[i]) continue;
    allArmed = false;
    if (elapsed >= rows[i].start_ms &&
        startAxisMove(rows[i].axis, rows[i].pos_mm, rows[i].end_ms - rows[i].start_ms)) {
      moveTriggered[i] = true;
    }
  }

  // Finished: every move armed and every axis has stopped.
  if (allArmed && !anyAxisActive()) {
    running = false;
    atBase = (curId != 2);                              // PRE and MAIN leave us at base, POST at 0
    while (Serial.available() > 0) Serial.read();       // drop commands sent mid-run
    Serial.print(F("DONE ")); Serial.println(SEQ_NAME[curId]);
  }
}
