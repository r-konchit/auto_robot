/*
 * File: TestHarness.h
 *
 * Test harness for the perimeter test build. It runs as its own service and
 * prints a log on the serial port (115200 baud) while the robot drives:
 *
 *   S,<ms>,<machine>,<state>      a state machine changed state (CT follow, SH shooter/hunt)
 *   T,<ms>,<mask>,<FL FC FR BL BC BR CR RB>
 *                                 a tape sensor changed (mask in hex, then 1 = tape per sensor)
 *   M,<ms>,<left>,<right>         the motor command changed (-100..100 after MIN_DUTY; B = brake)
 *   P,<ms>,<ct>,<sh>,<flags>,<FL FC FR BL BC BR CR RB>,<raw x8>,<left>,<right>,<mV>
 *                                 a snapshot every LOG_SNAPSHOT_MS, with the current states
 *   statelog:
 *   F,<ms>,<flags>                a follow flag changed (one letter each, '-' = off):
 *                                 V reversed, A corner sensor armed, B back blind,
 *                                 R/L FC recovery right/left, O overshoot push, P FC push,
 *                                 F rev recover field, U rev recover out, K rev corner check,
 *                                 Q bump pending, S corner-only search
 *   C,<ms>,<CR|RB>,<on|off>,<state before>,armed=<0|1>,<state after | no_turn | ->,<mask>
 *                                 the follow saw its corner sensor change. "on ... no_turn"
 *                                 is a corner hit that did NOT start a turn: the state and
 *                                 armed flag say why.
 *   K,<ms>,<CR|RB>,<peak>,<counted|MISSED>,<ms above>
 *                                 the corner sensor's raw reading rose and fell again: its
 *                                 highest reading. MISSED = never reached the tape threshold
 *                                 (1023), so the follow never knew there was tape.
 *   H,<ms>,<mask>,<who>           the corner sensor changed while the follow was paused
 *                                 (hunt, pre_shot_drive, turn180, post_shot_wait, shot_align,
 *                                 shooter): the follow did not see this change.
 *
 * Every line is comma separated, so the log can be pasted into a spreadsheet.
 *
 * Modes (set in the project's preprocessor macros, define at most one):
 *   (none)          normal run: the state machines drive the motors, everything is logged
 *   MOTOR_TEST      the state machines don't drive; the harness runs a fixed motor
 *                   sequence (forward at BASE and CREEP speed, pivot left and right) so
 *                   MS_PER_INCH_BASE, MS_PER_INCH_CREEP and MS_PER_DEG can be measured
 *   TAPE_CHECK_ONLY the robot never drives (TapeService prints its wiring check)
 *   HARNESS_QUIET   normal run with only the state lines (no T, M, P lines)
 */

#ifndef TESTHARNESS_H
#define TESTHARNESS_H

#include "ES_Configure.h"
#include "ES_Framework.h"

#define LOG_SNAPSHOT_MS 100     // P line period; 100 ms is about 800 bytes/s at 115200 baud

uint8_t InitTestHarness(uint8_t Priority);
uint8_t PostTestHarness(ES_Event ThisEvent);
ES_Event RunTestHarness(ES_Event ThisEvent);

// Called by the other modules
void Harness_LogState(const char *machine, const char *state);  // every state change
void Harness_LogTape(uint8_t mask);                             // every TAPE_CHANGED posted
void Harness_LogMotors(int8_t left, int8_t right, uint8_t brake); // every motor command
// statelog
void Harness_LogFlags(const char *flags);
void Harness_LogCorner(const char *sensor, uint8_t on, const char *before, uint8_t armed,
        const char *after, uint8_t mask);
void Harness_LogPeak(const char *sensor, unsigned int peak, uint8_t counted, unsigned long ms);
void Harness_LogHeld(const char *who, uint8_t mask);

#endif /* TESTHARNESS_H */
