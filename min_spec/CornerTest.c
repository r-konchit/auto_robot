/*
 * File: CornerTest.c
 *
 * SEARCH AND FOLLOW (2026-11-19): a copy of the GOLDEN bumper-reverse build (version AH)
 * with a "start anywhere" search in front of it. Everything from the first Kick on is the
 * golden code, unchanged.
 *
 *   Wait            3 s after reset to set the robot down
 *   Search          straight ahead (kick 80, then SEARCH_SPEED 75), NO steering. Only CR and
 *                   the FC+BC pair count.
 *   v2: FC and BC both on tape (in line with a line, at the start or while searching):
 *                   Search_FC_BC_on_follow -> kick 80 -> golden Drive follows that line, and
 *                   golden's CR corner (Pre_swing, Swing) turns onto the next line.
 *   Search_CR_on    CR sees tape: slow to 50 straight for SWING_DELAY_IN (like the golden corner)
 *   Find_swing      turn CW about the right wheel with the golden swing motors (right wheel
 *                   backward 300 ms, then braked; left forward 60) until FC and BC are BOTH on
 *                   the tape (they must have been "not both on" first, so a robot already
 *                   sitting on a line still turns onto the new one)
 *   Find_done       kick 75 -> golden perimeter following (CW, CR corners, bumper reverse)
 *   No FC+BC after FIND_SWING_MAX_MS (~180 deg): back to Search; CR must leave the tape first.
 * v4: CCW only, no 360s: Rev_realign sweeps side to side (600 ms, then 1200 ms each way)
 * instead of 1.5 s spins. (The 1.5 s CCW corner lockout was removed for working 11/19.)
 * Everything else (forward, and the CCW corner logic itself) is golden.
 * FOLLOW PATH (2026-11-20, copy of "working 11-19"). One set of rules, both directions:
 *   Corner sensor = CR going clockwise (forward), BR going counterclockwise (reversed).
 *   Following:  the corner sensor coming on ALWAYS starts the golden corner turn (CW: Pre_swing ->
 *               Swing; CCW: Rev_corner_slow -> Rev_swing). It must go off before it can fire again.
 *               (No more back-blind gate, BC corner check, BR time window or Rev_realign.)
 *   All white:  no sensor sees tape -> Search: straight (backward when reversed), no steering,
 *               until the corner sensor hits -> slow -> rotate until FC and BC are both on
 *               (CW: golden swing motors; CCW: the mirrored reverse swing) -> kick -> follow.
 *               FC and BC lined up on a line while searching -> follow it.
 *   Bumper while following (forward): golden Bump_stop -> reverse CCW for the rest of the run.
 * Bumps during the search are ignored. LED bank 3: LED2 search, LED3 find turn, LED4 follow.
 *
 * Line following around the perimeter with corner SWING turns (see CornerTest.h).
 * TopHSM hands every event here. The robot drives CLOCKWISE, so every corner is a
 * right turn.
 *
 * STRAIGHT LINE. The tape is 2" wide and the side sensors are 2" from the center, so
 * with the robot centered only FC and BC see tape:
 *
 *   row error   +2  center off, LEFT sensor on   (row is well right of the line)
 *               +1  center on,  LEFT sensor on   (row is a little right)
 *                0  center only                  (row centered)
 *               -1  center on,  RIGHT sensor on  (row is a little left)
 *               -2  center off, RIGHT sensor on  (row is well left)
 *               no sensor in the row: keep the last value
 *
 *   turn left by  KP * (front + back) / 2  +  KH * (front - back), ramped.
 *   Steering is the same strength both ways (outer wheel +turn, inner -turn/2).
 *
 * CORNER: a 90 degree swing turn about the right wheel.
 *   Sensor positions (CAD, inches from the axle, x right, y forward):
 *     FC (0, 4.4)  FL (-2, 2.4)  FR (2, 2.4)  BL (-2, -2.4)  BR (2, -2.4)  BC (0, -4.4)
 *     CR (3.7, 3.8)  front-right corner sensor, W-3 (Robot.h)
 *   The wheels are HALF_TRACK_IN to each side of the axle center.
 *
 *   When CR first sees the new line (its near edge), the axle is CR_AHEAD_IN + 1 = 4.8"
 *   short of the new line's centerline. A 90 degree swing about the right wheel moves
 *   the axle center HALF_TRACK_IN forward and HALF_TRACK_IN to the right, ending
 *   heading along the new line. So the swing starts after 4.8 - HALF_TRACK_IN more of
 *   travel (about 0.3"), and the axle lands on the new line.
 *
 *   Pre_swing  CR saw tape: drive straight SWING_DELAY_IN (about 0.3")
 *   Swing      right wheel braked, left wheel forward at SWING_SPEED. Ends when FC comes
 *              back onto tape (it swings off the tape mid-turn and back onto the new line
 *              at 90 degrees), but not before half of SWING_MS; or after SWING_MS.
 *              Then SWING_EXTRA_MS more (Swing_extra) so it lines up fully.
 *   Kick       then Drive on the new line. The back row is ignored ("back blind") until
 *              BC sees tape (or BLIND_MAX_MS goes by).
 *
 *   Wait   3 s after reset to set the robot down (once; skipped after a brownout), then Search
 *   (golden's Ready state, "wait for FC and BC", is replaced by the search)
 *
 * The serial log (115200 baud) prints S,<ms>,CT,<state> on every state change.
 *
 * v12 BUMPER REVERSE (HANDOFF_bumper_reverse_v12.md). The front bumper (Z-03 / Z-04,
 * EventCheckers.c) posts FRONT_BUMPED. The robot brakes (Bump_stop), then drives
 * BACKWARD along the same tape for the rest of the run, which goes around the field
 * COUNTERCLOCKWISE. The back row leads, BC finds the corners and every corner is a
 * left (CCW) PIVOT about the axle:
 *
 *   Rev_corner_check      BC left the tape (FR off, front row centered): corner or drift?
 *                         Corner: BR sees the new line, then BL, BC, BR are all off.
 *                         Drift: BC comes back (or BL lights): back to Drive.
 *   Rev_corner_confirmed  BR left the new line's far edge: axle 1.4" short of the new
 *                         centerline. Straight back REV_PIVOT_DELAY_IN more.
 *   Pivot_left            pivot CCW until BC lands on the new line (~77 degrees)...
 *   Pivot_extra           ...then REV_PIVOT_EXTRA_MS more. Then kick, back-blind, drive.
 *
 * The line-following code is shared: while reversing it sees a "travel frame" robot
 * whose front is the real back, with left and right swapped (TravelMask, DriveTravel).
 * With the bumper never pressed, everything runs exactly as v11.
 */

#include "ES_Configure.h"
#include "ES_Framework.h"
#include "BOARD.h"
#include "LED.h"
#include "Robot.h"
#include "TapeService.h"
#include "TestHarness.h"
#include "CornerTest.h"
#include <stdio.h>

/* ---- Straight-line tuning ---- */
#define ST_SPEED    75          // straight-driving speed (not in a corner turn)
#define ST_KP       8           // points per unit of sideways offset
#define ST_KH       8           // points per unit of angle
#define ST_MAX      16          // biggest correction, in points: outer wheel +16, inner wheel -8
#define ST_MAX_LEFT 14          // biggest LEFT correction (right wheel +14): 16 overshot, 12 too weak
#define FC_OFF_MIN  8           // the moment FC is off tape: at least this much RIGHT correction (right wheel backspins), no ramp
#define ST_RAMP     1          // the correction moves toward its target by this many points...
#define RAMP_MS     20          // ...every this many ms (16 points takes about 320 ms)
#define ST_FADE     2           // ...and fades back toward 0 this many per RAMP_MS
#define INNER_MIN   45          // the inner wheel never drops below this (below ~45 it stalls)
#define LEFT_CORR_TRIM_X10  (LEFT_TRIM * 10 + 25)  // left trim while steering left: +2.5% (107.5)
#define LEFT_RCORR_TRIM_X10 (LEFT_TRIM * 10 + 15)  // left trim while steering right: +1.5% (106.5)
#define RIGHT_CORR_TRIM_X10 (RIGHT_TRIM_X10 + 5)   // right trim while steering left: +0.5% (101.0)
#define RIGHT_RCORR_TRIM_X10 (RIGHT_TRIM_X10 - 5)  // right trim while steering right: -0.5% (100.0)
#define CORR_BACKSPIN     4    // steering right: right wheel spins BACKWARD at this power... (v7: 4; v6 5, v5 2, v3 8, was 10)
#define CORR_BACKSPIN_MS  250  // ...for this long at the start of each right correction
#define KICK_SPEED  80          // startup kick
#define CORNER_KICK_SPEED 75    // kick after a corner: a bit lighter than KICK_SPEED
#define KICK_MS     150

/* ---- Corner swing tuning [TUNE] ---- */
#define CR_AHEAD_IN     3.8     // CR in front of the axle (CAD; measure in Onshape)
// Axle center to the middle of a wheel (half the wheel spacing). MEASURE IT: center of
// the left tire to center of the right tire, divided by 2.
#define HALF_TRACK_IN   4.5
// Straight travel after CR sees tape, before the swing starts (4.8" - HALF_TRACK_IN).
// Robot ends the turn RIGHT of the new line (swung too late): lower it.
// LEFT of the new line / turns before reaching it: raise it.
#define SWING_DELAY_IN  (CR_AHEAD_IN + TAPE_W_IN / 2 - HALF_TRACK_IN)
#define SWING_SPEED     60      // left wheel power during the swing (the right wheel is braked)
// How long the swing takes for 90 degrees. The left wheel travels a quarter circle of
// radius 2 x HALF_TRACK_IN (about 14"); at SWING_SPEED that's about 1.45 s by the speed
// estimate. Turns too little: raise it. Too much: lower it.
#define SWING_MS        1450
// After the swing would end (FC back on tape, or SWING_MS), keep swinging this much
// longer (right wheel still locked) so the robot lines up fully with the new line.
#define SWING_EXTRA_MS  400
#define CW_SWING_EXTRA_MS 0     // v15: right (CW) corner only: no extra swing after FC is back on (was SWING_EXTRA_MS 400). ccw=cw: CCW uses this too now
#define REV_SWING_SPEED SWING_SPEED  // ccw=cw: CCW corner swing power = CW (60) (v11 was 70)
#define SWING_REV_MS    300     // right wheel runs BACKWARD this long at the start of the swing
#define BLIND_MAX_MS    1500    // back row ignored at most this long after a corner

/* ---- Search for the perimeter (start anywhere) [TUNE] ---- */
#define SEARCH_SPEED        ST_SPEED    // straight while searching (75); starts with KICK_SPEED for KICK_MS
// CR hit: slow to BASE_SPEED (50), straight, for this long before the turn. The golden corner
// uses the same (SWING_DELAY_IN at MS_PER_INCH_BASE, about 36 ms).
#define FIND_SLOW_MS        ((uint32_t) (SWING_DELAY_IN * MS_PER_INCH_BASE))
// After FC and BC are both on the tape, keep turning this much longer. 0 = stop turning right away.
// Robot leaves the turn pointing toward the OUTSIDE of the field (nose left of the line): raise
// it (try 150, the golden corner uses 400 after FC). Pointing into the field: keep it at 0.
#define FIND_EXTRA_MS       0
// No FC+BC by this time (about 180 degrees by the SWING_MS estimate): give up, drive straight
// again, and wait for CR to leave the tape and hit tape again.
#define FIND_SWING_MAX_MS   (2 * SWING_MS)
// Brownout restart: straight (no kick) this long so the tape readings settle, then FC and BC on
// the tape -> golden Drive (as golden did right away); otherwise -> Search.
#define BROWNOUT_CHECK_MS   100
#define LED_SEARCH          0x02    // LED bank 3, LED2: driving straight, looking for CR
#define LED_FIND            0x04    // LED3: CR hit, turning until FC and BC line up
#define LED_FOLLOW          0x08    // LED4: following the perimeter (golden code)

/* ---- Reverse after the bumper [TUNE] ---- */
// Version Z: reverse straights at the same speed as forward (CW) straights, ST_SPEED 75 (was 50).
// Used everywhere in reverse: straights, the corner turn (left motor) and the realign.
#define REV_SPEED           ST_SPEED
// Version AH: the same kicks as forward: after a corner CORNER_KICK_SPEED (75); starting to
// reverse after the bump is like the start, KICK_SPEED (80).
#define REV_KICK_SPEED      CORNER_KICK_SPEED
#define BUMP_STOP_MS        250     // brake this long after the bump before reversing
#define REV_CHECK_MAX_IN    3.0     // Rev_corner_check gives up after this (a real corner confirms after 2")
// Whole lead row off -> axle is SIDE_AHEAD_IN - TAPE_W_IN/2 = 1.4" short of the new line's
// centerline. Ends the corner past the new line (toward the outside): lower it. Short: raise it.
#define REV_PIVOT_DELAY_IN  (SIDE_AHEAD_IN - TAPE_W_IN / 2)   // (not used from version S on)
// Version S: the moment BR goes off, the RIGHT motor is reversed (spins forward) for
// REV_RIGHT_REV_MS while the left keeps driving backward, then E's normal turn continues.
// (Version E backed up 1.4" more here first.) Like SWING_REV_MS in the forward corner.
// Corner still wide: raise REV_RIGHT_REV_MS (350). Too tight / over-turns: lower it (150).
#define REV_RIGHT_REV_MS    365     // version Y (X: 360, W: 355, V: 350, U: 250)
#define REV_RIGHT_REV_SPEED 90      // version Y: +10 (X: 80, W: 70, V: 60, U: 50). Right motor power during that time
#define REV_PIVOT_SPEED     PIVOT_SPEED             // 45: MS_PER_DEG is estimated at this speed
// Version U: ignore BC landing for this long from the START of the turn (BR off). The turn now
// starts earlier, so BC lands at about 57 deg, and MS_PER_DEG is only an estimate: 40 could hide
// the landing, the robot then spun on to REV_PIVOT_MAX_MS and drove off the corner (version T).
// The first tape BC can reach while turning CCW is the new line, so a short window is safe.
#define REV_PIVOT_MIN_MS    DEG_TO_MS(25)
#define REV_PIVOT_MAX_MS    DEG_TO_MS(120)          // safety
// After BC lands, pivot this much more. Paper says 13 degrees; the robot keeps turning after
// the brake, so start at 8. Leaves angled toward the outside: raise. Toward the field: lower.
#define REV_PIVOT_EXTRA_MS  DEG_TO_MS(8)
// Version AA: SUPER tight reverse corners, like the forward CW corner (which turns the moment CR
// sees the new line). The reverse corner now starts the moment BR (back corner) goes ON, if that
// is within REV_BR_WINDOW_MS of BC leaving the tape (at a real corner both happen together, 3.4"
// before the new centerline). Then: brake REV_CORNER_BRAKE_MS (slow down), right wheel turns
// against the reversing (REV_RIGHT_REV_SPEED, REV_RIGHT_REV_MS) with the left backward at
// REV_TURN_LEFT_SPEED, then the CCW pivot. Starting this early, BC lands on the new line early
// (~35 deg), so the turn ends when BC has CROSSED the new line (~65 deg), then
// REV_EARLY_EXTRA_MS more. BR seen late: the old way (BR off, landing + REV_PIVOT_EXTRA_MS).
// Ends angled toward the outside: raise REV_EARLY_EXTRA_MS. Toward the field: lower it.
#define REV_BR_WINDOW_MS    150
#define REV_CORNER_BRAKE_MS 100     // (not used from version AD on: no brake)
// Version AD: NO brake. The same slow-down as the forward corner (BeginPreSwing): the moment the
// corner is seen, speed drops to BASE_SPEED (50), it keeps steering, for the same time the
// forward corner uses (SWING_DELAY_IN at MS_PER_INCH_BASE, about 36 ms), then the turn.
#define REV_SLOW_MS         ((uint32_t) (SWING_DELAY_IN * MS_PER_INCH_BASE))
// Version AF: during that slow-down the RIGHT motor runs 10 slower than the left (left 50,
// right 40, both backward): it slows down and starts easing into the CCW turn. No steering in
// this short phase (the back row is off the tape at the corner anyway).
// Version AG: slow-down motors: left 55 (AF: 50), right 30 (AF: 40), both backward. The right
// one is sent raw (not lifted to MIN_DUTY 40), so 30 really is 30 (it may barely turn).
#define REV_SLOW_LEFT       55      // (not used from version AH on)
#define REV_SLOW_RIGHT      30      // (not used from version AH on)
// Version AB: slower through the whole turn: left wheel (backward) at 40 (AA: 50 in the first
// part, 45 in the pivot). 40 = MIN_DUTY, the slowest it reliably turns.
#define REV_TURN_LEFT_SPEED 40
// Version AB: right wheel (against the reversing) in the pivot part of the turn (AA: 45).
// The first REV_RIGHT_REV_MS stays at REV_RIGHT_REV_SPEED (90).
#define REV_PIVOT_RIGHT     70
#define REV_EARLY_EXTRA_MS  DEG_TO_MS(20)
#define REV_LAND_MAX_MS     DEG_TO_MS(40)   // safety: BC on the new line this long -> end anyway

/* ---- Reverse steering, v3 [TUNE] ----
 * v2 (KH 14, max 24, ramp 2) over-corrected: the robot swung past the line, BC slid off the
 * tape on a STRAIGHT and the BC corner check pivoted there. v3 steers in reverse with the
 * same numbers and logic as the robot-tested CW forward follow (travel frame), plus:
 *   - FC and BC on, all 4 side sensors off -> drive straight at once (no fade past the line)
 *   - BC off the tape -> FC_OFF_MIN correction toward the line at once, either side
 * The forward numbers themselves are untouched. */
#define REV_KP          ST_KP       // 8
#define REV_KH          ST_KH       // 8
#define REV_MAX_LEFT    ST_MAX_LEFT // 14: biggest travel-left correction
#define REV_MAX         ST_MAX      // 16: biggest travel-right correction
#define REV_RAMP        ST_RAMP     // 1 point per RAMP_MS
#define REV_FADE        ST_FADE     // 2 points per RAMP_MS
// BC (the lead center) off the tape: jump to at least this correction toward the line.
#define REV_OFF_MIN     FC_OFF_MIN  // 8
// v4: reversing, it oversteered toward the outside of the field. Each correction back toward
// the field (travel-left: left wheel driving backward faster) now starts with the RIGHT wheel
// turning the other way (forward) at REV_BACKSPIN for REV_BACKSPIN_MS, and keeps doing it the
// whole time BC is off the tape on the outside. The same trick as the forward CORR_BACKSPIN.
// Still swings too far outside: raise REV_BACKSPIN (15) or REV_BACKSPIN_MS (350).
// Now snaps past the line toward the field: lower them (5 / 150).
#define REV_BACKSPIN     4          // right wheel power, forward, not lifted to MIN_DUTY (v7: 4; v6 5, v5 2, was 10)
#define REV_BACKSPIN_MS  250
// v5: reversing, FC and BC both off the tape (off the line entirely): Rev_realign steers
// back onto the tape with this correction, toward the side the line was last seen (toward
// the field, body right, if unknown), until FC or BC sees tape again. It never stops.
// If no tape after REV_REALIGN_MAX_MS, it steers the other way, and so on.
#define REV_REALIGN_TURN    16
#define REV_REALIGN_MAX_MS  1500    // (search build v4: not used, see REV_REALIGN_FIRST_MS)
// Search build v4, CCW only: no more 360s.
// Rev_realign spun (left back ~91, right forward) for 1.5 s each way: that can be a full circle.
// Now the first spin is REV_REALIGN_FIRST_MS, then each flip is REV_REALIGN_SWEEP_MS (twice as
// long: back through the start heading and the same amount the other way), so it only sweeps
// side to side within about +/- REV_REALIGN_FIRST_MS of turning and never goes all the way around.
#define REV_REALIGN_FIRST_MS    600
#define REV_REALIGN_SWEEP_MS    (2 * REV_REALIGN_FIRST_MS)
// Motor trims while reversing, tenths of a percent (1000 = 100 %). They start at the forward
// trims. Reversing straight it keeps curving the same way even when centered:
//   backs off toward the field side (body right): left wheel is faster -> raise REV_RIGHT_TRIM_X10
//   backs off toward the outside (body left): right wheel is faster    -> raise REV_LEFT_TRIM_X10
// in steps of 20 (2 %).
// Version X: the left motor is +3 % everywhere now (LEFT_TRIM 108 in Robot.h), so reverse
// just uses LEFT_TRIM too.
#define REV_LEFT_TRIM_X10   (LEFT_TRIM * 10)
#define REV_RIGHT_TRIM_X10  (RIGHT_TRIM_X10)

#define KICK_TIMER   TOP_TIMER
#define RAMP_TIMER   FOLLOW_TIMER        // free in this test
#define CORNER_TIMER FIND_PERIM_TIMER    // free in this test

typedef enum {
    CT_WAIT,        // 3 s start delay
    CT_SEARCH,      // straight, no steering, only CR counts
    CT_FIND_SLOW,   // CR hit: 50 straight for FIND_SLOW_MS
    CT_FIND_SWING,  // CW about the right wheel until FC and BC are both on the tape
    CT_FIND_EXTRA,  // FIND_EXTRA_MS more of the same turn (when FIND_EXTRA_MS > 0)
    CT_BROWNOUT_CHECK,  // brownout restart: straight BROWNOUT_CHECK_MS, then Drive or Search
    CT_KICK,
    CT_DRIVE,       // straight-line correction, watching CR
    CT_PRE_SWING,   // CR saw tape: a little further straight
    CT_SWING,       // right wheel locked, left wheel driving: 90 degrees right
    CT_SWING_EXTRA, // the same, SWING_EXTRA_MS longer
    CT_BUMP_STOP,       // braking after the bump
    CT_REV_CHECK,       // reversing: BC left the tape, corner or drift?
    CT_REV_PRE_PIVOT,   // corner confirmed: straight back REV_PIVOT_DELAY_IN more
    CT_REV_PIVOT,       // pivot left (CCW) about the axle until BC lands
    CT_REV_PIVOT_EXTRA, // REV_PIVOT_EXTRA_MS more
    CT_REV_REALIGN,     // v5: FC and BC both off the tape: steer back onto it
    CT_REV_BRAKE,       // version AA/AD: corner seen: slow down to 50 (AD: no brake) before the turn
    CT_ALIGN,           // v6: after a turn: pivot in place until FC and BC are lined up, then kick
    CT_ALIGN_BOOST,     // v9: CCW only: small boost forward before lining up
    CT_FRONT_TANK       // front_tank: FL+FC+FR all on (CW): tank turn right until FC+BC on the new line
} CornerState;

// v9, CCW only: after the CCW corner turn, a small boost (real FORWARD) before lining up
// FC and BC. Wrong way: make ALIGN_BOOST_SPEED negative (then it backs up instead).
#define ALIGN_BOOST_SPEED  50   // power (40 is the stall limit)
#define ALIGN_BOOST_MS     200

// v6: after every turn (CW swing, CCW pivot, find swing) the robot pivots in place at
// ALIGN_SPEED until FC and BC are both on the line and parallel, then kicks off. It only
// pivots when the two rows say it is angled; ALIGN_MAX_MS is the safety limit.
#define ALIGN_SPEED   45        // pivot power (45 = PIVOT_SPEED; lower stalls)
#define REV_ALIGN_SPEED ALIGN_SPEED   // ccw=cw: CCW align pivot = CW (45) (v11 was 55)
#define ALIGN_MAX_MS  1200      // give up and kick anyway after this long

static CornerState state = CT_WAIT;
// front_tank (2026-12-03): going CW, all three front sensors (FL FC FR) on -> tank turn RIGHT
// (left motor forward, right motor backward) until FC and BC are both on the new line (after
// being not both on), then the normal end of a turn (align, drive). Safety: FRONT_TANK_MAX_MS.
#define FRONT_TANK_SPEED   60      // power, each motor, opposite directions (same as the beacon turns)
#define FRONT_TANK_MAX_MS  2500    // safety: stop turning after this long anyway
static uint8_t frontTankArmed = FALSE; // FC and BC have been not both on during the tank turn
static int8_t lastFrontErr = 0;
static int8_t lastBackErr = 0;
static int16_t targetTurn = 0;      // what the sensors ask for (+ = turn left)
static int16_t turn = 0;            // what the motors get now; ramps toward targetTurn
static uint8_t backspinArmed = TRUE;   // next right correction starts with a backspin
static uint32_t backspinStart = 0;
static int16_t baseSpeed = ST_SPEED; // speed the correction steers around (KICK_SPEED during a kick)

static uint8_t backBlind = FALSE;   // just turned: ignore the back row until BC sees tape
static uint32_t blindStart = 0;
static uint32_t swingStart = 0;
static uint8_t fcRecover = FALSE;   // FC went off the tape: turning right until FC and BC are back on
static uint8_t fcOverLeft = FALSE;  // v2: right recovery overshot (BL came on): right motor pushes left until FC+BC
static uint8_t blOffSeen = FALSE;   // v2: BL has been off during this right recovery (so BL coming on = overshoot)
static int8_t fcRecoverDir = -1;    // fcdir: -1 = recover right (BL on / as before), +1 = recover LEFT (BR saw the line)
static uint8_t revRecoverOut = FALSE; // fcdir: reverse mirror: travel-right recovery (travel BL saw the line)
static uint8_t fcSeenOff = FALSE;   // during the swing: FC has been off tape at least once

// fc2left: if FC falls off a 2nd time within FC_REPEAT_MS of the 1st, push the RIGHT
// motor (left wheel stopped) for FC_PUSH_MS instead of the normal right-turn recovery.
#define FC_REPEAT_MS  1300    // rbw4_win13: was 1150 (win115), 1000 (win10), 1300 (win13), 1500 before
#define FC_PUSH_COUNT 3     // fc3left: the push comes on the 3rd FC-off within FC_REPEAT_MS (was 2)
#define FC_PUSH_MS    200     // push02: was 300
static uint8_t fcOffSeen = 0;       // fc3left: normal FC recoveries since fcOffTime (count)
static uint32_t fcOffTime = 0;
static uint8_t fcPushLeft = FALSE;  // the right-motor push is running
static uint32_t fcPushStart = 0;

static uint8_t reversed = FALSE;     // FALSE: forward, clockwise, CR corners. TRUE: backward, CCW, BC corners
static uint8_t bumpPending = FALSE;  // bumped mid-swing: reverse when the swing ends
static uint8_t cornerCheck = FALSE;  // in Rev_corner_check: UpdateTarget must not start fcRecover
static uint8_t leadSideSeen = FALSE; // Rev_corner_check: lead field-side sensor (real BR) has seen the new line
static uint32_t revCheckStart = 0;   // version AA: when Rev_corner_check started (BC left the tape)
static uint8_t revEarly = FALSE;     // version AA: this corner started at BR on (early)
static uint8_t bcLanded = FALSE;     // version AA: early corner: BC is on the new line, wait for it to cross
static uint8_t revCheckArmed = TRUE; // v3: after a cancelled check, BC must be back on tape before the next one
static uint8_t revBackspinArmed = TRUE; // v4: next reverse correction toward the field starts with a backspin
static uint32_t revBackspinStart = 0;
static uint8_t revRecoverField = FALSE; // v4: BC off the tape on the outside: backspin until it is back
static int8_t realignDir = 1;          // v5: Rev_realign steering: +1 travel-left (field), -1 travel-right


static uint8_t findArmed = FALSE;   // Find_swing: FC and BC have been "not both on" at least once
// bumpers: direction to take after Bump_stop. Front bumper -> TRUE (CCW, backward),
// back bumper -> FALSE (CW, forward). It can switch back and forth any number of times.
static uint8_t bumpToReversed = TRUE;
static uint8_t searchBump = FALSE;  // v10: the bump came while searching: after Bump_stop, search CCW

// LED bank 3 shows the phase, except after a brownout (all four stay lit then)
static void ShowPhase(uint8_t leds)
{
    if (!Robot_WasBrownout) {
        LED_SetBank(LED_BANK3, leds);
    }
}

static uint8_t crArmed = TRUE;      // the corner sensor (CR fwd / BR rev) has been off: its next "on" counts
static uint8_t crOnlySearch = FALSE;

/* statelog: every state change, every follow flag change and every corner sensor change */
static const char *stateName = "Wait"; // name of the current state, for the corner log
static uint8_t lastCornerSeen = FALSE; // corner sensor (travel mask) on the last tape event

static void SetState(CornerState s, const char *name)
{
    state = s;
    stateName = name;
    Harness_LogState("CT", name);
}

// One letter per flag ('-' = off), logged as an F line whenever any of them changes
static void LogFlags(void)
{
    static char last[16] = "";
    char f[16];
    uint8_t i;

    f[0] = reversed ? 'V' : '-';
    f[1] = crArmed ? 'A' : '-';
    f[2] = backBlind ? 'B' : '-';
    f[3] = fcRecover ? ((fcRecoverDir > 0) ? 'L' : 'R') : '-';
    f[4] = fcOverLeft ? 'O' : '-';
    f[5] = fcPushLeft ? 'P' : '-';
    f[6] = revRecoverField ? 'F' : '-';
    f[7] = revRecoverOut ? 'U' : '-';
    f[8] = cornerCheck ? 'K' : '-';
    f[9] = bumpPending ? 'Q' : '-';
    f[10] = crOnlySearch ? 'S' : '-';
    f[11] = 0;
    for (i = 0; i < 12; i++) {
        if (f[i] != last[i]) {
            break;
        }
    }
    if (i == 12) {
        return;                         // nothing changed
    }
    for (i = 0; i < 12; i++) {
        last[i] = f[i];
    }
    Harness_LogFlags(f);
}

/* ================================ travel frame ================================ */

// The robot as the line-following code sees it. Reversing, the back row leads and
// left/right swap:
//   travel FL = real BR   travel FC = real BC   travel FR = real BL
//   travel BL = real FR   travel BC = real FC   travel BR = real FL   (CR trails: dropped)
// Forward: the mask unchanged.
static uint8_t TravelMask(uint8_t m)
{
    uint8_t t = 0;

    if (!reversed) {
        return m & ~(1 << RB_BIT);  // rbw4: forward (CW) ignores RB (W4) completely
    }
    if (ON(m, BR_BIT)) t |= (1 << FL_BIT);
    if (ON(m, BC_BIT)) t |= (1 << FC_BIT);
    if (ON(m, BL_BIT)) t |= (1 << FR_BIT);
    if (ON(m, FR_BIT)) t |= (1 << BL_BIT);
    if (ON(m, FC_BIT)) t |= (1 << BC_BIT);
    if (ON(m, FL_BIT)) t |= (1 << BR_BIT);
    if (ON(m, RB_BIT)) t |= (1 << CR_BIT);   // tape1023 v2: right bottom (W4) = CCW corner sensor
    return t;
}

// Wheel commands in the travel frame. Reversing, the travel-left wheel is the
// body-right wheel and "forward" is backward.
// Version X: motor command for the reverse corner turn, with the reverse trims
// (REV_*_TRIM_X10), then back to the normal trims.
static void RevTurnMotors(int16_t left, int16_t right)
{
    Robot_LeftTrimX10 = REV_LEFT_TRIM_X10;
    Robot_RightTrimX10 = REV_RIGHT_TRIM_X10;
    Robot_SetMotors((int8_t) left, (int8_t) right);
    Robot_LeftTrimX10 = LEFT_TRIM * 10;
    Robot_RightTrimX10 = RIGHT_TRIM_X10;
}

// Follow path: the corner sensor in the travel mask. Forward: CR. Reversed: real BR (travel FL).
static uint8_t CornerOn(uint8_t m)
{
    return ON(m, CR_BIT);   // tape1023 v2: forward = CR (W3), reversed = RB (W4, via TravelMask); was real BR (V8)
}

// Follow path: the corner sensor just came on (it was off since the last trigger)
static uint8_t CornerTrigger(uint8_t m)
{
    if (!CornerOn(m)) {
        crArmed = TRUE;
        return FALSE;
    }
    if (crArmed) {
        crArmed = FALSE;
        return TRUE;
    }
    return FALSE;
}

static void DriveTravel(int16_t left, int16_t right)
{
    if (reversed) {
        Robot_SetMotors((int8_t) -right, (int8_t) -left);
    } else {
        Robot_SetMotors((int8_t) left, (int8_t) right);
    }
}

// Reversing on the line (travel mask): the lead center (real BC) just left the tape with
// nothing on the outer side and the trailing row centered. Maybe a corner.
static uint8_t RevCornerStart(uint8_t m)
{
    return !ON(m, FC_BIT) && !ON(m, FR_BIT)
            && ON(m, BC_BIT) && !ON(m, BL_BIT) && !ON(m, BR_BIT);
}

/* ============================ straight-line logic ============================ */

// Where one row is relative to the line (table at the top)
static int8_t RowError(uint8_t left, uint8_t center, uint8_t right, int8_t last)
{
    if (left && !right) {
        return center ? 1 : 2;
    }
    if (right && !left) {
        return center ? -1 : -2;
    }
    if (center) {
        return 0;               // center only, or a crossing line under the row
    }
    return last;
}

// v3: only FC and BC see tape, the 4 side sensors are off: centered on the line and
// parallel to it (travel frame).
static uint8_t StraightOnLine(uint8_t m)
{
    return ON(m, FC_BIT) && ON(m, BC_BIT)
            && !ON(m, FL_BIT) && !ON(m, FR_BIT) && !ON(m, BL_BIT) && !ON(m, BR_BIT);
}

// v3: the trailing row (travel BL/BC/BR = real FR/FC/FL) is centered on the line we're on.
// At a real reverse corner it stays centered until the pivot. If it isn't, the robot is
// angled (swinging across the line), so BC leaving the tape is drift, not a corner.
static uint8_t TrailingCentered(uint8_t m)
{
    return ON(m, BC_BIT) && !ON(m, BL_BIT) && !ON(m, BR_BIT);
}

// Reversing (m = travel mask, f/b = travel-frame row errors from UpdateTarget).
// Same formula as forward with REV_* gains. When the lead center (real BC) is off the
// tape, correct at least REV_OFF_MIN toward the side the line was last seen, at once.
static void UpdateTargetRev(uint8_t m, int8_t f)
{
    int8_t b = lastBackErr;
    int16_t t = (REV_KP * (f + b)) / 2 + REV_KH * (f - b);

    if (StraightOnLine(m)) {
        // v3: only FC and BC see tape: centered and parallel. Straight NOW, instead of
        // fading the last correction out (that fade swung the robot past the line).
        targetTurn = 0;
        turn = 0;
        fcRecover = FALSE;
        fcOverLeft = FALSE;              // v2
        revRecoverField = FALSE;
        revRecoverOut = FALSE;           // fcdir
        return;
    }
    // v8: the EXACT forward correction, mirrored (forward turns right toward the field,
    // reversed turns travel-left toward the field). Removed: the travel-right jump and the
    // trailing-center jump (forward has neither).
    if (t > REV_MAX_LEFT) {
        t = REV_MAX_LEFT;
    } else if (t < -REV_MAX) {
        t = -REV_MAX;
    }
    fcRecover = FALSE;                  // the forward flag is not used in reverse
    fcOverLeft = FALSE;              // v2
    if (!cornerCheck && !ON(m, FC_BIT) && ON(m, BL_BIT) && !ON(m, BR_BIT)
            && !revRecoverField && !revRecoverOut && !fcPushLeft) {
        // fcdir: mirror of forward: lead center off and travel BL sees the line: recover
        // travel-RIGHT until FC and BC are back on (does not count toward the fc3 push).
        revRecoverOut = TRUE;
    }
    if (!cornerCheck && !ON(m, FC_BIT) && ((f >= 0) || (ON(m, BR_BIT) && !ON(m, BL_BIT)))
            && !revRecoverField && !revRecoverOut && !fcPushLeft) {
        // fcdir: or travel BR sees the line: always recover travel-left
        // lead center (real BC) just left the tape. ccwmirror: exactly the forward fc3 logic,
        // mirrored: 1st and 2nd time turn toward the field until FC and BC are both back on
        // (= fcRecover); 3rd time within FC_REPEAT_MS of the 1st: push the other way for
        // FC_PUSH_MS (ApplyTurn)
        uint32_t now = ES_Timer_GetTime();

        if (fcOffSeen && ((now - fcOffTime) >= FC_REPEAT_MS)) {
            fcOffSeen = 0;              // 1.5 s window over: this one counts as the 1st again
        }
        if (fcOffSeen >= FC_PUSH_COUNT - 1) {
            fcPushLeft = TRUE;          // 3rd time within 1.5 s: mirrored push
            fcPushStart = now;
            fcOffSeen = 0;
        } else {
            revRecoverField = TRUE;
            if (fcOffSeen == 0) {
                fcOffTime = now;        // the 1.5 s window starts at the 1st one
            }
            fcOffSeen++;
        }
    }
    if (revRecoverField && ON(m, FC_BIT) && ON(m, BC_BIT)) {
        revRecoverField = FALSE;        // FC and BC back on the tape: done
        revRecoverOut = FALSE;           // fcdir
        turn = 0;                       // stop the recovery turn now (= forward v6)
    }
    if (revRecoverOut && ON(m, FC_BIT) && ON(m, BC_BIT)) {
        revRecoverOut = FALSE;          // fcdir: travel-right recovery done
        turn = 0;
    }
    if (revRecoverOut) {
        if (t > -REV_OFF_MIN) {
            t = -REV_OFF_MIN;           // fcdir: hold a travel-right correction, no ramp
        }
        if (turn > t) {
            turn = t;
        }
    }
    if (revRecoverField) {
        if (t < REV_OFF_MIN) {
            t = REV_OFF_MIN;            // hold a travel-left correction (right wheel backspins)
        }
        if (turn < t) {
            turn = t;                   // skip the ramp: right now
        }
    }
    targetTurn = t;
}

// New sensor reading: work out the target correction (the ramp applies it)
static void UpdateTarget(uint8_t m)
{
    int8_t f = RowError(ON(m, FL_BIT), ON(m, FC_BIT), ON(m, FR_BIT), lastFrontErr);
    int8_t b;
    int16_t t;

    b = RowError(ON(m, BL_BIT), ON(m, BC_BIT), ON(m, BR_BIT), lastBackErr);  // BC always used
    lastFrontErr = f;
    lastBackErr = b;
    if (reversed) {
        UpdateTargetRev(m, f);          // reversing: own gains and a two-way BC recovery
        return;
    }
    if (StraightOnLine(m)) {
        // v6: only FC and BC see tape: fully lined up. Straight NOW (no fade past the line),
        // the same as reverse already does.
        targetTurn = 0;
        turn = 0;
        fcRecover = FALSE;
        fcOverLeft = FALSE;              // v2
        return;
    }
    t = (ST_KP * (f + b)) / 2 + ST_KH * (f - b);
    if (t > ST_MAX_LEFT) {
        t = ST_MAX_LEFT;             // left corrections capped lower: they overshoot
    } else if (t < -ST_MAX) {
        t = -ST_MAX;
    }
    if (!cornerCheck && !ON(m, FC_BIT) && ON(m, BR_BIT) && !ON(m, BL_BIT)
            && !fcRecover && !fcPushLeft && !fcOverLeft) {
        // fcdir: FC just left the tape and BACK RIGHT sees the line: recover LEFT until
        // FC and BC are back on (does not count toward the fc3 push).
        fcRecover = TRUE;
        fcRecoverDir = 1;
    }
    if (!cornerCheck && !ON(m, FC_BIT) && ((f <= 0) || (ON(m, BL_BIT) && !ON(m, BR_BIT)))
            && !fcRecover && !fcPushLeft && !fcOverLeft) {
        // FC just left the tape (fcdir: or BACK LEFT sees the line: always recover RIGHT) (not during a reverse corner check: it would turn away from the new line)
        uint32_t now = ES_Timer_GetTime();

        fcRecoverDir = -1;               // fcdir: right recovery (BL on, or no back side sensor: as before)
        blOffSeen = !ON(m, BL_BIT);      // v2: BL must be off first, then coming on = overshoot
        if (fcOffSeen && ((now - fcOffTime) >= FC_REPEAT_MS)) {
            fcOffSeen = 0;               // 1.5 s window over: this one counts as the 1st again
        }
        if (fcOffSeen >= FC_PUSH_COUNT - 1) {
            fcPushLeft = TRUE;           // fc3left: 3rd time within 1.5 s: push the RIGHT motor
            fcPushStart = now;           // for FC_PUSH_MS instead (turns left, back onto the line)
            fcOffSeen = 0;
        } else {
            fcRecover = TRUE;            // turn right until FC and BC are both back on
            if (fcOffSeen == 0) {
                fcOffTime = now;         // the 1.5 s window starts at the 1st one
            }
            fcOffSeen++;
        }
    }
    if (fcRecover && ON(m, FC_BIT) && ON(m, BC_BIT)) {
        fcRecover = FALSE;               // FC and BC are back on the tape: done
        fcOverLeft = FALSE;              // v2
        turn = 0;                        // v6: stop the recovery turn now (it used to fade out
                                         // from -16 and keep turning right past the line)
    }
    if (fcRecover && (fcRecoverDir < 0)) {
        // v2: right recovery overshot: BL came on (BR off). Push the RIGHT motor (left wheel
        // stopped) to come back left, until FC and BC are both back on.
        if (!ON(m, BL_BIT)) {
            blOffSeen = TRUE;
        } else if (blOffSeen && !ON(m, BR_BIT)) {
            fcRecover = FALSE;
            fcOverLeft = TRUE;
            turn = 0;
            Harness_LogState("CT", "FC_overshoot_push_left");
        }
    }
    if (fcOverLeft && ON(m, FC_BIT) && ON(m, BC_BIT)) {
        fcOverLeft = FALSE;              // v2: back on the line: normal following
        turn = 0;
        targetTurn = 0;
        return;
    }
    if (fcOverLeft) {
        targetTurn = 0;
        return;                          // v2: ApplyTurn drives the push
    }
    if (fcRecover && (fcRecoverDir > 0)) {
        // fcdir: LEFT recovery: hold at least FC_OFF_MIN left (right wheel faster), no ramp
        if (t < FC_OFF_MIN) {
            t = FC_OFF_MIN;
        }
        if (turn < t) {
            turn = t;
        }
    } else if (fcRecover) {
        if (t > -FC_OFF_MIN) {
            t = -FC_OFF_MIN;             // hold a right correction (right wheel backspins)
        }
        if (turn > t) {
            turn = t;                    // skip the ramp: right now
        }
    }
    targetTurn = t;
}

// Steer the same way for both directions: the outer wheel speeds up by the full
// correction and the inner wheel slows by half of it, never below INNER_MIN.
// turn +16 (left): left 45 (50-8, held at 45), right 66.  turn -16: left 66, right 45.
static void ApplyTurn(void)
{
    int16_t mag;
    int16_t outer;
    int16_t inner;

    if (fcPushLeft) {
        if ((ES_Timer_GetTime() - fcPushStart) < FC_PUSH_MS) {
            if (reversed) {
                // ccwmirror: the forward push mirrored: travel-left wheel (body right) drives
                // backward, travel-right wheel (body left) stopped -> turns away from the field
                Robot_LeftTrimX10 = REV_LEFT_TRIM_X10;
                Robot_RightTrimX10 = REV_RIGHT_TRIM_X10;
                DriveTravel(baseSpeed + FC_OFF_MIN, 0);
                Robot_LeftTrimX10 = LEFT_TRIM * 10;
                Robot_RightTrimX10 = RIGHT_TRIM_X10;
                return;
            }
            // fc2left: mirror of the FC recovery: right wheel drives, left wheel stopped
            Robot_SetMotors(0, (int8_t) (baseSpeed + FC_OFF_MIN));
            return;
        }
        fcPushLeft = FALSE;              // 0.2 s done: back to normal following
        turn = 0;
    }
    if (fcOverLeft && !reversed) {
        // v2: overshoot fix: right wheel drives, left wheel stopped (turns left onto the line)
        Robot_SetMotors(0, (int8_t) (baseSpeed + FC_OFF_MIN));
        return;
    }
    mag = (turn >= 0) ? turn : -turn;
    outer = baseSpeed + mag;
    inner = baseSpeed - mag / 2;

    if (inner < INNER_MIN) {
        inner = INNER_MIN;
    }
    if (reversed) {
        // Reversing, with the reverse motor trims (REV_*_TRIM_X10). [TUNE]
        Robot_LeftTrimX10 = REV_LEFT_TRIM_X10;
        Robot_RightTrimX10 = REV_RIGHT_TRIM_X10;
        if (turn > 0) {
            // travel-left, toward the field: left wheel backward fast (outer)...
            if (revBackspinArmed) {
                revBackspinArmed = FALSE;   // a correction toward the field just started
                revBackspinStart = ES_Timer_GetTime();
            }
            if (revRecoverField || ((ES_Timer_GetTime() - revBackspinStart) < REV_BACKSPIN_MS)) {
                // ...v4: right wheel turning the other way (forward), slowly
                Robot_SetMotorsRightRaw((int8_t) -outer, REV_BACKSPIN);
            } else {
                DriveTravel(inner, outer);
            }
        } else {
            revBackspinArmed = TRUE;        // not correcting toward the field: arm the next backspin
            if (turn == 0) {
                DriveTravel(inner, outer);  // straight
            } else {
                DriveTravel(outer, inner);  // travel-right
            }
        }
        Robot_LeftTrimX10 = LEFT_TRIM * 10; // back to normal for everything else
        Robot_RightTrimX10 = RIGHT_TRIM_X10;
        return;
    }
    if (turn >= 0) {
        backspinArmed = TRUE;               // not steering right: arm the next backspin
    }
    if (turn > 0) {
        Robot_LeftTrimX10 = LEFT_CORR_TRIM_X10;             // left wheel +2.5% while steering left
        Robot_RightTrimX10 = RIGHT_CORR_TRIM_X10;           // right wheel +0.5% while steering left
        Robot_SetMotors((int8_t) inner, (int8_t) outer);    // turn left: right wheel faster
        Robot_LeftTrimX10 = LEFT_TRIM * 10;                 // back to normal for everything else
        Robot_RightTrimX10 = RIGHT_TRIM_X10;
    } else if (turn == 0) {
        Robot_SetMotors((int8_t) inner, (int8_t) outer);
    } else {
        Robot_LeftTrimX10 = LEFT_RCORR_TRIM_X10;            // left wheel +1.5% while steering right
        Robot_RightTrimX10 = RIGHT_RCORR_TRIM_X10;          // right wheel -0.5% while steering right
        if (backspinArmed) {
            backspinArmed = FALSE;          // a right correction just started: backspin now
            backspinStart = ES_Timer_GetTime();
        }
        if (fcRecover || ((ES_Timer_GetTime() - backspinStart) < CORR_BACKSPIN_MS)) {
            Robot_SetMotorsRightRaw((int8_t) outer, -CORR_BACKSPIN);  // right wheel backward, 4
        } else {
            Robot_SetMotors((int8_t) outer, (int8_t) inner);    // turn right: left wheel faster
        }
        Robot_LeftTrimX10 = LEFT_TRIM * 10;
        Robot_RightTrimX10 = RIGHT_TRIM_X10;
    }
}

// Every RAMP_MS: move the correction one step toward the target. Building up is
// gentle (ST_RAMP); easing off toward straight is quicker (ST_FADE).
static void RampStep(void)
{
    int16_t step;
    int16_t ramp = reversed ? REV_RAMP : ST_RAMP;   // reversing: faster (v2)
    int16_t fade = reversed ? REV_FADE : ST_FADE;

    if (turn < targetTurn) {
        step = (turn < 0) ? fade : ramp;
        turn += step;
        if (turn > targetTurn) {
            turn = targetTurn;
        }
    } else if (turn > targetTurn) {
        step = (turn > 0) ? fade : ramp;
        turn -= step;
        if (turn < targetTurn) {
            turn = targetTurn;
        }
    }
    ApplyTurn();
}

static void Kick(int16_t speed)
{
    lastFrontErr = 0;
    lastBackErr = 0;
    fcRecover = FALSE;
    fcOverLeft = FALSE;              // v2
    fcPushLeft = FALSE;                 // fc2left: fresh start
    fcOffSeen = FALSE;
    revRecoverField = FALSE;            // v8: the reverse recovery starts fresh too
    revRecoverOut = FALSE;           // fcdir
    targetTurn = 0;
    turn = 0;
    baseSpeed = speed;
    crArmed = CornerOn(TravelMask(Tape_GetMask())) ? FALSE : TRUE;  // follow path: already on -> wait for off
    if (!crArmed) {
        // statelog: the corner sensor is already on the tape here, so it has to go OFF and on
        // again before it can start a corner. A corner it is sitting on right now is skipped.
        Harness_LogState("CT", reversed ? "Kick_RB_already_on_disarmed" : "Kick_CR_already_on_disarmed");
    }
    UpdateTarget(TravelMask(Tape_GetMask()));   // keep correcting FC/BC during the kick too
    ApplyTurn();
    RobotTimer_Start(KICK_TIMER, KICK_MS);
    RobotTimer_Start(RAMP_TIMER, RAMP_MS);
    SetState(CT_KICK, "Kick");
}

static void BackBlindCheck(uint8_t m)
{
    if (backBlind && (ON(m, BC_BIT) || (ES_Timer_GetTime() - blindStart) >= BLIND_MAX_MS)) {
        backBlind = FALSE;
        Harness_LogState("CT", "Back_row_on");
    }
}

/* ================================ corner swing ================================ */

static void BeginSwing(void)
{
    swingStart = ES_Timer_GetTime();
    fcSeenOff = !ON(TravelMask(Tape_GetMask()), FC_BIT);
    Robot_SetMotors(SWING_SPEED, -SWING_SPEED);  // first SWING_REV_MS: right wheel backward
    RobotTimer_Start(KICK_TIMER, SWING_REV_MS);  // then right wheel locked (Robot_SwingRight)
    RobotTimer_Start(CORNER_TIMER, SWING_MS);
    SetState(CT_SWING, "Swing_right");
}

// CR saw the new line: drive straight SWING_DELAY_IN more, then swing
static void BeginPreSwing(void)
{
    uint32_t ms = (uint32_t) (SWING_DELAY_IN * MS_PER_INCH_BASE);

    if (ms == 0) {
        BeginSwing();
        return;
    }
    baseSpeed = BASE_SPEED;             // corner approach stays at the old speed (50), not ST_SPEED
    ApplyTurn();                        // keep correcting FC/BC until the swing starts
    RobotTimer_Start(CORNER_TIMER, ms);
    SetState(CT_PRE_SWING, "Corner_CR_on");
}

static void EndSwing(const char *why);

// front_tank: going CW (not reversed) and FL, FC, FR all on the tape
static uint8_t FrontAllOn(uint8_t m)
{
    return !reversed && ON(m, FL_BIT) && ON(m, FC_BIT) && ON(m, FR_BIT);
}

// searchrow: the leading row (travel FL FC FR) all on the tape, either direction. Going CW that
// is the real front row; reversed (after the front bumper) it is the real back row BR BC BL.
static uint8_t LeadRowAllOn(uint8_t m)
{
    return ON(m, FL_BIT) && ON(m, FC_BIT) && ON(m, FR_BIT);
}

// front_tank: start the tank turn right. searchrow: reversed (CCW, after the bumper) it is the
// mirror, a tank turn LEFT, the same way the CCW corner and the CCW find swing turn.
static void BeginFrontTank(void)
{
    RobotTimer_Stop(KICK_TIMER);
    frontTankArmed = FALSE;
    if (reversed) {
        RevTurnMotors(-FRONT_TANK_SPEED, FRONT_TANK_SPEED); // left backward, right forward
    } else {
        Robot_SetMotors(FRONT_TANK_SPEED, -FRONT_TANK_SPEED);   // left forward, right backward
    }
    RobotTimer_Start(CORNER_TIMER, FRONT_TANK_MAX_MS);
    SetState(CT_FRONT_TANK, reversed ? "Back_all_on_tank_left" : "Front_all_on_tank_right");
}

// The swing reached its end (FC back on, or SWING_MS): keep it going SWING_EXTRA_MS more
static void SwingExtra(const char *why)
{
    Harness_LogState("CT", why);
    if (CW_SWING_EXTRA_MS == 0) {
        EndSwing("Swing_done");
        return;
    }
    RobotTimer_Start(CORNER_TIMER, CW_SWING_EXTRA_MS);
    SetState(CT_SWING_EXTRA, "Swing_extra");
}

static void BeginBumpStop(void);
static void BeginAlign(void);
static uint8_t OnLine(uint8_t m);

// End of a forward swing, or of a reverse pivot ("Pivot_done")
static void EndSwing(const char *why)
{
    Robot_Stop();
    Harness_LogState("CT", why);
    if (bumpPending) {
        bumpPending = FALSE;
        BeginBumpStop();        // bumped mid-swing: reverse now that we're on the new line
        return;
    }
    BeginAlign();               // v6: line FC and BC up before kicking off
}

// v6: angle of the robot to the line from the two rows (travel frame): + = pivot left
// (CCW), - = pivot right (CW), 0 = parallel or can't tell. A pivot turns the same way
// forward or reversed, so the travel frame needs no mirroring here.
static int8_t AlignDir(uint8_t m)
{
    int8_t f = RowError(ON(m, FL_BIT), ON(m, FC_BIT), ON(m, FR_BIT), 0);
    int8_t b = RowError(ON(m, BL_BIT), ON(m, BC_BIT), ON(m, BR_BIT), 0);
    int8_t a = f - b;

    return (a > 0) ? 1 : ((a < 0) ? -1 : 0);
}

// v6: lined up enough to drive: FC and BC both on and the rows agree (parallel)
static uint8_t Aligned(uint8_t m)
{
    return StraightOnLine(m) || (OnLine(m) && AlignDir(m) == 0);
}

// v6: done aligning (or nothing to fix): the golden kick after a corner
static void EndAlign(const char *why)
{
    Robot_Stop();
    RobotTimer_Stop(CORNER_TIMER);
    Harness_LogState("CT", why);
    backBlind = TRUE;           // the back row may see the old line for a moment
    blindStart = ES_Timer_GetTime();
    // nokick: no kick after a turn. Same setup as Kick(), but at the normal drive speed
    // (ST_SPEED / REV_SPEED, 75) and straight into Drive (was a 150 ms kick at 75 first).
    Kick(reversed ? REV_SPEED : ST_SPEED);
    RobotTimer_Stop(KICK_TIMER);
    SetState(CT_DRIVE, backBlind ? "Drive_back_blind" : "Drive");
}

static int8_t alignDir = 0;     // v6: which way CT_ALIGN is pivoting

// v9: the pivot part of the alignment (after the CCW boost, or right away going CW)
static void StartAlignPivot(void)
{
    uint8_t m = TravelMask(Tape_GetMask());

    alignDir = AlignDir(m);
    if (0 && reversed && !Aligned(m) && alignDir == 0) {    // cwturn: off, CCW aligns like CW
        // v9, CCW only: after the CCW corner FC and BC must line up. The rows can't tell
        // which way it's off, so keep turning the way the CCW corner turns (left) until
        // FC and BC are both on (or it passes straight, or ALIGN_MAX_MS).
        alignDir = 1;
    }
    if (Aligned(m) || alignDir == 0) {
        EndAlign(Aligned(m) ? "Align_ok" : "Align_unknown");   // lined up, or can't tell which way
        return;
    }
    if (alignDir > 0) {
        Robot_PivotLeft(reversed ? REV_ALIGN_SPEED : ALIGN_SPEED);
    } else {
        Robot_PivotRight(reversed ? REV_ALIGN_SPEED : ALIGN_SPEED);
    }
    RobotTimer_Start(CORNER_TIMER, ALIGN_MAX_MS);
    SetState(CT_ALIGN, (alignDir > 0) ? "Align_pivot_left" : "Align_pivot_right");
}

// v9: after a turn. CCW only: a small boost (ALIGN_BOOST_SPEED for ALIGN_BOOST_MS) first,
// then line FC and BC up. CW: line up right away (unchanged).
static void BeginAlign(void)
{
    if (1) {                    // cwturn: CCW also lines up right away, no boost (like CW)
        StartAlignPivot();
        return;
    }
    Robot_SetMotors(ALIGN_BOOST_SPEED, ALIGN_BOOST_SPEED);
    RobotTimer_Start(CORNER_TIMER, ALIGN_BOOST_MS);
    SetState(CT_ALIGN_BOOST, "Align_boost");
}

/* ===================== search for the perimeter (start anywhere) ===================== */

static void BeginFindSlow(void);
static void BeginRevPrePivot(const char *why, uint8_t early);

// Follow path: the corner sensor fired while following: the golden corner turn
static void BeginCornerTurn(void)
{
    if (reversed) {
        BeginRevPrePivot("Rev_BR_on", TRUE);    // golden CCW corner: slow 50, mirrored swing
    } else {
        BeginPreSwing();                        // golden CW corner: Pre_swing, Swing
    }
}

// Follow path: the find swing's motors after the first SWING_REV_MS
static void FindSwingLocked(void)
{
    if (reversed) {
        Robot_SwingRightBackLeft(SWING_SPEED);
    } else {
        Robot_SwingRight(SWING_SPEED);
    }
}

// v2: FC and BC both on the tape = sitting in line with a tape line
static uint8_t OnLine(uint8_t m)
{
    return ON(m, FC_BIT) && ON(m, BC_BIT);
}

// v2: FC and BC lined up on a line while searching: follow it with the golden code. Golden
// Drive turns the corner (Pre_swing, Swing) when CR sees tape, then keeps following.
static void FollowFoundLine(void)
{
    RobotTimer_Stop(CORNER_TIMER);
    ShowPhase(LED_FOLLOW);
    Harness_LogState("CT", "Search_FC_BC_on_follow");
    Kick(KICK_SPEED);                   // golden start: kick 80 -> Drive 75 with steering
}

// Straight ahead, no steering, until CR sees tape. fromStop: kick first. armed: a CR that is
// already on the tape counts right away (start); otherwise CR must leave the tape first.
// hunt360 v2: after the 3 beacon shots the search only starts navigation on a corner sensor
// hit (CR forward, RB reversed): FC+BC on a line is ignored until the first corner hit.
// v3: start search (after the hunt, beacon or not): driving forward, CR (front) -> CW as
// before; RB (W4, back) -> CCW: same as a front bump while searching (stop, then search
// backward with RB as the corner sensor; RB still on the tape = the hit right away).
static void StartRbToCcw(void)
{
    crOnlySearch = FALSE;
    searchBump = TRUE;
    bumpToReversed = TRUE;              // bump stop ends going CCW
    RobotTimer_Stop(KICK_TIMER);
    Harness_LogState("CT", "Start_RB_on_CCW");
    BeginBumpStop();
}

void CornerTest_SetCrOnly(uint8_t on)
{
    crOnlySearch = on;
    LogFlags();
}

static void BeginSearch(uint8_t fromStop, const char *name, uint8_t armed)
{
    uint8_t crOn = CornerOn(TravelMask(Tape_GetMask()));    // CR forward, BR reversed

    lastFrontErr = 0;
    lastBackErr = 0;
    fcRecover = FALSE;
    fcOverLeft = FALSE;              // v2
    fcPushLeft = FALSE;                 // fc2left: fresh start
    fcOffSeen = FALSE;
    targetTurn = 0;
    turn = 0;
    baseSpeed = fromStop ? KICK_SPEED : SEARCH_SPEED;
    ApplyTurn();                        // turn 0: both wheels at baseSpeed, normal trims
    if (fromStop) {
        RobotTimer_Start(KICK_TIMER, KICK_MS);
    } else {
        RobotTimer_Stop(KICK_TIMER);
    }
    RobotTimer_Stop(CORNER_TIMER);
    crArmed = (armed || !crOn) ? TRUE : FALSE;
    ShowPhase(LED_SEARCH);
    SetState(CT_SEARCH, name);
    if (armed && crOn) {
        BeginFindSlow();                // CR is already on tape: that is the hit
    } else if (crOnlySearch && !reversed && ON(Tape_GetMask(), RB_BIT)) {
        StartRbToCcw();                 // v3: RB (back) already on the tape: CCW
    } else if (!crOnlySearch && OnLine(TravelMask(Tape_GetMask()))) {
        FollowFoundLine();              // FC and BC already on a line: follow it until CR
    }
}

static void BeginFindSwing(void);

// CR hit: slow to 50, straight, FIND_SLOW_MS (like the golden Pre_swing, without steering)
static void BeginFindSlow(void)
{
    uint32_t ms = FIND_SLOW_MS;

    crOnlySearch = FALSE;               // hunt360 v2: corner hit: back to normal from here
    RobotTimer_Stop(KICK_TIMER);
    ShowPhase(LED_FIND);
    if (ms == 0) {
        Harness_LogState("CT", "Search_CR_on");
        BeginFindSwing();
        return;
    }
    targetTurn = 0;
    turn = 0;
    baseSpeed = BASE_SPEED;
    ApplyTurn();
    RobotTimer_Start(CORNER_TIMER, ms);
    SetState(CT_FIND_SLOW, "Search_CR_on");
}

// Turn CW about the right wheel (the golden swing motors) until FC and BC are both on the tape
static void BeginFindSwing(void)
{
    uint8_t m = Tape_GetMask();

    findArmed = (ON(m, FC_BIT) && ON(m, BC_BIT)) ? FALSE : TRUE;
    if (reversed) {
        RevTurnMotors(-SWING_SPEED, SWING_SPEED);   // CCW: mirror of the forward swing (like Rev_swing)
    } else {
        Robot_SetMotors(SWING_SPEED, -SWING_SPEED);    // first SWING_REV_MS: right wheel backward
    }
    RobotTimer_Start(KICK_TIMER, SWING_REV_MS);    // then right wheel locked (Robot_SwingRight)
    RobotTimer_Start(CORNER_TIMER, FIND_SWING_MAX_MS);
    SetState(CT_FIND_SWING, "Find_swing_right");
}

// FC and BC are both on the tape: lined up. Hand over to the golden follow.
static void FindAligned(void)
{
    RobotTimer_Stop(CORNER_TIMER);
    ShowPhase(LED_FOLLOW);
    Harness_LogState("CT", "Find_FC_BC_on");
    if (FIND_EXTRA_MS == 0) {
        RobotTimer_Stop(KICK_TIMER);
        EndSwing("Find_done");          // brake, kick 75, golden Drive (CW, CR corners)
        return;
    }
    RobotTimer_Start(CORNER_TIMER, FIND_EXTRA_MS);
    SetState(CT_FIND_EXTRA, "Find_extra");
}

/* ============================ bumper and reverse ============================ */

// Front bumper hit: brake, then (Bump_stop timeout) reverse for the rest of the run
static void BeginBumpStop(void)
{
    Robot_Stop();
    RobotTimer_Stop(CORNER_TIMER);
    RobotTimer_Start(KICK_TIMER, BUMP_STOP_MS);
    SetState(CT_BUMP_STOP, "Bumped");
}

// Reversing: BC left the tape. Corner or drift? (m = travel mask)
static void BeginRevCheck(uint8_t m)
{
    cornerCheck = TRUE;
    fcRecover = FALSE;                  // don't turn away from a possible new line
    fcOverLeft = FALSE;              // v2
    leadSideSeen = ON(m, FL_BIT);
    revCheckStart = ES_Timer_GetTime();
    RobotTimer_Start(CORNER_TIMER, (uint32_t) (REV_CHECK_MAX_IN * MS_PER_INCH_BASE));
    SetState(CT_REV_CHECK, "Rev_corner_check");
    UpdateTarget(m);
}

// Drift, not a corner: back to plain following
static void EndRevCheck(void)
{
    cornerCheck = FALSE;
    revCheckArmed = FALSE;              // v3: no new check until BC is back on the tape
    RobotTimer_Stop(CORNER_TIMER);
    SetState(CT_DRIVE, "Rev_corner_cancel");
}

// v5, reversing: FC and BC are both off the tape (travel mask)
static uint8_t RevLineLost(uint8_t m)
{
    return !ON(m, FC_BIT) && !ON(m, BC_BIT);
}

// v5: off the line entirely. Steer back onto the tape toward where the line was last seen
// (row errors: + = line to the travel-left, the field side). Unknown: toward the field.
static void BeginRevRealign(const char *why)
{
    cornerCheck = FALSE;
    revCheckArmed = FALSE;              // no corner check until BC is back on the tape
    RobotTimer_Stop(CORNER_TIMER);
    Harness_LogState("CT", why);
    if (lastFrontErr < 0) {
        realignDir = -1;
    } else if (lastFrontErr > 0) {
        realignDir = 1;
    } else if (lastBackErr < 0) {
        realignDir = -1;
    } else {
        realignDir = 1;                 // body right, toward the field
    }
    baseSpeed = REV_SPEED;
    targetTurn = realignDir * REV_REALIGN_TURN;
    turn = targetTurn;                  // no ramp
    revRecoverField = (realignDir > 0) ? TRUE : FALSE;  // hold the right-wheel backspin
    revRecoverOut = FALSE;           // fcdir
    ApplyTurn();
    RobotTimer_Start(CORNER_TIMER, REV_REALIGN_FIRST_MS);  // v4: was REV_REALIGN_MAX_MS (1500)
    SetState(CT_REV_REALIGN, (realignDir > 0) ? "Rev_realign_field" : "Rev_realign_outside");
}

/* ---- Version AH: the reverse corner is the forward corner, mirrored ----
 * Forward (CW): CR sees the new line -> Pre_swing: BASE_SPEED (50), still steering, for
 * SWING_DELAY_IN -> Swing_right: right wheel BACKWARD at SWING_SPEED (60) for SWING_REV_MS
 * (300), left forward 60; then right wheel braked, left forward 60, until FC is back on the tape
 * (not before SWING_MS / 2) or SWING_MS (1450) -> SWING_EXTRA_MS (400) more -> kick 75.
 * Reverse (CCW), same speeds and times: BR sees the new line -> Rev_corner_slow: 50, still
 * steering, for the same time -> Rev_swing: right wheel turns AGAINST the reversing (forward)
 * at 60 for 300 ms, left BACKWARD 60; then right wheel braked, left backward 60, until BC is
 * back on the tape (not before SWING_MS / 2) or SWING_MS -> SWING_EXTRA_MS more -> kick 75. */

// Corner seen (early = BR just went on; else BR went off). Slow down like BeginPreSwing.
static void BeginRevPrePivot(const char *why, uint8_t early)
{
    cornerCheck = FALSE;
    Harness_LogState("CT", why);
    revEarly = early;
    bcLanded = FALSE;
    baseSpeed = BASE_SPEED;             // 75 -> 50, like the forward corner approach
    ApplyTurn();                        // keep steering until the swing starts
    RobotTimer_Start(CORNER_TIMER, REV_SLOW_MS);
    SetState(CT_REV_BRAKE, "Rev_corner_slow");
}

// Mirror of BeginSwing
static void BeginRevSwing(void)
{
    swingStart = ES_Timer_GetTime();
    fcSeenOff = !ON(TravelMask(Tape_GetMask()), FC_BIT);   // lead center = real BC
    RevTurnMotors(-REV_SWING_SPEED, REV_SWING_SPEED);   // first SWING_REV_MS: right wheel against the reversing
    RobotTimer_Start(KICK_TIMER, SWING_REV_MS); // then right wheel locked (Robot_SwingRightBackLeft)
    RobotTimer_Start(CORNER_TIMER, SWING_MS);
    SetState(CT_REV_PIVOT, "Rev_swing");
}

// Mirror of SwingExtra
static void RevSwingExtra(const char *why)
{
    Harness_LogState("CT", why);
    if (CW_SWING_EXTRA_MS == 0) {         // ccw=cw: same extra swing as CW (0), was SWING_EXTRA_MS 400
        EndSwing("Rev_swing_done");
        return;
    }
    RobotTimer_Start(CORNER_TIMER, CW_SWING_EXTRA_MS);
    SetState(CT_REV_PIVOT_EXTRA, "Rev_swing_extra");
}

// bumpcorner: right after a bump stop, the new lead corner sensor (RB going CCW after the front
// bumper, CR going CW after the back bumper) may already be on the tape. Kick() would disarm it
// (it has to go off and on again), so that corner would be skipped. After a bump it counts.
static void BumpCornerCheck(void)
{
    if (CornerOn(TravelMask(Tape_GetMask()))) {
        Harness_LogState("CT", reversed ? "Bump_RB_already_on_turn" : "Bump_CR_already_on_turn");
        BeginCornerTurn();
    }
}

/* ================================= top level ================================= */

ES_Event RunCornerTest(ES_Event ThisEvent)
{
    uint8_t m;
    uint8_t raw;

    if ((ThisEvent.EventType == ES_INIT) && Robot_WasBrownout) {
        // The supply dipped and reset the board mid-run: drive again right away,
        // no wait, no kick (its current spike may be what dipped it).
        // All four LEDs of bank 3 light up and stay lit: "the board reset from a brownout".
        // Search build: no tape reading exists yet, so drive straight BROWNOUT_CHECK_MS first,
        // then FC and BC on -> golden Drive, otherwise -> Search.
        LED_SetBank(LED_BANK3, 0x0F);
        targetTurn = 0;
        turn = 0;
        baseSpeed = SEARCH_SPEED;
        ApplyTurn();
        RobotTimer_Start(KICK_TIMER, BROWNOUT_CHECK_MS);
        SetState(CT_BROWNOUT_CHECK, "Brownout_check");
        ThisEvent.EventType = ES_NO_EVENT;
        return ThisEvent;
    }
    if (ThisEvent.EventType == ES_INIT) {
        Robot_Stop();
        SetState(CT_WAIT, "Wait");
        RobotTimer_Start(KICK_TIMER, START_DELAY_MS);
        ThisEvent.EventType = ES_NO_EVENT;
        return ThisEvent;
    }

    // The ramp ticks the whole time; it only drives the motors while following the line
    if (RobotTimer_Expired(ThisEvent, RAMP_TIMER)) {
        if (state == CT_DRIVE || state == CT_KICK || state == CT_PRE_SWING || state == CT_REV_CHECK
                || state == CT_REV_BRAKE
                || state == CT_REV_REALIGN) {
            RampStep();
        }
        RobotTimer_Start(RAMP_TIMER, RAMP_MS);
        LogFlags();                     // statelog: the FC push can end in RampStep
        ThisEvent.EventType = ES_NO_EVENT;
        return ThisEvent;
    }

    // bumpers: back bumper (Z-05 / Z-07) while going CCW (backward): brake, then forward CW.
    // Going CW already: ignored.
    if (ThisEvent.EventType == BACK_BUMPED) {
        if (!reversed || state == CT_BUMP_STOP) {
            Harness_LogState("CT", "Back_bump_ignored");
        } else if (state == CT_KICK || state == CT_DRIVE || state == CT_REV_CHECK
                || state == CT_REV_BRAKE || state == CT_REV_REALIGN
                || state == CT_ALIGN || state == CT_ALIGN_BOOST) {
            bumpToReversed = FALSE;
            RobotTimer_Stop(CORNER_TIMER);
            BeginBumpStop();
        } else if (state == CT_REV_PIVOT || state == CT_REV_PIVOT_EXTRA) {
            bumpToReversed = FALSE;
            bumpPending = TRUE;                 // finish the corner first; EndSwing switches
            Harness_LogState("CT", "Back_bump_pending");
        } else if (state == CT_SEARCH || state == CT_FIND_SLOW || state == CT_FIND_SWING
                || state == CT_FIND_EXTRA) {
            bumpToReversed = FALSE;
            searchBump = TRUE;                  // searching backward: search forward instead
            RobotTimer_Stop(KICK_TIMER);
            BeginBumpStop();
        }
        ThisEvent.EventType = ES_NO_EVENT;
        return ThisEvent;
    }

    // Front bumper (EventCheckers.c). Going CCW already: ignored. bumpers: going CW (also after
    // a back bump) -> CCW again.
    if (ThisEvent.EventType == FRONT_BUMPED) {
        if (reversed || state == CT_BUMP_STOP) {
            Harness_LogState("CT", "Bump_ignored");
        } else if (state == CT_KICK || state == CT_DRIVE || state == CT_PRE_SWING
                || state == CT_ALIGN) {             // v6: bumped while aligning: reverse now
            RobotTimer_Stop(CORNER_TIMER);
            BeginBumpStop();
        } else if (state == CT_SWING || state == CT_SWING_EXTRA) {
            bumpPending = TRUE;                 // finish the swing first; EndSwing reverses
            Harness_LogState("CT", "Bump_pending");
        } else if (state == CT_SEARCH || state == CT_FIND_SLOW || state == CT_FIND_SWING
                || state == CT_FIND_EXTRA || state == CT_BROWNOUT_CHECK) {
            // v10: bumped while still searching (not on the perimeter yet): brake, then go
            // counterclockwise right away: search backward, BR is the corner sensor
            searchBump = TRUE;
            RobotTimer_Stop(KICK_TIMER);
            BeginBumpStop();
        }
        // Wait, Bump_stop: not driving the line, ignore
        ThisEvent.EventType = ES_NO_EVENT;
        return ThisEvent;
    }

    // Every tape mask goes through TravelMask (unchanged when driving forward)
    m = 0;
    raw = 0xFF;
    if (ThisEvent.EventType == TAPE_CHANGED) {
        raw = (uint8_t) ThisEvent.EventParam;  // follow path: 0 = all white (no sensor, CR included, on tape)
        if (!reversed) {
            raw &= ~(1 << RB_BIT);      // rbw4: forward (CW): RB (W4) not part of "all white"
        }
        m = TravelMask(raw);
    }

    // statelog: remember what the corner sensor was and what state we were in before this event
    {
    uint8_t cornerNow = CornerOn(m);
    uint8_t cornerEdge = (ThisEvent.EventType == TAPE_CHANGED) && (cornerNow != lastCornerSeen);
    const char *stateBefore = stateName;
    uint8_t armedBefore = crArmed;

    if (ThisEvent.EventType == TAPE_CHANGED) {
        lastCornerSeen = cornerNow;
    }

    switch (state) {
    case CT_WAIT:
        if (RobotTimer_Expired(ThisEvent, KICK_TIMER)) {
            BeginSearch(TRUE, "Search_from_start", TRUE);   // straight until CR, sensors on or off
        }
        break;

    /* ---------------- search for the perimeter (forward, before the golden follow) ---------------- */

    case CT_SEARCH:
        if (RobotTimer_Expired(ThisEvent, KICK_TIMER)) {
            baseSpeed = SEARCH_SPEED;           // start kick over: cruise straight
            ApplyTurn();
        } else if (ThisEvent.EventType == TAPE_CHANGED) {
            if (!CornerOn(m)) {
                crArmed = TRUE;                 // corner sensor off the tape: the next "on" counts
            } else if (crArmed) {
                crArmed = FALSE;
                BeginFindSlow();                // corner sensor hit: a line
                break;
            }
            if (crOnlySearch && !reversed && ON((uint8_t) ThisEvent.EventParam, RB_BIT)) {
                StartRbToCcw();                 // v3: RB (back corner) hit first: CCW
                break;
            }
            if (!crOnlySearch && OnLine(m)) {
                FollowFoundLine();              // v2: FC and BC in line: follow it until CR
                break;
            }
            if (LeadRowAllOn(m)) {
                // searchrow: drove straight into a line (front row going CW, back row going
                // CCW after the bumper) without the corner sensor seeing it: tank turn onto it
                crOnlySearch = FALSE;
                ShowPhase(LED_FIND);
                BeginFrontTank();
            }
            // the other side sensors are ignored here
        }
        break;

    case CT_FIND_SLOW:
        if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            BeginFindSwing();
        }
        break;

    case CT_FIND_SWING:
        if (RobotTimer_Expired(ThisEvent, KICK_TIMER)) {
            FindSwingLocked();                  // first part done: right wheel locked
        } else if (ThisEvent.EventType == TAPE_CHANGED) {
            if (!(ON(m, FC_BIT) && ON(m, BC_BIT))) {
                findArmed = TRUE;               // not both on: the next "both on" is the new line
            } else if (findArmed) {
                FindAligned();                  // FC and BC both on the tape: lined up
            }
        } else if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            Robot_Stop();                       // ~180 deg and never lined up: search again
            BeginSearch(TRUE, "Find_no_FC_BC_search", FALSE);
        }
        break;

    case CT_FIND_EXTRA:
        if (RobotTimer_Expired(ThisEvent, KICK_TIMER)) {
            FindSwingLocked();
        } else if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            RobotTimer_Stop(KICK_TIMER);
            EndSwing("Find_done");              // brake, kick 75, golden Drive
        }
        break;

    case CT_BROWNOUT_CHECK:
        if (RobotTimer_Expired(ThisEvent, KICK_TIMER)) {
            m = TravelMask(Tape_GetMask());     // reversed is FALSE after a reset: forward
            if (ON(m, FC_BIT) && ON(m, BC_BIT)) {
                // on a line: the golden brownout restart
                ShowPhase(LED_FOLLOW);
                SetState(CT_DRIVE, "Drive_after_brownout");
                UpdateTarget(m);
                ApplyTurn();
                RobotTimer_Start(RAMP_TIMER, RAMP_MS);
            } else {
                BeginSearch(FALSE, "Search_after_brownout", TRUE);
            }
        }
        break;

    case CT_KICK:
        if (ThisEvent.EventType == TAPE_CHANGED) {
            BackBlindCheck(m);
            if (FrontAllOn(m)) {
                BeginFrontTank();               // front_tank: FL+FC+FR on -> tank turn right
                break;
            }
            if (CornerTrigger(m)) {
                BeginCornerTurn();              // follow path: the corner sensor always turns
                break;
            }
            UpdateTarget(m);                    // correcting during the kick
        } else if (RobotTimer_Expired(ThisEvent, KICK_TIMER)) {
            baseSpeed = reversed ? REV_SPEED : ST_SPEED;
            SetState(CT_DRIVE, backBlind ? "Drive_back_blind" : "Drive");
            UpdateTarget(TravelMask(Tape_GetMask()));
            RampStep();
            RobotTimer_Start(RAMP_TIMER, RAMP_MS);
        }
        break;

    case CT_DRIVE:
        if (ThisEvent.EventType == TAPE_CHANGED) {
            BackBlindCheck(m);
            // Follow path, both directions (CW: CR, CCW: BR):
            if (raw == 0) {
                // all white: straight (backward if reversed) until the corner sensor hits
                BeginSearch(FALSE, reversed ? "All_white_straight_back" : "All_white_straight", TRUE);
            } else if (FrontAllOn(m)) {
                BeginFrontTank();           // front_tank: FL+FC+FR on -> tank turn right
            } else if (CornerTrigger(m)) {
                BeginCornerTurn();          // the corner sensor came on: the golden corner turn
            } else {
                UpdateTarget(m);            // golden straight-line correction (travel frame)
            }
        }
        break;

    case CT_PRE_SWING:
        if (ThisEvent.EventType == TAPE_CHANGED) {
            UpdateTarget(m);                    // correcting until the swing
        } else if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            BeginSwing();
        }
        break;

    case CT_SWING:
        if (RobotTimer_Expired(ThisEvent, KICK_TIMER)) {
            Robot_SwingRight(SWING_SPEED);      // reverse done: right wheel locked, left forward
        } else if (ThisEvent.EventType == TAPE_CHANGED) {
            if (!ON(m, FC_BIT)) {
                fcSeenOff = TRUE;
            } else if (fcSeenOff && (ES_Timer_GetTime() - swingStart) >= SWING_MS / 2) {
                RobotTimer_Stop(CORNER_TIMER);
                SwingExtra("Swing_FC_on");      // FC back on: on the new line
            }
        } else if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            SwingExtra("Swing_time");           // SWING_MS: about 90 degrees
        }
        break;

    case CT_FRONT_TANK:
        // front_tank: tank turn right until FC and BC are both on the new line
        if (ThisEvent.EventType == TAPE_CHANGED) {
            if (!(ON(m, FC_BIT) && ON(m, BC_BIT))) {
                frontTankArmed = TRUE;          // not both on: the next "both on" is the new line
            } else if (frontTankArmed) {
                RobotTimer_Stop(CORNER_TIMER);
                EndSwing("Front_tank_FC_BC_on");    // brake, align, drive (same as after a corner)
            }
        } else if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            EndSwing("Front_tank_time");
        }
        break;

    case CT_SWING_EXTRA:
        if (RobotTimer_Expired(ThisEvent, KICK_TIMER)) {
            Robot_SwingRight(SWING_SPEED);      // reverse done: right wheel locked, left forward
        } else if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            EndSwing("Swing_done");             // lined up: kick and follow the line
        }
        break;

    /* ---------------- reverse (after the bumper), m = travel mask ---------------- */

    case CT_BUMP_STOP:
        if (RobotTimer_Expired(ThisEvent, KICK_TIMER)) {
            bumpPending = FALSE;
            cornerCheck = FALSE;
            backBlind = FALSE;
            if (!bumpToReversed) {
                // bumpers: back bumper: forward, clockwise, CR corners (as at the start)
                reversed = FALSE;
                bumpToReversed = TRUE;          // the next bump stop (front bumper) goes CCW
                fcSeenOff = FALSE;
                revRecoverField = FALSE;
                revRecoverOut = FALSE;           // fcdir
                Harness_LogState("CT", "Forward_CW");
                if (searchBump) {
                    searchBump = FALSE;
                    BeginSearch(TRUE, "Bump_search_CW", TRUE);
                    break;
                }
                Kick(KICK_SPEED);               // forward from here on (until the front bumper)
                BumpCornerCheck();              // bumpcorner: CR already on -> turn now
                break;
            }
            reversed = TRUE;
            revCheckArmed = TRUE;
            Harness_LogState("CT", "Reverse_CCW");
            if (searchBump) {
                // v10: bumped while searching: keep searching, but backward (CCW, BR corners)
                searchBump = FALSE;
                BeginSearch(TRUE, "Bump_search_CCW", TRUE);
                break;
            }
            Kick(KICK_SPEED);                   // backward from here on (version AH: like the start, 80)
            BumpCornerCheck();                  // bumpcorner: RB already on -> turn now
        }
        break;

    case CT_REV_CHECK:
        if (ThisEvent.EventType == TAPE_CHANGED) {
            if (RevLineLost(m)) {
                UpdateTarget(m);
                BeginRevRealign("Rev_FC_BC_off");   // v5: off the line: steer back on
            } else if (ON(m, FC_BIT)) {
                EndRevCheck();                  // BC came back: drift, corrected
                UpdateTarget(m);
            } else if (ON(m, FR_BIT)) {
                EndRevCheck();                  // BL lit: drift to the outside (fcRecover may start)
                UpdateTarget(m);
            } else if (!TrailingCentered(m)) {
                EndRevCheck();                  // v3: front row (real FC) off center: angled, drift
                UpdateTarget(m);
            } else if (ON(m, FL_BIT)) {
                leadSideSeen = TRUE;            // BR on the new line
                if ((ES_Timer_GetTime() - revCheckStart) <= REV_BR_WINDOW_MS) {
                    RobotTimer_Stop(CORNER_TIMER);
                    BeginRevPrePivot("Rev_BR_on", TRUE);   // version AA: turn NOW, like CR forward
                } else {
                    UpdateTarget(m);
                }
            } else if (leadSideSeen) {
                RobotTimer_Stop(CORNER_TIMER);
                BeginRevPrePivot("Rev_BR_off", FALSE);  // BR crossed the new line: a corner
            } else {
                UpdateTarget(m);                // back row all off, BR not seen yet: keep waiting
            }
        } else if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            if (leadSideSeen) {
                // v3: a real corner confirms (BR off) after 2"; still BR on after 3" means BR is
                // on the line we're following (drift toward the field), not a new line. Was a pivot.
                EndRevCheck();
                UpdateTarget(TravelMask(Tape_GetMask()));
            } else {
                // v5: was a stop (Rev_lost_need_FC_and_BC). Now: get FC and BC back on the line.
                BeginRevRealign("Rev_check_lost");
            }
        }
        break;

    case CT_REV_REALIGN:
        if (ThisEvent.EventType == TAPE_CHANGED) {
            if (ON(m, FC_BIT) || ON(m, BC_BIT)) {
                RobotTimer_Stop(CORNER_TIMER);
                revRecoverField = FALSE;
                revRecoverOut = FALSE;           // fcdir
                SetState(CT_DRIVE, "Rev_realigned");    // back on the tape: line FC and BC up
                UpdateTarget(m);
            }
        } else if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            realignDir = -realignDir;           // no tape that way: try the other way
            targetTurn = realignDir * REV_REALIGN_TURN;
            turn = targetTurn;
            revRecoverField = (realignDir > 0) ? TRUE : FALSE;
            revRecoverOut = FALSE;           // fcdir
            ApplyTurn();
            RobotTimer_Start(CORNER_TIMER, REV_REALIGN_SWEEP_MS);  // v4: sweep, never a full circle
            Harness_LogState("CT", (realignDir > 0) ? "Rev_realign_field" : "Rev_realign_outside");
        }
        break;

    case CT_REV_BRAKE:
        // Version AH: the slow-down, like CT_PRE_SWING: keep steering at 50, then swing
        if (ThisEvent.EventType == TAPE_CHANGED) {
            UpdateTarget(m);
        } else if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            BeginRevSwing();
        }
        break;

    case CT_REV_PIVOT:
        // Version AH: mirror of CT_SWING (m = travel mask: FC = real BC)
        if (RobotTimer_Expired(ThisEvent, KICK_TIMER)) {
            Robot_SwingRightBackLeft(REV_SWING_SPEED);  // right wheel locked, left backward
        } else if (ThisEvent.EventType == TAPE_CHANGED) {
            if (!ON(m, FC_BIT)) {
                fcSeenOff = TRUE;
            } else if (fcSeenOff && (ES_Timer_GetTime() - swingStart) >= SWING_MS / 2) {
                RobotTimer_Stop(CORNER_TIMER);
                RevSwingExtra("Rev_swing_BC_on");   // BC back on: on the new line
            }
        } else if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            RevSwingExtra("Rev_swing_time");        // SWING_MS: about 90 degrees
        }
        break;

    case CT_REV_PIVOT_EXTRA:
        // Version AH: mirror of CT_SWING_EXTRA
        if (RobotTimer_Expired(ThisEvent, KICK_TIMER)) {
            Robot_SwingRightBackLeft(REV_SWING_SPEED);
        } else if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            EndSwing("Rev_swing_done");             // lined up: kick and follow the line
        }
        break;

    case CT_ALIGN:
        // v6: pivoting in place after a turn until FC and BC are lined up
        if (ThisEvent.EventType == TAPE_CHANGED) {
            if (Aligned(m)) {
                EndAlign("Align_done");
            } else if (AlignDir(m) == -alignDir) {
                EndAlign("Align_passed");           // went past straight: stop here
            }
        } else if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            EndAlign("Align_timeout");
        }
        break;

    case CT_ALIGN_BOOST:
        // v9: CCW only: boost done, now line FC and BC up
        if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            Robot_Stop();
            StartAlignPivot();
        }
        break;

    default:
        break;
    }

    if (cornerEdge) {
        const char *after = "-";

        if (cornerNow) {
            after = (stateName != stateBefore) ? stateName : "no_turn";
        }
        Harness_LogCorner(reversed ? "RB" : "CR", cornerNow, stateBefore, armedBefore, after, raw);
    }
    }
    LogFlags();

    ThisEvent.EventType = ES_NO_EVENT;
    return ThisEvent;
}

/* ============================ shooter pause (2026-11-19) ============================
 * The tower tape sensor (Z-11) can stop the robot in the middle of anything (TopHSM.c,
 * Shooter.c). CornerTest_Pause freezes this state machine: its three timers keep the time
 * they had left and the motor command is saved. CornerTest_Resume puts it all back, so a
 * kick, corner swing, alignment or reverse turn carries on exactly where it was stopped,
 * CW or CCW. (follow_path_shoot: same code as the shooter build.) */

static uint32_t pauseStart = 0;

// Not during the 3 s start wait (robot is being set down)
uint8_t CornerTest_CanPause(void)
{
    return state != CT_WAIT;
}

void CornerTest_Pause(void)
{
    pauseStart = ES_Timer_GetTime();
    Robot_SaveMotors();
    RobotTimer_Pause(KICK_TIMER);
    RobotTimer_Pause(CORNER_TIMER);
    RobotTimer_Pause(RAMP_TIMER);
    Harness_LogState("CT", "Paused_for_shooter");
}

void CornerTest_Resume(void)
{
    uint32_t paused = ES_Timer_GetTime() - pauseStart;

    // every "time since ..." this machine measures skips the pause
    blindStart += paused;
    swingStart += paused;
    backspinStart += paused;
    revCheckStart += paused;
    revBackspinStart += paused;
    Robot_RestoreMotors();
    RobotTimer_Resume(KICK_TIMER);
    RobotTimer_Resume(CORNER_TIMER);
    RobotTimer_Resume(RAMP_TIMER);
    Harness_LogState("CT", "Resumed_after_shooter");
    LogFlags();
}

// towerfresh: after a tower shot. If it was driving the line (Drive or Kick), don't carry
// on with the old steering/FC recovery from before the stop: restart the drive the same way
// as after a corner turn (EndAlign). In a corner, swing or alignment: plain resume.
void CornerTest_ResumeFresh(void)
{
    CornerTest_Resume();
    if ((state == CT_DRIVE) || (state == CT_KICK)) {
        Kick(reversed ? REV_SPEED : ST_SPEED);
        RobotTimer_Stop(KICK_TIMER);
        SetState(CT_DRIVE, "Drive_after_tower");
    }
    LogFlags();
}
/* ============================ v2: line up before the shot ============================
 * Tower triggered (follow already paused): pivot in place until FC and BC are both on the
 * line and parallel, then TopHSM fires the shot. Same check and pivot as the after-turn
 * alignment (Aligned / AlignDir, ALIGN_SPEED), with its own direction so a paused CT_ALIGN
 * isn't disturbed. Works the same going CW or CCW (travel frame). */

static int8_t shotAlignDir = 0;

// v3: lined up for the shot = FC and BC on, all 4 side sensors off (centered and straight)
static uint8_t ShotAligned(uint8_t m)
{
    return StraightOnLine(m);
}

static void ShotPivot(void)
{
    if (shotAlignDir > 0) {
        Robot_PivotLeft(ALIGN_SPEED);       // tank turn: left wheel back, right forward
    } else {
        Robot_PivotRight(ALIGN_SPEED);      // tank turn: left wheel forward, right back
    }
    Harness_LogState("CT", (shotAlignDir > 0) ? "Shot_tank_left" : "Shot_tank_right");
}

// TRUE: already lined up: shoot now. FALSE: tank turning.
// v3: always tank turns until lined up. Which way: the rows now, else the rows' last known
// errors from the follow, else left first (TopHSM sweeps back and forth).
uint8_t CornerTest_ShotAlignStart(void)
{
    uint8_t m = TravelMask(Tape_GetMask());
    int8_t f, b;

    if (ShotAligned(m)) {
        Harness_LogState("CT", "Shot_align_ok");
        return TRUE;
    }
    shotAlignDir = AlignDir(m);
    if (shotAlignDir == 0) {
        f = RowError(ON(m, FL_BIT), ON(m, FC_BIT), ON(m, FR_BIT), lastFrontErr);
        b = RowError(ON(m, BL_BIT), ON(m, BC_BIT), ON(m, BR_BIT), lastBackErr);
        shotAlignDir = (f - b > 0) ? 1 : ((f - b < 0) ? -1 : 1);
    }
    ShotPivot();
    return FALSE;
}

// New tape mask while tank turning. 1: lined up, stopped: shoot now. 2: went past straight,
// turning back the other way. 0: keep turning.
uint8_t CornerTest_ShotAlignStep(uint8_t mask)
{
    uint8_t m = TravelMask(mask);

    if (ShotAligned(m)) {
        Robot_Stop();
        Harness_LogState("CT", "Shot_align_done");
        return 1;
    }
    if (AlignDir(m) == -shotAlignDir) {
        shotAlignDir = -shotAlignDir;       // past straight: small turn back
        ShotPivot();
        return 2;
    }
    return 0;
}

// Sweep time ran out without lining up: tank turn the other way
void CornerTest_ShotAlignFlip(void)
{
    shotAlignDir = -shotAlignDir;
    ShotPivot();
}
// v7: TRUE once the robot is going counterclockwise (reversed, after the bump)
uint8_t CornerTest_Reversed(void)
{
    return reversed;
}