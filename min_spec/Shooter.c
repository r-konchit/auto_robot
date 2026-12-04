/*
 * File: Shooter.c
 *
 * Shooter FSM (see Shooter.h). Started by the tower tape sensor on Z-11; TopHSM pauses the
 * perimeter follow while it runs and resumes it on SHOOT_DONE.
 *
 *   tower tape (Z-11) -> Spinup: brake drive motors, flywheels ON, servo down
 *                     -> Feed:   servo UP 45 deg, flywheels on        (SHOOT_FEED_MS)
 *                     -> Hold:   flywheels OFF, servo still up        (SHOOT_HOLD_MS = 5 s)
 *                     -> servo DOWN, SHOOT_DONE: keep following the perimeter
 *
 * Pins (Robot.h): Z-06 Darlington (flywheels), Z-08 feed servo, Z-11 tower tape sensor.
 * LED bank 3 shows 0x01 (LED1 only) while shooting, then goes back to what it showed.
 * The serial log prints S,<ms>,SH,<state> on every state change.
 */

#include "ES_Configure.h"
#include "ES_Framework.h"
#include "BOARD.h"
#include <xc.h>             // port registers behind the Z-06 / Z-11 pin macros
#include "LED.h"
#include "RC_Servo.h"
#include "Robot.h"
#include "TestHarness.h"
#include "Shooter.h"

/* ---- Timing [TUNE] ---- */
// Flywheels on, servo still down, before the feed. The flywheels need time to reach speed or
// the ball comes out weak. 0 = flywheels and servo at the same moment.
#define SHOOT_SPINUP_MS     1000
// Servo up, flywheels still on: time for the ball to roll into the wheels and leave.
// Ball still in the robot when the flywheels stop: raise it.
#define SHOOT_FEED_MS       1000
// Flywheels off, servo still up, then the servo goes down and the robot drives on.
#define SHOOT_HOLD_MS       5000
// After a shot, ignore the tower sensor this long (it may flicker as it leaves the tape).
// The sensor must also leave the tape and come back on before it fires again.
#define SHOOT_LOCKOUT_MS    2000

/* ---- Feed servo [TUNE] ----
 * RC_Servo pulses are 1000..2000 us. A standard servo turns about 90 deg over that range,
 * so 45 deg is about 500 us. Watch it on the robot:
 *   - goes the wrong way (down instead of up): set SERVO_UP_DIR to -1 (up = 1000 us)
 *   - turns too little / too much: change SERVO_US_PER_90DEG (or SERVO_FEED_DEG)
 *   - rest position is wrong: change SERVO_DOWN_US (it moves there at power-on)
 * v4: rest is CENTER (1500 us), up is 2000 us. With rest at 1000 us the servo whined and never
 * moved. Most likely 1000 is past the mechanism's down stop (the servo stalls against it), and
 * "up" at 1500 only brought it back to where it rests. A servo whining while still = stalled. */
#define SERVO_DOWN_US       2100    // v6: a little further down (was 2000); needs MAXPULSE 2100 in the local RC_Servo.h
#define SERVO_UP_DIR        (-1)    // v4: flipped (was +1): up = 1000 us
#define SERVO_FEED_DEG      99      // v6: 99 (was 90) so up stays at 2100 - 1100 = 1000 us
#define SERVO_US_PER_90DEG  1000
#define SERVO_UP_US         (SERVO_DOWN_US + SERVO_UP_DIR * (SERVO_FEED_DEG * SERVO_US_PER_90DEG) / 90)

#define LED_SHOOTING        0x01    // LED bank 3, LED1

/* ---- v5 servo cycle test [TUNE] (SHOOT_TEST_TIMED) ----
 * Forever: slowly up (SERVO_DOWN_US -> SERVO_UP_US over SERVO_RAMP_MS), hold SERVO_HOLD_UP_MS,
 * slowly down over SERVO_RAMP_MS, rest SERVO_REST_DOWN_MS, again. Flywheels stay off. */
#define SERVO_RAMP_MS       1000    // time for the slow move up (and the same down). Slower: raise it
#define SERVO_STEP_MS       20      // the pulse changes every this many ms (servo frame is 20 ms)
// v7 shot cycle: flywheels ON for CYCLE_SPINUP_MS (servo down), servo slowly all the way up,
// flywheels OFF as soon as it is up (+ SERVO_HOLD_UP_MS), servo slowly down, rest, again.
#define CYCLE_SPINUP_MS     2500    // flywheels on, servo down, before the servo goes up (v8: 2.5 s, was 4)
#define SERVO_HOLD_UP_MS    1750      // flywheel1s: +1 s flywheels on before servo down (was 750). servo up with flywheels still on before they turn off (0 = right away)
#define SERVO_REST_DOWN_MS  5000    // flywheels off, servo down this long before the next shot (load a ball)
#define SERVO_STEPS         (SERVO_RAMP_MS / SERVO_STEP_MS)

// follow_path_shoot: the real shot is the shootingFSM cycle (ServoShootCycle.hex), once:
//   Z-11 off -> drive motors braked, flywheels ON CYCLE_SPINUP_MS (4 s), servo down
//            -> servo slowly up (SERVO_RAMP_MS), flywheels on
//            -> hold up SERVO_HOLD_UP_MS (0.75 s), flywheels on
//            -> flywheels OFF, servo slowly down (SERVO_RAMP_MS)
//            -> servo down + flywheels off: SHOOT_DONE, the perimeter follow resumes (CW or CCW)
typedef enum {
    SH_IDLE,
    SH_SPINUP,      // flywheels on, servo down, CYCLE_SPINUP_MS
    SH_UP,          // flywheels on, servo ramping up
    SH_HOLD_UP,     // flywheels on, servo up, SERVO_HOLD_UP_MS
    SH_DOWN         // flywheels off, servo ramping down
} ShooterState;

static uint16_t CyclePulse(uint16_t step);
static uint16_t shotStep = 0;       // servo ramp position, 0 = down .. SERVO_STEPS = up

static ShooterState state = SH_IDLE;
static uint32_t lastShotEnd = 0;
static uint8_t shotDone = FALSE;    // at least one shot finished (lockout applies)
static char savedLeds = 0;          // LED bank 3 before the shot

static void SetState(ShooterState s, const char *name)
{
    state = s;
    Harness_LogState("SH", name);
}

static void Flywheels(uint8_t on)
{
    FLYWHEEL_LAT = on ? FLYWHEEL_ON : !FLYWHEEL_ON;
}

static void Servo(uint16_t us)
{
    RC_SetPulseTime(FEED_SERVO_PIN, us);
}


/*******************************************************************************
 * PUBLIC FUNCTIONS                                                            *
 ******************************************************************************/

void Shooter_Init(void)
{
    FLYWHEEL_LAT = !FLYWHEEL_ON;        // output level first, then make it an output: no blip
    FLYWHEEL_TRIS = 0;
    TOWER_TAPE_TRIS = 1;                // tower tape sensor: input

    RC_Init();                          // TIMER4
#ifndef SHOOT_TEST_TIMED
    RC_AddPins(FEED_SERVO_PIN);
    Servo(SERVO_DOWN_US);               // set before the pin turns on: goes straight to down
#endif
    // v3 test: no servo signal at all (servo limp, doesn't move) until the flywheels have been
    // on CYCLE_SPINUP_MS; ServoCycle_Run turns the pin on then (ServoSignalOn)
    state = SH_IDLE;
}

uint8_t Shooter_Busy(void)
{
    return state != SH_IDLE;
}

uint8_t Shooter_LockedOut(void)
{
    return shotDone && ((ES_Timer_GetTime() - lastShotEnd) < SHOOT_LOCKOUT_MS);
}

void Shooter_Start(void)
{
    Robot_Stop();                       // all drive motors: brake
    shotStep = 0;
    Servo(CyclePulse(0));               // servo down
    Flywheels(TRUE);
    savedLeds = LED_GetBank(LED_BANK3);
    LED_SetBank(LED_BANK3, LED_SHOOTING);
    RobotTimer_Start(SHOOT_TIMER, CYCLE_SPINUP_MS);
    SetState(SH_SPINUP, "Shoot_flywheels_on_4s");
}

/* ================= v5: servo cycle test (slow up, hold, slow down, forever) ================= */

typedef enum {
    SC_SPINUP,      // flywheels on, servo down, CYCLE_SPINUP_MS
    SC_UP,          // flywheels on, servo ramping up
    SC_HOLD_UP,     // servo up, flywheels on, SERVO_HOLD_UP_MS
    SC_DOWN,        // flywheels off, servo ramping down
    SC_REST_DOWN    // flywheels off, servo down, SERVO_REST_DOWN_MS
} ServoCycleState;

static void CycleSpinup(void);

static ServoCycleState cycle = SC_UP;
static uint16_t cycleStep = 0;
static uint8_t servoSignalOn = FALSE;

// First time only: start the servo pulses on Z-08, down position first
static void ServoSignalOn(void)
{
    if (!servoSignalOn) {
        RC_AddPins(FEED_SERVO_PIN);
        servoSignalOn = TRUE;
    }
}

// Pulse after `step` of SERVO_STEPS steps from down (0) to up (SERVO_STEPS)
static uint16_t CyclePulse(uint16_t step)
{
    int32_t span = (int32_t) SERVO_UP_US - (int32_t) SERVO_DOWN_US;

    return (uint16_t) ((int32_t) SERVO_DOWN_US + span * step / SERVO_STEPS);
}

// Servo down, flywheels on, wait CYCLE_SPINUP_MS
static void CycleSpinup(void)
{
    cycleStep = 0;
    Servo(CyclePulse(0));
    Flywheels(TRUE);
    cycle = SC_SPINUP;
    RobotTimer_Start(SHOOT_TIMER, CYCLE_SPINUP_MS);
    Harness_LogState("SH", "Cycle_flywheels_on_4s");
}

void ServoCycle_Start(void)
{
    CycleSpinup();
}

void ServoCycle_Run(ES_Event ThisEvent)
{
    if (!RobotTimer_Expired(ThisEvent, SHOOT_TIMER)) {
        return;
    }
    switch (cycle) {
    case SC_SPINUP:
        ServoSignalOn();                // flywheels on CYCLE_SPINUP_MS: now the servo comes on
        Servo(CyclePulse(0));
        cycle = SC_UP;
        RobotTimer_Start(SHOOT_TIMER, SERVO_STEP_MS);
        Harness_LogState("SH", "Cycle_servo_up_slow");
        break;

    case SC_UP:
        if (cycleStep < SERVO_STEPS) {
            cycleStep++;
            Servo(CyclePulse(cycleStep));
            RobotTimer_Start(SHOOT_TIMER, SERVO_STEP_MS);
        } else if (SERVO_HOLD_UP_MS > 0) {
            cycle = SC_HOLD_UP;
            RobotTimer_Start(SHOOT_TIMER, SERVO_HOLD_UP_MS);
            Harness_LogState("SH", "Cycle_servo_up_hold");
        } else {
            Flywheels(FALSE);           // servo all the way up: flywheels off
            cycle = SC_DOWN;
            RobotTimer_Start(SHOOT_TIMER, SERVO_STEP_MS);
            Harness_LogState("SH", "Cycle_flywheels_off_servo_down");
        }
        break;

    case SC_HOLD_UP:
        Flywheels(FALSE);
        cycle = SC_DOWN;
        RobotTimer_Start(SHOOT_TIMER, SERVO_STEP_MS);
        Harness_LogState("SH", "Cycle_flywheels_off_servo_down");
        break;

    case SC_DOWN:
        if (cycleStep > 0) {
            cycleStep--;
            Servo(CyclePulse(cycleStep));
            RobotTimer_Start(SHOOT_TIMER, SERVO_STEP_MS);
        } else {
            cycle = SC_REST_DOWN;
            RobotTimer_Start(SHOOT_TIMER, SERVO_REST_DOWN_MS);
            Harness_LogState("SH", "Servo_rest_down");
        }
        break;

    case SC_REST_DOWN:
    default:
        CycleSpinup();                  // next shot
        break;
    }
}

ES_Event RunShooter(ES_Event ThisEvent)
{
    ES_Event ret;

    ret.EventType = ES_NO_EVENT;
    ret.EventParam = 0;
    if (!RobotTimer_Expired(ThisEvent, SHOOT_TIMER)) {
        return ret;                     // only our timer moves this FSM
    }

    switch (state) {
    case SH_SPINUP:
        RobotTimer_Start(SHOOT_TIMER, SERVO_STEP_MS);   // flywheels up to speed: servo up, slowly
        SetState(SH_UP, "Shoot_servo_up_slow");
        break;

    case SH_UP:
        if (shotStep < SERVO_STEPS) {
            shotStep++;
            Servo(CyclePulse(shotStep));
            RobotTimer_Start(SHOOT_TIMER, SERVO_STEP_MS);
        } else if (SERVO_HOLD_UP_MS > 0) {
            RobotTimer_Start(SHOOT_TIMER, SERVO_HOLD_UP_MS);
            SetState(SH_HOLD_UP, "Shoot_servo_up_hold");
        } else {
            Flywheels(FALSE);           // servo all the way up: flywheels off
            RobotTimer_Start(SHOOT_TIMER, SERVO_STEP_MS);
            SetState(SH_DOWN, "Shoot_flywheels_off_servo_down");
        }
        break;

    case SH_HOLD_UP:
        Flywheels(FALSE);               // ball is out: flywheels off
        RobotTimer_Start(SHOOT_TIMER, SERVO_STEP_MS);
        SetState(SH_DOWN, "Shoot_flywheels_off_servo_down");
        break;

    case SH_DOWN:
        if (shotStep > 0) {
            shotStep--;
            Servo(CyclePulse(shotStep));
            RobotTimer_Start(SHOOT_TIMER, SERVO_STEP_MS);
        } else {
            // servo back down and flywheels off: back to the perimeter follow
            Servo(SERVO_DOWN_US);
            LED_SetBank(LED_BANK3, savedLeds);
            lastShotEnd = ES_Timer_GetTime();
            shotDone = TRUE;
            SetState(SH_IDLE, "Shoot_done_servo_down");
            ret.EventType = SHOOT_DONE;
        }
        break;

    default:
        break;
    }
    return ret;
}
