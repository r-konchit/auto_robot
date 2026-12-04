/*
 * File: TopHSM.c
 *
 * Top-level service for the shooter build. Normally it hands every event (ES_INIT,
 * TAPE_CHANGED, timer timeouts, FRONT_BUMPED) to the perimeter follow in CornerTest.c.
 *
 * Shooter (2026-11-19): TOWER_TAPE_SEEN (tower tape sensor on Z-11, EventCheckers.c) pauses
 * the follow (CornerTest_Pause: timers and motor command frozen) and starts the shooter FSM
 * (Shooter.c). While it shoots, every event goes to the shooter. When it returns SHOOT_DONE the
 * follow resumes where it stopped, and gets anything it missed: the current tape mask (if it
 * changed) and a bumper press (if there was one).
 *
 * TEST MODE (SHOOT_TEST_TIMED in Robot.h): servo only (v5). The drive motors never run, the
 * flywheels stay off and the perimeter follow doesn't run at all. Braked from reset;
 * SHOOT_TEST_DELAY_MS (3 s) later the feed servo starts its cycle (Shooter.c ServoCycle_*):
 * slowly up, hold 3 s, slowly down, rest 1 s, forever. Z-11 is ignored.
 */

#include "ES_Configure.h"
#include "ES_Framework.h"
#include "BOARD.h"
#include "LED.h"
#include "TopHSM.h"
#include "CornerTest.h"
#include "Shooter.h"
#include "TapeService.h"
#include "TestHarness.h"
#include "Robot.h"

static uint8_t MyPriority;
static uint8_t followGotEvent = FALSE;  // statelog: the follow got the current event
static uint8_t lastMaskToFollow = 0;    // last tape mask the follow was given
static uint8_t bumpHeld = FALSE;        // bumper pressed during a shot: hand it over after
static ES_EventTyp_t bumpHeldType = FRONT_BUMPED;  // bumpers: which bumper (FRONT_ or BACK_BUMPED)
static uint8_t shotAligning = FALSE;    // v2: tower triggered, lining FC and BC up before the shot
// v3: small tank turns until FC and BC line up. First turn SHOT_SWEEP_MS, then it turns back
// the other way for 2 x SHOT_SWEEP_MS (through the start heading and as far the other side),
// and so on, so it stays near where it stopped. Shoots once lined up, or after SHOT_ALIGN_MAX_MS.
#define SHOT_ALIGN_MAX_MS  3000
#define SHOT_SWEEP_MS      300
#define SHOT_SWEEP_TIMER   SHOOT_TEST_TIMER  // timer 7: only used in test mode
// v4: after the shot (servo down, flywheels off) stay stopped this long, then follow again
#define POST_SHOT_WAIT_MS  2000
static uint8_t postShotWait = FALSE;
// v6: tower triggered: drive straight at PRE_SHOT_SPEED for PRE_SHOT_MS, then brake and shoot.
// v7: in the travel direction: CW forward, CCW backward (the way it is going). 0.15 s (was 0.5).
#define PRE_SHOT_SPEED     50       // power, both wheels (40 is the stall limit)
#define PRE_SHOT_MS        150
#define PRE_SHOT_CCW_MS    5        // v21: going CCW: reverse this long, then shoot
static uint8_t preShotDrive = FALSE;
// v9: 180 tank turn so the shooter faces the inside of the field for the shot, then turns back.
//   pre-shot drive -> tank turn 180 (TURN180_FIRST_LEFT) -> shot -> tank turn 180 the other way
//   -> POST_SHOT_WAIT_MS -> path following resumes (same heading as before, so CW/CCW unchanged).
// v10: each turn is timed only: right motor +TURN180_SPEED, left motor -TURN180_SPEED for
// TURN180_MS (the turn back: the other way round). Tape is ignored during the turns.
#define TURN180_SPEED       60              // power, each motor (opposite directions)
#define TURN180_MS          2050            // hopes beacon: was 2325. turn time (beacon_3x v5: 2.325 s; v26: 2.5 s; v22 was 2.15 s, v21 2 s). Too far / not far enough: change this
#define LATE_TURN180_MS     1850            // v33: late beacon 180 turn 1.85 s (v32: TURN180_MS 2.05 s)
#define TURN180_FIRST_LEFT  1               // 1: first turn left (right wheel fwd, left back), back right. 0: opposite
// v11: only the first turn: rotate 3 s, stop, shoot, stop 2 s, follow (no turn back)
// v17: Z-11 (tower) = v8 shot, no turns. W6 (beacon) = drive, turn, shoot, turn back, follow.
static uint8_t beaconRun = FALSE;           // TRUE: this shot came from the beacon (W6)
static uint8_t turnPhase = 0;              // 0 none, 1 turning to face in, 2 turning back (unused in v11)
// v21 (beacon_shoot v9 spin): beacon = brake where it is (no 0.15 s drive), turn 2 s, shoot
// SHOTS_PER_BEACON full shooter cycles, turn back 2 s, follow. Z-11 unchanged (v8).
#define SHOTS_PER_BEACON    3       // hopes beacon: was 2
static uint8_t shotsDone = 0;              // shooter cycles fired in this beacon run
// beacon_3x (2026-11-25, from v26): the beacon run only starts once the beacon has gone on
// BEACON_HITS_NEEDED times within BEACON_WINDOW_MS (each hit = one BEACON_SEEN: W6 must drop
// below 400 and come back to 1023). Then: turn 180, shoot twice, turn back, follow. Only ONCE:
// after that the beacon is ignored for good and only the towers (Z-11) shoot.
#define BEACON_HITS_NEEDED  3       // hopes beacon x3: three hits of 700+ start the run
#define BEACON_WINDOW_MS    750     // hopes beacon: all hits within 0.75 s (was 2000)
static uint32_t beaconHitTime[BEACON_HITS_NEEDED];  // times of the last hits (oldest first)
static uint8_t beaconHits = 0;             // hits stored (up to BEACON_HITS_NEEDED)
static uint8_t beaconPending = FALSE;      // 3 hits seen, run starts as soon as it can
static uint8_t beaconUsed = FALSE;         // beacon run started: beacon ignored from now on
static uint8_t beaconAlign = FALSE;        // v2: shotAligning after the beacon turn back
static uint8_t towerAlign = FALSE;         // towerfresh: shotAligning after a tower shot
// tower1s: a tower shot can't start again within TOWER_REPEAT_MS of the last tower trigger
#define TOWER_REPEAT_MS 1000
static uint8_t towerEverFired = FALSE;     // tower1s: a tower shot has been triggered once
static uint32_t lastTowerFire = 0;         // tower1s: time of the last accepted tower trigger

// hunt360 (2026-12-02): new start. At power-up it spins 360 (left, TURN180_SPEED) looking for
// the beacon (W6, one BEACON_SEEN = 700+). Seen: keep turning the same way HUNT_TURN1_MS, stop,
// shoot; turn HUNT_TURN2_MS, shoot; turn HUNT_TURN2_MS, shoot. Then the follow's normal start
// (3 s wait, then search / path following). Not seen after a full 360: straight to the follow
// start. The beacon is never looked at again after the start (beaconUsed set at power-up).
#define HUNT_360_MS         10000   // v6: spin looking for the beacon for 10 s (was one 360 = 4.1 s)
#define HUNT_STOP_MS        1000    // v9: 1 s (was 250). v8: beacon seen -> stop this long, then the opposite-way turn
#define HUNT_TURN1_MS       1900    // v10: 1.9 s (was 2500). v9: 2.5 s (was 3000). v8: 3 s (was 2500). v6: was 3000 (v5), 1800. after the beacon is seen: turn this long (opposite way), 1st shot
#define HUNT_TURN2_MS       200     // 2shots_turn02: 0.2 s turn before the 3rd shot only (2nd shot = no turn). v19: 0.12 s (was 150)
#define HUNT_TURN3_MS       100     // hunt_4shots v3: 0.1 s turn before the 3rd AND the 4th shot
#define HUNT_SHOTS          4       // hunt_4shots: was 3
#define HUNT_NONE           0
#define HUNT_SPIN           1       // spinning 360, looking for the beacon
#define HUNT_TURN           2       // timed turn before a shot
#define HUNT_SHOOT          3       // shooter cycle running
#define HUNT_STOP           4       // v8: stopped after the beacon, before the opposite-way turn
static uint8_t huntPhase = HUNT_NONE;
static uint8_t huntShots = 0;              // shots fired in the hunt
// v25 latebeacon (2026-12-03): no beacon in the 10 s start spin -> armed. The first beacon
// (BEACON_SEEN) after that, at any time, does the exact same hunt shot: stop HUNT_STOP_MS,
// opposite-way turn HUNT_TURN1_MS, shoot, 0.12 s shifts, 3 shots, then the follow's start
// (3 s wait, then search). Once only. If a tower shot is in progress it finishes first.
static uint8_t lateBeaconArmed = FALSE;    // start spin found no beacon: watch for it
static uint8_t lateBeaconPending = FALSE;  // beacon seen, late hunt starts as soon as it can
static uint8_t lateHuntTurn180 = FALSE;    // v32: late hunt: first turn = full 180 (TURN180_MS)

static void HuntSpin(void)
{
    if (TURN180_FIRST_LEFT) {
        Robot_SetMotors(-TURN180_SPEED, TURN180_SPEED);     // left back, right forward
    } else {
        Robot_SetMotors(TURN180_SPEED, -TURN180_SPEED);
    }
}

// Hunt over (shots done or no beacon): hand the follow its ES_INIT (3 s wait, then search)
static void HuntEnd(const char *why)
{
    ES_Event e;

    RobotTimer_Stop(SHOOT_TIMER);
    Robot_Stop();
    huntPhase = HUNT_NONE;
    Harness_LogState("SH", why);
    e.EventType = ES_INIT;
    e.EventParam = 0;
    RunCornerTest(e);
}

// hunt360: every event goes here while huntPhase != HUNT_NONE. Tape and bumpers are ignored
// (the follow's 3 s start wait ignores them too).
static void RunHunt(ES_Event ThisEvent)
{
    switch (huntPhase) {
    case HUNT_SPIN:
        if (ThisEvent.EventType == BEACON_SEEN) {
            huntShots = 0;
            // v8: stop first, then turn the OPPOSITE way to the spin (HUNT_STOP below)
            Robot_Stop();
            huntPhase = HUNT_STOP;
            RobotTimer_Start(SHOOT_TIMER, HUNT_STOP_MS);
            Harness_LogState("SH", "Hunt_beacon_stop");
        } else if (RobotTimer_Expired(ThisEvent, SHOOT_TIMER)) {
            // v11: no CR-only: same startup search as cwturn_bumpers (FC+BC line -> follow, CR -> CW)
            lateBeaconArmed = TRUE;     // v25: beacon seen later -> same hunt shot
            HuntEnd("Hunt_no_beacon_10s");
        }
        break;
    case HUNT_STOP:
        if (RobotTimer_Expired(ThisEvent, SHOOT_TIMER)) {
            huntPhase = HUNT_TURN;
            // v4: the turn after the beacon goes the OPPOSITE way to the spin
            if (TURN180_FIRST_LEFT) {
                Robot_SetMotors(TURN180_SPEED, -TURN180_SPEED);     // left forward, right back
            } else {
                Robot_SetMotors(-TURN180_SPEED, TURN180_SPEED);
            }
            // v32: late beacon (after the spin): full 180 the opposite way (TURN180_MS)
            if (lateHuntTurn180) {
                lateHuntTurn180 = FALSE;
                RobotTimer_Start(SHOOT_TIMER, LATE_TURN180_MS);
                Harness_LogState("SH", "Late_hunt_turn180_opposite");
            } else {
                RobotTimer_Start(SHOOT_TIMER, HUNT_TURN1_MS);
                Harness_LogState("SH", "Hunt_turn_opposite_1.9s");
            }
        }
        break;
    case HUNT_TURN:
        if (RobotTimer_Expired(ThisEvent, SHOOT_TIMER)) {
            Robot_Stop();
            huntPhase = HUNT_SHOOT;
            Shooter_Start();
            Harness_LogState("SH", "Hunt_shoot");
        }
        break;
    case HUNT_SHOOT:
        if (RunShooter(ThisEvent).EventType == SHOOT_DONE) {
            huntShots++;
            if (huntShots >= HUNT_SHOTS) {
                // v11: no CR-only: same startup search as cwturn_bumpers (FC+BC line -> follow, CR -> CW)
                HuntEnd("Hunt_done_4_shots");
            } else if (huntShots == 1) {
                // 2shots_turn02: 2nd shot right away, same spot (no turn)
                Shooter_Start();
                Harness_LogState("SH", "Hunt_shoot_again");
            } else {
                // v12: 0.2 s shifts go the opposite way to the spin (was HuntSpin())
                if (TURN180_FIRST_LEFT) {
                    Robot_SetMotors(TURN180_SPEED, -TURN180_SPEED);     // left forward, right back
                } else {
                    Robot_SetMotors(-TURN180_SPEED, TURN180_SPEED);
                }
                huntPhase = HUNT_TURN;
                if (huntShots == 2) {
                    RobotTimer_Start(SHOOT_TIMER, HUNT_TURN3_MS);   // hunt_4shots v2: before the 3rd shot: 0.1 s
                    Harness_LogState("SH", "Hunt_turn_0.1s");
                } else {
                    RobotTimer_Start(SHOOT_TIMER, HUNT_TURN3_MS);   // hunt_4shots v3: before the 4th shot: 0.1 s too
                    Harness_LogState("SH", "Hunt_turn_0.1s");
                }
            }
        }
        break;
    default:
        break;
    }
}

// One beacon hit: keep the last 3 times; TRUE when the 3rd one is within 2 s of the 1st
static uint8_t BeaconHit(void)
{
    uint32_t now = ES_Timer_GetTime();
    uint8_t i;

    if (beaconHits < BEACON_HITS_NEEDED) {
        beaconHitTime[beaconHits++] = now;
    } else {
        for (i = 1; i < BEACON_HITS_NEEDED; i++) {
            beaconHitTime[i - 1] = beaconHitTime[i];
        }
        beaconHitTime[BEACON_HITS_NEEDED - 1] = now;
    }
    return (beaconHits == BEACON_HITS_NEEDED) && ((now - beaconHitTime[0]) <= BEACON_WINDOW_MS);
}

/**
 * @Function InitTopHSM(uint8_t Priority)
 * @brief Called by the framework at start-up; posts ES_INIT to itself. */
uint8_t InitTopHSM(uint8_t Priority)
{
    MyPriority = Priority;
    return ES_PostToService(MyPriority, INIT_EVENT);
}

/**
 * @Function PostTopHSM(ES_Event ThisEvent)
 * @brief TapeService posts TAPE_CHANGED here; the event checkers post FRONT_BUMPED and
 *        TOWER_TAPE_SEEN; timers 2-4, 6 and 7 post their timeouts here. */
uint8_t PostTopHSM(ES_Event ThisEvent)
{
    return ES_PostToService(MyPriority, ThisEvent);
}

#ifdef SHOOT_TEST_TIMED

/**
 * @Function RunTopHSM(ES_Event ThisEvent)
 * @brief TEST MODE: drive motors braked the whole time, shooter fires once after 3 s. */
ES_Event RunTopHSM(ES_Event ThisEvent)
{
    ES_Event ret;

    ret.EventType = ES_NO_EVENT;
    ret.EventParam = 0;

    if (ThisEvent.EventType == ES_INIT) {
        Robot_Stop();                   // drive motors: brake, and they stay that way
        if (Robot_WasBrownout) {
            LED_SetBank(LED_BANK3, 0x0F);   // all four lit: the board reset from a brownout
        }
        RobotTimer_Start(SHOOT_TEST_TIMER, SHOOT_TEST_DELAY_MS);
        Harness_LogState("SH", "Test_wait_3s_drive_off");
    } else if (RobotTimer_Expired(ThisEvent, SHOOT_TEST_TIMER)) {
        ServoCycle_Start();             // v5: servo slow up, hold 5 s, slow down, forever
    } else {
        ServoCycle_Run(ThisEvent);      // only the shooter timer moves it
    }
    // tape changes, bumper: ignored in the test
    return ret;
}

#else

// The shot is over: the follow carries on, then gets what happened while it was paused
static void ResumeFollow(void)
{
    ES_Event e;
    uint8_t m = Tape_GetMask();

    CornerTest_Resume();
    if (m != lastMaskToFollow) {
        lastMaskToFollow = m;
        e.EventType = TAPE_CHANGED;
        e.EventParam = m;
        followGotEvent = TRUE;          // statelog: the follow gets the latest mask now
        RunCornerTest(e);
    }
    if (bumpHeld) {
        bumpHeld = FALSE;
        e.EventType = bumpHeldType;     // bumpers: the last bumper pressed (front or back)
        e.EventParam = 0;
        RunCornerTest(e);
    }
}

// towerfresh: after a tower shot: same as ResumeFollow, but if the follow was driving the
// line it restarts fresh (steering + FC recovery cleared, like after a corner turn)
static void ResumeFollowTower(void)
{
    ES_Event e;
    uint8_t m = Tape_GetMask();

    CornerTest_ResumeFresh();
    if (m != lastMaskToFollow) {
        lastMaskToFollow = m;
        e.EventType = TAPE_CHANGED;
        e.EventParam = m;
        followGotEvent = TRUE;          // statelog: the follow gets the latest mask now
        RunCornerTest(e);
    }
    if (bumpHeld) {
        bumpHeld = FALSE;
        e.EventType = bumpHeldType;     // bumpers: the last bumper pressed (front or back)
        e.EventParam = 0;
        RunCornerTest(e);
    }
}

// v9: phase 1 = first turn (face in), phase 2 = turn back the other way
static void StartTurn180(uint8_t phase)
{
    uint8_t left = (phase == 1) ? TURN180_FIRST_LEFT : !TURN180_FIRST_LEFT;

    turnPhase = phase;
    if (left) {
        Robot_SetMotors(-TURN180_SPEED, TURN180_SPEED);     // left back, right forward
    } else {
        Robot_SetMotors(TURN180_SPEED, -TURN180_SPEED);     // left forward, right back
    }
    RobotTimer_Start(SHOOT_TIMER, TURN180_MS);
    Harness_LogState("SH", (phase == 1) ? "Turn180_face_in" : "Turn180_back");
}

static void EndTurn180(const char *why)
{
    uint8_t phase = turnPhase;

    RobotTimer_Stop(SHOOT_TIMER);
    Robot_Stop();
    turnPhase = 0;
    Harness_LogState("SH", why);
    if (phase == 1) {
        shotsDone = 0;
        Shooter_Start();                // facing in: shoot
    } else {
        beaconRun = FALSE;
        // beacon_3x v2: back on the track: line FC and BC up on the tape first (small tank
        // turns, same as the v3 shot align, max SHOT_ALIGN_MAX_MS), then follow again
        if (CornerTest_ShotAlignStart()) {
            ResumeFollow();             // already lined up
        } else {
            shotAligning = TRUE;
            beaconAlign = TRUE;
            RobotTimer_Start(SHOOT_TIMER, SHOT_ALIGN_MAX_MS);
            RobotTimer_Start(SHOT_SWEEP_TIMER, SHOT_SWEEP_MS);
            Harness_LogState("SH", "Beacon_back_align_FC_BC");
        }
    }
}

// beacon_3x v2: shotAligning is over: after the beacon turn back -> follow; tower -> shoot
static void AlignDone(void)
{
    shotAligning = FALSE;
    if (towerAlign) {
        towerAlign = FALSE;
        ResumeFollowTower();
    } else if (beaconAlign) {
        beaconAlign = FALSE;
        ResumeFollow();
    } else {
        Shooter_Start();
    }
}

// beacon_3x: 3 hits in 2 s seen and nothing else running: brake, turn, 2 shots, turn back
static void StartBeaconRun(void)
{
    beaconPending = FALSE;
    beaconUsed = TRUE;                  // the one and only beacon run
    beaconRun = TRUE;
    CornerTest_Pause();                 // freeze the follow (timers, motor command)
    Robot_Stop();                       // v21: beacon spin starts right here (no pre-shot drive)
    StartTurn180(1);
}

// v25: late beacon: same as the hunt from the beacon on (stop, opposite turn, 3 shots, restart)
static void StartLateHunt(void)
{
    lateBeaconPending = FALSE;
    CornerTest_Pause();                 // freeze the follow's timers (it restarts with ES_INIT)
    bumpHeld = FALSE;
    huntShots = 0;
    lateHuntTurn180 = TRUE;             // v32: turn 180 opposite way (not 1.9 s)
    Robot_Stop();
    huntPhase = HUNT_STOP;
    RobotTimer_Start(SHOOT_TIMER, HUNT_STOP_MS);
    Harness_LogState("SH", "Late_beacon_stop");
}

static uint8_t LateHuntCanStart(void)
{
    return lateBeaconPending && !preShotDrive && (turnPhase == 0) && !postShotWait
            && !shotAligning && !Shooter_Busy();
}

static uint8_t BeaconCanStart(void)
{
    return beaconPending && CornerTest_CanPause() && !Shooter_LockedOut();
}

/* statelog: did the follow get this event? If a tape change that moved a corner sensor (CR or
 * RB) is held back (shot, turn, hunt...), log it: the follow never sees that corner. */
static uint8_t lastTopMask = 0;

static const char *HeldBy(void)
{
    if (huntPhase != HUNT_NONE) return "hunt";
    if (preShotDrive) return "pre_shot_drive";
    if (turnPhase != 0) return "turn180";
    if (postShotWait) return "post_shot_wait";
    if (shotAligning) return "shot_align";
    if (Shooter_Busy()) return "shooter";
    return "top";
}

static ES_Event RunTopHSMInner(ES_Event ThisEvent);

/**
 * @Function RunTopHSM(ES_Event ThisEvent)
 * @brief Shooter while it is busy, otherwise the perimeter follow (CornerTest.c). */
ES_Event RunTopHSM(ES_Event ThisEvent)
{
    ES_Event ret;
    const char *who = HeldBy();
    uint8_t cornerChanged = FALSE;

    if (ThisEvent.EventType == TAPE_CHANGED) {
        uint8_t m = (uint8_t) ThisEvent.EventParam;

        cornerChanged = ((m ^ lastTopMask) & ((1 << CR_BIT) | (1 << RB_BIT))) ? TRUE : FALSE;
        lastTopMask = m;
    }
    followGotEvent = FALSE;
    ret = RunTopHSMInner(ThisEvent);
    if (cornerChanged && !followGotEvent) {
        Harness_LogHeld(who, (uint8_t) ThisEvent.EventParam);
    }
    return ret;
}

static ES_Event RunTopHSMInner(ES_Event ThisEvent)
{
    ES_Event ret;

    ret.EventType = ES_NO_EVENT;
    ret.EventParam = 0;

    if ((ThisEvent.EventType == ES_INIT) && !Robot_WasBrownout) {
        // hunt360: spin 360 looking for the beacon before the follow starts
        beaconUsed = TRUE;              // beacon runs during the follow: never
        huntPhase = HUNT_SPIN;
        HuntSpin();
        RobotTimer_Start(SHOOT_TIMER, HUNT_360_MS);
        Harness_LogState("SH", "Hunt_spin_10s");
        return ret;
    }
    if (ThisEvent.EventType == ES_INIT) {
        beaconUsed = TRUE;              // brownout reset mid-run: no hunt, no beacon
    }
    if (huntPhase != HUNT_NONE) {
        RunHunt(ThisEvent);
        return ret;
    }

    if ((ThisEvent.EventType == BEACON_SEEN) && lateBeaconArmed) {
        // v25: first beacon after a start spin that found none
        // v31: once only (as v28): after this, beacon ignored forever
        lateBeaconArmed = FALSE;
        lateBeaconPending = TRUE;
        if (LateHuntCanStart()) {
            StartLateHunt();
        }
        return ret;
    }

    if (ThisEvent.EventType == BEACON_SEEN) {
        // beacon_3x: just count it (at any time). 3 hits within 2 s -> beacon run pending.
        if (!beaconUsed && !beaconPending && BeaconHit()) {
            beaconPending = TRUE;
            Harness_LogState("SH", "Beacon_3_hits_in_2s");
        }
        if (!BeaconCanStart() || preShotDrive || (turnPhase != 0) || postShotWait
                || shotAligning || Shooter_Busy()) {
            return ret;                 // not now (or not yet 3 hits): the follow never sees it
        }
        StartBeaconRun();
        return ret;
    }

    if (preShotDrive) {
        // v6: driving forward PRE_SHOT_MS before the shot; the follow stays paused
        if ((ThisEvent.EventType == FRONT_BUMPED) || (ThisEvent.EventType == BACK_BUMPED)) {
            bumpHeld = TRUE;
            bumpHeldType = ThisEvent.EventType;
        } else if (RobotTimer_Expired(ThisEvent, SHOOT_TIMER)) {
            preShotDrive = FALSE;
            if (beaconRun) {
                StartTurn180(1);        // beacon (W6): turn, then shoot
            } else {
                Shooter_Start();        // tower (Z-11): shoot right here, no turn (v8)
            }
        }
        return ret;
    }

    if (turnPhase != 0) {
        // v10: timed tank turn (TURN180_MS); the follow stays paused, tape ignored
        if ((ThisEvent.EventType == FRONT_BUMPED) || (ThisEvent.EventType == BACK_BUMPED)) {
            bumpHeld = TRUE;
            bumpHeldType = ThisEvent.EventType;
        } else if (RobotTimer_Expired(ThisEvent, SHOOT_TIMER)) {
            EndTurn180("Turn180_done_3s");
        }
        return ret;
    }

    if (postShotWait) {
        // v4: shot done, robot stopped: wait POST_SHOT_WAIT_MS, then back to path following
        if ((ThisEvent.EventType == FRONT_BUMPED) || (ThisEvent.EventType == BACK_BUMPED)) {
            bumpHeld = TRUE;
            bumpHeldType = ThisEvent.EventType;
        } else if (RobotTimer_Expired(ThisEvent, SHOOT_TIMER)) {
            postShotWait = FALSE;
            Harness_LogState("SH", "Post_shot_wait_done");
            // v27: no FC/BC align after the tower shot: follow again right away
            ResumeFollowTower();
        }
        return ret;
    }

    if (shotAligning) {
        // v2: pivoting to line FC and BC up; the follow stays paused
        if ((ThisEvent.EventType == FRONT_BUMPED) || (ThisEvent.EventType == BACK_BUMPED)) {
            bumpHeld = TRUE;
            bumpHeldType = ThisEvent.EventType;
        } else if (ThisEvent.EventType == TAPE_CHANGED) {
            uint8_t r = CornerTest_ShotAlignStep((uint8_t) ThisEvent.EventParam);

            if (r == 1) {
                RobotTimer_Stop(SHOOT_TIMER);
                RobotTimer_Stop(SHOT_SWEEP_TIMER);
                AlignDone();            // lined up (v2: follow again after the beacon)
            } else if (r == 2) {
                RobotTimer_Start(SHOT_SWEEP_TIMER, 2 * SHOT_SWEEP_MS);  // turned back: new sweep
            }
        } else if (RobotTimer_Expired(ThisEvent, SHOT_SWEEP_TIMER)) {
            CornerTest_ShotAlignFlip(); // not lined up this way: small turn the other way
            RobotTimer_Start(SHOT_SWEEP_TIMER, 2 * SHOT_SWEEP_MS);
        } else if (RobotTimer_Expired(ThisEvent, SHOOT_TIMER)) {
            RobotTimer_Stop(SHOT_SWEEP_TIMER);
            Robot_Stop();
            Harness_LogState("SH", "Shot_align_timeout");
            AlignDone();
        }
        return ret;
    }

    if (Shooter_Busy()) {
        if ((ThisEvent.EventType == FRONT_BUMPED) || (ThisEvent.EventType == BACK_BUMPED)) {
            bumpHeld = TRUE;            // the bumper only posts once per press: keep it
            bumpHeldType = ThisEvent.EventType;
        } else if (RunShooter(ThisEvent).EventType == SHOOT_DONE) {
            if (beaconRun) {
                shotsDone++;
                if (shotsDone < SHOTS_PER_BEACON) {
                    Shooter_Start();    // v21: next shot (servo down, flywheels spin up again)
                    Harness_LogState("SH", "Beacon_shoot_again");
                    return ret;
                }
                StartTurn180(2);        // beacon: turn back the opposite way, then follow
            } else {
                Robot_Stop();           // tower (v8): stay stopped 2 s after the shot
                postShotWait = TRUE;
                RobotTimer_Start(SHOOT_TIMER, POST_SHOT_WAIT_MS);
                Harness_LogState("SH", "Post_shot_wait_2s");
            }
        }
        return ret;                     // tape changes and the follow's timers wait
    }

    if (ThisEvent.EventType == TOWER_TAPE_SEEN) {
        if (!CornerTest_CanPause()) {
            Harness_LogState("SH", "Tower_ignored_start_wait");
        } else if (Shooter_LockedOut()) {
            Harness_LogState("SH", "Tower_ignored_lockout");
        } else if (towerEverFired && ((ES_Timer_GetTime() - lastTowerFire) < TOWER_REPEAT_MS)) {
            Harness_LogState("SH", "Tower_ignored_1s_window");     // tower1s
        } else {
            towerEverFired = TRUE;      // tower1s: start the 1 s window
            lastTowerFire = ES_Timer_GetTime();
            beaconRun = FALSE;          // Z-11: no turns (beacon runs start in StartBeaconRun)
            CornerTest_Pause();         // freeze the follow (timers, motor command)
            // v5: no tank turn. v6: drive PRE_SHOT_MS first, then the shot.
            // v7: travel direction: forward going CW, backward going CCW
            // beacon_3x v3: going CCW: no 0.15 s drive, shoot right where it stopped
            // v21: going CCW: reverse PRE_SHOT_CCW_MS (5 ms), then shoot
            if (CornerTest_Reversed()) {
                // ccw_noreverse: no 5 ms reverse: shoot right away (Shooter_Start brakes the drive)
                Shooter_Start();        // tower (Z-11): shoot right here, no turn (v8)
                Harness_LogState("SH", "Tower_CCW_shoot_now");
                return ret;
            } else {
                Robot_SetMotors(PRE_SHOT_SPEED, PRE_SHOT_SPEED);
            }
            preShotDrive = TRUE;
            RobotTimer_Start(SHOOT_TIMER, PRE_SHOT_MS);
            Harness_LogState("SH", "Pre_shot_forward");
        }
        return ret;
    }

    if (ThisEvent.EventType == TAPE_CHANGED) {
        lastMaskToFollow = (uint8_t) ThisEvent.EventParam;
    }
    followGotEvent = TRUE;              // statelog
    ret = RunCornerTest(ThisEvent);
    if (LateHuntCanStart()) {
        StartLateHunt();                // v25: beacon came during a tower shot: go now
        return ret;
    }
    if (BeaconCanStart()) {
        // beacon_3x: 3 hits came while it was busy (shot, start wait, lockout): go now,
        // after the follow has had this event (so it never misses a timer or tape change)
        StartBeaconRun();
    }
    return ret;
}

#endif /* SHOOT_TEST_TIMED */
