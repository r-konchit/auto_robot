/*
 * File:   EventCheckers.c
 *
 * Event checker for the perimeter test build (from TemplateEventChecker.c).
 */

/*******************************************************************************
 * MODULE #INCLUDE                                                             *
 ******************************************************************************/

#include "ES_Configure.h"
#include "ES_Framework.h"
#include "EventCheckers.h"
#include "ES_Events.h"
#include <xc.h>             // PORTE/PORTF bits for the bumper pins
#include "AD.h"
#include "Robot.h"
#include "TopHSM.h"

/*******************************************************************************
 * MODULE #DEFINES                                                             *
 ******************************************************************************/

#define BATTERY_LOW_HOLD_MS 1000

/*******************************************************************************
 * PRIVATE MODULE VARIABLES                                                    *
 ******************************************************************************/

static uint8_t batteryLowPosted = FALSE;
static uint8_t batteryWasLow = FALSE;
static uint32_t batteryLowSince = 0;

static uint8_t bumpRaw = FALSE;        // last raw reading (TRUE = pressed)
static uint8_t bumpStable = FALSE;     // accepted (debounced) state
static uint32_t bumpRawSince = 0;      // when the raw reading last changed

static uint8_t backRaw = FALSE;        // bumpers: back bumper (Z-05 / Z-07), same debounce
static uint8_t backStable = FALSE;
static uint32_t backRawSince = 0;

static uint8_t towerRaw = FALSE;       // tower tape sensor (Z-11), same debounce as the bumper
static uint8_t towerStable = FALSE;
static uint32_t towerRawSince = 0;

/*******************************************************************************
 * PUBLIC FUNCTIONS                                                            *
 ******************************************************************************/

/**
 * @Function CheckBattery(void)
 * @return TRUE or FALSE
 * @brief Posts BATTERY_LOW (param = mV) once, after the battery has read below
 *        BATTERY_LOW_MV for 1 s. Readings below BATTERY_ABSENT_MV mean the board
 *        is running from USB with no battery, which is not "low". */
uint8_t CheckBattery(void)
{
    ES_Event thisEvent;
    uint16_t mv;
    uint8_t low;

#ifdef NEVER_CUT_POWER
    return FALSE;   // never react to the battery voltage
#endif
    if (batteryLowPosted) {
        return FALSE;
    }
    mv = Robot_BatteryMv();
    low = (mv > BATTERY_ABSENT_MV) && (mv < BATTERY_LOW_MV);
    if (low && !batteryWasLow) {
        batteryLowSince = ES_Timer_GetTime();
    }
    batteryWasLow = low;
    if (low && ((ES_Timer_GetTime() - batteryLowSince) >= BATTERY_LOW_HOLD_MS)) {
        batteryLowPosted = TRUE;
        thisEvent.EventType = BATTERY_LOW;
        thisEvent.EventParam = mv;
        PostTopHSM(thisEvent);
        return TRUE;
    }
    return FALSE;
}

/**
 * @Function CheckBumper(void)
 * @return TRUE or FALSE
 * @brief Posts FRONT_BUMPED once per press, after either front switch (Z-03 or Z-04)
 *        has read "pressed" for BUMP_STABLE_MS. Nothing is posted on release. Using
 *        elapsed time keeps the debounce right however often the framework calls this. */
uint8_t CheckBumper(void)
{
    ES_Event thisEvent;
    uint8_t raw = (BUMPER1_BIT == BUMPER_PRESSED) || (BUMPER2_BIT == BUMPER_PRESSED);
    uint32_t now = ES_Timer_GetTime();

    if (raw != bumpRaw) {
        bumpRaw = raw;
        bumpRawSince = now;
    }
    if ((raw != bumpStable) && ((now - bumpRawSince) >= BUMP_STABLE_MS)) {
        bumpStable = raw;
        if (raw) {
            thisEvent.EventType = FRONT_BUMPED;
            thisEvent.EventParam = 0;
            PostTopHSM(thisEvent);
            return TRUE;
        }
    }
    return FALSE;
}

/**
 * @Function CheckBackBumper(void)
 * @return TRUE or FALSE
 * @brief bumpers: posts BACK_BUMPED once per press, after either back switch (Z-05 or Z-07)
 *        has read "pressed" for BUMP_STABLE_MS. Nothing is posted on release. */
uint8_t CheckBackBumper(void)
{
    ES_Event thisEvent;
    uint8_t raw = (BACK_BUMPER1_BIT == BUMPER_PRESSED) || (BACK_BUMPER2_BIT == BUMPER_PRESSED);
    uint32_t now = ES_Timer_GetTime();

    if (raw != backRaw) {
        backRaw = raw;
        backRawSince = now;
    }
    if ((raw != backStable) && ((now - backRawSince) >= BUMP_STABLE_MS)) {
        backStable = raw;
        if (raw) {
            thisEvent.EventType = BACK_BUMPED;
            thisEvent.EventParam = 0;
            PostTopHSM(thisEvent);
            return TRUE;
        }
    }
    return FALSE;
}

/**
 * @Function CheckTowerTape(void)
 * @return TRUE or FALSE
 * @brief Posts TOWER_TAPE_SEEN once each time the tower tape sensor (Z-11) goes onto the tape,
 *        after it has read TOWER_TAPE_LEVEL for TOWER_STABLE_MS. Nothing is posted when it
 *        leaves the tape, so it must go off and back on to fire again. */
uint8_t CheckTowerTape(void)
{
    ES_Event thisEvent;
    uint8_t raw = (TOWER_TAPE_BIT == TOWER_TAPE_LEVEL);
    uint32_t now = _CP0_GET_COUNT();     // v24: core timer ticks (40 MHz)

#ifdef SHOOT_TEST_TIMED
    return FALSE;   // test mode (Robot.h): Z-11 ignored, TopHSM fires the shooter on a timer
#endif
    if (raw != towerRaw) {
        towerRaw = raw;
        towerRawSince = now;
    }
    if ((raw != towerStable) && ((now - towerRawSince) >= (TOWER_STABLE_US * CORE_TICKS_PER_US))) {
        towerStable = raw;
        if (raw) {
            thisEvent.EventType = TOWER_TAPE_SEEN;
            thisEvent.EventParam = 0;
            PostTopHSM(thisEvent);
            return TRUE;
        }
    }
    return FALSE;
}

/**
 * @Function CheckBeacon(void)
 * @return TRUE or FALSE
 * @brief v30: beacon detection = beacon_sliding_window rule. W6 is sampled every
 *        BEACON_SAMPLE_US (0.5 ms, core timer) into a BEACON_WINDOW_SAMPLES (20 = 10 ms)
 *        ring buffer. range = max - min over the window:
 *          range > BEACON_SWING_RANGE (100) -> beacon ON
 *          range < BEACON_FLAT_RANGE (20)   -> beacon OFF
 *          in between                       -> keep last state
 *        Posts BEACON_SEEN once each time it goes OFF -> ON (same event as before). */
#define BEACON_SAMPLE_US        500
#define BEACON_WINDOW_SAMPLES   20      // 20 x 0.5 ms = 10 ms
#define BEACON_FLAT_RANGE       20
#define BEACON_SWING_RANGE      100

uint8_t CheckBeacon(void)
{
    static unsigned int window[BEACON_WINDOW_SAMPLES];
    static uint8_t head = 0;
    static uint8_t filled = 0;          // samples in the window so far (until full)
    static uint8_t beaconSeen = FALSE;
    static uint8_t started = FALSE;
    static uint32_t nextSample = 0;
    ES_Event thisEvent;
    unsigned int v, minV, maxV, range;
    uint8_t i;
    uint32_t now = _CP0_GET_COUNT();

#ifdef SHOOT_TEST_TIMED
    return FALSE;
#endif
    if (started && ((int32_t) (now - nextSample) < 0)) {
        return FALSE;                   // not time for the next 0.5 ms sample yet
    }
    v = AD_ReadADPin(BEACON_AD);
    if (v > 1023) {
        return FALSE;                   // no reading yet
    }
    started = TRUE;
    nextSample = now + (BEACON_SAMPLE_US * CORE_TICKS_PER_US);

    // slide: newest sample replaces the oldest
    window[head] = v;
    head++;
    if (head >= BEACON_WINDOW_SAMPLES) {
        head = 0;
    }
    if (filled < BEACON_WINDOW_SAMPLES) {
        filled++;
        return FALSE;                   // decide only once the 10 ms window is full
    }

    // min / max over the last 10 ms
    minV = window[0];
    maxV = window[0];
    for (i = 1; i < BEACON_WINDOW_SAMPLES; i++) {
        if (window[i] < minV) minV = window[i];
        if (window[i] > maxV) maxV = window[i];
    }
    range = maxV - minV;

    if (!beaconSeen && (range > BEACON_SWING_RANGE)) {
        beaconSeen = TRUE;
        thisEvent.EventType = BEACON_SEEN;
        thisEvent.EventParam = range;
        PostTopHSM(thisEvent);
        return TRUE;
    } else if (beaconSeen && (range < BEACON_FLAT_RANGE)) {
        beaconSeen = FALSE;
    }
    return FALSE;
}
