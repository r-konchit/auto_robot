/*
 * File: CornerTest.h
 *
 * Line following with corners. Set the robot on a straight part of the line
 * (FC and BC on the tape), reset, and it follows the line with the same
 * straight-line correction as StraightTest, notices a 90 degree corner in
 * either direction, turns onto the next line and keeps going.
 *
 * TopHSM.c hands it every event.
 */

#ifndef CORNERTEST_H
#define CORNERTEST_H

#include "ES_Configure.h"
#include "ES_Framework.h"

ES_Event RunCornerTest(ES_Event ThisEvent);

// Shooter build: freeze / unfreeze the whole follow (timers keep their time left, motors saved)
void CornerTest_SetCrOnly(uint8_t on); // hunt360 v2: search waits for a corner sensor only
uint8_t CornerTest_CanPause(void);     // FALSE during the 3 s start wait
void CornerTest_Pause(void);
void CornerTest_Resume(void);
void CornerTest_ResumeFresh(void);             // towerfresh: resume; if driving the line, fresh restart

// v2: line FC and BC up before the shot (follow paused). TRUE = lined up / stopped: shoot now.
uint8_t CornerTest_ShotAlignStart(void);         // starts the pivot (FALSE) or says done (TRUE)
uint8_t CornerTest_ShotAlignStep(uint8_t mask);  // each new mask: 1 done, 2 turned back, 0 keep going
void CornerTest_ShotAlignFlip(void);             // v3: sweep ran out: tank turn the other way
uint8_t CornerTest_Reversed(void);               // v7: TRUE = going CCW (driving backward)

#endif /* CORNERTEST_H */
