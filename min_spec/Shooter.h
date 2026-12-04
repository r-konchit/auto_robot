/*
 * File: Shooter.h
 *
 * Shooter FSM (2026-11-19). The tower tape sensor on Z-11 starts it (TOWER_TAPE_SEEN from
 * EventCheckers.c). TopHSM pauses the perimeter follow (CornerTest_Pause), runs this FSM,
 * and when it returns SHOOT_DONE resumes the follow exactly where it stopped.
 *
 *   Idle      flywheels off, servo down
 *   Spinup    drive motors braked, flywheels ON (Darlington, Z-06), servo still down,
 *             SHOOT_SPINUP_MS so the wheels are up to speed before the ball gets there
 *   Feed      servo up SERVO_FEED_DEG (Z-08): the ball rolls into the flywheels.
 *             Flywheels stay on SHOOT_FEED_MS
 *   Hold      flywheels OFF, servo still up, SHOOT_HOLD_MS (5 s)
 *   -> servo down, SHOOT_DONE: the robot keeps following the perimeter
 *
 * Pins and numbers to tune are at the top of Shooter.c.
 */

#ifndef SHOOTER_H
#define SHOOTER_H

#include "ES_Configure.h"
#include "ES_Framework.h"

// Pins: Darlington output low (flywheels off), servo on Z-08 to the down position,
// tower tape sensor input. Call from Robot_Init (after BOARD_Init).
void Shooter_Init(void);

// TRUE from Shooter_Start until RunShooter returns SHOOT_DONE
uint8_t Shooter_Busy(void);

// TRUE for SHOOT_LOCKOUT_MS after a shot: a new tower trigger is ignored
uint8_t Shooter_LockedOut(void);

// Brake the drive motors, flywheels on, start the spin-up timer
void Shooter_Start(void);

// Every event while Shooter_Busy(). Returns SHOOT_DONE when the shot is over
// (servo commanded down), ES_NO_EVENT otherwise.
ES_Event RunShooter(ES_Event ThisEvent);

// v5 test (SHOOT_TEST_TIMED): servo slowly up, hold 3 s, slowly down, rest, forever
void ServoCycle_Start(void);
void ServoCycle_Run(ES_Event ThisEvent);

#endif /* SHOOTER_H */
