/*
 * File: EventCheckers.h
 *
 * Event checker for the perimeter test build (design 4.4):
 *   CheckBattery - BATTERY_LOW once, after the battery reads low for 1 s
 *   CheckBumper  - FRONT_BUMPED once per front bumper press
 *   CheckTowerTape - TOWER_TAPE_SEEN once each time the tower sensor (Z-11) hits tape
 *
 * Remember that EventCheckers should only return TRUE when an event has occured,
 * and that the event is a TRANSITION between two detectable differences.
 */

#ifndef EVENTCHECKERS_H
#define	EVENTCHECKERS_H

/*******************************************************************************
 * PUBLIC #INCLUDES                                                            *
 ******************************************************************************/

#include "ES_Configure.h"   // defines ES_Event, INIT_EVENT, ENTRY_EVENT, and EXIT_EVENT
#include "BOARD.h"

/*******************************************************************************
 * PUBLIC FUNCTION PROTOTYPES                                                  *
 ******************************************************************************/

uint8_t CheckBattery(void);
uint8_t CheckBumper(void);     // FRONT_BUMPED once per press (Z-03 or Z-04, debounced)
uint8_t CheckBackBumper(void); // BACK_BUMPED once per press (Z-05 or Z-07, debounced)
uint8_t CheckTowerTape(void);  // TOWER_TAPE_SEEN once each time Z-11 goes onto the tower tape
uint8_t CheckBeacon(void);     // BEACON_SEEN once each time the beacon detector (W6) goes on

#endif	/* EVENTCHECKERS_H */
