/** @file isaev_plant.h
 *  Simulated marking installation with independent actuator/sensor interfaces.
 */
#ifndef ISAEV_PLANT_H
#define ISAEV_PLANT_H
#include "isaev_marking.h"

typedef struct IsaevMarkingPlant {
    unsigned int consecutive_ticks;
    int item_present;
    int item_aligned;
    int item_marked;
    int inspection_completed;
    int item_released;
    int fail_quality;
} IsaevMarkingPlant;

/** Reset the simulated equipment and optionally fail quality control. */
void isaev_plant_reset(IsaevMarkingPlant *plant, int fail_quality);
/** Advance physical equipment once and report an event when a sensor changes. */
IsaevMarkingEvent isaev_plant_tick(IsaevMarkingPlant *plant, IsaevMarkingCommands commands);

#endif
