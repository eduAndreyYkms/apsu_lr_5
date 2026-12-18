#include "isaev_plant.h"
#include <stddef.h>
#include <string.h>

void isaev_plant_reset(IsaevMarkingPlant *plant, int fail_quality)
{
    if (plant != NULL) {
        (void)memset(plant, 0, sizeof(*plant));
        plant->fail_quality = (fail_quality != 0);
    }
}

IsaevMarkingEvent isaev_plant_tick(IsaevMarkingPlant *plant, IsaevMarkingCommands commands)
{
    if (plant == NULL) {
        return ISA_EV_NONE;
    }
    ++plant->consecutive_ticks;
    if ((commands.belt != 0) && (plant->item_present == 0) &&
        (plant->consecutive_ticks >= 2U)) {
        plant->item_present = 1;
        plant->consecutive_ticks = 0U;
        return ISA_EV_PACK_AT_GATE;
    }
    if ((commands.clamp != 0) && (commands.marker == 0) &&
        (plant->item_present != 0) && (plant->item_aligned == 0) &&
        (plant->consecutive_ticks >= 2U)) {
        plant->item_aligned = 1;
        plant->consecutive_ticks = 0U;
        return ISA_EV_ALIGNED;
    }
    if ((commands.marker != 0) && (plant->item_aligned != 0) &&
        (plant->item_marked == 0) && (plant->consecutive_ticks >= 2U)) {
        plant->item_marked = 1;
        plant->consecutive_ticks = 0U;
        return ISA_EV_MARKED;
    }
    if ((commands.clamp != 0) && (commands.marker == 0) &&
        (plant->item_marked != 0) && (plant->inspection_completed == 0) &&
        (plant->consecutive_ticks >= 2U)) {
        plant->inspection_completed = 1;
        plant->consecutive_ticks = 0U;
        return (plant->fail_quality != 0) ? ISA_EV_QA_FAIL : ISA_EV_QA_PASS;
    }
    if ((commands.ejector != 0) && (plant->inspection_completed != 0) &&
        (plant->item_released == 0) && (plant->consecutive_ticks >= 2U)) {
        plant->item_released = 1;
        plant->consecutive_ticks = 0U;
        return ISA_EV_EXIT_CLEAR;
    }
    if ((commands.belt == 0) && (commands.clamp == 0) &&
        (commands.marker == 0) && (commands.ejector == 0) &&
        (plant->item_released != 0) && (plant->consecutive_ticks >= 2U)) {
        plant->item_released = 0;
        plant->item_present = 0;
        plant->item_aligned = 0;
        plant->item_marked = 0;
        plant->inspection_completed = 0;
        plant->consecutive_ticks = 0U;
        return ISA_EV_OPERATOR_ACK;
    }
    if (plant->consecutive_ticks > 2U) {
        plant->consecutive_ticks = 2U;
    }
    return ISA_EV_NONE;
}
