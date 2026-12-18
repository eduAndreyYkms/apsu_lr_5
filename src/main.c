#include "isaev_marking.h"
#include "isaev_plant.h"
#include <stdio.h>

int main(void)
{
    IsaevMarkingPlant plant;
    IsaevMarkingState state = ISA_IDLE;
    IsaevMarkingEvent event = ISA_EV_START;
    unsigned int tick;
    isaev_plant_reset(&plant, 0);
    for (tick = 0U; tick < 30U; ++tick) {
        IsaevMarkingCommands outputs;
        state = isaev_switch_step(state, event);
        outputs = isaev_marking_commands(state);
        (void)printf("tick=%u state=%s outputs=%d%d%d%d event=%d\n", tick,
                     isaev_marking_state_name(state), outputs.belt, outputs.clamp,
                     outputs.marker, outputs.ejector, (int)event);
        event = isaev_plant_tick(&plant, outputs);
    }
    return 0;
}
