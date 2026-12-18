#include "isaev_marking.h"
#include "isaev_plant.h"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <stdio.h>

static void isaev_test_equivalence(void)
{
    unsigned int mask;
    int state;
    int event;
    unsigned int coverage[32] = {0U};
    unsigned int reached = 0U;
    assert(isaev_marking_transition_count() <= 32U);
    for (state = 0; state < ISA_MARKING_STATE_COUNT; ++state) {
        for (event = 0; event < ISA_MARKING_EVENT_COUNT; ++event) {
            IsaevMarkingState before = (IsaevMarkingState)state;
            IsaevMarkingEvent signal = (IsaevMarkingEvent)event;
            IsaevMarkingState a = isaev_switch_step(before, signal);
            IsaevMarkingState b = isaev_table_step(before, signal);
            IsaevMarkingState c = isaev_pattern_step(before, signal);
            assert((a == b) && (b == c));
        }
    }
    for (mask = 0U; mask < isaev_marking_transition_count(); ++mask) {
        IsaevMarkingState from;
        IsaevMarkingState to;
        IsaevMarkingEvent signal;
        assert(isaev_marking_transition_at(mask, &from, &signal, &to));
        assert(isaev_switch_step(from, signal) == to);
        coverage[mask] = 1U;
    }
    for (mask = 0U; mask < isaev_marking_transition_count(); ++mask) {
        reached += coverage[mask];
    }
    assert(reached == isaev_marking_transition_count());
    (void)printf("coverage=%u/%u transitions\n", reached,
                 isaev_marking_transition_count());
}

static void isaev_test_plant(int fail_quality)
{
    IsaevMarkingPlant plant;
    IsaevMarkingState a = ISA_IDLE;
    IsaevMarkingState b = ISA_IDLE;
    IsaevMarkingState c = ISA_IDLE;
    IsaevMarkingEvent event = ISA_EV_START;
    unsigned int tick;
    int finished = 0;
    isaev_plant_reset(&plant, fail_quality);
    for (tick = 0U; tick < 40U; ++tick) {
        IsaevMarkingCommands output_a;
        IsaevMarkingCommands output_b;
        a = isaev_switch_step(a, event);
        b = isaev_table_step(b, event);
        c = isaev_pattern_step(c, event);
        assert((a == b) && (b == c));
        output_a = isaev_marking_commands(a);
        output_b = isaev_marking_commands(b);
        assert(output_a.belt == output_b.belt);
        if ((fail_quality != 0) && (a == ISA_FAULT)) {
            finished = 1;
            break;
        }
        if ((fail_quality == 0) && (a == ISA_CONFIRM)) {
            finished = 1;
            break;
        }
        event = isaev_plant_tick(&plant, output_a);
    }
    assert(finished != 0);
}

int main(void)
{
    isaev_test_equivalence();
    isaev_test_plant(0);
    isaev_test_plant(1);
    (void)puts("PASS: three implementations have identical states and outputs");
    return 0;
}
