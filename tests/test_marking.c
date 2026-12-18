#include "isaev_marking.h"
#include "isaev_plant.h"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <stdio.h>

/* Recover a shortest route from IDLE to the source of each model edge. */
static void isaev_test_transition_routes(void)
{
    int reached[ISA_MARKING_STATE_COUNT];
    IsaevMarkingState predecessor[ISA_MARKING_STATE_COUNT];
    IsaevMarkingEvent predecessor_event[ISA_MARKING_STATE_COUNT];
    IsaevMarkingState queue[ISA_MARKING_STATE_COUNT];
    unsigned int covered[32] = {0U};
    unsigned int count;
    unsigned int index;
    unsigned int first;
    unsigned int last;
    unsigned int route_length;
    IsaevMarkingState state;
    IsaevMarkingState next;
    IsaevMarkingState target;
    IsaevMarkingState from;
    IsaevMarkingEvent event;
    IsaevMarkingEvent route[ISA_MARKING_STATE_COUNT];
    IsaevMarkingState a;
    IsaevMarkingState b;
    IsaevMarkingState c;

    count = isaev_marking_transition_count();
    assert(count <= 32U);
    for (index = 0U; index < count; ++index) {
        unsigned int edge_index;
        int walk;

        assert(isaev_marking_transition_at(index, &from, &event, &target) == 1);
        for (walk = 0; walk < ISA_MARKING_STATE_COUNT; ++walk) {
            reached[walk] = 0;
        }
        reached[ISA_IDLE] = 1;
        first = 0U;
        last = 1U;
        queue[0] = ISA_IDLE;
        while ((first < last) && (reached[from] == 0)) {
            state = queue[first++];
            for (edge_index = 0U; edge_index < count; ++edge_index) {
                IsaevMarkingState source;
                IsaevMarkingState destination;
                IsaevMarkingEvent signal;
                assert(isaev_marking_transition_at(edge_index, &source, &signal,
                                                   &destination) == 1);
                if ((source == state) && (reached[destination] == 0)) {
                    reached[destination] = 1;
                    predecessor[destination] = state;
                    predecessor_event[destination] = signal;
                    queue[last++] = destination;
                }
            }
        }
        assert(reached[from] != 0);
        route_length = 0U;
        state = from;
        while (state != ISA_IDLE) {
            route[route_length++] = predecessor_event[state];
            state = predecessor[state];
        }
        a = ISA_IDLE;
        b = ISA_IDLE;
        c = ISA_IDLE;
        while (route_length > 0U) {
            IsaevMarkingEvent signal = route[--route_length];
            a = isaev_switch_step(a, signal);
            b = isaev_table_step(b, signal);
            c = isaev_pattern_step(c, signal);
            assert((a == b) && (b == c));
        }
        assert(a == from);
        a = isaev_switch_step(a, event);
        b = isaev_table_step(b, event);
        c = isaev_pattern_step(c, event);
        next = target;
        assert((a == b) && (b == c) && (c == next));
        covered[index] = 1U;
    }
    for (index = 0U; index < count; ++index) {
        assert(covered[index] == 1U);
    }
    (void)printf("PASS: reachable transition scenarios %u/%u\n", count, count);
}

static void isaev_test_all_input_pairs(void)
{
    int state;
    int event;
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
        assert(output_a.clamp == output_b.clamp);
        assert(output_a.marker == output_b.marker);
        assert(output_a.ejector == output_b.ejector);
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
    isaev_test_all_input_pairs();
    isaev_test_transition_routes();
    isaev_test_plant(0);
    isaev_test_plant(1);
    (void)puts("PASS: three implementations have identical states and outputs");
    return 0;
}