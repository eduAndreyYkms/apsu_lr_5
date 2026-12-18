#include "isaev_marking.h"
#include <stddef.h>

typedef struct IsaevMarkingRule {
    IsaevMarkingState from;
    IsaevMarkingEvent event;
    IsaevMarkingState to;
} IsaevMarkingRule;

/* The canonical model is reported verbatim in docs/REPORT.md. */
static const IsaevMarkingRule isaev_marking_spec[] = {
    {ISA_IDLE, ISA_EV_START, ISA_FEED},
    {ISA_FEED, ISA_EV_PACK_AT_GATE, ISA_ALIGN},
    {ISA_ALIGN, ISA_EV_ALIGNED, ISA_MARK},
    {ISA_MARK, ISA_EV_MARKED, ISA_INSPECT},
    {ISA_INSPECT, ISA_EV_QA_PASS, ISA_DISCHARGE},
    {ISA_INSPECT, ISA_EV_QA_FAIL, ISA_FAULT},
    {ISA_DISCHARGE, ISA_EV_EXIT_CLEAR, ISA_CONFIRM},
    {ISA_CONFIRM, ISA_EV_OPERATOR_ACK, ISA_FEED},
    {ISA_CONFIRM, ISA_EV_STOP, ISA_IDLE},
    {ISA_FAULT, ISA_EV_OPERATOR_ACK, ISA_IDLE},
    {ISA_FEED, ISA_EV_STOP, ISA_IDLE},
    {ISA_ALIGN, ISA_EV_STOP, ISA_IDLE},
    {ISA_MARK, ISA_EV_STOP, ISA_IDLE},
    {ISA_INSPECT, ISA_EV_STOP, ISA_IDLE},
    {ISA_DISCHARGE, ISA_EV_STOP, ISA_IDLE},
    {ISA_FEED, ISA_EV_TIMEOUT, ISA_FAULT},
    {ISA_ALIGN, ISA_EV_TIMEOUT, ISA_FAULT},
    {ISA_MARK, ISA_EV_TIMEOUT, ISA_FAULT},
    {ISA_INSPECT, ISA_EV_TIMEOUT, ISA_FAULT},
    {ISA_DISCHARGE, ISA_EV_TIMEOUT, ISA_FAULT},
    {ISA_CONFIRM, ISA_EV_TIMEOUT, ISA_FAULT}
};

static IsaevMarkingState isaev_process_interrupts(IsaevMarkingState state,
                                                  IsaevMarkingEvent event)
{
    if ((state >= ISA_FEED) && (state <= ISA_DISCHARGE)) {
        if (event == ISA_EV_STOP) {
            return ISA_IDLE;
        }
        if (event == ISA_EV_TIMEOUT) {
            return ISA_FAULT;
        }
    }
    if ((state == ISA_CONFIRM) && (event == ISA_EV_TIMEOUT)) {
        return ISA_FAULT;
    }
    return state;
}

/* Implementation 1: the model is directly written in a switch statement. */
IsaevMarkingState isaev_switch_step(IsaevMarkingState state, IsaevMarkingEvent event)
{
    IsaevMarkingState interrupted = isaev_process_interrupts(state, event);
    if (interrupted != state) {
        return interrupted;
    }
    switch (state) {
    case ISA_IDLE:
        return (event == ISA_EV_START) ? ISA_FEED : ISA_IDLE;
    case ISA_FEED:
        return (event == ISA_EV_PACK_AT_GATE) ? ISA_ALIGN : ISA_FEED;
    case ISA_ALIGN:
        return (event == ISA_EV_ALIGNED) ? ISA_MARK : ISA_ALIGN;
    case ISA_MARK:
        return (event == ISA_EV_MARKED) ? ISA_INSPECT : ISA_MARK;
    case ISA_INSPECT:
        if (event == ISA_EV_QA_PASS) {
            return ISA_DISCHARGE;
        }
        return (event == ISA_EV_QA_FAIL) ? ISA_FAULT : ISA_INSPECT;
    case ISA_DISCHARGE:
        return (event == ISA_EV_EXIT_CLEAR) ? ISA_CONFIRM : ISA_DISCHARGE;
    case ISA_CONFIRM:
        if (event == ISA_EV_OPERATOR_ACK) {
            return ISA_FEED;
        }
        return (event == ISA_EV_STOP) ? ISA_IDLE : ISA_CONFIRM;
    case ISA_FAULT:
        return (event == ISA_EV_OPERATOR_ACK) ? ISA_IDLE : ISA_FAULT;
    default:
        return ISA_FAULT;
    }
}

typedef IsaevMarkingState (*IsaevMarkingCallback)(IsaevMarkingState target);

static IsaevMarkingState isaev_accept_target(IsaevMarkingState target)
{
    return target;
}

static IsaevMarkingState isaev_fault_target(IsaevMarkingState target)
{
    (void)target;
    return ISA_FAULT;
}

typedef struct IsaevTransitionHandler {
    IsaevMarkingState from;
    IsaevMarkingEvent event;
    IsaevMarkingState target;
    IsaevMarkingCallback action;
} IsaevTransitionHandler;

/* Implementation 2: transition table and pointers to action functions. */
static const IsaevTransitionHandler isaev_action_rows[] = {
    {ISA_IDLE, ISA_EV_START, ISA_FEED, isaev_accept_target},
    {ISA_FEED, ISA_EV_PACK_AT_GATE, ISA_ALIGN, isaev_accept_target},
    {ISA_ALIGN, ISA_EV_ALIGNED, ISA_MARK, isaev_accept_target},
    {ISA_MARK, ISA_EV_MARKED, ISA_INSPECT, isaev_accept_target},
    {ISA_INSPECT, ISA_EV_QA_PASS, ISA_DISCHARGE, isaev_accept_target},
    {ISA_INSPECT, ISA_EV_QA_FAIL, ISA_FAULT, isaev_fault_target},
    {ISA_DISCHARGE, ISA_EV_EXIT_CLEAR, ISA_CONFIRM, isaev_accept_target},
    {ISA_CONFIRM, ISA_EV_OPERATOR_ACK, ISA_FEED, isaev_accept_target},
    {ISA_CONFIRM, ISA_EV_STOP, ISA_IDLE, isaev_accept_target},
    {ISA_FAULT, ISA_EV_OPERATOR_ACK, ISA_IDLE, isaev_accept_target},
    {ISA_FEED, ISA_EV_STOP, ISA_IDLE, isaev_accept_target},
    {ISA_ALIGN, ISA_EV_STOP, ISA_IDLE, isaev_accept_target},
    {ISA_MARK, ISA_EV_STOP, ISA_IDLE, isaev_accept_target},
    {ISA_INSPECT, ISA_EV_STOP, ISA_IDLE, isaev_accept_target},
    {ISA_DISCHARGE, ISA_EV_STOP, ISA_IDLE, isaev_accept_target},
    {ISA_FEED, ISA_EV_TIMEOUT, ISA_FAULT, isaev_fault_target},
    {ISA_ALIGN, ISA_EV_TIMEOUT, ISA_FAULT, isaev_fault_target},
    {ISA_MARK, ISA_EV_TIMEOUT, ISA_FAULT, isaev_fault_target},
    {ISA_INSPECT, ISA_EV_TIMEOUT, ISA_FAULT, isaev_fault_target},
    {ISA_DISCHARGE, ISA_EV_TIMEOUT, ISA_FAULT, isaev_fault_target},
    {ISA_CONFIRM, ISA_EV_TIMEOUT, ISA_FAULT, isaev_fault_target}
};

IsaevMarkingState isaev_table_step(IsaevMarkingState state, IsaevMarkingEvent event)
{
    size_t index;
    for (index = 0U; index < sizeof(isaev_action_rows) /
                               sizeof(isaev_action_rows[0]); ++index) {
        const IsaevTransitionHandler *entry = &isaev_action_rows[index];
        if ((entry->from == state) && (entry->event == event)) {
            return entry->action(entry->target);
        }
    }
    return state;
}

typedef IsaevMarkingState (*IsaevStateMethod)(IsaevMarkingEvent event);

typedef struct IsaevStateObject {
    IsaevMarkingState identity;
    IsaevStateMethod on_event;
} IsaevStateObject;

/* Implementation 3: explicit state objects and their event methods. */
static IsaevMarkingState isaev_idle_event(IsaevMarkingEvent event)
{
    return (event == ISA_EV_START) ? ISA_FEED : ISA_IDLE;
}

static IsaevMarkingState isaev_feed_event(IsaevMarkingEvent event)
{
    if (event == ISA_EV_PACK_AT_GATE) {
        return ISA_ALIGN;
    }
    return isaev_process_interrupts(ISA_FEED, event);
}

static IsaevMarkingState isaev_align_event(IsaevMarkingEvent event)
{
    if (event == ISA_EV_ALIGNED) {
        return ISA_MARK;
    }
    return isaev_process_interrupts(ISA_ALIGN, event);
}

static IsaevMarkingState isaev_mark_event(IsaevMarkingEvent event)
{
    if (event == ISA_EV_MARKED) {
        return ISA_INSPECT;
    }
    return isaev_process_interrupts(ISA_MARK, event);
}

static IsaevMarkingState isaev_inspect_event(IsaevMarkingEvent event)
{
    if (event == ISA_EV_QA_PASS) {
        return ISA_DISCHARGE;
    }
    if (event == ISA_EV_QA_FAIL) {
        return ISA_FAULT;
    }
    return isaev_process_interrupts(ISA_INSPECT, event);
}

static IsaevMarkingState isaev_discharge_event(IsaevMarkingEvent event)
{
    if (event == ISA_EV_EXIT_CLEAR) {
        return ISA_CONFIRM;
    }
    return isaev_process_interrupts(ISA_DISCHARGE, event);
}

static IsaevMarkingState isaev_confirm_event(IsaevMarkingEvent event)
{
    if (event == ISA_EV_OPERATOR_ACK) {
        return ISA_FEED;
    }
    if (event == ISA_EV_STOP) {
        return ISA_IDLE;
    }
    return (event == ISA_EV_TIMEOUT) ? ISA_FAULT : ISA_CONFIRM;
}

static IsaevMarkingState isaev_fault_event(IsaevMarkingEvent event)
{
    return (event == ISA_EV_OPERATOR_ACK) ? ISA_IDLE : ISA_FAULT;
}

static const IsaevStateObject isaev_state_objects[] = {
    {ISA_IDLE, isaev_idle_event},
    {ISA_FEED, isaev_feed_event},
    {ISA_ALIGN, isaev_align_event},
    {ISA_MARK, isaev_mark_event},
    {ISA_INSPECT, isaev_inspect_event},
    {ISA_DISCHARGE, isaev_discharge_event},
    {ISA_CONFIRM, isaev_confirm_event},
    {ISA_FAULT, isaev_fault_event}
};

IsaevMarkingState isaev_pattern_step(IsaevMarkingState state, IsaevMarkingEvent event)
{
    if ((state < ISA_IDLE) || (state >= ISA_MARKING_STATE_COUNT)) {
        return ISA_FAULT;
    }
    return isaev_state_objects[(int)state].on_event(event);
}

IsaevMarkingCommands isaev_marking_commands(IsaevMarkingState state)
{
    IsaevMarkingCommands commands = {0, 0, 0, 0};
    if (state == ISA_FEED) {
        commands.belt = 1;
    } else if ((state == ISA_ALIGN) || (state == ISA_MARK) || (state == ISA_INSPECT)) {
        commands.clamp = 1;
        commands.marker = (state == ISA_MARK) ? 1 : 0;
    } else if (state == ISA_DISCHARGE) {
        commands.ejector = 1;
    }
    return commands;
}

unsigned int isaev_marking_transition_count(void)
{
    return (unsigned int)(sizeof(isaev_marking_spec) / sizeof(isaev_marking_spec[0]));
}

int isaev_marking_transition_at(unsigned int index, IsaevMarkingState *state,
                               IsaevMarkingEvent *event, IsaevMarkingState *target)
{
    if ((index >= isaev_marking_transition_count()) || (state == NULL) ||
        (event == NULL) || (target == NULL)) {
        return 0;
    }
    *state = isaev_marking_spec[index].from;
    *event = isaev_marking_spec[index].event;
    *target = isaev_marking_spec[index].to;
    return 1;
}

const char *isaev_marking_state_name(IsaevMarkingState state)
{
    static const char *names[] = {
        "IDLE", "FEED", "ALIGN", "MARK", "INSPECT", "DISCHARGE", "CONFIRM", "FAULT"
    };
    if ((state < ISA_IDLE) || (state >= ISA_MARKING_STATE_COUNT)) {
        return "UNKNOWN";
    }
    return names[(int)state];
}
