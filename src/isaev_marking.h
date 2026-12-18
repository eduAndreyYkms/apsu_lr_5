/** @file isaev_marking.h
 *  Eight-state package-marking controller with three C90 implementations.
 */
#ifndef ISAEV_MARKING_H
#define ISAEV_MARKING_H

typedef enum IsaevMarkingState {
    ISA_IDLE,
    ISA_FEED,
    ISA_ALIGN,
    ISA_MARK,
    ISA_INSPECT,
    ISA_DISCHARGE,
    ISA_CONFIRM,
    ISA_FAULT,
    ISA_MARKING_STATE_COUNT
} IsaevMarkingState;

typedef enum IsaevMarkingEvent {
    ISA_EV_NONE,
    ISA_EV_START,
    ISA_EV_PACK_AT_GATE,
    ISA_EV_ALIGNED,
    ISA_EV_MARKED,
    ISA_EV_QA_PASS,
    ISA_EV_QA_FAIL,
    ISA_EV_EXIT_CLEAR,
    ISA_EV_OPERATOR_ACK,
    ISA_EV_STOP,
    ISA_EV_TIMEOUT,
    ISA_MARKING_EVENT_COUNT
} IsaevMarkingEvent;

typedef struct IsaevMarkingCommands {
    int belt;
    int clamp;
    int marker;
    int ejector;
} IsaevMarkingCommands;

/** A pure state transition; missing events leave the state unchanged. */
IsaevMarkingState isaev_switch_step(IsaevMarkingState state, IsaevMarkingEvent event);
/** Table-driven transition with callback actions. */
IsaevMarkingState isaev_table_step(IsaevMarkingState state, IsaevMarkingEvent event);
/** State-pattern dispatch with one behavior object for each state. */
IsaevMarkingState isaev_pattern_step(IsaevMarkingState state, IsaevMarkingEvent event);
/** Mealy input/output interface: fixed actuator commands for each state. */
IsaevMarkingCommands isaev_marking_commands(IsaevMarkingState state);
/** Count meaningful, explicitly specified transitions for coverage. */
unsigned int isaev_marking_transition_count(void);
/** Read a transition from the model specification by index; returns 1 when valid. */
int isaev_marking_transition_at(unsigned int index, IsaevMarkingState *state,
                               IsaevMarkingEvent *event, IsaevMarkingState *target);
/** Printable names match those used in the diagram and transition table. */
const char *isaev_marking_state_name(IsaevMarkingState state);

#endif
