#include "app_state_machine.h"

void app_state_machine_init(app_state_machine_t *machine, uint64_t now_us)
{
    if (machine != NULL) {
        machine->state = APP_STATE_BOOT;
        machine->entered_at_us = now_us;
        machine->transitions = 0U;
    }
}

bool app_state_transition_allowed(app_system_state_t from, app_system_state_t to)
{
    if ((to == APP_STATE_FAULT) || (to == APP_STATE_EMERGENCY_STOP)) return true;
    switch (from) {
    case APP_STATE_BOOT:                  return to == APP_STATE_SELF_TEST;
    case APP_STATE_SELF_TEST:             return to == APP_STATE_IDLE;
    case APP_STATE_IDLE:                  return to == APP_STATE_POSITIONING_THETA;
    case APP_STATE_POSITIONING_THETA:     return to == APP_STATE_WAIT_MANUAL_Y_CONTACT;
    case APP_STATE_WAIT_MANUAL_Y_CONTACT: return to == APP_STATE_ACQUIRE;
    case APP_STATE_ACQUIRE:               return to == APP_STATE_COMPLETE;
    case APP_STATE_COMPLETE:              return to == APP_STATE_IDLE;
    case APP_STATE_FAULT:
    case APP_STATE_EMERGENCY_STOP:        return to == APP_STATE_SELF_TEST;
    default:                              return false;
    }
}

app_status_t app_state_transition(app_state_machine_t *machine,
                                  app_system_state_t next, uint64_t now_us)
{
    if (machine == NULL) return APP_EINVAL;
    if (!app_state_transition_allowed(machine->state, next)) return APP_ESTATE;
    machine->state = next;
    machine->entered_at_us = now_us;
    ++machine->transitions;
    return APP_OK;
}
