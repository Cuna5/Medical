#include "app_state_machine.h"

#include <string.h>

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

bool app_jog_state_allows(app_system_state_t state)
{
    return (state == APP_STATE_IDLE) ||
           (state == APP_STATE_POSITIONING_THETA);
}

void app_jog_controller_init(app_jog_controller_t *controller,
                             bool require_release)
{
    head_id_t head;

    if (controller == NULL) return;
    (void)memset(controller, 0, sizeof(*controller));
    for (head = HEAD_CUN; head < HEAD_COUNT;
         head = (head_id_t)(head + 1)) {
        controller->request[head] = APP_MOTOR_STOP;
        controller->blocked[head] = require_release;
    }
}

void app_jog_controller_stop_all(app_jog_controller_t *controller,
                                 bool require_release)
{
    head_id_t head;

    if (controller == NULL) return;
    for (head = HEAD_CUN; head < HEAD_COUNT;
         head = (head_id_t)(head + 1)) {
        controller->request[head] = APP_MOTOR_STOP;
        controller->started_tick[head] = 0U;
        if (require_release) controller->blocked[head] = true;
    }
}

app_status_t app_jog_controller_apply_batch(
    app_jog_controller_t *controller, app_state_machine_t *machine,
    const bool present[HEAD_COUNT],
    const app_motor_action_t action[HEAD_COUNT],
    const bool reset_before_action[HEAD_COUNT],
    const uint32_t received_tick[HEAD_COUNT], bool fail_closed,
    uint64_t now_us)
{
    head_id_t head;
    app_system_state_t system_state;

    if ((controller == NULL) || (machine == NULL) || (present == NULL) ||
        (action == NULL) || (reset_before_action == NULL) ||
        (received_tick == NULL)) {
        return APP_EINVAL;
    }
    for (head = HEAD_CUN; head < HEAD_COUNT;
         head = (head_id_t)(head + 1)) {
        if (present[head] && (action[head] != APP_MOTOR_STOP) &&
            (action[head] != APP_MOTOR_FORWARD) &&
            (action[head] != APP_MOTOR_BACKWARD)) {
            app_jog_controller_stop_all(controller, true);
            return APP_EINVAL;
        }
    }
    if (fail_closed) {
        app_jog_controller_stop_all(controller, true);
        return APP_ESAFETY;
    }

    system_state = machine->state;
    for (head = HEAD_CUN; head < HEAD_COUNT;
         head = (head_id_t)(head + 1)) {
        if (!present[head]) continue;
        if (reset_before_action[head]) {
            controller->request[head] = APP_MOTOR_STOP;
            controller->started_tick[head] = 0U;
            controller->refresh_tick[head] = received_tick[head];
            controller->blocked[head] = false;
        }
        if (action[head] == APP_MOTOR_STOP) {
            controller->request[head] = APP_MOTOR_STOP;
            controller->started_tick[head] = 0U;
            controller->refresh_tick[head] = received_tick[head];
            controller->blocked[head] = false;
            continue;
        }
        if (!app_jog_state_allows(system_state)) {
            controller->request[head] = APP_MOTOR_STOP;
            controller->started_tick[head] = 0U;
            controller->blocked[head] = true;
            continue;
        }
        if (controller->blocked[head]) continue;

        if (controller->request[head] == APP_MOTOR_STOP) {
            if (system_state == APP_STATE_IDLE) {
                app_status_t status = app_state_transition(
                    machine, APP_STATE_POSITIONING_THETA, now_us);
                if (status != APP_OK) {
                    controller->blocked[head] = true;
                    return status;
                }
                system_state = APP_STATE_POSITIONING_THETA;
            }
            controller->request[head] = action[head];
            controller->refresh_tick[head] = received_tick[head];
            controller->started_tick[head] = received_tick[head];
        } else if (controller->request[head] == action[head]) {
            controller->refresh_tick[head] = received_tick[head];
        } else {
            controller->request[head] = APP_MOTOR_STOP;
            controller->started_tick[head] = 0U;
            controller->blocked[head] = true;
        }
    }
    return APP_OK;
}

void app_jog_controller_snapshot(app_jog_controller_t *controller,
                                 uint32_t now_tick, uint32_t lease_ticks,
                                 uint32_t max_jog_ticks, bool jog_allowed,
                                 app_motor_action_t output[HEAD_COUNT])
{
    head_id_t head;

    if ((controller == NULL) || (output == NULL)) return;
    if ((lease_ticks == 0U) || (max_jog_ticks == 0U)) jog_allowed = false;

    for (head = HEAD_CUN; head < HEAD_COUNT;
         head = (head_id_t)(head + 1)) {
        app_motor_action_t requested = controller->request[head];
        bool expired = (requested != APP_MOTOR_STOP) &&
            (((now_tick - controller->refresh_tick[head]) >= lease_ticks) ||
             ((now_tick - controller->started_tick[head]) >= max_jog_ticks));

        if (!jog_allowed || expired) {
            if (requested != APP_MOTOR_STOP) controller->blocked[head] = true;
            requested = APP_MOTOR_STOP;
            controller->request[head] = APP_MOTOR_STOP;
            controller->started_tick[head] = 0U;
        }
        output[head] = requested;
    }
}
