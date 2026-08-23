#ifndef APP_STATE_MACHINE_H
#define APP_STATE_MACHINE_H

#include "app_types.h"

typedef enum {
    APP_STATE_BOOT = 0,
    APP_STATE_SELF_TEST,
    APP_STATE_IDLE,
    APP_STATE_POSITIONING_THETA,
    APP_STATE_WAIT_MANUAL_Y_CONTACT,
    APP_STATE_ACQUIRE,
    APP_STATE_COMPLETE,
    APP_STATE_FAULT,
    APP_STATE_EMERGENCY_STOP
} app_system_state_t;

typedef struct {
    app_system_state_t state;
    uint64_t entered_at_us;
    uint32_t transitions;
} app_state_machine_t;

typedef struct {
    app_motor_action_t request[HEAD_COUNT];
    uint32_t refresh_tick[HEAD_COUNT];
    uint32_t started_tick[HEAD_COUNT];
    bool blocked[HEAD_COUNT];
} app_jog_controller_t;

void app_state_machine_init(app_state_machine_t *machine, uint64_t now_us);
bool app_state_transition_allowed(app_system_state_t from, app_system_state_t to);
app_status_t app_state_transition(app_state_machine_t *machine,
                                  app_system_state_t next, uint64_t now_us);
bool app_jog_state_allows(app_system_state_t state);
void app_jog_controller_init(app_jog_controller_t *controller,
                             bool require_release);
void app_jog_controller_stop_all(app_jog_controller_t *controller,
                                 bool require_release);
app_status_t app_jog_controller_apply_batch(
    app_jog_controller_t *controller, app_state_machine_t *machine,
    const bool present[HEAD_COUNT],
    const app_motor_action_t action[HEAD_COUNT],
    const bool reset_before_action[HEAD_COUNT],
    const uint32_t received_tick[HEAD_COUNT], bool fail_closed,
    uint64_t now_us);
void app_jog_controller_snapshot(app_jog_controller_t *controller,
                                 uint32_t now_tick, uint32_t lease_ticks,
                                 uint32_t max_jog_ticks, bool jog_allowed,
                                 app_motor_action_t output[HEAD_COUNT]);

#endif
