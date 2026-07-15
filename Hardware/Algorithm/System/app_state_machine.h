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

void app_state_machine_init(app_state_machine_t *machine, uint64_t now_us);
bool app_state_transition_allowed(app_system_state_t from, app_system_state_t to);
app_status_t app_state_transition(app_state_machine_t *machine,
                                  app_system_state_t next, uint64_t now_us);

#endif
