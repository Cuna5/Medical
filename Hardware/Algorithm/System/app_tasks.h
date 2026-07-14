#ifndef APP_TASKS_H
#define APP_TASKS_H

#include "app_types.h"

app_status_t app_tasks_init(void);
void app_acquisition_tick_from_isr(void);
void app_fatal_hook(void);

#endif
