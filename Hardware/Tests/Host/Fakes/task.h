#ifndef HOST_FAKE_TASK_H
#define HOST_FAKE_TASK_H

#include "FreeRTOS.h"

TaskHandle_t xTaskCreateStatic(void (*entry)(void *), const char *name,
                               uint32_t stack_depth, void *argument,
                               UBaseType_t priority, StackType_t *stack,
                               StaticTask_t *control);
TickType_t xTaskGetTickCount(void);
void vTaskDelay(TickType_t ticks);
void vTaskDelayUntil(TickType_t *last_wake, TickType_t period);
uint32_t ulTaskNotifyTake(BaseType_t clear_on_exit, TickType_t wait_ticks);
void vTaskNotifyGiveFromISR(TaskHandle_t task, BaseType_t *higher_priority_woken);

#endif
