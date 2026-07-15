#ifndef HOST_FAKE_FREERTOS_H
#define HOST_FAKE_FREERTOS_H

#include <stdint.h>

typedef int BaseType_t;
typedef unsigned int UBaseType_t;
typedef uint32_t TickType_t;
typedef uint32_t StackType_t;
typedef void *TaskHandle_t;
typedef void *QueueHandle_t;
typedef struct { uint32_t opaque[32]; } StaticTask_t;
typedef struct { uint32_t opaque[32]; } StaticQueue_t;

#define pdFALSE 0
#define pdTRUE  1
#define pdPASS  1
#define portMAX_DELAY UINT32_MAX
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#define taskENTER_CRITICAL() do { } while (0)
#define taskEXIT_CRITICAL()  do { } while (0)
#define taskDISABLE_INTERRUPTS() do { } while (0)
#define portYIELD_FROM_ISR(value) do { (void)(value); } while (0)

#endif
