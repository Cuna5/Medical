#ifndef MAX30100_H
#define MAX30100_H

#include "bsp_bindings.h"

#define MAX30100_I2C_ADDRESS 0x57U
#define MAX30100_FIFO_DEPTH  16U

typedef struct {
    uint16_t red_raw;
    uint16_t ir_raw;
    uint32_t sequence;
} max30100_sample_t;

typedef struct {
    const app_i2c_bus_t *bus;
    uint32_t sample_sequence;
    uint32_t fifo_overflows;
    uint32_t samples_dropped;
    uint32_t io_errors;
    app_status_t init_status;
    uint8_t part_id;
    bool initialized;
} max30100_t;

app_status_t max30100_init(max30100_t *device, const app_i2c_bus_t *bus,
                           uint8_t spo2_config, uint8_t led_config);
app_status_t max30100_shutdown(max30100_t *device);
app_status_t max30100_fifo_available(max30100_t *device, uint8_t *available);
app_status_t max30100_read_fifo(max30100_t *device, max30100_sample_t *samples,
                                size_t capacity, size_t *sample_count);

#endif
