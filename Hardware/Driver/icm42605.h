#ifndef ICM42605_H
#define ICM42605_H

#include "bsp_bindings.h"

typedef struct {
    int16_t temperature_raw;
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t gx;
    int16_t gy;
    int16_t gz;
    uint64_t read_timestamp_us;
    bool valid;
} icm42605_sample_t;

typedef struct {
    const app_spi_device_t *spi;
    uint32_t io_errors;
    app_status_t init_status;
    uint8_t who_am_i;
    bool initialized;
} icm42605_t;

app_status_t icm42605_init(icm42605_t *device, const app_spi_device_t *spi);
app_status_t icm42605_read(icm42605_t *device, uint64_t timestamp_us,
                           icm42605_sample_t *sample);

#endif
