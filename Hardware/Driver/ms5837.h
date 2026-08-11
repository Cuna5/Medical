#ifndef MS5837_H
#define MS5837_H

#include "bsp_bindings.h"

#define MS5837_I2C_ADDRESS 0x76U
#define MS5837_PROM_WORD_COUNT 7U

typedef enum {
    MS5837_CONVERSION_NONE = 0,
    MS5837_CONVERSION_PRESSURE,
    MS5837_CONVERSION_TEMPERATURE
} ms5837_conversion_t;

typedef struct {
    uint32_t pressure_raw;
    uint32_t temperature_raw;
    int32_t pressure_pa;
    int32_t temperature_centi_c;
    bool valid;
} ms5837_sample_t;

typedef struct {
    const app_i2c_bus_t *bus;
    uint16_t prom[8];
    uint8_t osr_code;
    ms5837_conversion_t pending;
    uint64_t ready_at_us;
    ms5837_sample_t sample;
    uint32_t io_errors;
    app_status_t init_status;
    uint8_t init_prom_index;
    uint8_t init_command;
    bool initialized;
} ms5837_t;

uint8_t ms5837_crc4(const uint16_t prom[8]);
app_status_t ms5837_compensate_02ba(const uint16_t prom[8], uint32_t pressure_raw,
                                    uint32_t temperature_raw, int32_t *pressure_pa,
                                    int32_t *temperature_centi_c);
app_status_t ms5837_init(ms5837_t *device, const app_i2c_bus_t *bus, uint8_t osr_code);
app_status_t ms5837_start(ms5837_t *device, ms5837_conversion_t conversion,
                          uint64_t now_us);
app_status_t ms5837_read_ready(ms5837_t *device, uint64_t now_us,
                               ms5837_conversion_t *completed);
const ms5837_sample_t *ms5837_sample(const ms5837_t *device);

#endif
