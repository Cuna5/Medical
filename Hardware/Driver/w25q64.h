#ifndef W25Q64_H
#define W25Q64_H

#include "bsp_bindings.h"

#define W25Q64_CAPACITY_BYTES  (8U * 1024U * 1024U)
#define W25Q64_PAGE_SIZE       256U
#define W25Q64_SECTOR_SIZE     4096U
#define W25Q64_MAX_READ_SIZE   W25Q64_SECTOR_SIZE
#define W25Q64_JEDEC_ID_4017   UINT32_C(0x00EF4017)
#define W25Q64_JEDEC_ID_7017   UINT32_C(0x00EF7017)

typedef enum {
    W25Q64_UNINITIALIZED = 0,
    W25Q64_READY,
    W25Q64_PROGRAMMING,
    W25Q64_ERASING,
    W25Q64_ERROR
} w25q64_state_t;

typedef struct {
    const app_qspi_bus_t *bus;
    w25q64_state_t state;
    uint32_t jedec_id;
    uint32_t deadline_ms;
    uint32_t io_errors;
    uint32_t timeout_errors;
} w25q64_t;

app_status_t w25q64_init(w25q64_t *device, const app_qspi_bus_t *bus);
bool w25q64_jedec_id_supported(uint32_t jedec_id);
app_status_t w25q64_read_jedec_id(w25q64_t *device, uint32_t *jedec_id);
app_status_t w25q64_read(w25q64_t *device, uint32_t address,
                         uint8_t *data, size_t length);
app_status_t w25q64_start_page_program(w25q64_t *device, uint32_t address,
                                       const uint8_t *data, size_t length);
app_status_t w25q64_start_sector_erase(w25q64_t *device, uint32_t address);
app_status_t w25q64_poll(w25q64_t *device);

#endif
