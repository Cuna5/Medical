#ifndef W25Q32_H
#define W25Q32_H

#include "bsp_bindings.h"

#define W25Q32_CAPACITY_BYTES  (4U * 1024U * 1024U)
#define W25Q32_PAGE_SIZE       256U
#define W25Q32_SECTOR_SIZE     4096U
#define W25Q32_MAX_READ_SIZE   W25Q32_SECTOR_SIZE
#define W25Q32_JEDEC_ID_4016   UINT32_C(0x00EF4016)
#define W25Q32_JEDEC_ID_7016   UINT32_C(0x00EF7016)

typedef enum {
    W25Q32_UNINITIALIZED = 0,
    W25Q32_READY,
    W25Q32_PROGRAMMING,
    W25Q32_ERASING,
    W25Q32_ERROR
} w25q32_state_t;

typedef struct {
    const app_qspi_bus_t *bus;
    w25q32_state_t state;
    uint32_t jedec_id;
    uint32_t deadline_ms;
    uint32_t io_errors;
    uint32_t timeout_errors;
} w25q32_t;

app_status_t w25q32_init(w25q32_t *device, const app_qspi_bus_t *bus);
bool w25q32_jedec_id_supported(uint32_t jedec_id);
app_status_t w25q32_read_jedec_id(w25q32_t *device, uint32_t *jedec_id);
app_status_t w25q32_read(w25q32_t *device, uint32_t address,
                         uint8_t *data, size_t length);
app_status_t w25q32_start_page_program(w25q32_t *device, uint32_t address,
                                       const uint8_t *data, size_t length);
app_status_t w25q32_start_sector_erase(w25q32_t *device, uint32_t address);
app_status_t w25q32_poll(w25q32_t *device);

#endif
