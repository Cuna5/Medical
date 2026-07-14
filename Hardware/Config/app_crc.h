#ifndef APP_CRC_H
#define APP_CRC_H

#include <stddef.h>
#include <stdint.h>

/* CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, xorout 0. */
uint16_t app_crc16_ccitt_false(const uint8_t *data, size_t length);

#endif
