#ifndef CRC16_H
#define CRC16_H
#include <stdint.h>
#include <stddef.h>
/* CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, без отражения, xorout 0. Контроль "123456789" → 0x29B1. */
uint16_t crc16_ccitt(const uint8_t *data, size_t len);
uint16_t crc16_update(uint16_t crc, const uint8_t *data, size_t len);
#endif
