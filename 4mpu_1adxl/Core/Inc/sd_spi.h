/**
 * sd_spi.h — драйвер SD/SDHC-карты по SPI2 (режим SPI, 512-байтовые секторы) для FatFs (ФТ-2.1).
 * Протокол по «SD Physical Layer Simplified Specification, SPI mode» (последовательности CMD0/CMD8/ACMD41/CMD58,
 * CMD17/18/24/25). Спецификация не входит в загруженные документы: проверка на реальной карте — сценарий T6 плана.
 */
#ifndef SD_SPI_H
#define SD_SPI_H

#include <stdint.h>
#include <stdbool.h>
#include "ff.h"
#include "diskio.h"

bool     sd_init(void);                       /* true — карта готова, скорость переключена на быструю */
uint32_t sd_sector_count(void);
uint32_t sd_spi_hz(void);                     /* текущая скорость SPI2 */
uint32_t sd_last_error(void);                 /* код последней ошибки (для отладочного вывода) */

/* Обёртки для drivers FatFs (user_diskio.c) */
DSTATUS sd_disk_initialize(void);
DSTATUS sd_disk_status(void);
DRESULT sd_disk_read(BYTE *buff, DWORD sector, UINT count);
DRESULT sd_disk_write(const BYTE *buff, DWORD sector, UINT count);
DRESULT sd_disk_ioctl(BYTE cmd, void *buff);

#endif
