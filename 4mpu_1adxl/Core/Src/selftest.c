/**
 * selftest.c — проверки на стенде по командам UART (план испытаний, T3–T7).
 */
#include "app.h"
#include "app_config.h"
#include "hw.h"
#include "adxl345.h"
#include "timebase.h"
#include "ff.h"
#include <string.h>

extern FIL USERFile;      /* объект FatFs из fatfs.c (CubeMX): общий, тест SD идёт только когда запись не идёт */

void selftest_sd(void)
{
    if (!SD_ENABLE) {
        dbg_printf("SD отключена (SD_ENABLE=0)\r\n");
        return;
    }
    uint8_t *blk = rec_scratch();
    enum { BLK = 1024 };
    const uint32_t blocks = 1024u;
    dbg_printf("Тест SD: запись 1 МиБ…\r\n");
    FRESULT r = f_open(&USERFile, "SDTEST.BIN", FA_CREATE_ALWAYS | FA_WRITE);
    if (r != FR_OK) {
        dbg_printf("f_open: %d\r\n", (int)r);
        return;
    }
    uint32_t tmax = 0, t_all = HAL_GetTick();
    for (uint32_t b = 0; b < blocks; b++) {
        for (uint32_t i = 0; i < BLK; i++) {
            blk[i] = (uint8_t)(b * 31u + i * 7u);
        }
        UINT bw;
        uint32_t t0 = HAL_GetTick();
        r = f_write(&USERFile, blk, BLK, &bw);
        uint32_t d = HAL_GetTick() - t0;
        if (d > tmax) tmax = d;
        if (r != FR_OK || bw != BLK) {
            dbg_printf("f_write блок %lu: r=%d bw=%u\r\n", (unsigned long)b, (int)r, (unsigned)bw);
            (void)f_close(&USERFile);
            return;
        }
    }
    (void)f_close(&USERFile);
    t_all = HAL_GetTick() - t_all;
    dbg_printf("Запись: %lu мс (%lu кБ/с), самая долгая f_write = %lu мс (очереди держат ≈ 250 мс)\r\n",
               (unsigned long)t_all, (unsigned long)(1024ul * 1000ul / (t_all ? t_all : 1u)), (unsigned long)tmax);

    r = f_open(&USERFile, "SDTEST.BIN", FA_READ);
    if (r != FR_OK) {
        dbg_printf("f_open(read): %d\r\n", (int)r);
        return;
    }
    uint32_t bad = 0;
    for (uint32_t b = 0; b < blocks; b++) {
        UINT br;
        r = f_read(&USERFile, blk, BLK, &br);
        if (r != FR_OK || br != BLK) { bad++; break; }
        for (uint32_t i = 0; i < BLK; i++) {
            if (blk[i] != (uint8_t)(b * 31u + i * 7u)) { bad++; }
        }
    }
    (void)f_close(&USERFile);
    (void)f_unlink("SDTEST.BIN");
    dbg_printf("Сверка: %s (ошибочных байт: %lu)\r\n", bad ? "НЕ ПРОЙДЕНА" : "пройдена", (unsigned long)bad);
}
