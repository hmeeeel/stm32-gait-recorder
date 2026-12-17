/**
 * emd_port.c — порт MotionDriver 6.12 (modm-io/Invensense-eMD) на HAL: inv_i2c_write/read, inv_delay_ms, inv_get_ms.
 * MotionDriver не знает про несколько датчиков: адрес и шина берутся у «текущего» датчика (emd_select).
 */
#include "emd_api.h"
#include "mpu_drv.h"
#include "i2c_bus.h"
#include <stdint.h>

static mpu_dev_t *s_cur;

void emd_select(void *dev)
{
    s_cur = (mpu_dev_t *)dev;
}

int inv_i2c_write(uint8_t slave_addr, uint8_t reg_addr, uint8_t length, uint8_t const *data)
{
    (void)slave_addr;                      /* адрес берётся у выбранного датчика: 0x68 или 0x69 */
    if (s_cur == 0) {
        return -1;
    }
    return i2cb_write(s_cur->bus, s_cur->addr, reg_addr, data, length) ? 0 : -1;
}

int inv_i2c_read(uint8_t slave_addr, uint8_t reg_addr, uint8_t length, uint8_t *data)
{
    (void)slave_addr;
    if (s_cur == 0) {
        return -1;
    }
    return i2cb_read(s_cur->bus, s_cur->addr, reg_addr, data, length) ? 0 : -1;
}

void inv_delay_ms(uint32_t num_ms)
{
    HAL_Delay(num_ms);
}

void inv_get_ms(uint32_t *count)
{
    *count = HAL_GetTick();
}

/* Заглушка журнала MotionDriver (log.h → _MLPrintLog) */
int _MLPrintLog(int priority, const char *tag, const char *fmt, ...)
{
    (void)priority; (void)tag; (void)fmt;
    return 0;
}
