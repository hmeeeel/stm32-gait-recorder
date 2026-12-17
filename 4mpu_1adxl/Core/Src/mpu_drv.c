#include "mpu_drv.h"
#include "app_config.h"
#include "sensor_config.h"
#include "mpu_logic.h"
#include "hw.h"
#include "diag.h"
#include <string.h>

#if GAIT_USE_EMD
#include "emd_api.h"
#include "inv_mpu.h"                      /* INV_XYZ_GYRO, INV_XYZ_ACCEL */
#include "inv_mpu_dmp_motion_driver.h"   /* DMP_FEATURE_* */
#endif

/* Регистры MPU-6000/6050/6500  */
#define R_INT_ENABLE   0x38u
#define R_FIFO_EN      0x23u
#define R_USER_CTRL    0x6Au
#define R_PWR_MGMT_1   0x6Bu

#define BIT_FIFO_RST   0x04u
#define BIT_DMP_RST    0x08u
#define BIT_FIFO_EN    0x40u
#define BIT_DMP_EN     0x80u
#define BIT_DMP_INT_EN 0x02u

#define WHO_6500       0x70u
#define WHO_6050       0x68u

mpu_dev_t g_mpu[4];

const char *mpu_type_name(uint8_t type)
{
    return (type == CHIP_6500) ? "MPU6500" : (type == CHIP_6050) ? "MPU6050" : "?";
}

void mpu_setup_devices(void)
{
    memset(g_mpu, 0, sizeof g_mpu);
    for (int i = 0; i < 4; i++) {
        g_mpu[i].bus = i2cb_get(MPU_CFG[i].bus);
        g_mpu[i].addr = MPU_CFG[i].addr7;
        g_mpu[i].seg = MPU_CFG[i].segment;
        g_mpu[i].expect = MPU_CFG[i].expect;
        g_mpu[i].type = CHIP_AUTO;
        g_mpu[i].state = MS_ABSENT;
    }
}

void mpu_reset_counters(mpu_dev_t *d)
{
    d->c_pkts = d->c_empty = d->c_dropped = d->c_fiforst = d->c_partial = d->c_buserr = d->c_badq = 0;
}

bool mpu_probe(mpu_dev_t *d)
{
    uint8_t who = 0;
    if (!i2cb_read(d->bus, d->addr, MPU_R_WHO_AM_I, &who, 1)) {
        d->fault = MF_NO_RESP;
        d->state = MS_FAILED;
        return false;
    }
    d->who = who;
    if (who == WHO_6500) {
        d->type = CHIP_6500;
    } else if (who == WHO_6050) {
        d->type = CHIP_6050;
    } else {
        d->fault = MF_BAD_WHO;
        d->state = MS_FAILED;
        return false;
    }
    d->fifo_cap = (d->type == CHIP_6500) ? MPU_FIFO_BYTES_6500 : MPU_FIFO_BYTES_6050;
    if (d->expect != CHIP_AUTO && d->expect != d->type) {
        d->fault = MF_TYPE;                  /* тип не совпал с sensor_config.h */
        d->state = MS_FAILED;
        return false;
    }
    return true;
}

#if GAIT_USE_EMD
#define DMP_FEATURES (DMP_FEATURE_6X_LP_QUAT | DMP_FEATURE_SEND_RAW_ACCEL | DMP_FEATURE_SEND_CAL_GYRO | \
                      (MPU_ENABLE_DMP_GYRO_CAL ? DMP_FEATURE_GYRO_CAL : 0))

/* Одна и та же последовательность для обоих вариантов eMD (порядок — как в примере eMPL из MotionDriver).
 * Диапазоны и ФНЧ задаются явно (а не остаются «как сделал mpu_init»): эти же значения пишутся в заголовок файла,
 * и анализатор масштабирует данные по ним. Коды шагов 1…9 — прежние, 10…12 — новые. */
#define DMP_INIT_SEQUENCE(S)                                                         \
    static uint8_t dmp_init_##S(void)                                                \
    {                                                                                \
        if (mpu_init_##S(0)) return 1;                                               \
        if (mpu_set_sensors_##S(INV_XYZ_GYRO | INV_XYZ_ACCEL)) return 2;             \
        if (mpu_set_gyro_fsr_##S(MPU_GYRO_FSR_DPS)) return 10;                       \
        if (mpu_set_accel_fsr_##S(MPU_ACCEL_FSR_G)) return 11;                       \
        if (mpu_set_lpf_##S(MPU_LPF_HZ)) return 12;                                  \
        if (mpu_configure_fifo_##S(INV_XYZ_GYRO | INV_XYZ_ACCEL)) return 3;          \
        if (mpu_set_sample_rate_##S(DMP_RATE_HZ)) return 4;                          \
        if (dmp_load_motion_driver_firmware_##S()) return 5;                         \
        if (dmp_set_orientation_##S(0x88)) return 6;   /* единичная матрица (X, Y, Z) */ \
        if (dmp_enable_feature_##S(DMP_FEATURES)) return 7;                          \
        if (dmp_set_fifo_rate_##S(DMP_RATE_HZ)) return 8;                            \
        if (mpu_set_dmp_state_##S(1)) return 9;                                      \
        return 0;                                                                    \
    }

DMP_INIT_SEQUENCE(6050)
DMP_INIT_SEQUENCE(6500)
#endif

static bool read_count(mpu_dev_t *d, uint16_t *count)
{
    uint8_t b[2];
    if (!i2cb_read(d->bus, d->addr, MPU_R_FIFO_COUNT_H, b, 2)) {   /* сначала H: чтение H защёлкивает оба регистра */
        return false;
    }
    *count = (uint16_t)((((uint16_t)b[0] << 8) | b[1]) & 0x1FFFu);
    return true;
}

bool mpu_dmp_start(mpu_dev_t *d)
{
#if GAIT_USE_EMD
    emd_select(d);
    uint32_t saved = d->bus->timeout_ms;
    d->bus->timeout_ms = I2C_INIT_TIMEOUT_MS;
    uint8_t rc = (d->type == CHIP_6500) ? dmp_init_6500() : dmp_init_6050();
    d->bus->timeout_ms = saved;
    d->init_step = rc;
    if (rc) {
        d->fault = MF_DMP_INIT;
        d->state = MS_FAILED;
        return false;
    }
    /* Проверка длины пакета (ФТ-1.1): спустя 40 мс в FIFO должны лежать целые пакеты по 28 байт */
    HAL_Delay(40);
    uint16_t c = 0;
    bool ok = read_count(d, &c) && c >= MPU_PACKET_LEN && (c % MPU_PACKET_LEN) == 0u;
    if (!ok) {
        HAL_Delay(10);
        ok = read_count(d, &c) && c >= MPU_PACKET_LEN && (c % MPU_PACKET_LEN) == 0u;
    }
    if (!ok) {
        d->fault = MF_PKT_LEN;
        d->state = MS_FAILED;
        return false;
    }
    d->state = MS_OK;
    d->fault = MF_NONE;
    d->rst_wait = 0;
    return true;
#else
    d->fault = MF_NO_EMD;                    /* стенд без DMP: GAIT_USE_EMD = 0 */
    d->state = MS_FAILED;
    return false;
#endif
}

/* Номер шага сброса, на котором была ошибка (0 — без ошибок); нужен только для диагностики.
 * Нумерация совпадает с прежней (diag.c, step_name): 1…4 — фаза begin, 5…7 — фаза end. */
static uint8_t s_rst_step;

uint8_t mpu_reset_last_step(void)
{
    return s_rst_step;
}

static bool wr(mpu_dev_t *d, uint8_t step, uint8_t reg, uint8_t v)
{
    if (!i2cb_write(d->bus, d->addr, reg, &v, 1)) {
        s_rst_step = step;
        return false;
    }
    return true;
}

bool mpu_reset_begin(mpu_dev_t *d)
{
    s_rst_step = 0;
    return wr(d, 1, R_INT_ENABLE, 0) && wr(d, 2, R_FIFO_EN, 0) && wr(d, 3, R_USER_CTRL, 0) &&
           wr(d, 4, R_USER_CTRL, (uint8_t)(BIT_FIFO_RST | BIT_DMP_RST));
}

bool mpu_reset_end(mpu_dev_t *d)
{
    s_rst_step = 0;
    return wr(d, 5, R_USER_CTRL, (uint8_t)(BIT_DMP_EN | BIT_FIFO_EN)) && wr(d, 6, R_INT_ENABLE, BIT_DMP_INT_EN) &&
           wr(d, 7, R_FIFO_EN, 0);
}

bool mpu_flush_all(void)
{
    bool ok = true;
    uint8_t begun = 0;
    for (int i = 0; i < 4; i++) {
        if (g_mpu[i].state != MS_OK) {
            ok = false;
            continue;
        }
        if (mpu_reset_begin(&g_mpu[i])) {
            begun |= (uint8_t)(1u << i);
        } else {
            dbg_printf("MPU%d: не удалось сбросить FIFO перед стартом (шаг %u)\r\n", i, (unsigned)s_rst_step);
            ok = false;
        }
    }
    HAL_Delay(MPU_RESET_WAIT_MS);            /* одна пауза на все датчики */
    for (int i = 0; i < 4; i++) {
        if (begun & (1u << i)) {
            g_mpu[i].rst_wait = 0;
            if (!mpu_reset_end(&g_mpu[i])) {
                dbg_printf("MPU%d: не удалось включить FIFO после сброса (шаг %u)\r\n", i, (unsigned)s_rst_step);
                ok = false;
            }
        }
    }
    return ok;
}

void mpu_diag_probe(mpu_dev_t *d, uint32_t *packed, uint8_t *valid)
{
    *packed = 0;
    *valid = 0;
#if DIAG_MPU_LOG
    static const uint8_t regs[4] = { R_USER_CTRL, R_PWR_MGMT_1, R_INT_ENABLE, R_FIFO_EN };
    for (int i = 0; i < 4; i++) {
        uint8_t v = 0;
        if (i2cb_read(d->bus, d->addr, regs[i], &v, 1)) {
            *packed |= (uint32_t)v << (8 * i);
            *valid |= (uint8_t)(1u << i);
        }
    }
#else
    (void)d;
#endif
}
