/**
 * emd_api.h — прототипы функций MotionDriver в двух вариантах (суффиксы _6050 и _6500).
 * Имена получаются автоматически tools/gen_emd_variants.py; здесь — только то, что вызывает приложение.
 * struct int_param_s в сборке не используется (reg_int_cb — пустая заглушка), передаётся NULL.
 */
#ifndef EMD_API_H
#define EMD_API_H

#define EMD_DECLARE(S)                                                    \
    int mpu_init_##S(void *int_param);                                    \
    int mpu_set_sensors_##S(unsigned char sensors);                       \
    int mpu_configure_fifo_##S(unsigned char sensors);                    \
    int mpu_set_sample_rate_##S(unsigned short rate);                     \
    int mpu_set_gyro_fsr_##S(unsigned short fsr);                         \
    int mpu_set_accel_fsr_##S(unsigned char fsr);                         \
    int mpu_set_lpf_##S(unsigned short lpf);                              \
    int mpu_set_dmp_state_##S(unsigned char enable);                      \
    int dmp_load_motion_driver_firmware_##S(void);                        \
    int dmp_set_orientation_##S(unsigned short orient);                   \
    int dmp_enable_feature_##S(unsigned short mask);                      \
    int dmp_set_fifo_rate_##S(unsigned short rate);

EMD_DECLARE(6050)
EMD_DECLARE(6500)

/* Порт: выбор датчика, к которому обращается MotionDriver */
struct mpu_dev_s;
void emd_select(void *dev);

#endif
