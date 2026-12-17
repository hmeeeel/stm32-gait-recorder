#include "mpu_logic.h"

fifo_plan_t mpu_fifo_plan(uint16_t count, uint16_t cap, bool rechecked)
{
    fifo_plan_t r = { FP_EMPTY, 0 };

    if (count == 0u) {
        return r;
    }
    /* Заполнение до предела: при перезаписи MPU выставляет флаг переполнения, а FIFO_COUNT = cap.
     * Порог «cap − 1 пакет» отсекает также состояние, когда за один тик накопилось почти всё FIFO. */
    if (count + MPU_PACKET_LEN > cap) {
        r.act = FP_RESET_OVERFLOW;
        return r;
    }
    if ((count % MPU_PACKET_LEN) != 0u) {
        r.act = rechecked ? FP_RESET_DESYNC : FP_RECHECK;
        return r;
    }
    r.act = FP_READ;
    r.n_pkts = (uint16_t)(count / MPU_PACKET_LEN);
    return r;
}

static int32_t be32(const uint8_t *p)
{
    return (int32_t)(((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3]);
}

static int16_t be16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

void mpu_parse_packet(const uint8_t p[MPU_PACKET_LEN], mpu_sample_t *out)
{
    for (int i = 0; i < 4; i++) {
        out->q[i] = be32(&p[4 * i]);
    }
    for (int i = 0; i < 3; i++) {
        out->a[i] = be16(&p[16 + 2 * i]);
        out->g[i] = be16(&p[22 + 2 * i]);
    }
}

bool mpu_quat_plausible(const mpu_sample_t *s)
{
    /* сумма квадратов в формате Q60; единица = 2^60 */
    uint64_t sum = 0;
    for (int i = 0; i < 4; i++) {
        int64_t v = s->q[i];
        sum += (uint64_t)(v * v);
    }
    const uint64_t one = 1ULL << 60;
    return sum > (one - one / 4u) && sum < (one + one / 4u);
}
