#include "spsc.h"
#include <string.h>

#if defined(__GNUC__) && defined(__arm__)
#define BARRIER() __asm volatile ("dmb" ::: "memory")
#else
#define BARRIER() __sync_synchronize()
#endif

void spsc_init(spsc_t *q, uint8_t *storage, uint32_t size)
{
    q->buf = storage;
    q->size = size;
    q->head = 0;
    q->tail = 0;
    q->dropped = 0;
    q->put_ok = 0;
    q->peak = 0;
}

void spsc_reset(spsc_t *q)
{
    q->head = 0;
    q->tail = 0;
    q->dropped = 0;
    q->put_ok = 0;
    q->peak = 0;
}

static uint32_t used_of(uint32_t head, uint32_t tail, uint32_t size)
{
    return (head >= tail) ? (head - tail) : (size - (tail - head));
}

uint32_t spsc_used(const spsc_t *q)
{
    return used_of(q->head, q->tail, q->size);
}

bool spsc_put(spsc_t *q, const uint8_t *frame, uint32_t len)
{
    uint32_t head = q->head;
    uint32_t tail = q->tail;
    uint32_t freeb = q->size - 1u - used_of(head, tail, q->size);

    if (len > freeb) {
        q->dropped++;
        return false;
    }
    uint32_t first = q->size - head;
    if (first > len) {
        first = len;
    }
    memcpy(&q->buf[head], frame, first);
    if (len > first) {
        memcpy(&q->buf[0], frame + first, len - first);
    }
    head += len;
    if (head >= q->size) {
        head -= q->size;
    }
    BARRIER();
    q->head = head;
    q->put_ok++;
    uint32_t u = used_of(head, tail, q->size);
    if (u > q->peak) {
        q->peak = u;
    }
    return true;
}

uint32_t spsc_peek(const spsc_t *q, uint32_t offset, uint8_t *dst, uint32_t n)
{
    uint32_t avail = spsc_used(q);
    if (offset >= avail) {
        return 0;
    }
    if (n > avail - offset) {
        n = avail - offset;
    }
    uint32_t pos = q->tail + offset;
    if (pos >= q->size) {
        pos -= q->size;
    }
    uint32_t first = q->size - pos;
    if (first > n) {
        first = n;
    }
    memcpy(dst, &q->buf[pos], first);
    if (n > first) {
        memcpy(dst + first, &q->buf[0], n - first);
    }
    return n;
}

void spsc_consume(spsc_t *q, uint32_t n)
{
    uint32_t tail = q->tail + n;
    if (tail >= q->size) {
        tail -= q->size;
    }
    BARRIER();
    q->tail = tail;
}

uint32_t spsc_linear(const spsc_t *q, const uint8_t **p)
{
    uint32_t head = q->head;
    uint32_t tail = q->tail;
    *p = &q->buf[tail];
    return (head >= tail) ? (head - tail) : (q->size - tail);
}

uint8_t *spsc_claim(spsc_t *q, uint32_t len)
{
    uint32_t freeb = q->size - 1u - spsc_used(q);
    if (len > freeb || q->head + len > q->size) {
        return 0;
    }
    return &q->buf[q->head];
}

void spsc_commit(spsc_t *q, uint32_t len)
{
    uint32_t head = q->head + len;
    if (head >= q->size) {
        head -= q->size;
    }
    BARRIER();
    q->head = head;
}
