// ATKP 组帧与流式解析实现
#include "atkp.h"

#include <string.h>

// 累加和：帧头 + msgID + dataLen + data
static uint8_t atkp_sum(const uint8_t *p, size_t n)
{
    uint8_t s = 0;
    for (size_t i = 0; i < n; i++) {
        s = (uint8_t)(s + p[i]);
    }
    return s;
}

size_t atkp_build_remoter_data(uint8_t *out, size_t out_size, const atkp_remoter_data_t *d)
{
    const size_t total = 2 + 1 + 1 + 1 + sizeof(atkp_remoter_data_t) + 1; // 33
    if (out == NULL || d == NULL || out_size < total) {
        return 0;
    }
    out[0] = ATKP_DOWN_H1;
    out[1] = ATKP_DOWN_H2;
    out[2] = ATKP_DOWN_REMOTER;
    out[3] = (uint8_t)(1 + sizeof(atkp_remoter_data_t)); // 28
    out[4] = ATKP_REMOTER_DATA;
    memcpy(&out[5], d, sizeof(atkp_remoter_data_t));
    out[total - 1] = atkp_sum(out, total - 1);
    return total;
}

size_t atkp_build_remoter_cmd(uint8_t *out, size_t out_size, uint8_t cmd, uint8_t param)
{
    const size_t total = 2 + 1 + 1 + 3 + 1; // 8
    if (out == NULL || out_size < total) {
        return 0;
    }
    out[0] = ATKP_DOWN_H1;
    out[1] = ATKP_DOWN_H2;
    out[2] = ATKP_DOWN_REMOTER;
    out[3] = 3;
    out[4] = ATKP_REMOTER_CMD;
    out[5] = cmd;
    out[6] = param;
    out[total - 1] = atkp_sum(out, total - 1);
    return total;
}
