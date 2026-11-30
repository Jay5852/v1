#ifndef BNO085_H
#define BNO085_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float w, x, y, z;
    uint64_t time_us;
    uint8_t accuracy;  /* 0 unreliable, 1 low, 2 medium, 3 high */
} bno085_sample_t;

/* Call from a single foreground loop after board initialization.
 * 1 = fresh rotation vector, 0 = waiting, negative = sh2_err.h code.
 * Only a fresh sample changes *out. The next call after a session error
 * attempts a new hardware reset and opens a new session.
 */
int bno085_read(bno085_sample_t *out);

#ifdef __cplusplus
}
#endif

#endif
