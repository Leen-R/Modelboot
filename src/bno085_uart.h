#pragma once
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float x;   // Roll (deg)
    float y;   // Pitch (deg)
    float z;   // Yaw (deg)
    float ax;  // Accel X (m/s^2)
    float ay;  // Accel Y (m/s^2)
    float az;  // Accel Z (m/s^2)
} bno085_data_t;

bool bno085_uart_init(void);
bool bno085_uart_update(bno085_data_t *out);

#ifdef __cplusplus
}
#endif