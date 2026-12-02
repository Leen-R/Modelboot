#pragma once

#include <stdbool.h>
#include "esp_err.h"

typedef struct {
    float sensor1_cm;
    float sensor2_cm;
    esp_err_t sensor1_err;
    esp_err_t sensor2_err;
} ultrasonic_data_t;

// Initializes both ultrasonic sensors
void ultrasonic_sensors_init(void);

// Measures both sensors one after the other (with a 50ms crosstalk gap)
void ultrasonic_sensors_update(ultrasonic_data_t *out);

// Converts ultrasonic error codes to a short readable string for printing
const char *ultrasonic_err_to_str(esp_err_t err);