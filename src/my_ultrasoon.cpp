#include "my_ultrasoon.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include <ultrasonic.h>

// 2.5m - 3.0m is plenty for an RC vehicle and keeps echo timeouts shorter
#define MAX_DISTANCE_M 3.0f

// Sensor 1 pins — CHANGED from 4 & 5 to avoid conflict with Servo (4) and Throttle (5)!
// Pick two free GPIOs for your specific ESP32 board (avoid 6-11 on classic ESP32, 18-19 on C3)
#define TRIGGER_1_GPIO GPIO_NUM_4
#define ECHO_1_GPIO    GPIO_NUM_5

// Sensor 2 pins
#define TRIGGER_2_GPIO GPIO_NUM_7
#define ECHO_2_GPIO    GPIO_NUM_6

static ultrasonic_sensor_t s_sensor1;
static ultrasonic_sensor_t s_sensor2;

static esp_err_t measure_cm(const ultrasonic_sensor_t *sensor, float *out_cm) {
    float distance_m = 0.0f;
    esp_err_t res = ultrasonic_measure(sensor, MAX_DISTANCE_M, &distance_m);
    if (res == ESP_OK) {
        *out_cm = distance_m * 100.0f;
    }
    return res;
}

void ultrasonic_sensors_init(void) {
    s_sensor1.trigger_pin = TRIGGER_1_GPIO;
    s_sensor1.echo_pin    = ECHO_1_GPIO;

    s_sensor2.trigger_pin = TRIGGER_2_GPIO;
    s_sensor2.echo_pin    = ECHO_2_GPIO;

    ESP_ERROR_CHECK(ultrasonic_init(&s_sensor1));
    ESP_ERROR_CHECK(ultrasonic_init(&s_sensor2));
}

void ultrasonic_sensors_update(ultrasonic_data_t *out) {
    out->sensor1_err = measure_cm(&s_sensor1, &out->sensor1_cm);

    // Wait 50ms between sensors so echoes die down and avoid acoustic crosstalk
    vTaskDelay(pdMS_TO_TICKS(50));

    out->sensor2_err = measure_cm(&s_sensor2, &out->sensor2_cm);
}

const char *ultrasonic_err_to_str(esp_err_t err) {
    switch (err) {
        case ESP_OK:                        return "OK";
        case ESP_ERR_ULTRASONIC_PING:         return "PING_ERR";
        case ESP_ERR_ULTRASONIC_PING_TIMEOUT: return "NO_DEV";
        case ESP_ERR_ULTRASONIC_ECHO_TIMEOUT: return "OUT_OF_RANGE";
        default:                              return esp_err_to_name(err);
    }
}