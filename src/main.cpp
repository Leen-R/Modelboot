#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "espnow.h"
#include "bno085_uart.h"
#include "my_ultrasoon.h"

// Shared robot state accessed safely across all tasks
typedef struct {
    bno085_data_t imu;
    ultrasonic_data_t ultrasonic;
    int16_t steering;
    int16_t throttle;
    bool rc_connected;
} robot_state_t;

static portMUX_TYPE s_state_mux = portMUX_INITIALIZER_UNLOCKED;
static robot_state_t s_robot_state = {};

// Task 1: Gyro / IMU (drains queued UART packets so only the freshest reading is kept)
static void imu_task(void *arg) {
    bno085_data_t local_imu;
    while (1) {
        int drained = 0;
        while (drained < 10 && bno085_uart_update(&local_imu)) {
            portENTER_CRITICAL(&s_state_mux);
            s_robot_state.imu = local_imu;
            portEXIT_CRITICAL(&s_state_mux);
            drained++;
        }
        vTaskDelay(1);
    }
}

// Task 2: Ultrasonic sensors (reads Sensor 1, waits 50ms, reads Sensor 2)
static void ultrasonic_task(void *arg) {
    ultrasonic_data_t local_us;
    while (1) {
        ultrasonic_sensors_update(&local_us);

        portENTER_CRITICAL(&s_state_mux);
        s_robot_state.ultrasonic = local_us;
        portEXIT_CRITICAL(&s_state_mux);

        vTaskDelay(pdMS_TO_TICKS(50)); // Brief pause before next pair of pings
    }
}

// Task 3: Actuator control loop (fixed 50Hz)
static void control_task(void *arg) {
    TickType_t last_wake = xTaskGetTickCount();
    while (1) {
        rc_state_t rc = espnow_get_state();

        portENTER_CRITICAL(&s_state_mux);
        ultrasonic_data_t us = s_robot_state.ultrasonic;
        portEXIT_CRITICAL(&s_state_mux);

        int16_t steering = rc.steering;
        int16_t throttle = rc.throttle;

        // Example collision stop using Sensor 1:
        // if (us.sensor1_err == ESP_OK && us.sensor1_cm < 25.0f && throttle > 0) {
        //     throttle = 0;
        // }
        (void)us;

        pwm_set_actuators(steering, throttle);

        portENTER_CRITICAL(&s_state_mux);
        s_robot_state.steering = steering;
        s_robot_state.throttle = throttle;
        s_robot_state.rc_connected = rc.connected;
        portEXIT_CRITICAL(&s_state_mux);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(20)); // 50Hz
    }
}

// Task 4: Serial telemetry print (20Hz so printing never slows down sensors/PWM)
static void telemetry_task(void *arg) {
    TickType_t last_wake = xTaskGetTickCount();
    while (1) {
        robot_state_t snap;
        portENTER_CRITICAL(&s_state_mux);
        snap = s_robot_state;
        portEXIT_CRITICAL(&s_state_mux);

        printf("RC:%s S:%4d T:%4d | XYZ:%6.1f,%6.1f,%6.1f | ",
               snap.rc_connected ? "OK" : "LOST",
               snap.steering, snap.throttle,
               snap.imu.x, snap.imu.y, snap.imu.z);

        if (snap.ultrasonic.sensor1_err == ESP_OK) {
            printf("US1:%6.1fcm ", snap.ultrasonic.sensor1_cm);
        } else {
            printf("US1:%s ", ultrasonic_err_to_str(snap.ultrasonic.sensor1_err));
        }

        if (snap.ultrasonic.sensor2_err == ESP_OK) {
            printf("US2:%6.1fcm\n", snap.ultrasonic.sensor2_cm);
        } else {
            printf("US2:%s\n", ultrasonic_err_to_str(snap.ultrasonic.sensor2_err));
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(50)); // 20Hz
    }
}

extern "C" void app_main(void) {
    vTaskDelay(pdMS_TO_TICKS(2000));

    espnow_and_pwm_init();
    ultrasonic_sensors_init();

    if (!bno085_uart_init()) {
        printf("BNO085 init failed!\n");
        return;
    }

    xTaskCreate(control_task,    "control",    4096, NULL, 5, NULL);
    xTaskCreate(imu_task,        "imu",        4096, NULL, 4, NULL);
    xTaskCreate(ultrasonic_task, "ultrasonic", 4096, NULL, 3, NULL);
    xTaskCreate(telemetry_task,  "telemetry",  4096, NULL, 1, NULL);
}