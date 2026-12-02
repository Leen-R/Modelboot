#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "espnow.h"
#include "bno085_uart.h"

// Shared robot state accessed safely across all tasks
typedef struct {
    bno085_data_t imu;
    float distance_cm;      // Ready for ultrasonic sensor
    int16_t steering;
    int16_t throttle;
    bool rc_connected;
} robot_state_t;

static portMUX_TYPE s_state_mux = portMUX_INITIALIZER_UNLOCKED;
static robot_state_t s_robot_state = {};

// Task 1: Gyro / IMU reader (keeps UART buffer drained so packets aren't dropped)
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

// Task 2: Future Ultrasonic reader (isolated so echo waits never block IMU or PWM)
static void ultrasonic_task(void *arg) {
    TickType_t last_wake = xTaskGetTickCount();
    while (1) {
        // TODO: Trigger ultrasonic & read distance via RMT or GPIO ISR + esp_timer
        float measured_cm = 999.0f;

        portENTER_CRITICAL(&s_state_mux);
        s_robot_state.distance_cm = measured_cm;
        portEXIT_CRITICAL(&s_state_mux);

        // HC-SR04 needs >= 50-60ms between pings to avoid echo crosstalk
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(60));
    }
}

// Task 3: Actuator control loop (exact 50Hz cadence)
static void control_task(void *arg) {
    TickType_t last_wake = xTaskGetTickCount();
    while (1) {
        rc_state_t rc = espnow_get_state();

        // Read latest sensor state if needed for safety/PID
        portENTER_CRITICAL(&s_state_mux);
        float dist = s_robot_state.distance_cm;
        portEXIT_CRITICAL(&s_state_mux);

        int16_t throttle = rc.throttle;
        int16_t steering = rc.steering;

        // Example future safety override using ultrasonic:
        // if (dist < 25.0f && throttle > 0) throttle = 0;
        (void)dist;

        pwm_set_actuators(steering, throttle);

        portENTER_CRITICAL(&s_state_mux);
        s_robot_state.steering = steering;
        s_robot_state.throttle = throttle;
        s_robot_state.rc_connected = rc.connected;
        portEXIT_CRITICAL(&s_state_mux);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(20)); // Fixed 50Hz
    }
}

// Task 4: Low-priority telemetry print (keeps slow UART printf out of control loop)
static void telemetry_task(void *arg) {
    TickType_t last_wake = xTaskGetTickCount();
    while (1) {
        robot_state_t snap;
        portENTER_CRITICAL(&s_state_mux);
        snap = s_robot_state;
        portEXIT_CRITICAL(&s_state_mux);

        printf("RC:%s | Steer:%4d | Throt:%4d | XYZ:%6.1f,%6.1f,%6.1f\n",
               snap.rc_connected ? "OK" : "LOST",
               snap.steering, snap.throttle,
               snap.imu.x, snap.imu.y, snap.imu.z);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(100)); // 10Hz logging
    }
}

extern "C" void app_main(void) {
    vTaskDelay(pdMS_TO_TICKS(2000));

    espnow_and_pwm_init();

    if (!bno085_uart_init()) {
        printf("BNO085 init failed!\n");
        return;
    }

    // Spawn concurrent tasks (higher number = higher priority)
    xTaskCreate(control_task,    "control",    4096, NULL, 5, NULL);
    xTaskCreate(imu_task,        "imu",        4096, NULL, 4, NULL);
    xTaskCreate(ultrasonic_task, "ultrasonic", 2048, NULL, 3, NULL);
    xTaskCreate(telemetry_task,  "telemetry",  4096, NULL, 1, NULL);
}