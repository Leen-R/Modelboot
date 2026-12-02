#pragma once

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    int16_t steering;
    int16_t throttle;
    bool connected;     // False if no packet received within failsafe timeout
} rc_state_t;

// Initializes NVS, Wi-Fi, ESP-NOW, prints MAC address, and sets up 50Hz LEDC PWM
void espnow_and_pwm_init(void);

// Thread-safe getter for the latest RC steering/throttle state + failsafe check
rc_state_t espnow_get_state(void);

// Applies -100..100 steering and throttle values to the LEDC PWM hardware
void pwm_set_actuators(int16_t steering, int16_t throttle);