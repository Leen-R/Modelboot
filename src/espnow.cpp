#include "espnow.h"

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/ledc.h"

#define SERVO_PIN           GPIO_NUM_3
#define THROTTLE_PIN        GPIO_NUM_10
#define FAILSAFE_TIMEOUT_US 500000  // 500 ms without signal -> neutral failsafe

typedef struct {
    int16_t steering;
    int16_t throttle;
} espnow_payload_t;

static portMUX_TYPE s_rc_mux = portMUX_INITIALIZER_UNLOCKED;
static int16_t s_target_steering = 0;
static int16_t s_target_throttle = 0;
static int64_t s_last_rx_us = 0;

static int16_t clamp_100(int16_t val) {
    if (val > 100) return 100;
    if (val < -100) return -100;
    return val;
}

extern "C" void OnDataRecv(const esp_now_recv_info_t *esp_now_info, const uint8_t *incomingData, int len) {
    if (len != sizeof(espnow_payload_t)) {
        return; // Ignore malformed packets
    }

    espnow_payload_t payload;
    memcpy(&payload, incomingData, sizeof(payload));

    portENTER_CRITICAL(&s_rc_mux);
    s_target_steering = clamp_100(payload.steering);
    s_target_throttle = clamp_100(payload.throttle);
    s_last_rx_us = esp_timer_get_time();
    portEXIT_CRITICAL(&s_rc_mux);
}

static void wifi_espnow_init(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    esp_netif_init();
    esp_event_loop_create_default();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_start();

    esp_now_init();
    esp_now_register_recv_cb(OnDataRecv);

    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    printf("\n=========================================\n");
    printf("DEVICE MAC ADDRESS: %02X:%02X:%02X:%02X:%02X:%02X\n",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    printf("=========================================\n\n");
}

static void pwm_timer_and_channels_init(void) {
    // Shared 50Hz timer
    ledc_timer_config_t ledc_timer = {};
    ledc_timer.speed_mode       = LEDC_LOW_SPEED_MODE;
    ledc_timer.duty_resolution  = LEDC_TIMER_14_BIT; // 16384 steps
    ledc_timer.timer_num        = LEDC_TIMER_0;
    ledc_timer.freq_hz          = 50;
    ledc_timer.clk_cfg          = LEDC_AUTO_CLK;
    ledc_timer_config(&ledc_timer);

    // Steering Channel (Channel 0 -> GPIO 4)
    ledc_channel_config_t steering_channel = {};
    steering_channel.gpio_num   = SERVO_PIN;
    steering_channel.speed_mode = LEDC_LOW_SPEED_MODE;
    steering_channel.channel    = LEDC_CHANNEL_0;
    steering_channel.intr_type  = LEDC_INTR_DISABLE;
    steering_channel.timer_sel  = LEDC_TIMER_0;
    steering_channel.duty       = 0;
    steering_channel.hpoint     = 0;
    ledc_channel_config(&steering_channel);

    // Throttle Channel (Channel 1 -> GPIO 5)
    ledc_channel_config_t throttle_channel = {};
    throttle_channel.gpio_num   = THROTTLE_PIN;
    throttle_channel.speed_mode = LEDC_LOW_SPEED_MODE;
    throttle_channel.channel    = LEDC_CHANNEL_1;
    throttle_channel.intr_type  = LEDC_INTR_DISABLE;
    throttle_channel.timer_sel  = LEDC_TIMER_0;
    throttle_channel.duty       = 0;
    throttle_channel.hpoint     = 0;
    ledc_channel_config(&throttle_channel);
}

void espnow_and_pwm_init(void) {
    wifi_espnow_init();
    pwm_timer_and_channels_init();
}

rc_state_t espnow_get_state(void) {
    rc_state_t state;
    int64_t last_rx;

    portENTER_CRITICAL(&s_rc_mux);
    state.steering = s_target_steering;
    state.throttle = s_target_throttle;
    last_rx = s_last_rx_us;
    portEXIT_CRITICAL(&s_rc_mux);

    int64_t now = esp_timer_get_time();
    state.connected = (last_rx > 0) && ((now - last_rx) < FAILSAFE_TIMEOUT_US);

    if (!state.connected) {
        state.steering = 0;
        state.throttle = 0;
    }

    return state;
}

void pwm_set_actuators(int16_t steering, int16_t throttle) {
    steering = clamp_100(steering);
    throttle = clamp_100(throttle);

    uint32_t steering_pulse_us = 1500 + (steering * 5);
    uint32_t throttle_pulse_us = 1500 + (throttle * 5);

    uint32_t steering_duty = (steering_pulse_us * 16384) / 20000;
    uint32_t throttle_duty = (throttle_pulse_us * 16384) / 20000;

    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, steering_duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);

    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, throttle_duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}