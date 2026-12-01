#include "bno085_uart.h"

#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_rom_sys.h"

#include "sh2.h"
#include "sh2_SensorValue.h"
#include "sh2_err.h"

#define TAG "BNO085_UART"

#define BNO_UART_PORT   UART_NUM_1
#define BNO_TX_PIN      17   // BNO085 SCL
#define BNO_RX_PIN      18   // BNO085 SDA
#define BNO_RST_PIN     16   // BNO085 RST (-1 if unused)
#define BNO_BAUD_RATE   3000000
#define BNO_INTERVAL_US 20000 // 50 Hz

typedef enum {
    RX_WAIT_START,
    RX_WAIT_PROTO,
    RX_IN_FRAME
} rx_state_t;

static uint8_t    s_rx_buf[SH2_HAL_MAX_TRANSFER_IN];
static unsigned   s_rx_len = 0;
static rx_state_t s_rx_state = RX_WAIT_START;
static bool       s_rx_escaped = false;

static volatile bool s_reset_occurred = false;
static bno085_data_t s_latest = {0};
static bool          s_new_data = false;

static int uart_hal_write(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len)
{
    (void)self;
    uint8_t tx_frame[SH2_HAL_MAX_TRANSFER_OUT * 2 + 4];
    unsigned idx = 0;

    if (len > SH2_HAL_MAX_TRANSFER_OUT) {
        return 0;
    }

    tx_frame[idx++] = 0x7E;
    tx_frame[idx++] = 0x01;

    for (unsigned i = 0; i < len; i++) {
        uint8_t c = pBuffer[i];
        if (c == 0x7E || c == 0x7D) {
            tx_frame[idx++] = 0x7D;
            tx_frame[idx++] = c ^ 0x20;
        } else {
            tx_frame[idx++] = c;
        }
    }

    tx_frame[idx++] = 0x7E;

    // BNO085 requires >= 100 us spacing between host -> sensor UART bytes
    for (unsigned i = 0; i < idx; i++) {
        uart_write_bytes(BNO_UART_PORT, &tx_frame[i], 1);
        uart_wait_tx_done(BNO_UART_PORT, pdMS_TO_TICKS(5));
        esp_rom_delay_us(200);
    }

    return (int)len;
}

static int uart_hal_open(sh2_Hal_t *self)
{
    uart_flush_input(BNO_UART_PORT);
    s_rx_state = RX_WAIT_START;
    s_rx_len = 0;
    s_rx_escaped = false;

    if (BNO_RST_PIN >= 0) {
        gpio_set_level(BNO_RST_PIN, 0);
        vTaskDelay(pdMS_TO_TICKS(20));
        gpio_set_level(BNO_RST_PIN, 1);
    } else {
        uint8_t softreset_cmd[] = {0x05, 0x00, 0x01, 0x00, 0x01};
        uart_hal_write(self, softreset_cmd, sizeof(softreset_cmd));
    }

    return 0;
}

static void uart_hal_close(sh2_Hal_t *self)
{
    (void)self;
    uart_flush_input(BNO_UART_PORT);
}

static int uart_hal_read(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len, uint32_t *t_us)
{
    (void)self;
    uint8_t c = 0;

    while (uart_read_bytes(BNO_UART_PORT, &c, 1, 0) == 1) {
        switch (s_rx_state) {
        case RX_WAIT_START:
            if (c == 0x7E) {
                s_rx_state = RX_WAIT_PROTO;
            }
            break;

        case RX_WAIT_PROTO:
            if (c == 0x7E) {
                // Consecutive flag byte
            } else if (c == 0x01) {
                s_rx_len = 0;
                s_rx_escaped = false;
                s_rx_state = RX_IN_FRAME;
            } else {
                s_rx_state = RX_WAIT_START;
            }
            break;

        case RX_IN_FRAME:
            if (c == 0x7E) {
                if (s_rx_len > 0) {
                    unsigned copy_len = (s_rx_len <= len) ? s_rx_len : len;
                    memcpy(pBuffer, s_rx_buf, copy_len);
                    if (t_us) {
                        *t_us = (uint32_t)esp_timer_get_time();
                    }
                    s_rx_len = 0;
                    s_rx_state = RX_WAIT_PROTO;
                    return (int)copy_len;
                } else {
                    s_rx_state = RX_WAIT_PROTO;
                }
            } else if (c == 0x7D) {
                s_rx_escaped = true;
            } else {
                if (s_rx_escaped) {
                    c ^= 0x20;
                    s_rx_escaped = false;
                }
                if (s_rx_len < sizeof(s_rx_buf)) {
                    s_rx_buf[s_rx_len++] = c;
                } else {
                    s_rx_len = 0;
                    s_rx_state = RX_WAIT_START;
                }
            }
            break;
        }
    }

    vTaskDelay(1);
    return 0;
}

static uint32_t hal_get_time_us(sh2_Hal_t *self)
{
    (void)self;
    return (uint32_t)esp_timer_get_time();
}

static void sh2_event_cb(void *cookie, sh2_AsyncEvent_t *pEvent)
{
    (void)cookie;
    if (pEvent->eventId == SH2_RESET) {
        s_reset_occurred = true;
    }
}

static void sh2_sensor_cb(void *cookie, sh2_SensorEvent_t *pEvent)
{
    (void)cookie;
    sh2_SensorValue_t val;
    if (sh2_decodeSensorEvent(&val, pEvent) != SH2_OK) {
        return;
    }

    if (val.sensorId == SH2_ROTATION_VECTOR) {
        float w = val.un.rotationVector.real;
        float x = val.un.rotationVector.i;
        float y = val.un.rotationVector.j;
        float z = val.un.rotationVector.k;

        float sinp = 2.0f * (w * y - z * x);
        if (sinp > 1.0f) sinp = 1.0f;
        if (sinp < -1.0f) sinp = -1.0f;

        const float rad_to_deg = 57.2957795f;
        s_latest.x = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y)) * rad_to_deg;
        s_latest.y = asinf(sinp) * rad_to_deg;
        s_latest.z = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z)) * rad_to_deg;
        s_new_data = true;
    } else if (val.sensorId == SH2_ACCELEROMETER) {
        s_latest.ax = val.un.accelerometer.x;
        s_latest.ay = val.un.accelerometer.y;
        s_latest.az = val.un.accelerometer.z;
        s_new_data = true;
    }
}

static void enable_reports(void)
{
    sh2_SensorConfig_t cfg = {
        .reportInterval_us = BNO_INTERVAL_US,
    };
    sh2_setSensorConfig(SH2_ROTATION_VECTOR, &cfg);
    sh2_setSensorConfig(SH2_ACCELEROMETER, &cfg);
}

bool bno085_uart_init(void)
{
    if (BNO_RST_PIN >= 0) {
        gpio_config_t io_conf = {
            .pin_bit_mask = (1ULL << BNO_RST_PIN),
            .mode = GPIO_MODE_OUTPUT,
        };
        gpio_config(&io_conf);
        gpio_set_level(BNO_RST_PIN, 1);
    }

    const uart_config_t uart_cfg = {
        .baud_rate  = BNO_BAUD_RATE,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_param_config(BNO_UART_PORT, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(BNO_UART_PORT, BNO_TX_PIN, BNO_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(BNO_UART_PORT, 2048, 1024, 0, NULL, 0));

    static sh2_Hal_t hal = {
        .open      = uart_hal_open,
        .close     = uart_hal_close,
        .read      = uart_hal_read,
        .write     = uart_hal_write,
        .getTimeUs = hal_get_time_us,
    };

    while (1) {
        s_reset_occurred = false;
        if (sh2_open(&hal, sh2_event_cb, NULL) != SH2_OK) {
            ESP_LOGW(TAG, "sh2_open failed, retrying...");
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        for (int i = 0; i < 150 && !s_reset_occurred; i++) {
            sh2_service();
            vTaskDelay(pdMS_TO_TICKS(10));
        }

        if (s_reset_occurred) {
            break;
        }

        ESP_LOGW(TAG, "No BNO085 response yet, retrying...");
        sh2_close();
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    sh2_setSensorCallback(sh2_sensor_cb, NULL);
    enable_reports();
    s_reset_occurred = false;
    return true;
}

bool bno085_uart_update(bno085_data_t *out)
{
    if (s_reset_occurred) {
        s_reset_occurred = false;
        enable_reports();
    }

    sh2_service();

    if (s_new_data && out) {
        *out = s_latest;
        s_new_data = false;
        return true;
    }

    return false;
}