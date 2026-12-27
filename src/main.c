#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"

// Піни
#define SERVO_GPIO          GPIO_NUM_4
#define POT_ADC_CHANNEL     ADC_CHANNEL_0   // Для ESP32-S3: ADC1_CH0 = GPIO 1

// Межі кутів і PWM
#define POT_MAX_ANGLE       300.0f
#define SERVO_MAX_ANGLE     180.0f
#define SERVO_MIN_US        500.0f
#define SERVO_MAX_US        2500.0f

#define SERVO_MAX_DUTY      ((1U << 14) - 1U)
#define SERVO_PERIOD_US     20000.0f

// Функція обмеження значення в діапазоні [min_val, max_val]
static float clampf(float value, float min_val, float max_val) {
    if (value < min_val) return min_val;
    if (value > max_val) return max_val;
    return value;
}

static uint32_t angle_to_duty(float angle_deg) {
    float pulse_us = SERVO_MIN_US + (angle_deg / SERVO_MAX_ANGLE) * (SERVO_MAX_US - SERVO_MIN_US);
    return (uint32_t)((pulse_us * SERVO_MAX_DUTY) / SERVO_PERIOD_US);
}

static void init_servo_pwm(float initial_angle_deg) {
    ledc_timer_config_t timer_cfg = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_14_BIT,
        .timer_num       = LEDC_TIMER_0,
        .freq_hz         = 50,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&timer_cfg);

    ledc_channel_config_t ch_cfg = {
        .gpio_num   = SERVO_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_0,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = LEDC_TIMER_0,
        .duty       = angle_to_duty(initial_angle_deg), // Одразу стартуємо з поточного положення потенціометра
        .hpoint     = 0,
    };
    ledc_channel_config(&ch_cfg);
}

static adc_oneshot_unit_handle_t init_pot_adc(void) {
    adc_oneshot_unit_handle_t adc_handle = NULL;
    adc_oneshot_unit_init_cfg_t init_cfg = {
        .unit_id = ADC_UNIT_1,
    };
    adc_oneshot_new_unit(&init_cfg, &adc_handle);

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    adc_oneshot_config_channel(adc_handle, POT_ADC_CHANNEL, &chan_cfg);

    return adc_handle;
}

void app_main(void) {
    
    // Даємо час Serial Monitor підключитися після перезавантаження плати
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 1. Спочатку вмикаємо АЦП і читаємо початкове положення потенціометра
    adc_oneshot_unit_handle_t adc_handle = init_pot_adc();
    int raw = 0;
    adc_oneshot_read(adc_handle, POT_ADC_CHANNEL, &raw);
    float pot_angle = ((float)raw / 4095.0f) * POT_MAX_ANGLE;
    float servo_angle = clampf(pot_angle, 0.0f, SERVO_MAX_ANGLE);

    // 2. Запускаємо PWM одразу з цього кута (без зайвого ривка в 90°)
    init_servo_pwm(servo_angle);

    while (1) {
        adc_oneshot_read(adc_handle, POT_ADC_CHANNEL, &raw);

        pot_angle = ((float)raw / 4095.0f) * POT_MAX_ANGLE;
        servo_angle = clampf(pot_angle, 0.0f, SERVO_MAX_ANGLE);

        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, angle_to_duty(servo_angle));
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);

        printf("RAW: %4d | Pot: %5.1f deg | Servo: %5.1f deg\n", raw, pot_angle, servo_angle);

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}