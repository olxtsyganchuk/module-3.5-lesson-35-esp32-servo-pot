#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/ledc.h"
#include "driver/gpio.h"

#define SERVO_GPIO      GPIO_NUM_4
#define SERVO_FREQ_HZ   50
#define SERVO_MAX_DUTY  ((1U << 14) - 1U)
#define SERVO_PERIOD_US 20000.0f

#define SERVO_MIN_US    500.0f
#define SERVO_MAX_US    2500.0f
#define STEP_DEG        15.0f
#define DELAY_MS        500   // Пауза між кроками (0.5 с)

static void set_servo_angle(float angle_deg) {
    float pulse_us = SERVO_MIN_US + (angle_deg / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US);
    uint32_t duty = (uint32_t)((pulse_us * SERVO_MAX_DUTY) / SERVO_PERIOD_US);

    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);

    printf("Angle: %5.1f deg | PWM: %4.0f us\n", angle_deg, pulse_us);
}

static void init_servo_pwm(void) {
    ledc_timer_config_t timer_cfg = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_14_BIT,
        .timer_num       = LEDC_TIMER_0,
        .freq_hz         = SERVO_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&timer_cfg);

    ledc_channel_config_t ch_cfg = {
        .gpio_num   = SERVO_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_0,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = LEDC_TIMER_0,
        .duty       = (uint32_t)((1500.0f * SERVO_MAX_DUTY) / SERVO_PERIOD_US),
        .hpoint     = 0,
    };
    ledc_channel_config(&ch_cfg);
}

void app_main(void) {
    init_servo_pwm();

    // 1. Старт у центрі (90° / 1500 us)
    set_servo_angle(90.0f);
    vTaskDelay(pdMS_TO_TICKS(1500));

    // 2. Повний прохід від 90° -> 180° -> 0° -> 90°
    for (float a = 90.0f; a <= 180.0f; a += STEP_DEG) {
        set_servo_angle(a);
        vTaskDelay(pdMS_TO_TICKS(DELAY_MS));
    }

    for (float a = 180.0f; a >= 0.0f; a -= STEP_DEG) {
        set_servo_angle(a);
        vTaskDelay(pdMS_TO_TICKS(DELAY_MS));
    }

    for (float a = 0.0f; a <= 90.0f; a += STEP_DEG) {
        set_servo_angle(a);
        vTaskDelay(pdMS_TO_TICKS(DELAY_MS));
    }

    printf("Done! Parked at center (90 deg).\n");
}