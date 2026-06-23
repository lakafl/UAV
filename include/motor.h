#ifndef __MOTOR_H
#define __MOTOR_H

#include "stm32f4xx_hal.h"

/* ESC standard: 50 Hz (20 ms period), 1000-2000 us pulse */
#define MOTOR_PWM_FREQ_HZ        50u
#define MOTOR_PULSE_MIN_US       1000u
#define MOTOR_PULSE_MAX_US       2000u
#define MOTOR_PERIOD_US          20000u

/* TIM4 CH1-PD12, CH2-PD13, CH3-PD14, CH4-PD15 */
#define MOTOR_TIM                TIM4
#define MOTOR_TIM_CLK_ENABLE()   __HAL_RCC_TIM4_CLK_ENABLE()
#define MOTOR_GPIO_CLK_ENABLE()  __HAL_RCC_GPIOD_CLK_ENABLE()
#define MOTOR_GPIO_PORT          GPIOD
#define MOTOR_CH1_PIN            GPIO_PIN_12
#define MOTOR_CH2_PIN            GPIO_PIN_13
#define MOTOR_CH3_PIN            GPIO_PIN_14
#define MOTOR_CH4_PIN            GPIO_PIN_15
#define MOTOR_GPIO_AF            GPIO_AF2_TIM4
#define MOTOR_CHANNELS           4u

/* Timer tick constants (168 MHz system clock → TIM4 on APB1 @ 84 MHz) */
#define TIM4_PRESCALER          83u    /* 84 MHz / 84 = 1 MHz → 1 us tick */
#define TIM4_ARR                19999u /* 20000 us period → 50 Hz           */

void Motor_Init(void);
void Motor_SetPulse(uint8_t ch, uint16_t pulse_us);
void Motor_SetAllPulses(uint16_t m1_us, uint16_t m2_us,
                        uint16_t m3_us, uint16_t m4_us);
void Motor_StopAll(void);

#endif
