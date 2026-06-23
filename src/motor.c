#include "motor.h"

static TIM_HandleTypeDef htim4;

void Motor_Init(void)
{
    GPIO_InitTypeDef  GPIO_InitStruct = {0};
    TIM_OC_InitTypeDef sConfigOC = {0};

    /* ---- Clocks ---- */
    MOTOR_TIM_CLK_ENABLE();
    MOTOR_GPIO_CLK_ENABLE();

    /* ---- GPIO: PD12..PD15 → AF2 (TIM4) ---- */
    GPIO_InitStruct.Pin       = MOTOR_CH1_PIN | MOTOR_CH2_PIN |
                                MOTOR_CH3_PIN | MOTOR_CH4_PIN;
    GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull      = GPIO_NOPULL;
    GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate = MOTOR_GPIO_AF;
    HAL_GPIO_Init(MOTOR_GPIO_PORT, &GPIO_InitStruct);

    /* ---- TIM4 base ---- */
    htim4.Instance               = MOTOR_TIM;
    htim4.Init.Prescaler         = TIM4_PRESCALER;        /* 84-1   → 1 us  */
    htim4.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim4.Init.Period            = TIM4_ARR;              /* 19999  → 20 ms */
    htim4.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_PWM_Init(&htim4);

    /* ---- Four PWM channels ---- */
    sConfigOC.OCMode     = TIM_OCMODE_PWM1;
    sConfigOC.Pulse      = 1000u;  /* 1000 us = motor stop at boot */
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

    HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1);
    HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_2);
    HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_3);
    HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4);

    /* Start all channels and force outputs low */
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
}

void Motor_SetPulse(uint8_t ch, uint16_t pulse_us)
{
    /* Clamp to valid range */
    if (pulse_us < MOTOR_PULSE_MIN_US) pulse_us = MOTOR_PULSE_MIN_US;
    if (pulse_us > MOTOR_PULSE_MAX_US) pulse_us = MOTOR_PULSE_MAX_US;

    switch (ch)
    {
    case 1u:  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, pulse_us); break;
    case 2u:  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, pulse_us); break;
    case 3u:  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, pulse_us); break;
    case 4u:  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, pulse_us); break;
    default:  break;
    }
}

void Motor_SetAllPulses(uint16_t m1_us, uint16_t m2_us,
                        uint16_t m3_us, uint16_t m4_us)
{
    Motor_SetPulse(1u, m1_us);
    Motor_SetPulse(2u, m2_us);
    Motor_SetPulse(3u, m3_us);
    Motor_SetPulse(4u, m4_us);
}

void Motor_StopAll(void)
{
    Motor_SetAllPulses(MOTOR_PULSE_MIN_US, MOTOR_PULSE_MIN_US,
                       MOTOR_PULSE_MIN_US, MOTOR_PULSE_MIN_US);
}
