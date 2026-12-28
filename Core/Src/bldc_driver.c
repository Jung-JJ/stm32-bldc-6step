/*
 * bldc_driver.c
 *
 *  Created on: 2026. 12. 13.
 *      Author: Jung-JJ
 */


#include "bldc_driver.h"

extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;

void BLDC_Driver_Init(void)
{
    BLDC_Driver_Disable();
    BLDC_Driver_SetPWM(0, 0, 0);

    /* Slave Timer Start */
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);

    /* Master Timer Start */
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
}

void BLDC_Driver_Enable(void)
{
    HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port,
                      MOTOR_EN_Pin,
                      GPIO_PIN_SET);
}

void BLDC_Driver_Disable(void)
{
    HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin, GPIO_PIN_RESET);
}

void BLDC_Driver_SetPWM(uint16_t u, uint16_t v, uint16_t w)
{
    if (u > BLDC_PWM_PERIOD) u = BLDC_PWM_PERIOD;
    if (v > BLDC_PWM_PERIOD) v = BLDC_PWM_PERIOD;
    if (w > BLDC_PWM_PERIOD) w = BLDC_PWM_PERIOD;

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, u);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, v);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, w);
}
