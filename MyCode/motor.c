#include "motor.h"
#include <stdlib.h>

// 左轮 TIM1_CH1(PA8)+PB14/15，右轮 TIM1_CH4(PA11)+PB12/13
// PWM 0~7200 (10kHz)

extern TIM_HandleTypeDef htim1;

void Robert_MotorSet(int moto1, int moto2)
{
    if (moto1 > 0)
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);
    }
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, abs(moto1));

    if (moto2 > 0)
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
    }
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4, abs(moto2));
}
