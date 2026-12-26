#include "grey.h"

// PA4~7, PB0/1/10/11

uint8_t Grey[8];
int xunjishu;

void Robert_GreyRead(void)
{
    Grey[0] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4);
    Grey[1] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5);
    Grey[2] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6);
    Grey[3] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_7);
    Grey[4] = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0);
    Grey[5] = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1);
    Grey[6] = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10);
    Grey[7] = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11);

    xunjishu = Grey[0]*(1<<7) + Grey[1]*(1<<6) + Grey[2]*(1<<5) + Grey[3]*(1<<4) +
               Grey[4]*(1<<3) + Grey[5]*(1<<2) + Grey[6]*(1<<1) + Grey[7]*(1<<0);
}
