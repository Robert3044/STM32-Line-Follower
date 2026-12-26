#include "encoder.h"
#include "grey.h"
#include "motor_control.h"

// TIM2 右轮 / TIM4 左轮 编码器，TIM3 10ms 中断驱动控制

extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;

float Speed_L = 0.0f, Speed_R = 0.0f;
double encoder_L = 0.0, encoder_R = 0.0;
float Distance_L = 0.0f, Distance_R = 0.0f;
int32_t distance_L_cnt = 0, distance_R_cnt = 0;

void Robert_EncoderReset(void)
{
    distance_L_cnt = 0;
    distance_R_cnt = 0;
    Distance_L = 0.0f;
    Distance_R = 0.0f;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    int temp;

    if (htim == &htim3)
    {
        // 右轮
        temp = (short)__HAL_TIM_GetCounter(&htim2);
        __HAL_TIM_SetCounter(&htim2, 0);
        encoder_R = temp;
        distance_R_cnt += temp;
        // 周长0.048*pi，线数1040
        Distance_R = ((float)distance_R_cnt * 0.048f * 3.14f) / (1040.0f);
        Speed_R = ((float)temp * 0.048f * 3.14f) / (10.4f);

        // 左轮安装方向相反
        temp = (short)__HAL_TIM_GetCounter(&htim4);
        __HAL_TIM_SetCounter(&htim4, 0);
        encoder_L = -temp;
        distance_L_cnt -= temp;
        Distance_L = ((float)distance_L_cnt * 0.048f * 3.14f) / (1040.0f);
        Speed_L = ((float)encoder_L * 0.048f * 3.14f) / (10.4f);

        Robert_GreyRead();
        Robert_MotorGuard();
    }
}
