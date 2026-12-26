#include "motor_control.h"
#include "pid.h"
#include "motor.h"
#include "encoder.h"
#include "track.h"
#include "track_route.h"
#include "grey.h"

// 10ms 周期：循迹差速 + 双轮速度环 → Load

int16_t Grey_Black_Line_PID_Out;
int16_t Left_Speed_PID_Out;
int16_t Right_Speed_PID_Out;

volatile uint8_t Robert_MotorStop = 0;

void Robert_MotorRun(void)
{
    total = Grey[0] + Grey[1] + Grey[2] + Grey[3] + Grey[4] + Grey[5] + Grey[6] + Grey[7];

    Robert_RouteRun();

    // 按本周期目标速度选档，速度环和循迹环一起换参数
    Robert_PidBandSelect(Speed_target);

    Grey_BlackLine_Pid.Target_Value = 0;
    // 第三个参数 0 是 D 项输入，想用上 Kd 得换成 Robert_PidCalc
    Grey_Black_Line_PID_Out = (int16_t)Robert_PidCalcGyro(&Grey_BlackLine_Pid, Grey_Current_Line_Data, 0);

    Speed_Left_Pid.Target_Value = Speed_target + Grey_Black_Line_PID_Out;
    Speed_Right_Pid.Target_Value = Speed_target - Grey_Black_Line_PID_Out;

    Left_Speed_PID_Out = (int16_t)Robert_PidCalc(&Speed_Left_Pid, encoder_L);
    Right_Speed_PID_Out = (int16_t)Robert_PidCalc(&Speed_Right_Pid, encoder_R);

    Robert_MotorSet(Left_Speed_PID_Out, Right_Speed_PID_Out);
}

void Robert_MotorGuard(void)
{
    static int flag = 0;
    static uint8_t last_run = 0;
    static uint16_t start_delay = 0;   // 起步延时，单位 10ms，50 就是 0.5s

    if (flag == 0 && (Grey[0] == 1 || Grey[7] == 1) && Err >= 9.35)
    {
        Last_distance_1 = distance;
        flag = 1;
    }
    if (flag == 1)
        ERR = distance - Last_distance_1;

    if (ERR > 0.23)
    {
        Robert_MotorStop = 0;
        flag = 0;
    }

    // 按键按下后先等一会，不马上起步
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_12) == 0)
    {
        if (Robert_MotorStop == 0 && start_delay == 0)
            start_delay = 50;      // 0.5s
    }

    if (start_delay > 0)
    {
        start_delay--;
        if (start_delay == 0)
            Robert_MotorStop = 1;  // 延时结束，开始跑
    }

    if (Robert_MotorStop == 1)
    {
        if (last_run == 0)
            Robert_RouteReset();  // 停→跑：清零里程与赛段状态
        last_run = 1;
        Robert_MotorRun();
    }
    else
    {
        last_run = 0;
        Robert_MotorSet(0, 0);    // 没起步，电机不动
    }
}
