#include "pid.h"

void Robert_PidInit(PID_Structure* pid, float Kp, float Ki, float Kd, float Output_Limit, float Target_Value, float Integral_Limit)
{
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    pid->Output_Limit = Output_Limit;
    pid->Integral_Limit = Integral_Limit;
    pid->Prev_Error = 0.0f;
    pid->Integral = 0.0f;
    pid->Target_Value = Target_Value;
}

PID_Structure Speed_Left_Pid;
PID_Structure Speed_Right_Pid;
PID_Structure Grey_BlackLine_Pid;

// 增益表，字段顺序：{ Kp, Ki, Kd, Output_Limit, Integral_Limit }
// 索引就是档位，同一时刻只用其中一套
Pid_Gain Speed_Pid_Gain_Table[2] =
{
    // [PID_BAND_LOW]  速度环低速档
    { 229.9f, 4.7932f, 0.0f, 7200.0f, 400.0f },
    // [PID_BAND_HIGH] 速度环高速档
    { 289.9f, 4.7932f, 0.0f, 7200.0f, 750.0f }
};

Pid_Gain Line_Pid_Gain_Table[2] =
{
    // [PID_BAND_LOW]  循迹环低速档
    { -1.38f, 0.0000f, 0.0f, 7200.0f, 900.0f },
    // [PID_BAND_HIGH] 循迹环高速档
    { -1.48f, 0.0000f, 0.0f, 7200.0f, 1500.0f }
};

static void PidInitFromGain(PID_Structure* pid, const Pid_Gain* gain)
{
    Robert_PidInit(pid, gain->Kp, gain->Ki, gain->Kd, gain->Output_Limit, 0.0f, gain->Integral_Limit);
}

// 当前用的是哪一档，用来判断要不要真换参数
static int cur_band = PID_BAND_HIGH;

void Robert_PidSetup(void)
{
    PidInitFromGain(&Speed_Left_Pid, &Speed_Pid_Gain_Table[PID_BAND_HIGH]);
    PidInitFromGain(&Speed_Right_Pid, &Speed_Pid_Gain_Table[PID_BAND_HIGH]);
    PidInitFromGain(&Grey_BlackLine_Pid, &Line_Pid_Gain_Table[PID_BAND_HIGH]);
    cur_band = PID_BAND_HIGH;
}

static void PidApplyGain(PID_Structure* pid, const Pid_Gain* gain)
{
    // 按 Ki 变化比例换算积分，让 Ki*Integral 连续，换档那一拍输出不会跳
    if (pid->Ki > 0.0f && gain->Ki > 0.0f)
        pid->Integral *= pid->Ki / gain->Ki;
    else
        pid->Integral = 0.0f;

    pid->Kp = gain->Kp;
    pid->Ki = gain->Ki;
    pid->Kd = gain->Kd;
    pid->Output_Limit = gain->Output_Limit;
    pid->Integral_Limit = gain->Integral_Limit;

    if (pid->Integral > pid->Integral_Limit) pid->Integral = pid->Integral_Limit;
    else if (pid->Integral < -pid->Integral_Limit) pid->Integral = -pid->Integral_Limit;
}

// 每个控制周期调一次：档位没变就直接返回，跨 80 时才真正换参数
void Robert_PidBandSelect(int Speed_target)
{
    int band = (Speed_target >= PID_BAND_LIMIT) ? PID_BAND_HIGH : PID_BAND_LOW;

    if (band == cur_band)
        return;
    cur_band = band;

    PidApplyGain(&Speed_Left_Pid, &Speed_Pid_Gain_Table[band]);
    PidApplyGain(&Speed_Right_Pid, &Speed_Pid_Gain_Table[band]);
    PidApplyGain(&Grey_BlackLine_Pid, &Line_Pid_Gain_Table[band]);
}

float Robert_PidCalc(PID_Structure* pid, float Current_Value)
{
    float Error = pid->Target_Value - Current_Value;

    pid->Integral += Error;
    if (pid->Integral > pid->Integral_Limit) pid->Integral = pid->Integral_Limit;
    else if (pid->Integral < -pid->Integral_Limit) pid->Integral = -pid->Integral_Limit;

    float derivative = Error - pid->Prev_Error;

    float Output = (pid->Kp * Error)
                + (pid->Ki * pid->Integral)
                + (pid->Kd * derivative);

    if (Output > pid->Output_Limit) Output = pid->Output_Limit;
    else if (Output < -pid->Output_Limit) Output = -pid->Output_Limit;

    pid->Prev_Error = Error;
    return Output;
}

// D 用外部角速度（陀螺仪）
float Robert_PidCalcGyro(PID_Structure* pid, float Current_Value, int16_t Angle_Speed)
{
    float Error = pid->Target_Value - Current_Value;

    pid->Integral += Error;
    if (pid->Integral > pid->Integral_Limit) pid->Integral = pid->Integral_Limit;
    else if (pid->Integral < -pid->Integral_Limit) pid->Integral = -pid->Integral_Limit;

    float Output = (pid->Kp * Error)
                + (pid->Ki * pid->Integral)
                + (pid->Kd * Angle_Speed);

    if (Output > pid->Output_Limit) Output = pid->Output_Limit;
    else if (Output < -pid->Output_Limit) Output = -pid->Output_Limit;

    return Output;
}
