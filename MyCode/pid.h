#ifndef __PID_H__
#define __PID_H__

#include "main.h"

typedef struct
{
	float Kp;
	float Ki;
	float Kd;
	float Target_Value;
	float Prev_Error;
	float Integral;
	float Output_Limit;
	float Integral_Limit;
} PID_Structure;

// 一组 PID 增益，速度环和循迹环各有一张表
typedef struct
{
	float Kp;
	float Ki;
	float Kd;
	float Output_Limit;
	float Integral_Limit;
} Pid_Gain;

typedef enum
{
	PID_BAND_LOW = 0,    // Speed_target <  PID_BAND_LIMIT
	PID_BAND_HIGH = 1    // Speed_target >= PID_BAND_LIMIT
} Pid_Band;

#define PID_BAND_LIMIT  50   // 高速/低速分界，改这里两环一起挪

extern PID_Structure Speed_Left_Pid;
extern PID_Structure Speed_Right_Pid;
extern PID_Structure Grey_BlackLine_Pid;
extern Pid_Gain Speed_Pid_Gain_Table[2];
extern Pid_Gain Line_Pid_Gain_Table[2];

void Robert_PidInit(PID_Structure* pid, float Kp, float Ki, float Kd, float Output_Limit, float Target_Value, float Integral_Limit);
float Robert_PidCalc(PID_Structure* pid, float Current_Value);
float Robert_PidCalcGyro(PID_Structure* pid, float Current_Value, int16_t Angle_Speed);
void Robert_PidSetup(void);
void Robert_PidBandSelect(int Speed_target);

#endif
