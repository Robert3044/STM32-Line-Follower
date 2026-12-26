#include "track_route.h"
#include "track.h"
#include "grey.h"
#include "encoder.h"
#include "pid.h"

// 按行驶距离分路段，设置车速并选择循迹模式

int Speed_target = 65;
float distance = 0;
float Err = 0, ERR = 0;
float Last_distance = 0;
float Last_distance_1 = 0;
int Turn_flag = 0;
int total = 0;

// 速度渐变，每周期往目标速度靠近 step
static void Speed_Ramp(int goal, int step)
{
    if (Speed_target < goal) {
        Speed_target += step;
        if (Speed_target > goal) Speed_target = goal;
    } else if (Speed_target > goal) {
        Speed_target -= step;
        if (Speed_target < goal) Speed_target = goal;
    }
}

// 记一下上一段跑的是哪个函数，用来判断有没有换段
static void (*last_seg_fn)(void) = 0;

// Seg12/Seg13 状态，启动时一并清零
static int seg12_flag = 0;
static float seg12_last_distance = 0, seg12_err = 0;
static int seg12_sta_ru_0 = 0, seg12_sta_ru_1 = 0, seg12_sta_mid_1 = 0,
           seg12_sta_ru_2 = 0, seg12_sta_mid_2 = 0,
           seg12_sta_ru_3 = 0, seg12_sta_mid_3 = 0;
static int seg13_flag = 0;

void Robert_RouteReset(void)
{
    Speed_target = 65;
    distance = 0;
    Err = 0;
    ERR = 0;
    Last_distance = 0;
    Last_distance_1 = 0;
    Turn_flag = 0;
    total = 0;

    seg12_flag = 0;
    seg12_last_distance = 0;
    seg12_err = 0;
    seg12_sta_ru_0 = 0;
    seg12_sta_ru_1 = 0;
    seg12_sta_mid_1 = 0;
    seg12_sta_ru_2 = 0;
    seg12_sta_mid_2 = 0;
    seg12_sta_ru_3 = 0;
    seg12_sta_mid_3 = 0;
    seg13_flag = 0;
    last_seg_fn = 0;

    Robert_EncoderReset();
}

void Robert_Seg01(void)  // 起步直线
{
    if (distance < 0.4)
        Speed_target = 55;
    else
        Speed_Ramp(130, 4);   // 慢慢加到 130
    Robert_LineErr(TRACK_PRECISE);
}

void Robert_Seg02(void)  // 直线
{
    Speed_target = 40;
    Robert_LineErr(TRACK_DEFAULT);
}

void Robert_Seg03(void)  // S弯
{
    Speed_target = 58;
    Robert_LineErr(TRACK_DEFAULT);
}

void Robert_Seg04(void)  // 圆弧01
{
    Speed_target = 70;
    Robert_LineErr(TRACK_DEFAULT);
}

void Robert_Seg05(void)  // 直线
{
    Speed_Ramp(90, 4);
    Robert_LineErr(TRACK_PRECISE);
}

void Robert_Seg06(void)  // 圆弧02
{
    Speed_target = 85;
    Robert_LineErr(TRACK_DEFAULT);
}

void Robert_Seg07(void)  // 十字圆弧01
{
    Speed_target = 65;
    Robert_LineErr(TRACK_DEFAULT);
}

void Robert_Seg08(void)  // 直线
{
    Speed_Ramp(100, 4);
    Robert_LineErr(TRACK_PRECISE);
}

void Robert_Seg09(void)  // 十字圆弧02
{
    Speed_target = 65;
    Robert_LineErr(TRACK_DEFAULT);
}

void Robert_Seg10(void)  // 直线
{
    Speed_Ramp(100, 4);
    Robert_LineErr(TRACK_PRECISE);
}

void Robert_Seg11(void)  // U掉头
{
    Speed_target = 75;
    Robert_LineErr(TRACK_DEFAULT);
}

void Robert_Seg12(void)  // 圆弧堆叠状态机
{
    Speed_target = 55;

    if (Turn_flag == 4)
        seg12_err = 0;
    else
    {
        if (total >= 5)
        {
            seg12_flag = 1;
            seg12_last_distance = distance;
        }
        if (seg12_flag == 1)
            seg12_err = distance - seg12_last_distance;
        if (seg12_err > 0.5 && seg12_flag == 1)
        {
            Turn_flag++;
            seg12_flag = 0;
        }
    }

    if (Turn_flag == 1 && Grey[0] == 1)
        seg12_sta_ru_1 = 1;
    if (seg12_sta_ru_1 == 1 && Grey[0] == 0 && Grey[1] == 0)
    { seg12_sta_mid_1 = 1; seg12_sta_ru_1 = 0; }

    if (Turn_flag == 2 && Grey[7] == 1)
        seg12_sta_ru_2 = 1;
    if (seg12_sta_ru_2 == 1 && Grey[6] == 0 && Grey[7] == 0)
    { seg12_sta_mid_2 = 1; seg12_sta_ru_2 = 0; }

    if (Turn_flag == 3 && Grey[0] == 1)
        seg12_sta_ru_3 = 1;
    if (seg12_sta_ru_3 == 1 && Grey[0] == 0 && Grey[1] == 0)
    { seg12_sta_mid_3 = 1; seg12_sta_ru_3 = 0; }

    if (Turn_flag == 0 && Grey[7] == 1)
        seg12_sta_ru_0 = 1;
    if (seg12_sta_ru_0 == 1 && Grey[6] == 0 && Grey[7] == 0)
        seg12_sta_ru_0 = 0;

    if      (Turn_flag == 1 && seg12_sta_ru_1 == 1)    Robert_LineErr(TRACK_RIGHT);
    else if (Turn_flag == 1 && seg12_sta_mid_1 == 1)   Robert_LineErr(TRACK_LEFT);
    else if (Turn_flag == 2 && seg12_sta_ru_2 == 1)    Robert_LineErr(TRACK_LEFT);
    else if (Turn_flag == 2 && seg12_sta_mid_2 == 1)   Robert_LineErr(TRACK_RIGHT);
    else if (Turn_flag == 3 && seg12_sta_ru_3 == 1)    Robert_LineErr(TRACK_RIGHT);
    else if (Turn_flag == 3 && seg12_sta_mid_3 == 1)   Robert_LineErr(TRACK_LEFT);
    else if (Turn_flag == 0 && seg12_sta_ru_0 == 1)    Robert_LineErr(TRACK_PRECISE);
    else                                               Robert_LineErr(TRACK_DEFAULT);
}

void Robert_Seg13(void)  // 转向直线
{
    if (seg13_flag == 0)
    {
        Last_distance = distance;
        seg13_flag = 1;
    }
    Err = distance - Last_distance;

    Speed_target = 24;

    Robert_LineErr(TRACK_FORCE);
}

void Robert_Seg14(void)
{
    Err = distance - Last_distance;
    Speed_target = 45;
    Robert_LineErr(TRACK_DEFAULT);
}

void Robert_Seg15(void)
{
    Err = distance - Last_distance;
    if (Err < 2.3)
        Speed_target = 55;
    else
        Speed_target = 68;
    Robert_LineErr(TRACK_DEFAULT);
}

void Robert_Seg16(void)
{
    Err = distance - Last_distance;
    if (Speed_target < 100)
        Speed_target += 2;
    Robert_LineErr(TRACK_PRECISE);
}

void Robert_Seg17(void)
{
    Err = distance - Last_distance;
    Speed_target = 40;
    Robert_LineErr(TRACK_DEFAULT);
}

void Robert_Seg18(void)  // 直线段加速
{
    Err = distance - Last_distance;
    if (Speed_target < 88)
        Speed_target += 2;
    Robert_LineErr(TRACK_PRECISE);
}

void Robert_Seg19(void)  // 终点前减速
{
    Err = distance - Last_distance;
    if (Speed_target >= 50)
        Speed_target -= 4;
    Robert_LineErr(TRACK_PRECISE);
}

void Robert_RouteRun(void)
{
    void (*seg_fn)(void) = 0;

    distance = (Distance_L + Distance_R) / 2;

    if (distance <= 1.9)                                    seg_fn = Robert_Seg01;
    else if (distance > 1.9 && distance <= 3.43)            seg_fn = Robert_Seg02;
    else if (distance > 3.43 && distance <= 7.3)            seg_fn = Robert_Seg03;
    else if (distance > 7.3 && distance <= 8.1)             seg_fn = Robert_Seg04;
    else if (distance > 8.1 && distance <= 9)               seg_fn = Robert_Seg05;
    else if (distance > 9 && distance <= 11.8)              seg_fn = Robert_Seg06;
    else if (distance > 11.8 && distance <= 13.5)             seg_fn = Robert_Seg07;
    else if (distance > 13.5 && distance <= 14)             seg_fn = Robert_Seg08;
    else if (distance > 14 && distance <= 17)             seg_fn = Robert_Seg09;
    else if (distance > 17 && distance <= 18)               seg_fn = Robert_Seg10;
    else if (distance > 18 && distance <= 21.2)             seg_fn = Robert_Seg11;
    else if (distance > 21.2 && Turn_flag <= 3)             seg_fn = Robert_Seg12;
    else if (Turn_flag == 4 && Err <= 0.8)                  seg_fn = Robert_Seg13;
    else if (Turn_flag == 4 && Err > 0.8 && Err <= 1.8)    seg_fn = Robert_Seg14;
    else if (Turn_flag == 4 && Err > 1.8 && Err <= 6.2)   seg_fn = Robert_Seg15;
    else if (Turn_flag == 4 && Err > 6.2 && Err <= 7.7)   seg_fn = Robert_Seg16;
    else if (Turn_flag == 4 && Err > 7.7 && Err <= 8.4)    seg_fn = Robert_Seg17;
    else if (Turn_flag == 4 && Err > 8.4 && Err <= 9.3)      seg_fn = Robert_Seg18;
    else if (Turn_flag == 4 && Err > 9.3)                    seg_fn = Robert_Seg19;
    else
    {
        Speed_target = 0;
        seg_fn = 0;
    }

    if (seg_fn != 0)
        seg_fn();

    // 换段时把左右轮积分拉平，不然两边不对称会越跑越偏
    if (seg_fn != last_seg_fn)
    {
        float avg = (Speed_Left_Pid.Integral + Speed_Right_Pid.Integral) * 0.5f;
        Speed_Left_Pid.Integral = avg;
        Speed_Right_Pid.Integral = avg;
        Grey_BlackLine_Pid.Integral = 0.0f;
        last_seg_fn = seg_fn;
    }
}
