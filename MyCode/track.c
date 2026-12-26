#include "track.h"
#include "grey.h"

// 权重表：按循迹模式选择偏差增益
static const int16_t WeightTable[6][8] = {
    {-45, -25, -13,  -1,   1,  13,  25,  45},
    {-45, -25, -13,  -3,   3,  13,  25,  45},
    {-60, -30, -20, -10,   1,  13,  30,  45},
    {-45, -30, -13,  -1,  10,  20,  30,  60},
    {-80, -40, -13,  -3,   3,  13,  40,  80},
    {-40, -20, -10,  -1,   1,  10,  20,  40}
};

int16_t Grey_Current_Line_Data = 0;
int16_t Weight_Grey[8] = {0};

static void LineErr_PairOutIn(void)
{
    if (xunjishu == 0xff)
    {
        Grey_Current_Line_Data = 0;
        return;
    }
    if (Grey[0] == 1 || Grey[7] == 1)
    {
        if (Grey[0] == 1) Grey_Current_Line_Data = Weight_Grey[0];
        if (Grey[7] == 1) Grey_Current_Line_Data = Weight_Grey[7];
        return;
    }
    if (Grey[1] == 1 || Grey[6] == 1)
    {
        if (Grey[1] == 1) Grey_Current_Line_Data = Weight_Grey[1];
        if (Grey[6] == 1) Grey_Current_Line_Data = Weight_Grey[6];
        return;
    }
    if (Grey[2] == 1 || Grey[5] == 1)
    {
        if (Grey[2] == 1) Grey_Current_Line_Data = Weight_Grey[2];
        if (Grey[5] == 1) Grey_Current_Line_Data = Weight_Grey[5];
        return;
    }
    if (Grey[3] == 1 || Grey[4] == 1)
    {
        if (Grey[3] == 1) Grey_Current_Line_Data = Weight_Grey[3];
        if (Grey[4] == 1) Grey_Current_Line_Data = Weight_Grey[4];
    }
}

static void LineErr_PairInOut(void)
{
    if (Grey[3] == 1 || Grey[4] == 1)
    {
        if (Grey[3] == 1) Grey_Current_Line_Data = Weight_Grey[3];
        if (Grey[4] == 1) Grey_Current_Line_Data = Weight_Grey[4];
        return;
    }
    if (Grey[2] == 1 || Grey[5] == 1)
    {
        if (Grey[2] == 1) Grey_Current_Line_Data = Weight_Grey[2];
        if (Grey[5] == 1) Grey_Current_Line_Data = Weight_Grey[5];
        return;
    }
    if (Grey[1] == 1 || Grey[6] == 1)
    {
        if (Grey[1] == 1) Grey_Current_Line_Data = Weight_Grey[1];
        if (Grey[6] == 1) Grey_Current_Line_Data = Weight_Grey[6];
        return;
    }
    if (Grey[0] == 1 || Grey[7] == 1)
    {
        if (Grey[0] == 1) Grey_Current_Line_Data = Weight_Grey[0];
        if (Grey[7] == 1) Grey_Current_Line_Data = Weight_Grey[7];
    }
}

static void LineErr_LeftToRight(void)
{
    if (Grey[0] == 1) { Grey_Current_Line_Data = Weight_Grey[0]; return; }
    if (Grey[1] == 1) { Grey_Current_Line_Data = Weight_Grey[1]; return; }
    if (Grey[2] == 1) { Grey_Current_Line_Data = Weight_Grey[2]; return; }
    if (Grey[3] == 1) { Grey_Current_Line_Data = Weight_Grey[3]; return; }
    if (Grey[4] == 1) { Grey_Current_Line_Data = Weight_Grey[4]; return; }
    if (Grey[5] == 1) { Grey_Current_Line_Data = Weight_Grey[5]; return; }
    if (Grey[6] == 1) { Grey_Current_Line_Data = Weight_Grey[6]; return; }
    if (Grey[7] == 1) { Grey_Current_Line_Data = Weight_Grey[7]; return; }
}

static void LineErr_RightToLeft(void)
{
    if (Grey[7] == 1) { Grey_Current_Line_Data = Weight_Grey[7]; return; }
    if (Grey[6] == 1) { Grey_Current_Line_Data = Weight_Grey[6]; return; }
    if (Grey[5] == 1) { Grey_Current_Line_Data = Weight_Grey[5]; return; }
    if (Grey[4] == 1) { Grey_Current_Line_Data = Weight_Grey[4]; return; }
    if (Grey[3] == 1) { Grey_Current_Line_Data = Weight_Grey[3]; return; }
    if (Grey[2] == 1) { Grey_Current_Line_Data = Weight_Grey[2]; return; }
    if (Grey[1] == 1) { Grey_Current_Line_Data = Weight_Grey[1]; return; }
    if (Grey[0] == 1) { Grey_Current_Line_Data = Weight_Grey[0]; return; }
}

void Robert_LineErr(TrackMode mode)
{
    int i;

    for (i = 0; i < 8; i++)
        Weight_Grey[i] = WeightTable[mode][i];

    switch (mode)
    {
    case TRACK_PRECISE:
        LineErr_PairInOut();
        break;
    case TRACK_LEFT:
        LineErr_LeftToRight();
        break;
    case TRACK_RIGHT:
    case TRACK_FORCE:
        LineErr_RightToLeft();
        break;
    case TRACK_DEFAULT:
    case TRACK_S_CURVE:
    default:
        LineErr_PairOutIn();
        break;
    }
}
