#ifndef __TRACK_H__
#define __TRACK_H__

#include "main.h"

// 循迹模式
typedef enum {
    TRACK_DEFAULT = 0,
    TRACK_PRECISE,
    TRACK_LEFT,
    TRACK_RIGHT,
    TRACK_FORCE,
    TRACK_S_CURVE
} TrackMode;

extern int16_t Grey_Current_Line_Data;
extern int16_t Weight_Grey[8];

void Robert_LineErr(TrackMode mode);

#endif
