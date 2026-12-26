#ifndef __ENCODER_H__
#define __ENCODER_H__

#include "stm32f1xx_hal.h"

extern float Speed_L, Speed_R;
extern double encoder_L, encoder_R;
extern float Distance_L, Distance_R;
extern int32_t distance_L_cnt, distance_R_cnt;

void Robert_EncoderReset(void);

#endif
