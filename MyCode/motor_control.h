#ifndef __MOTOR_CONTROL_H__
#define __MOTOR_CONTROL_H__

#include "main.h"

extern volatile uint8_t Robert_MotorStop;

void Robert_MotorRun(void);
void Robert_MotorGuard(void);

#endif
