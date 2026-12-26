#ifndef __TRACK_ROUTE_H__
#define __TRACK_ROUTE_H__

#include "main.h"

extern int Speed_target;
extern float distance;
extern float Err;
extern float ERR;
extern float Last_distance;
extern float Last_distance_1;
extern int Turn_flag;
extern int total;

void Robert_RouteRun(void);
void Robert_RouteReset(void);

#endif
