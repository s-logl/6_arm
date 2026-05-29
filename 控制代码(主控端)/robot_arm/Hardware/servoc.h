#ifndef __SERVOC_H__
#define __SERVOC_H__

#include "main.h"
#include "tim.h"
#include "openmv.h"

    
int kinematics_analysis_optimized(float x, float y, float z,float Alpha);



int kinematics_move(float x, float y, float z);




#endif
