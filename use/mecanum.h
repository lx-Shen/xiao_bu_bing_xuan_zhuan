#ifndef __MECANUM_H
#define __MECANUM_H

#define SQRT2       1.41421356f
#define WHEEL_R     0.318f   // 轮中心到底盘中心距离r，根据你的底盘修改

void Mecanum_Inv(float vx, float vy, float w,
                 float *v1, float *v2, float *v3, float *v4);



#endif
