#include "mecanum.h"

void Mecanum_Inv(float vx, float vy, float w, float *v1, float *v2, float *v3, float *v4)
{

    float k = w * WHEEL_R;

    *v1 = vx - vy - k;
    *v2 = vx + vy - k;
    *v3 = vx + vy + k;
    *v4 = vx - vy + k;

}
    