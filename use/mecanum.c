#include "mecanum.h"

void Mecanum_Inv(float vx, float vy, float w, float *v1, float *v2, float *v3, float *v4)
{
    *v1 = SQRT2 *vx + SQRT2 *vy - w * WHEEL_R;
    *v2 = -SQRT2 *vx + SQRT2 *vy - w *WHEEL_R;
    *v3 = SQRT2 *vx + SQRT2 *vy + w * WHEEL_R;
    *v4 = -SQRT2 *vx + SQRT2 *vy + w *WHEEL_R;

}
    