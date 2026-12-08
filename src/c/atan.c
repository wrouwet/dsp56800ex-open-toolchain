/* Arctangent of y / x over four quadrants (see mclib.h). */
#include "mc_internal.h"

/* atan(2^-i) / pi in Q31, rounded */
const int32_t mc_atan_tab[16] = {
    536870912, 316933406, 167458907, 85004756, 42667331, 21354465, 10679838, 5340245,
    2670163, 1335087, 667544, 333772, 166886, 83443, 41722, 20861,
};

frac16 mc_atan2(frac16 y, frac16 x)
{
    /* CORDIC vectoring: rotate (x, y) onto the positive x axis and add up
     * the rotation angles. x and y start in Q29 so that the growth by the
     * CORDIC gain (1.65) times sqrt(2) stays within 32 bits. */
    int32_t xv = (int32_t)x * 16384, yv = (int32_t)y * 16384;
    uint32_t z = 0;
    if (xv < 0) {
        xv = -xv;
        yv = -yv;
        z = 0x80000000u;                        /* pi */
    }
    for (int16_t i = 0; i < 16; i++) {
        int32_t xs = xv >> i, ys = yv >> i;
        if (yv >= 0) {
            xv += ys;
            yv -= xs;
            z += (uint32_t)mc_atan_tab[i];
        } else {
            xv -= ys;
            yv += xs;
            z -= (uint32_t)mc_atan_tab[i];
        }
    }
    return (frac16)((z + 0x8000u) >> 16);
}
