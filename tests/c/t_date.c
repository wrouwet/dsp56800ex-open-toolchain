/* Calendar arithmetic: days from civil date and back (Howard Hinnant's
 * algorithm), weekday, leap years, day of year, ISO week number. */
#include "harness.h"

static int32_t days_from_civil(int32_t y, unsigned m, unsigned d)
{
    y -= m <= 2;
    int32_t era = (y >= 0 ? y : y - 399) / 400;
    uint32_t yoe = (uint32_t)(y - era * 400);
    uint32_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    uint32_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + (int32_t)doe - 719468;
}

static void civil_from_days(int32_t z, int32_t *y, unsigned *m, unsigned *d)
{
    z += 719468;
    int32_t era = (z >= 0 ? z : z - 146096) / 146097;
    uint32_t doe = (uint32_t)(z - era * 146097);
    uint32_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    int32_t yy = (int32_t)yoe + era * 400;
    uint32_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    uint32_t mp = (5 * doy + 2) / 153;
    *d = doy - (153 * mp + 2) / 5 + 1;
    *m = mp < 10 ? mp + 3 : mp - 9;
    *y = yy + (*m <= 2);
}

static int leap(int32_t y) { return (y % 4 == 0 && y % 100 != 0) || y % 400 == 0; }

static unsigned weekday(int32_t z)                 /* 0 = Sunday */
{
    return (unsigned)(z >= -4 ? (z + 4) % 7 : (z + 5) % 7 + 6);
}

static unsigned iso_week(int32_t y, unsigned m, unsigned d)
{
    int32_t z = days_from_civil(y, m, d);
    int32_t thursday = z - (int32_t)((weekday(z) + 6) % 7) + 3;
    int32_t ty;
    unsigned tm, td;
    civil_from_days(thursday, &ty, &tm, &td);
    return (unsigned)((thursday - days_from_civil(ty, 1, 1)) / 7 + 1);
}

void run_tests(void)
{
    static const int16_t dates[][3] = {
        {1970, 1, 1}, {2000, 2, 29}, {1999, 12, 31}, {2026, 12, 1}, {1900, 3, 1},
        {1600, 1, 1}, {-1, 12, 31}, {2038, 1, 19}, {2100, 2, 28}, {2024, 12, 30}};
    for (int i = 0; i < 10; i++) {
        int32_t z = days_from_civil(dates[i][0], (unsigned)dates[i][1], (unsigned)dates[i][2]);
        R32(z);
        R16(weekday(z));
        R16(iso_week(dates[i][0], (unsigned)dates[i][1], (unsigned)dates[i][2]));
        int32_t y;
        unsigned m, d;
        civil_from_days(z + 1000, &y, &m, &d);
        R32(y);
        R16(m);
        R16(d);
    }
    uint16_t leaps = 0;
    for (int32_t y = 1583; y <= 2400; y++)
        leaps += (uint16_t)leap(y);
    R16(leaps);
    int32_t y;
    unsigned m, d, bad = 0;
    for (int32_t z = -800000; z < 800000; z += 7919) {
        civil_from_days(z, &y, &m, &d);
        if (days_from_civil(y, m, d) != z)
            bad++;
    }
    R16(bad);
}
