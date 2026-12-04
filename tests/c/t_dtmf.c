/* DTMF tone decoding: the dual-tone signal of each of the 16 keys is built
 * from a sine table (phase accumulators, Q15), noise is added, and eight
 * Goertzel filters (a recursive Q14 filter: each sample depends on the
 * previous two) measure the row and column tones; the decoder picks the
 * strongest pair and checks twist and the ratio to the other tones. */
#include "harness.h"

#define FS 8000u
#define N 205                                  /* the classic block size */

static const uint16_t freqs[8] = {697, 770, 852, 941, 1209, 1336, 1477, 1633};
static const char keys[16] = {'1', '2', '3', 'A', '4', '5', '6', 'B',
                              '7', '8', '9', 'C', '*', '0', '#', 'D'};
/* 2*cos(2*pi*k/N) in Q14 for k = round(N*f/FS): 18 20 22 24 31 34 38 42. */
static const int16_t coef[8] = {27980, 26956, 25701, 24218, 19073, 16325, 13085, 9315};

/* sin of a 16-bit phase, 64-entry quarter table, Q15. */
static const int16_t qsin[17] = {0, 3212, 6393, 9512, 12539, 15446, 18204, 20787, 23170,
                                 25329, 27245, 28898, 30273, 31356, 32137, 32609, 32767};
static int16_t sin16(uint16_t ph)
{
    uint16_t i = (ph >> 10) & 15, q = ph >> 14;
    int16_t v = (q & 1) ? qsin[16 - i] : qsin[i];
    return q & 2 ? (int16_t)-v : v;
}

static int16_t buf[N];
static uint32_t noise_state = 0x1234567u;

static void synth(uint16_t f1, uint16_t f2, int16_t amp1, int16_t amp2, int16_t noise)
{
    uint16_t p1 = 0, p2 = 0;
    /* phase step = f * 65536 / FS */
    uint16_t d1 = (uint16_t)(((uint32_t)f1 << 16) / FS), d2 = (uint16_t)(((uint32_t)f2 << 16) / FS);
    for (int16_t n = 0; n < N; n++) {
        noise_state = noise_state * 1103515245u + 12345u;
        int32_t s = ((int32_t)sin16(p1) * amp1 >> 15) + ((int32_t)sin16(p2) * amp2 >> 15) +
                    ((int16_t)(noise_state >> 16) * (int32_t)noise >> 15);
        buf[n] = (int16_t)(s > 32767 ? 32767 : s < -32768 ? -32768 : s);
        p1 = (uint16_t)(p1 + d1);
        p2 = (uint16_t)(p2 + d2);
    }
}

/* Goertzel power (scaled) of one frequency. */
static uint32_t goertzel(int16_t c)
{
    int32_t s1 = 0, s2 = 0;
    for (int16_t n = 0; n < N; n++) {
        int32_t s0 = (buf[n] >> 6) + (int32_t)(((int64_t)c * s1) >> 14) - s2;
        s2 = s1;
        s1 = s0;
    }
    int64_t p = (int64_t)s1 * s1 + (int64_t)s2 * s2 - (((int64_t)c * s1 >> 14) * s2);
    return (uint32_t)(p >> 8);
}

/* Returns the key, or '-' when no valid pair. */
static char decode(uint32_t pw[8])
{
    for (int16_t i = 0; i < 8; i++)
        pw[i] = goertzel(coef[i]);
    int16_t r = 0, c = 4;
    for (int16_t i = 1; i < 4; i++)
        if (pw[i] > pw[r]) r = i;
    for (int16_t i = 5; i < 8; i++)
        if (pw[i] > pw[c]) c = i;
    if (pw[r] < 2000u || pw[c] < 2000u)
        return '-';
    if (pw[r] > pw[c] * 8u || pw[c] > pw[r] * 8u)          /* twist */
        return '-';
    for (int16_t i = 0; i < 8; i++)                          /* tone purity */
        if (i != r && i != c && pw[i] * 4u > (pw[r] < pw[c] ? pw[r] : pw[c]))
            return '-';
    return keys[r * 4 + (c - 4)];
}

void run_tests(void)
{
    uint32_t pw[8];
    for (int16_t k = 0; k < 16; k++) {
        synth(freqs[k / 4], freqs[4 + k % 4], 9000, 9000, 1500);
        char d = decode(pw);
        R8(d);
        R32(pw[k / 4]);
        R32(pw[4 + k % 4]);
    }
    /* Single tone, silence, strong twist, noise only: no key. */
    synth(941, 941, 9000, 9000, 0);
    R8(decode(pw));
    synth(697, 1209, 0, 0, 0);
    R8(decode(pw));
    synth(697, 1633, 9000, 560, 0);             /* column 24 dB weaker: twist */
    R8(decode(pw));
    synth(697, 1209, 0, 0, 12000);
    R8(decode(pw));
    for (int16_t i = 0; i < 8; i++)
        R32(pw[i]);
}
