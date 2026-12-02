/* Pattern matching: a recursive regex matcher (. * + ? ^ $ and [a-z]
 * classes), glob with * ? and backtracking, and word frequency counting
 * with an open-addressing table keyed by strings. */
#include "harness.h"

static int match_here(const char *re, const char *s);

static int match_class(const char **pre, char c)
{
    const char *re = *pre + 1;
    int neg = 0, hit = 0;
    if (*re == '^') { neg = 1; re++; }
    while (*re && *re != ']') {
        if (re[1] == '-' && re[2] && re[2] != ']') {
            if (c >= re[0] && c <= re[2]) hit = 1;
            re += 3;
        } else {
            if (c == *re) hit = 1;
            re++;
        }
    }
    *pre = *re ? re + 1 : re;
    return c && (hit ^ neg);
}

/* Length of the atom at re and whether c matches it. */
static int atom(const char *re, char c, const char **next)
{
    if (*re == '[') { const char *p = re; int m = match_class(&p, c); *next = p; return m; }
    *next = re + 1;
    return c && (*re == '.' || *re == c);
}

static int match_star(const char *re, const char *after, const char *s, int min)
{
    const char *t = s, *dummy;
    int n = 0;
    while (*t && atom(re, *t, &dummy)) { t++; n++; }
    for (; n >= min; n--, t--)
        if (match_here(after, t)) return 1;
    return 0;
}

static int match_here(const char *re, const char *s)
{
    const char *next;
    if (!*re) return 1;
    if (re[0] == '$' && !re[1]) return !*s;
    atom(re, 'x', &next);
    if (*next == '*') return match_star(re, next + 1, s, 0);
    if (*next == '+') return match_star(re, next + 1, s, 1);
    if (*next == '?') {
        if (*s && atom(re, *s, &next) && match_here(next + 1, s + 1)) return 1;
        return match_here(next + 1, s);
    }
    if (*s && atom(re, *s, &next)) return match_here(next, s + 1);
    return 0;
}

static int16_t regex(const char *re, const char *s)   /* offset of the first match or -1 */
{
    const char *p = s;
    if (*re == '^') return match_here(re + 1, s) ? 0 : -1;
    do {
        if (match_here(re, p)) return (int16_t)(p - s);
    } while (*p++);
    return -1;
}

static int glob(const char *g, const char *s)
{
    const char *star = 0, *ss = 0;
    while (*s) {
        if (*g == '?' || *g == *s) { g++; s++; }
        else if (*g == '*') { star = g++; ss = s; }
        else if (star) { g = star + 1; s = ++ss; }
        else return 0;
    }
    while (*g == '*') g++;
    return !*g;
}

static const char *const res[] = {"abc", "a.c", "ab*c", "^ab+c$", "colou?r", "[0-9]+", "[^a-z ]",
                                  "x*y", "^$", "b[aeiou]*t$", ".*z", "[a-c-]+d"};
static const char *const strs[] = {"abc", "xxabbbcx", "ac", "the color 42", "colour", "", "beet",
                                   "zz9 BAT", "a-b-cd", "xyz"};
static const char *const globs[] = {"*", "a*", "*c", "?b?", "*o*o*", "b??t", "*-*-*", "*9*", "x?z", "**c"};

static const char text[] =
    "the quick brown fox jumps over the lazy dog the dog sleeps and the fox runs over a hill";

struct entry { char w[8]; uint16_t count; };
static uint16_t hash(const char *s, int n) { uint16_t h = 0; while (n--) h = (uint16_t)(h * 31 + *s++); return h; }

void run_tests(void)
{
    static struct entry tab[32];
    unsigned i, j;
    uint32_t acc = 0;
    for (i = 0; i < N_ELEMS(res); i++) {
        uint32_t row = 0;
        for (j = 0; j < N_ELEMS(strs); j++)
            row = row * 37 + (uint32_t)(regex(res[i], strs[j]) + 1);
        R32(row);
    }
    for (i = 0; i < N_ELEMS(globs); i++) {
        uint16_t bitsv = 0;
        for (j = 0; j < N_ELEMS(strs); j++)
            bitsv |= (uint16_t)(glob(globs[i], strs[j]) << j);
        R16(bitsv);
    }
    for (i = 0; text[i];) {
        int n = 0;
        uint16_t h;
        while (text[i + n] && text[i + n] != ' ') n++;
        h = hash(text + i, n) & 31;
        for (;;) {
            if (!tab[h].count) {
                for (j = 0; j < (unsigned)n && j < 7; j++) tab[h].w[j] = text[i + j];
                tab[h].count = 1;
                break;
            }
            for (j = 0; j < (unsigned)n && j < 7 && tab[h].w[j] == text[i + j]; j++) {}
            if (j == (unsigned)(n < 7 ? n : 7) && (j == 7 || !tab[h].w[j])) { tab[h].count++; break; }
            h = (h + 1) & 31;
        }
        i += n;
        while (text[i] == ' ') i++;
    }
    for (i = 0; i < 32; i++) {
        acc = acc * 7 + tab[i].count;
        if (tab[i].count > 1) R32(hash(tab[i].w, 7) * 256ul + tab[i].count);
    }
    R32(acc);
}
