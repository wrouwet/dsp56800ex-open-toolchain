/* Recursive-descent expression evaluator over strings: precedence,
 * parentheses, unary minus, variables, errors; plus a tokenizer that
 * builds RPN with a shunting-yard stack and evaluates it. */
#include "harness.h"

struct parser { const char *p; int16_t err; int32_t vars[26]; };

static void skip(struct parser *ps) { while (*ps->p == ' ') ps->p++; }

static int32_t expr(struct parser *ps);

static int32_t primary(struct parser *ps)
{
    int32_t v = 0;
    skip(ps);
    if (*ps->p == '(') {
        ps->p++;
        v = expr(ps);
        skip(ps);
        if (*ps->p == ')') ps->p++; else ps->err = 1;
    } else if (*ps->p == '-') {
        ps->p++;
        v = -primary(ps);
    } else if (*ps->p >= '0' && *ps->p <= '9') {
        while (*ps->p >= '0' && *ps->p <= '9') v = v * 10 + (*ps->p++ - '0');
    } else if (*ps->p >= 'a' && *ps->p <= 'z') {
        v = ps->vars[*ps->p++ - 'a'];
    } else {
        ps->err = 2;
    }
    return v;
}

static int32_t term(struct parser *ps)
{
    int32_t v = primary(ps);
    for (;;) {
        skip(ps);
        char op = *ps->p;
        if (op != '*' && op != '/' && op != '%') return v;
        ps->p++;
        int32_t w = primary(ps);
        if (op == '*') v *= w;
        else if (w == 0) { ps->err = 3; v = 0; }
        else if (op == '/') v /= w;
        else v %= w;
    }
}

static int32_t expr(struct parser *ps)
{
    int32_t v = term(ps);
    for (;;) {
        skip(ps);
        char op = *ps->p;
        if (op == '+') { ps->p++; v += term(ps); }
        else if (op == '-') { ps->p++; v -= term(ps); }
        else if (op == '<' && ps->p[1] == '<') { ps->p += 2; v <<= term(ps) & 31; }
        else return v;
    }
}

static int prec(char c) { return c == '+' || c == '-' ? 1 : c == '*' || c == '/' ? 2 : 0; }

/* Single-digit operands; returns the value of the RPN it builds. */
static int32_t rpn(const char *s, char *out)
{
    char ops[16];
    int nops = 0, n = 0, i, sp = 0;
    int32_t st[16];
    for (; *s; s++) {
        char c = *s;
        if (c >= '0' && c <= '9') out[n++] = c;
        else if (c == '(') ops[nops++] = c;
        else if (c == ')') { while (nops && ops[nops - 1] != '(') out[n++] = ops[--nops]; nops--; }
        else if (prec(c)) {
            while (nops && prec(ops[nops - 1]) >= prec(c)) out[n++] = ops[--nops];
            ops[nops++] = c;
        }
    }
    while (nops) out[n++] = ops[--nops];
    out[n] = 0;
    for (i = 0; i < n; i++) {
        char c = out[i];
        if (c >= '0' && c <= '9') st[sp++] = c - '0';
        else {
            int32_t b = st[--sp], a = st[--sp];
            st[sp++] = c == '+' ? a + b : c == '-' ? a - b : c == '*' ? a * b : b ? a / b : 0;
        }
    }
    return st[0];
}

static const char *const exprs[] = {
    "1 + 2 * 3", "(1 + 2) * 3", "100 / 7 % 4", "-5 * -(3 - 10)", "2 * (3 + (4 - 1) * 5) - 7",
    "a * b + c", "a * a * a * a", "1 << 20", "70000 * 3 / 2", "(a + b) * (a - b) / c",
    "7 / 0", "(1 + 2", "3 + * 4", "-2147483647 - 1", "z - -z", "12345 * 6789 % 1000",
};
static const char *const rpns[] = {"1+2*3", "(1+2)*3", "9-4-3", "8/2/2", "(5-9)*(2+3)", "1+2*3-4/2+(5*6)"};
static volatile const int16_t seed = 3;

static uint32_t strsum(const char *s) { uint32_t h = 5381; while (*s) h = h * 33 + (uint8_t)*s++; return h; }

void run_tests(void)
{
    struct parser ps;
    char out[40];
    unsigned i;
    for (i = 0; i < 26; i++) ps.vars[i] = (int32_t)(i * i * seed) - 50;
    for (i = 0; i < N_ELEMS(exprs); i++) {
        ps.p = exprs[i];
        ps.err = 0;
        R32(expr(&ps));
        R16(ps.err);
        R16(ps.p - exprs[i]);
    }
    for (i = 0; i < N_ELEMS(rpns); i++) {
        R32(rpn(rpns[i], out));
        R32(strsum(out));
    }
}
