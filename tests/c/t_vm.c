/* A small stack bytecode interpreter: a dispatch switch over 25 opcodes,
 * 32-bit operand stack, call/return frames with locals, a data memory,
 * and an instruction budget. Programs: iterative and recursive factorial,
 * Fibonacci, gcd, a prime sieve in VM memory, Collatz lengths, and error
 * cases (stack underflow, bad opcode, division by zero, budget). */
#include "harness.h"

enum {
    HALT, PUSH, POP, DUP, SWAP, OVER,
    ADD, SUB, MUL, DIV, MOD, NEG, AND, SHL, SHR,
    LT, EQ, JMP, JZ, CALL, RET, LDL, STL, LDM, STM, NOPS
};
enum { OK, E_UNDER, E_OVER, E_OP, E_DIV, E_BUDGET, E_MEM };

#define STACK 32
#define FRAMES 24
#define MEM 128

struct vm {
    int32_t s[STACK];
    int16_t sp;
    struct { int16_t ret, base; } f[FRAMES];
    int16_t fp;
    int32_t mem[MEM];
    uint32_t steps;
};

/* Code is 16-bit words; PUSH takes a 32-bit literal in two words (low,
 * high), jumps and CALL an absolute target, CALL also an argument count,
 * LDL/STL a local index (arguments first). The arguments start on the
 * stack as the first locals of the top level. */
static int16_t run(struct vm *m, const int16_t *code, const int32_t *args, int16_t nargs,
                   uint32_t budget, int32_t *out)
{
    int16_t pc = 0;
    int32_t a, b;
    for (m->sp = 0; m->sp < nargs; m->sp++)
        m->s[m->sp] = args[m->sp];
    m->fp = 0;
    m->f[0].base = 0;
    m->steps = 0;
#define NEED(n) do { if (m->sp < (n) + m->f[m->fp].base) return E_UNDER; } while (0)
#define ROOM(n) do { if (m->sp + (n) > STACK) return E_OVER; } while (0)
    for (;;) {
        if (++m->steps > budget)
            return E_BUDGET;
        int16_t op = code[pc++];
        switch (op) {
        case HALT:
            NEED(1);
            *out = m->s[--m->sp];
            return OK;
        case PUSH:
            ROOM(1);
            m->s[m->sp++] = (int32_t)(((uint32_t)(uint16_t)code[pc + 1] << 16) | (uint16_t)code[pc]);
            pc += 2;
            break;
        case POP:
            NEED(1);
            m->sp--;
            break;
        case DUP:
            NEED(1);
            ROOM(1);
            m->s[m->sp] = m->s[m->sp - 1];
            m->sp++;
            break;
        case SWAP:
            NEED(2);
            a = m->s[m->sp - 1];
            m->s[m->sp - 1] = m->s[m->sp - 2];
            m->s[m->sp - 2] = a;
            break;
        case OVER:
            NEED(2);
            ROOM(1);
            m->s[m->sp] = m->s[m->sp - 2];
            m->sp++;
            break;
        case ADD: case SUB: case MUL: case DIV: case MOD:
        case AND: case SHL: case SHR: case LT: case EQ:
            NEED(2);
            b = m->s[--m->sp];
            a = m->s[m->sp - 1];
            switch (op) {
            case ADD: a = (int32_t)((uint32_t)a + (uint32_t)b); break;
            case SUB: a = (int32_t)((uint32_t)a - (uint32_t)b); break;
            case MUL: a = (int32_t)((uint32_t)a * (uint32_t)b); break;
            case DIV:
            case MOD:
                if (b == 0 || (a == INT32_MIN && b == -1))
                    return E_DIV;
                a = op == DIV ? a / b : a % b;
                break;
            case AND: a &= b; break;
            case SHL: a = (int32_t)((uint32_t)a << (b & 31)); break;
            case SHR: a >>= (b & 31); break;
            case LT: a = a < b; break;
            default: a = a == b; break;
            }
            m->s[m->sp - 1] = a;
            break;
        case NEG:
            NEED(1);
            m->s[m->sp - 1] = (int32_t)(0u - (uint32_t)m->s[m->sp - 1]);
            break;
        case JMP:
            pc = code[pc];
            break;
        case JZ:
            NEED(1);
            pc = m->s[--m->sp] ? (int16_t)(pc + 1) : code[pc];
            break;
        case CALL:
            if (m->fp + 1 >= FRAMES)
                return E_OVER;
            NEED(code[pc + 1]);
            m->fp++;
            m->f[m->fp].ret = (int16_t)(pc + 2);
            m->f[m->fp].base = (int16_t)(m->sp - code[pc + 1]);
            pc = code[pc];
            break;
        case RET:                                    /* result on top */
            if (m->fp == 0)
                return E_UNDER;
            NEED(1);
            a = m->s[m->sp - 1];
            m->sp = m->f[m->fp].base;
            pc = m->f[m->fp].ret;
            m->fp--;
            m->s[m->sp++] = a;
            break;
        case LDL:
            ROOM(1);
            a = m->f[m->fp].base + code[pc++];
            if (a >= m->sp)
                return E_UNDER;
            m->s[m->sp++] = m->s[a];
            break;
        case STL:
            NEED(1);
            a = m->f[m->fp].base + code[pc++];
            if (a >= m->sp - 1)
                return E_UNDER;
            m->s[a] = m->s[--m->sp];
            break;
        case LDM:
            NEED(1);
            a = m->s[m->sp - 1];
            if ((uint32_t)a >= MEM)
                return E_MEM;
            m->s[m->sp - 1] = m->mem[a];
            break;
        case STM:                                    /* value addr STM */
            NEED(2);
            a = m->s[--m->sp];
            if ((uint32_t)a >= MEM)
                return E_MEM;
            m->mem[a] = m->s[--m->sp];
            break;
        default:
            return E_OP;
        }
    }
}

#define P(v) PUSH, (int16_t)((v) & 0xffff), (int16_t)((uint32_t)(v) >> 16)

static const int16_t fact_iter[] = {
    P(1),
    LDL, 0,
    P(1),
    LT,
    JZ, 14,
    LDL, 1,
    HALT,
    LDL, 1,
    LDL, 0,
    MUL,
    STL, 1,
    LDL, 0,
    P(1),
    SUB,
    STL, 0,
    JMP, 3,
};

static const int16_t fact_rec[] = {
    CALL, 4, 1,
    HALT,
    LDL, 0,
    P(2),
    LT,
    JZ, 16,
    P(1),
    RET,
    LDL, 0,
    LDL, 0,
    P(1),
    SUB,
    CALL, 4, 1,
    MUL,
    RET,
};

static const int16_t fib_rec[] = {
    CALL, 4, 1,
    HALT,
    LDL, 0,
    P(2),
    LT,
    JZ, 15,
    LDL, 0,
    RET,
    LDL, 0,
    P(1),
    SUB,
    CALL, 4, 1,
    LDL, 0,
    P(2),
    SUB,
    CALL, 4, 1,
    ADD,
    RET,
};

static const int16_t gcd[] = {
    LDL, 1,
    JZ, 17,
    LDL, 0,
    LDL, 1,
    MOD,
    LDL, 1,
    STL, 0,
    STL, 1,
    JMP, 0,
    LDL, 0,
    HALT,
};

static const int16_t sieve[] = {
    P(2),
    P(0),
    P(0),
    LDL, 1,
    LDL, 0,
    LT,
    JZ, 70,
    LDL, 1,
    LDM,
    JZ, 23,
    JMP, 60,
    LDL, 3,
    P(1),
    ADD,
    STL, 3,
    LDL, 1,
    LDL, 1,
    MUL,
    STL, 2,
    LDL, 2,
    LDL, 0,
    LT,
    JZ, 60,
    P(1),
    LDL, 2,
    STM,
    LDL, 2,
    LDL, 1,
    ADD,
    STL, 2,
    JMP, 38,
    LDL, 1,
    P(1),
    ADD,
    STL, 1,
    JMP, 9,
    LDL, 3,
    HALT,
};

static const int16_t collatz[] = {
    P(0),
    LDL, 0,
    P(1),
    EQ,
    JZ, 14,
    LDL, 1,
    HALT,
    LDL, 0,
    P(1),
    AND,
    JZ, 36,
    LDL, 0,
    P(3),
    MUL,
    P(1),
    ADD,
    STL, 0,
    JMP, 44,
    LDL, 0,
    P(1),
    SHR,
    STL, 0,
    LDL, 1,
    P(1),
    ADD,
    STL, 1,
    JMP, 3,
};

static const int16_t bad_under[] = {P(5), ADD, HALT};
static const int16_t bad_op[] = {P(5), 77, HALT};
static const int16_t bad_div[] = {P(5), P(0), DIV, HALT};
static const int16_t bad_ovf[] = {P(INT32_MIN), P(-1), MOD, HALT};
static const int16_t bad_loop[] = {JMP, 0};
static const int16_t bad_mem[] = {P(5), P(MEM), STM, HALT};
static const int16_t bad_ret[] = {P(5), RET};
static const int16_t deep[] = {CALL, 0, 0};
static const int16_t push_all[] = {P(1), JMP, 0};
static const int16_t mixed[] = {
    P(-123456), P(1000), DIV, P(7), SHL, P(0x55aa), AND, NEG,
    P(10), OVER, OVER, SWAP, SUB, MUL, DUP, POP, ADD, HALT,
};

static struct vm m;

static void go(const int16_t *code, volatile const int32_t *argv, int16_t n, uint32_t budget)
{
    int32_t args[4], out = -1;
    for (int16_t i = 0; i < n; i++)
        args[i] = argv[i];
    RS16(run(&m, code, args, n, budget, &out));
    R32(out);
    R32(m.steps);
}

static volatile const int32_t nums[] = {0, 1, 2, 5, 10, 12, 13, 17, 20, 27, 97, 127};
static volatile const int32_t pairs[] = {1071, 462, 0, 9, 9, 0, 832040, 514229,
                                         -48, 18, 65536, 4096, 99991, 7};

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(nums); i++) {
        volatile const int32_t *a = &nums[i];
        go(fact_iter, a, 1, 1000);
        if (*a <= 13)
            go(fact_rec, a, 1, 1000);
        if (*a <= 17)
            go(fib_rec, a, 1, 100000);
        if (*a >= 1)
            go(collatz, a, 1, 5000);
        for (int16_t k = 0; k < MEM; k++)
            m.mem[k] = 0;
        go(sieve, a, 1, 20000);
        R32(m.mem[(*a + 1) % MEM]);
    }
    for (unsigned i = 0; i < N_ELEMS(pairs); i += 2)
        go(gcd, &pairs[i], 2, 500);
    /* Errors: each stops with its code and the steps taken so far. */
    go(bad_under, nums, 0, 100);
    go(bad_op, nums, 0, 100);
    go(bad_div, nums, 0, 100);
    go(bad_ovf, nums, 0, 100);
    go(bad_loop, nums, 0, 777);
    go(bad_mem, nums, 0, 100);
    go(bad_ret, nums, 0, 100);
    go(deep, nums, 0, 100);
    go(push_all, nums, 0, 1000);
    go(fib_rec, &nums[11], 1, 100000);              /* fib(127): frames run out */
    go(fact_iter, &nums[3], 1, 10);                 /* budget too small */
    go(mixed, nums, 0, 100);
}
