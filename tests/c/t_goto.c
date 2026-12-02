/* Computed goto (GNU labels as values): a threaded interpreter for a
 * small stack machine, and goto through a label table. */
#include "harness.h"

enum { PUSH, ADD, SUB, MUL, DUP, SWAP, JNZ, DEC, HALT };

static int32_t run(const int16_t *code)
{
    static void *const dispatch[] = {&&op_push, &&op_add, &&op_sub, &&op_mul, &&op_dup,
                                     &&op_swap, &&op_jnz, &&op_dec, &&op_halt};
    int32_t stack[16];
    int sp = 0, pc = 0;
#define NEXT goto *dispatch[code[pc++]]
    NEXT;
op_push: stack[sp++] = code[pc++]; NEXT;
op_add:  sp--; stack[sp - 1] += stack[sp]; NEXT;
op_sub:  sp--; stack[sp - 1] -= stack[sp]; NEXT;
op_mul:  sp--; stack[sp - 1] *= stack[sp]; NEXT;
op_dup:  stack[sp] = stack[sp - 1]; sp++; NEXT;
op_swap: { int32_t t = stack[sp - 1]; stack[sp - 1] = stack[sp - 2]; stack[sp - 2] = t; } NEXT;
op_jnz:  { int16_t target = code[pc++]; if (stack[sp - 1]) pc = target; } NEXT;
op_dec:  stack[sp - 1]--; NEXT;
op_halt: return stack[sp - 1] + sp * 1000000;
#undef NEXT
}

static int16_t classify(int16_t v)
{
    static void *const labels[] = {&&neg, &&zero, &&small, &&big};
    int k = v < 0 ? 0 : v == 0 ? 1 : v < 100 ? 2 : 3;
    goto *labels[k];
neg:   return -1;
zero:  return 0;
small: return (int16_t)(v * 2);
big:   return (int16_t)(v / 2);
}

void run_tests(void)
{
    /* 5! with a loop: acc=1, n=5; loop: acc*=n; n--; jnz */
    static const int16_t fact[] = {PUSH, 1, PUSH, 5,
                                   /* 4: */ DUP, PUSH, 0, ADD, SWAP, /* stack: n acc? */
                                   HALT};
    R32(run(fact));
    static const int16_t arith[] = {PUSH, 7, PUSH, 6, MUL, PUSH, 2, SUB, DUP, ADD, HALT};
    R32(run(arith));
    /* countdown: push 10; loop: dec; jnz loop -> leaves 0 */
    static const int16_t loop[] = {PUSH, 10, DEC, JNZ, 2, PUSH, 3, ADD, HALT};
    R32(run(loop));
    /* sum 1..20: acc=0, n=20; loop: swap... done with mul/add mix */
    static const int16_t mix[] = {PUSH, 3, PUSH, 4, SWAP, SUB, PUSH, 100, MUL, HALT};
    R32(run(mix));
    for (unsigned i = 0; i < N_ELEMS(s16v); i++)
        RS16(classify(s16v[i]));
}
