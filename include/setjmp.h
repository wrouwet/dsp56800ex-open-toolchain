/* setjmp/longjmp for the DSC runtime (runtime/setjmp.asm). */
#ifndef DSC_SETJMP_H
#define DSC_SETJMP_H

/* C10, D10, R4, R5, SP and the return frame (see setjmp.asm). */
typedef long jmp_buf[6];

__attribute__((returns_twice)) int setjmp(jmp_buf env);
__attribute__((noreturn)) void longjmp(jmp_buf env, int val);

#endif
