/* Atomic operations for a single core: clang/LLVM turn every atomic access
 * into one of these calls (the DSC has no atomic read-modify-write
 * instructions). Each masks interrupts around the access, so they are safe
 * against interrupt handlers. Sizes 1, 2 and 4 bytes. */
#include <stdint.h>

uint16_t __dsc_irq_save(void);          /* runtime/crt0.asm */
void __dsc_irq_restore(uint16_t sr);

#define ATOMIC_FUNCS(N, T)                                                      \
    T __atomic_load_##N(const volatile void *p, int order)                      \
    {                                                                           \
        uint16_t s = __dsc_irq_save();                                          \
        T v = *(const volatile T *)p;                                           \
        __dsc_irq_restore(s);                                                   \
        return v;                                                               \
    }                                                                           \
    void __atomic_store_##N(volatile void *p, T v, int order)                   \
    {                                                                           \
        uint16_t s = __dsc_irq_save();                                          \
        *(volatile T *)p = v;                                                   \
        __dsc_irq_restore(s);                                                   \
    }                                                                           \
    T __atomic_exchange_##N(volatile void *p, T v, int order)                   \
    {                                                                           \
        uint16_t s = __dsc_irq_save();                                          \
        T old = *(volatile T *)p;                                               \
        *(volatile T *)p = v;                                                   \
        __dsc_irq_restore(s);                                                   \
        return old;                                                             \
    }                                                                           \
    _Bool __atomic_compare_exchange_##N(volatile void *p, void *expected,       \
                                        T desired, int success, int failure)    \
    {                                                                           \
        uint16_t s = __dsc_irq_save();                                          \
        T cur = *(volatile T *)p;                                               \
        _Bool ok = cur == *(T *)expected;                                       \
        if (ok)                                                                 \
            *(volatile T *)p = desired;                                         \
        else                                                                    \
            *(T *)expected = cur;                                               \
        __dsc_irq_restore(s);                                                   \
        return ok;                                                              \
    }                                                                           \
    ATOMIC_RMW(N, T, add, old + v)                                              \
    ATOMIC_RMW(N, T, sub, old - v)                                              \
    ATOMIC_RMW(N, T, and, old & v)                                              \
    ATOMIC_RMW(N, T, or, old | v)                                               \
    ATOMIC_RMW(N, T, xor, old ^ v)                                              \
    ATOMIC_RMW(N, T, nand, ~(old & v))

#define ATOMIC_RMW(N, T, NAME, EXPR)                                            \
    T __atomic_fetch_##NAME##_##N(volatile void *p, T v, int order)             \
    {                                                                           \
        uint16_t s = __dsc_irq_save();                                          \
        T old = *(volatile T *)p;                                               \
        *(volatile T *)p = (T)(EXPR);                                           \
        __dsc_irq_restore(s);                                                   \
        return old;                                                             \
    }                                                                           \
    T __atomic_##NAME##_fetch_##N(volatile void *p, T v, int order)             \
    {                                                                           \
        uint16_t s = __dsc_irq_save();                                          \
        T old = *(volatile T *)p;                                               \
        T new = (T)(EXPR);                                                      \
        *(volatile T *)p = new;                                                 \
        __dsc_irq_restore(s);                                                   \
        return new;                                                             \
    }

ATOMIC_FUNCS(1, uint8_t)
ATOMIC_FUNCS(2, uint16_t)
ATOMIC_FUNCS(4, uint32_t)
