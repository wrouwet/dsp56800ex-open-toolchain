/* Atomics on a single core: C11 _Atomic, __atomic and __sync builtins
 * (fetch-add, exchange, compare-exchange, flags), 16- and 32-bit. */
#include <stdatomic.h>
#include "harness.h"

static _Atomic int16_t a16;
static _Atomic int32_t a32;
static volatile int32_t plain;
static atomic_flag flag = ATOMIC_FLAG_INIT;

void run_tests(void)
{
    atomic_store(&a16, 5);
    atomic_store(&a32, 100000);
    RS16(atomic_fetch_add(&a16, 3));
    RS16(atomic_load(&a16));
    R32(atomic_fetch_sub(&a32, 1));
    R32(atomic_load(&a32));
    RS16(atomic_exchange(&a16, -7));
    RS16(a16);
    int16_t expect = -7;
    R16(atomic_compare_exchange_strong(&a16, &expect, 42));
    RS16(a16);
    expect = 1;
    R16(atomic_compare_exchange_strong(&a16, &expect, 43));
    RS16(expect);
    R32(atomic_fetch_or(&a32, 0x10000));
    R32(atomic_fetch_and(&a32, 0x1FFFF));
    R32(atomic_fetch_xor(&a32, 0xFF));
    R32(a32);
    R16(atomic_flag_test_and_set(&flag));
    R16(atomic_flag_test_and_set(&flag));
    atomic_flag_clear(&flag);
    R16(atomic_flag_test_and_set(&flag));
    plain = 10;
    R32(__sync_fetch_and_add(&plain, 5));
    R32(__sync_add_and_fetch(&plain, 5));
    R32(__sync_val_compare_and_swap(&plain, 20, 99));
    R32(plain);
    R32(__atomic_exchange_n(&plain, 7, __ATOMIC_SEQ_CST));
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    R32(__atomic_load_n(&plain, __ATOMIC_ACQUIRE));
}
