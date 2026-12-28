#include "macros.inc"

test_suite external_regs

#if XCHAL_HAVE_EXTERN_REGS

test rer
    set_vector kernel, .Lrer_exception_handler
    movi    a2, 0
    movi    a3, 0x56789abc
    mov     a4, a3
.Lrer:
    /*rer   a3, a2*/
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    .byte   0x30, 0x62, 0x40
#elif __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
    .byte   0x03, 0x26, 0x04
#else
#error Unsupported byte order
#endif
    assert  ne, a3, a4
    j       1f
.Lrer_exception_handler:
    rsr     a2, exccause
    assert  eqi, a2, 0
    rsr     a2, epc1
    movi    a3, .Lrer
    assert  eq, a2, a3
1:
test_end

#endif

test_suite_end
