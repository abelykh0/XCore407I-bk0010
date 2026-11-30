//! Cortex-M4F word copy used by the canvas renderer.
//!
//! The FPU register bank acts as a 128-byte transfer buffer. Placed in
//! initialized SRAM (`.data.ramcode`) so the USB-facing copy path executes
//! with zero flash wait states.
//!
//! All inputs MUST be 4-byte aligned and `words` is the number of `u32` words.

use core::arch::global_asm;

global_asm!(r#"
    .syntax unified
    .arch armv7e-m
    .fpu fpv4-sp-d16
    .thumb
    .section .data.ramcode,"awx",%progbits
    .balign 4
    .global rust_copy_words_asm
    .type rust_copy_words_asm,%function
    .thumb_func
rust_copy_words_asm:
    src   .req r0
    dst   .req r1
    count .req r2

    @ Decompose the word count into powers of two. Each right shift moves
    @ the next low bit into carry; that bit selects a 1-, 2-, 4-, 8-, or
    @ 16-word transfer. This handles the remainder without a scalar loop.
    @ For bulk copies, the remaining count is the number of 32-word
    @ (128-byte) transfers.
    cmp     count, #16
    bhs.n   2f

    @ Small-copy path (1..=15 words): uses only s0-s7, a subset of the
    @ caller-saved FPU registers, so no register save/restore is needed.
    lsrs    count, count, #1
    itt     cs
    vldmcs.32 src!, {s0}
    vstmcs.32 dst!, {s0}

    lsrs    count, count, #1
    itt     cs
    vldmcs.32 src!, {s0-s1}
    vstmcs.32 dst!, {s0-s1}

    lsrs    count, count, #1
    itt     cs
    vldmcs.32 src!, {s0-s3}
    vstmcs.32 dst!, {s0-s3}

    lsrs    count, count, #1
    itt     cs
    vldmcs.32 src!, {s0-s7}
    vstmcs.32 dst!, {s0-s7}

    bx      lr

2:  @ Bulk path (>= 16 words): preserve s16-s31 because they are
    @ callee-saved under the ARM procedure-call standard. The 32 single-
    @ precision registers s0-s31 provide a 128-byte transfer buffer.
    vpush   {s16-s31}

    lsrs    count, count, #1
    itt     cs
    vldmcs.32 src!, {s0}
    vstmcs.32 dst!, {s0}

    lsrs    count, count, #1
    itt     cs
    vldmcs.32 src!, {s0-s1}
    vstmcs.32 dst!, {s0-s1}

    lsrs    count, count, #1
    itt     cs
    vldmcs.32 src!, {s0-s3}
    vstmcs.32 dst!, {s0-s3}

    lsrs    count, count, #1
    itt     cs
    vldmcs.32 src!, {s0-s7}
    vstmcs.32 dst!, {s0-s7}

    lsrs    count, count, #1
    itt     cs
    vldmcs.32 src!, {s0-s15}
    vstmcs.32 dst!, {s0-s15}

    @ The first five shifts copied the low five count bits (up to 31
    @ words). Each remaining count unit represents one 32-word burst.
    beq.n   1f

    .balign 4
0:
    @ Transfer one full 128-byte block, then repeat until all full blocks
    @ are copied. The ! suffix advances each pointer by the transfer size.
    vldm.32 src!, {s0-s31}
    vstm.32 dst!, {s0-s31}
    subs    count, count, #1
    bne.n   0b

1:
    @ Restore the callee-saved FPU registers before returning to Rust.
    vpop    {s16-s31}
    bx      lr

    .size rust_copy_words_asm, .-rust_copy_words_asm
    .unreq src
    .unreq dst
    .unreq count
"#, options(raw));

unsafe extern "C" {
    fn rust_copy_words_asm(src: *const u32, dst: *mut u32, words: u32);
}

/// Copy `words` 32-bit words from `src` to `dst` using the FPU register bank.
///
/// # Safety
/// - `src` and `dst` must be 4-byte aligned, non-overlapping, and valid for
///   `words` `u32` elements.
#[inline(always)]
pub(crate) unsafe fn copy_words_u32(src: *const u32, dst: *mut u32, words: usize) {
    debug_assert!((src as usize) & 3 == 0, "src must be 4-byte aligned");
    debug_assert!((dst as usize) & 3 == 0, "dst must be 4-byte aligned");

    if words != 0 {
        unsafe {
            rust_copy_words_asm(src, dst, words as u32);
        }
    }
}

/// Copy a byte count using the word-copy assembly routine.
///
/// This is a thin adapter for callers that naturally have a byte length:
/// convert it to a count of u32 words and invoke copy_words_u32.
/// The assembly transfers data through the Cortex-M4F FPU register bank in
/// chunks; it does not perform byte-tail handling, so the length must be
/// divisible by four. Use copy_bytes when the length or alignment is
/// arbitrary.
///
/// # Safety
/// - `src` and `dst` must be 4-byte aligned, non-overlapping, and valid for
///   `bytes` bytes.
/// - `bytes` must be a multiple of 4.
#[inline(always)]
pub(crate) unsafe fn copy_words(src: *const u8, dst: *mut u8, bytes: usize) {
    debug_assert!((src as usize) & 3 == 0, "src must be 4-byte aligned");
    debug_assert!((dst as usize) & 3 == 0, "dst must be 4-byte aligned");
    debug_assert!(bytes & 3 == 0, "bytes must be a multiple of 4");

    unsafe {
        copy_words_u32(src.cast(), dst.cast(), bytes >> 2);
    }
}

/// Copy an arbitrary byte span, using the word-copy engine for its aligned
/// middle when source and destination have matching alignment.
///
/// Small spans and pointers with different alignment are copied bytewise by
/// the compiler's normal memcpy lowering. This avoids alignment assumptions
/// at network and filesystem API boundaries.
///
/// # Safety
/// - Both pointers must be valid for `bytes` bytes and non-overlapping.
/// - The caller must ensure the copy runs in a context where the FPU is usable.
#[inline(always)]
pub(crate) unsafe fn copy_bytes(src: *const u8, dst: *mut u8, bytes: usize) {
    const WORD_COPY_THRESHOLD: usize = 64;

    if bytes < WORD_COPY_THRESHOLD || ((src as usize) ^ (dst as usize)) & 3 != 0 {
        unsafe {
            core::ptr::copy_nonoverlapping(src, dst, bytes);
        }
        return;
    }

    let prefix = (4 - ((src as usize) & 3)) & 3;
    if prefix >= bytes {
        unsafe {
            core::ptr::copy_nonoverlapping(src, dst, bytes);
        }
        return;
    }

    unsafe {
        core::ptr::copy_nonoverlapping(src, dst, prefix);
    }

    let word_bytes = (bytes - prefix) & !3;
    if word_bytes != 0 {
        unsafe {
            copy_words(
                src.add(prefix),
                dst.add(prefix),
                word_bytes,
            );
        }
    }

    let tail_start = prefix + word_bytes;
    if tail_start < bytes {
        unsafe {
            core::ptr::copy_nonoverlapping(
                src.add(tail_start),
                dst.add(tail_start),
                bytes - tail_start,
            );
        }
    }
}
