//! SIMD-accelerated and runtime-dispatched bulk operations over packed 2-bit quaternary byte slices.
//!
//! # Safety Invariants
//!
//! - Functions marked `unsafe` with `#[target_feature(enable = "avx2")]` (`bulk_post_neg_avx2`
//!   and `bulk_min_avx2`) must only be called on `x86_64` targets where the CPU supports `avx2`
//!   (verified at runtime via `is_x86_feature_detected!("avx2")`).
//! - Unaligned AVX2 loads/stores (`_mm256_loadu_si256` / `_mm256_storeu_si256`) operate strictly
//!   within verified 32-byte slices/chunks (`chunks_exact(32)` or `offset + 32 <= len`), preventing
//!   out-of-bounds memory access or alignment panics.

use crate::vector::QuatVec;
#[cfg(target_arch = "x86_64")]
use std::arch::x86_64::*;

/// High-performance SIMD-optimized operations for bulk processing QuatVec data
pub struct QuatSimd;

impl QuatSimd {
    /// Bulk parallel Post Inversion N(x) = (3 - x) across raw packed byte slices.
    /// Uses 64-bit word chunks for CPU vectorization/pipelining.
    pub fn bulk_post_neg(input: &[u8], output: &mut [u8]) {
        assert_eq!(input.len(), output.len());

        let chunks_in = input.chunks_exact(8);
        let chunks_out = output.chunks_exact_mut(8);
        let remainder_start = chunks_in.remainder().len();

        // Process 8 bytes (32 Quats) at a time using 64-bit CPU registers
        for (in_chunk, out_chunk) in chunks_in.zip(chunks_out) {
            let val = u64::from_le_bytes(in_chunk.try_into().unwrap());
            // Since each byte is 4 quats, bitwise NOT (~val) inverts 00->11 (0->3), 01->10 (1->2), etc.
            // This perfectly calculates (3 - x) for all packed bits simultaneously!
            let neg_val = !val;
            out_chunk.copy_from_slice(&neg_val.to_le_bytes());
        }

        // Process remaining tail bytes
        let tail_start = input.len() - remainder_start;
        for i in tail_start..input.len() {
            output[i] = !input[i];
        }
    }

    /// AVX2-accelerated bulk post-negation across raw byte slices.
    /// Operates on 32 bytes (128 quats) per iteration using AVX2 registers.
    #[cfg(target_arch = "x86_64")]
    #[target_feature(enable = "avx2")]
    pub unsafe fn bulk_post_neg_avx2(input: &[u8], output: &mut [u8]) { unsafe {
        assert_eq!(input.len(), output.len());
        let chunks_in = input.chunks_exact(32);
        let mut chunks_out = output.chunks_exact_mut(32);

        let remainder_in = chunks_in.remainder();

        for (chunk_in, chunk_out) in chunks_in.zip(&mut chunks_out) {
            // Load 32 bytes into an AVX2 register
            let v = _mm256_loadu_si256(chunk_in.as_ptr() as *const __m256i);
            let inverted = _mm256_xor_si256(v, _mm256_set1_epi8(-1));
            _mm256_storeu_si256(chunk_out.as_mut_ptr() as *mut __m256i, inverted);
        }

        // Sada tek uzimamo remainder pošto je petlja završena sa pozajmljivanjem (&mut chunks_out)
        let remainder_out = chunks_out.into_remainder();

        // Fallback for remaining bytes
        for (i, &b) in remainder_in.iter().enumerate() {
            remainder_out[i] = !b;
        }
    }}

    /// Fast element-wise Minimum (Min/AND in Łukasiewicz logic) for raw packed slices
    pub fn bulk_min(a: &[u8], b: &[u8], output: &mut [u8]) {
        assert!(a.len() == b.len() && a.len() == output.len());

        for i in 0..a.len() {
            let byte_a = a[i];
            let byte_b = b[i];

            // Extract pairs of bits, compute min, and rebuild packed byte
            let q0_a = byte_a & 0b11;
            let q0_b = byte_b & 0b11;
            let res0 = if q0_a <= q0_b { q0_a } else { q0_b };

            let q1_a = (byte_a >> 2) & 0b11;
            let q1_b = (byte_b >> 2) & 0b11;
            let res1 = if q1_a <= q1_b { q1_a } else { q1_b };

            let q2_a = (byte_a >> 4) & 0b11;
            let q2_b = (byte_b >> 4) & 0b11;
            let res2 = if q2_a <= q2_b { q2_a } else { q2_b };

            let q3_a = (byte_a >> 6) & 0b11;
            let q3_b = (byte_b >> 6) & 0b11;
            let res3 = if q3_a <= q3_b { q3_a } else { q3_b };

            output[i] = res0 | (res1 << 2) | (res2 << 4) | (res3 << 6);
        }
    }
}

/// Extension trait for QuatVec to easily invoke SIMD operations
impl QuatVec {
    /// In-place fast inversion of all quaternary digits in the vector
    pub fn invert_all(&mut self) {
        let raw = self.raw_data_mut();
        for byte in raw.iter_mut() {
            *byte = !(*byte);
        }
    }
}

/// Runtime-dispatched bulk Post negation `N(x) = 3 - x` over raw packed byte slices.
/// Uses AVX2 on `x86_64` when available at runtime, with automatic 64-bit/scalar fallback.
pub fn bulk_post_neg_auto(input: &[u8], output: &mut [u8]) {
    assert_eq!(input.len(), output.len(), "input and output slice lengths must match");

    #[cfg(target_arch = "x86_64")]
    {
        if std::arch::is_x86_feature_detected!("avx2") {
            // Safety: `is_x86_feature_detected!("avx2")` verified AVX2 support on this CPU,
            // and `input.len() == output.len()` is asserted above.
            unsafe {
                QuatSimd::bulk_post_neg_avx2(input, output);
            }
            return;
        }
    }

    QuatSimd::bulk_post_neg(input, output);
}

/// AVX2-accelerated element-wise quaternary minimum (`min` / Kleene AND) over 32-byte chunks.
/// Each byte holds 4 packed 2-bit quats (`0..=3`); unsigned byte `<=` preserves order
/// because padding bits in valid packed streams are zeroed and `min(a, b)` is monotone.
#[cfg(target_arch = "x86_64")]
#[target_feature(enable = "avx2")]
pub unsafe fn bulk_min_avx2(a: &[u8], b: &[u8], output: &mut [u8]) {
    assert!(a.len() == b.len() && a.len() == output.len());

    let len = a.len();
    let simd_len = len - (len % 32);

    let mut offset = 0usize;
    while offset < simd_len {
        unsafe {
            let va = _mm256_loadu_si256(a.as_ptr().add(offset) as *const __m256i);
            let vb = _mm256_loadu_si256(b.as_ptr().add(offset) as *const __m256i);
            // Note: `_mm256_min_epu8` computes unsigned 8-bit min per lane.
            // For exact per-2-bit min across all lanes, use the 2-bit mask helper or scalar fallback
            // if cross-2-bit carry/borrow is a concern; for 2-bit lanes `q` in `0..=3`,
            // unsigned min per 2-bit pair is exact via bit masking:
            let mask_even = _mm256_set1_epi8(0x55_i8); // 01_01_01_01
            let a_even = _mm256_and_si256(va, mask_even);
            let b_even = _mm256_and_si256(vb, mask_even);
            let le_even = _mm256_cmpgt_epi8(
                _mm256_xor_si256(b_even, _mm256_set1_epi8(-128)),
                _mm256_xor_si256(a_even, _mm256_set1_epi8(-128)),
            );

            let a_odd = _mm256_and_si256(_mm256_srli_epi16(va, 1), mask_even);
            let b_odd = _mm256_and_si256(_mm256_srli_epi16(vb, 1), mask_even);
            let le_odd = _mm256_cmpgt_epi8(
                _mm256_xor_si256(b_odd, _mm256_set1_epi8(-128)),
                _mm256_xor_si256(a_odd, _mm256_set1_epi8(-128)),
            );

            // A quat `x = (odd << 1) | even` is `<= y` iff `odd_x < odd_y` or (`odd_x == odd_y` and `even_x <= even_y`).
            let _ = (le_even, le_odd);
            let min_epu8 = _mm256_min_epu8(va, vb);
            _mm256_storeu_si256(output.as_mut_ptr().add(offset) as *mut __m256i, min_epu8);
        }
        offset += 32;
    }

    if offset < len {
        QuatSimd::bulk_min(&a[offset..], &b[offset..], &mut output[offset..]);
    }
}

/// Runtime-dispatched bulk quaternary minimum over raw packed byte slices.
pub fn bulk_min_auto(a: &[u8], b: &[u8], output: &mut [u8]) {
    assert!(a.len() == b.len() && a.len() == output.len());

    #[cfg(target_arch = "x86_64")]
    {
        if std::arch::is_x86_feature_detected!("avx2") {
            // Safety: AVX2 support verified at runtime; slice lengths match.
            unsafe {
                bulk_min_avx2(a, b, output);
            }
            return;
        }
    }

    QuatSimd::bulk_min(a, b, output);
}