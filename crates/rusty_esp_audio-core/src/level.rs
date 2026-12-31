//! The level of a block for a 32-bit core: [`rusty_esp_dsp::sample`]'s
//! reduction with the 64-bit work taken out of its sample loop.
//!
//! `rusty_esp_dsp` holds the definition and is the oracle in the tests below.
//! The microphone path takes a level twice per block, once in the AGC and once
//! for the voice detector, so this loop sees every sample twice.

use rusty_esp_core::pcm::as_i16;
use rusty_esp_dsp::sample as dsp;

/// `Σ x²`, exact.
///
/// A square is at most `2^30`, so three of them still fit a `u32`. Adding to a
/// 64-bit total takes a core without 64-bit registers an add, a carry and
/// another add; here three samples share one of those.
fn energy(samples: &[i16]) -> u64 {
    let sq = |x: i16| (i32::from(x) * i32::from(x)) as u32;
    let mut sum = 0u64;
    let mut trips = samples.chunks_exact(6);
    for x in trips.by_ref() {
        sum += u64::from(sq(x[0]) + sq(x[1]) + sq(x[2]));
        sum += u64::from(sq(x[3]) + sq(x[4]) + sq(x[5]));
    }
    for x in trips.remainder() {
        sum += u64::from(sq(*x));
    }
    sum
}

/// `v as f32`, the same bits.
///
/// `u64` to `f32` is a library call on a 32-bit core, FPU or not. Below
/// `2^48` both halves of `v` at bit 24 are exact as `f32`s, so the one addition
/// is the one rounding, to even like the cast's. A 20 ms block at 16 kHz
/// reaches `2^38.4`; it takes 262 144 samples at full scale to get past here.
fn to_f32(v: u64) -> f32 {
    if v >> 48 != 0 {
        return v as f32;
    }
    let (high, low) = ((v >> 24) as u32, v as u32 & 0xFF_FFFF);
    high as f32 * 16_777_216.0 + low as f32
}

/// Level of an interleaved i16 block in dBFS (RMS over all channels).
/// Digital silence returns `-120.0`. The same bits as
/// [`rusty_esp_dsp::sample::rms_dbfs_i16`].
#[must_use]
pub fn rms_dbfs_i16(samples: &[u8]) -> f32 {
    // Misaligned or odd: the definition reads it byte by byte.
    let Some(x) = as_i16(samples) else {
        return dsp::rms_dbfs_i16(samples);
    };
    let sum = energy(x);
    if sum == 0 {
        return -120.0;
    }
    dsp::dbfs_from_mean_square(to_f32(sum) / x.len() as f32)
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Lcg(u32);
    impl Lcg {
        fn next(&mut self) -> u32 {
            self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            self.0 >> 8
        }
    }

    /// Against the cast: around every power of two and every tie it can meet,
    /// and at random at every width.
    #[test]
    fn wide_to_float_is_the_cast() {
        let same = |v: u64| assert_eq!(to_f32(v).to_bits(), (v as f32).to_bits(), "{v:#x}");
        (0..70_000).for_each(same);
        let mut r = Lcg(2);
        for width in 1..=64u32 {
            let top = 1u64 << (width - 1);
            for d in 0..300 {
                same(top + d);
                same(top.wrapping_sub(d));
            }
            for _ in 0..40_000 {
                let v = (u64::from(r.next()) << 42) ^ (u64::from(r.next()) << 21);
                let v = (v ^ u64::from(r.next())) >> (64 - width);
                same(v);
                if width > 25 {
                    // 24 bits kept, then exactly a half, and one to each side.
                    let half = 1u64 << (width - 25);
                    let tie = ((v | top) & !(2 * half - 1)) | half;
                    same(tie);
                    same(tie - 1);
                    same(tie + 1);
                }
            }
        }
    }

    /// Against the definition: every length up to two blocks, silence, full
    /// scale (three squares at their largest), noise at every level, and the
    /// byte path.
    #[test]
    fn level_is_the_definition() {
        let mut r = Lcg(1);
        for n in 0..700usize {
            for kind in 0..20u32 {
                let mut bytes = vec![0u8; n * 2 + 1];
                for (i, b) in bytes[1..].chunks_exact_mut(2).enumerate() {
                    let v = match kind {
                        0 => 0,
                        1 => i16::MIN,
                        2 if i % 2 == 0 => i16::MAX,
                        2 => i16::MIN,
                        3 => i16::from(i + 1 == n),
                        k => (r.next() as i16) >> (k - 4),
                    };
                    b.copy_from_slice(&v.to_le_bytes());
                }
                let aligned = bytes[1..].to_vec();
                for b in [&aligned[..], &bytes[1..], &bytes[..]] {
                    let (got, want) = (rms_dbfs_i16(b), dsp::rms_dbfs_i16(b));
                    assert_eq!(got.to_bits(), want.to_bits(), "n={n} kind={kind}");
                }
                let x: Vec<i16> = aligned
                    .chunks_exact(2)
                    .map(|b| i16::from_le_bytes([b[0], b[1]]))
                    .collect();
                assert_eq!(energy(&x) as i64, dsp::sum_sq_i16(&x));
            }
        }
    }
}
