//! `LinearResampler`: exact-rational-phase linear interpolation between
//! sample rates. Deterministic on every target; the cheap option for
//! control-rate changes (16 k → 48 k for a codec chip, 48 k → 16 k for a voice
//! pipeline). It is not a windowed-sinc resampler; the LEDGER says what its
//! aliasing is.

use rusty_esp_core::error::{Error, Result};
use rusty_esp_core::pcm::{PcmBlock, PcmFormat, as_i16, as_i16_mut};

use super::{MAX_CHANNELS, require_i16, require_room};
use crate::pipeline::Element;
use crate::{get_i16, put_i16};

/// Linear interpolation from `in_rate` to `out_rate` over up to
/// [`MAX_CHANNELS`] channels of i16.
///
/// The phase is a rational number: with the rates reduced by their gcd to
/// `in_r : out_r`, output frame `k` sits at input position `k·in_r/out_r`
/// exactly, so 16 k → 48 k lands every third output on an input sample and
/// the long-run rate error is zero. The interpolation is
/// `y = x0 + ((x1 − x0)·frac_q32 + 2^31) >> 32` with `frac_q32 =
/// (rem << 32) / out_r`. The last frame of each block is kept so blocks join
/// seamlessly; output frames that need the next block wait for it. Same-rate
/// setups are a byte-exact copy.
#[derive(Debug, Clone)]
pub struct LinearResampler {
    in_rate: u32,
    out_rate: u32,
    ratio: Ratio,
    /// Position of the next output frame, in the shifted coordinate where 0
    /// is `last` and `k` is `frame(k − 1)`: whole input frames, and the rest
    /// in units of `1/out_r`.
    skip: u32,
    rem: u32,
    last: [i16; MAX_CHANNELS],
    primed: bool,
}

// REFUTED, measured worse, and removed rather than parked -- a dead struct
// field costs RAM on a chip. `rem` is always below `out_r`, so a small
// reduced ratio has only a handful of distinct phases (16k <-> 48k is
// `out_r = 3`), and precomputing all of them in `new` turns two hardware
// divides per OUTPUT FRAME into one indexed load. It measured **+3.7%** on an
// ESP32-S3 (2026-09-19): two `quou` on a small divisor are already cheap, and
// the indexed load plus the branch selecting it cost more than they save.

/// The reduced ratio `in_r : out_r`, as one output frame steps it: `whole`
/// input frames and `part / out_r` of one more. Both fit a machine word, so
/// the walk needs no 64-bit position.
#[derive(Debug, Clone, Copy)]
struct Ratio {
    out_r: u32,
    whole: u32,
    part: u32,
}

/// `(rem << 32) / out_r`, the interpolation phase as Q32.
///
/// A 64-bit division is a LIBCALL on a 32-bit core. `out_r` is a *reduced*
/// rate ratio, so it fits 16 bits, and long division in base 2^16 gives the
/// identical quotient from two 32-bit divides, which are instructions:
/// `rem < out_r`, so the quotient's high half is `(rem << 16) / out_r` and
/// the low half is that remainder shifted and divided again.
#[inline]
fn frac_q32(rem: u32, out_r: u32) -> u32 {
    if out_r < 0x1_0000 {
        let hi = rem << 16;
        let (q1, r1) = (hi / out_r, hi % out_r);
        (q1 << 16) | ((r1 << 16) / out_r)
    } else {
        ((u64::from(rem) << 32) / u64::from(out_r)) as u32
    }
}

/// `x0 + (dx·frac + 2^31) >> 32`.
#[inline(always)]
fn lerp(x0: i32, dx: i32, frac: u32) -> i16 {
    (x0 + ((i64::from(dx) * i64::from(frac) + (1 << 31)) >> 32) as i32) as i16
}

/// Call `emit(k, idx, rem)` for every output frame `k` whose right endpoint
/// `idx` is one of `in_frames`, and return how many there were and the
/// position left for the next block.
///
/// The one comparison per frame, of the step against the input frames left,
/// both ends the loop and gives the next block's start.
#[inline(always)]
fn walk(
    ratio: Ratio,
    (skip, mut rem): (u32, u32),
    in_frames: usize,
    mut emit: impl FnMut(usize, usize, u32),
) -> (usize, (u32, u32)) {
    let mut idx = skip as usize;
    if idx >= in_frames {
        return (0, ((idx - in_frames) as u32, rem));
    }
    // `rem + part` could pass 2^32 at absurd rates; this side of it cannot.
    let wrap = ratio.out_r - ratio.part;
    let mut k = 0usize;
    loop {
        emit(k, idx, rem);
        k += 1;
        let mut step = ratio.whole;
        if rem >= wrap {
            rem -= wrap;
            step += 1;
        } else {
            rem += ratio.part;
        }
        let left = in_frames - idx;
        if step as usize >= left {
            return (k, ((step as usize - left) as u32, rem));
        }
        idx += step as usize;
    }
}

/// The resample loop over ALIGNED samples, for the channel count `CH`.
///
/// One halfword load per endpoint and one halfword store per output frame,
/// where the byte form needs two loads plus a shift and an or, and two
/// stores. The arithmetic is untouched, so the byte loop in `process` stays
/// the oracle.
fn resample<const CH: usize>(
    src: &[i16],
    dst: &mut [i16],
    last: &[i16; MAX_CHANNELS],
    ratio: Ratio,
    at: (u32, u32),
) -> (usize, (u32, u32)) {
    // The endpoints are a function of `idx` alone, and `idx` holds still for
    // several output frames when upsampling -- three at 16k -> 48k.
    let (mut held, mut x0, mut dx) = (usize::MAX, [0i32; CH], [0i32; CH]);
    walk(ratio, at, src.len() / CH, |k, idx, rem| {
        if idx != held {
            for c in 0..CH {
                x0[c] = i32::from(if idx == 0 {
                    last[c]
                } else {
                    src[(idx - 1) * CH + c]
                });
                dx[c] = i32::from(src[idx * CH + c]) - x0[c];
            }
            held = idx;
        }
        let o = &mut dst[k * CH..k * CH + CH];
        // On an input frame: every output of an integer decimation (48k ->
        // 16k), every third of 16k -> 48k. No phase and no products.
        if rem == 0 {
            for c in 0..CH {
                o[c] = x0[c] as i16;
            }
            return;
        }
        let frac = frac_q32(rem, ratio.out_r);
        for c in 0..CH {
            o[c] = lerp(x0[c], dx[c], frac);
        }
    })
}

const fn gcd(mut a: u64, mut b: u64) -> u64 {
    while b != 0 {
        let t = a % b;
        a = b;
        b = t;
    }
    a
}

impl LinearResampler {
    /// A resampler from `in_rate` to `out_rate` (both non-zero).
    pub fn new(in_rate: u32, out_rate: u32) -> Result<Self> {
        if in_rate == 0 || out_rate == 0 {
            return Err(Error::InvalidFormat);
        }
        let g = gcd(u64::from(in_rate), u64::from(out_rate));
        // Reduced from `u32` rates, so both fit back.
        let (in_r, out_r) = (
            (u64::from(in_rate) / g) as u32,
            (u64::from(out_rate) / g) as u32,
        );
        Ok(LinearResampler {
            in_rate,
            out_rate,
            ratio: Ratio {
                out_r,
                whole: in_r / out_r,
                part: in_r % out_r,
            },
            skip: 0,
            rem: 0,
            last: [0; MAX_CHANNELS],
            primed: false,
        })
    }

    /// Output frames this element can emit for `in_frames` input frames.
    #[must_use]
    pub fn max_output_frames(&self, in_frames: usize) -> usize {
        // frames · out/in, rounded up, plus one for the phase carried in.
        ((in_frames as u64 * u64::from(self.out_rate)).div_ceil(u64::from(self.in_rate)) + 1)
            as usize
    }
}

impl Element for LinearResampler {
    fn output_format(&self, input: PcmFormat) -> Result<PcmFormat> {
        require_i16(input)?;
        if input.sample_rate_hz != self.in_rate {
            return Err(Error::Unsupported);
        }
        PcmFormat::new(self.out_rate, input.channels, input.sample)
    }

    fn max_output_bytes(&self, input: PcmFormat, input_bytes: usize) -> usize {
        let fb = input.frame_bytes().max(1);
        self.max_output_frames(input_bytes / fb) * fb
    }

    fn process(&mut self, input: PcmBlock<'_>, out: &mut [u8]) -> Result<usize> {
        self.output_format(input.format)?;
        let ch = input.format.channels as usize;
        let fb = ch * 2;
        let in_frames = input.frames();
        if self.in_rate == self.out_rate {
            require_room(out, input.data.len())?;
            out[..input.data.len()].copy_from_slice(input.data);
            return Ok(input.data.len());
        }
        let cap = self.max_output_frames(in_frames) * fb;
        require_room(out, cap)?;

        let frame = |i: usize, c: usize| -> i16 { get_i16(&input.data[i * fb + c * 2..]) };
        if !self.primed {
            // The stream starts at the first frame: emit it at phase zero.
            for (c, l) in self.last[..ch].iter_mut().enumerate() {
                *l = frame(0, c);
            }
            self.primed = true;
            (self.skip, self.rem) = (1, 0); // shifted position 1 = frame(0)
        }
        // Interpolation needs frame(idx) to exist, i.e. shifted idx < in_frames.
        let at = (self.skip, self.rem);

        // FAST ARM: aligned samples. The byte loop below is the oracle and
        // takes misaligned buffers and big-endian targets.
        if let (Some(src), Some(dst)) = (as_i16(input.data), as_i16_mut(&mut out[..cap])) {
            let (written, next) = if ch == 1 {
                resample::<1>(src, dst, &self.last, self.ratio, at)
            } else {
                resample::<2>(src, dst, &self.last, self.ratio, at)
            };
            self.last[..ch].copy_from_slice(&src[src.len() - ch..]);
            (self.skip, self.rem) = next;
            return Ok(written * fb);
        }

        let (ratio, last) = (self.ratio, self.last);
        let (written, next) = walk(ratio, at, in_frames, |k, idx, rem| {
            let frac = frac_q32(rem, ratio.out_r);
            for c in 0..ch {
                let x0 = i32::from(if idx == 0 { last[c] } else { frame(idx - 1, c) });
                let dx = i32::from(frame(idx, c)) - x0;
                put_i16(&mut out[k * fb + c * 2..], lerp(x0, dx, frac));
            }
        });
        // Carry the last frame and rebase the phase onto it.
        for (c, l) in self.last[..ch].iter_mut().enumerate() {
            *l = frame(in_frames - 1, c);
        }
        (self.skip, self.rem) = next;
        Ok(written * fb)
    }

    fn reset(&mut self) {
        (self.skip, self.rem) = (0, 0);
        self.primed = false;
        self.last = [0; MAX_CHANNELS];
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rusty_esp_core::time::Micros;

    fn run(rs: &mut LinearResampler, fmt: PcmFormat, samples: &[i16]) -> Vec<i16> {
        let mut bytes = vec![0u8; samples.len() * 2];
        for (b, s) in bytes.chunks_exact_mut(2).zip(samples) {
            put_i16(b, *s);
        }
        let blk = PcmBlock::new(fmt, Micros::ZERO, &bytes).unwrap();
        let mut out = vec![0u8; rs.max_output_bytes(fmt, bytes.len())];
        let n = rs.process(blk, &mut out).unwrap();
        out[..n].chunks_exact(2).map(get_i16).collect()
    }

    /// Output frame `k` of the whole stream is at input position
    /// `k·in/out`: every sample checked against that, whatever the blocks,
    /// in both arms, at ratios from the usual to the absurd.
    #[test]
    fn matches_the_closed_form_across_blocks() {
        let mut lcg = 5u32;
        for (a, b) in [
            (16_000u32, 48_000u32),
            (48_000, 16_000),
            (44_100, 16_000),
            (16_000, 44_100),
            (44_100, 48_000),
            (48_000, 44_100),
            (16_000, 24_000),
            (7, 3),
            (99_991, 65_537),
            (65_537, 99_991),
            (200_003, 1),
            (4_000_000_007, 4_294_967_291),
            (4_294_967_291, 4_000_000_007),
            (4_294_967_295, 1),
        ] {
            for ch in [1usize, 2] {
                let f = PcmFormat::new(a, ch as u8, PcmFormat::PCM16_16K_MONO.sample).unwrap();
                let pcm: Vec<i16> = (0..900 * ch)
                    .map(|i| {
                        lcg = lcg.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                        match i / 300 {
                            0 => (lcg >> 16) as i16,
                            1 if (i / ch) % 2 == 0 => i16::MAX,
                            _ => i16::MIN,
                        }
                    })
                    .collect();
                for off in [0usize, 1] {
                    let mut rs = LinearResampler::new(a, b).unwrap();
                    let mut got = Vec::new();
                    let mut rest = &pcm[..];
                    for n in [1usize, 1, 2, 3, 160, 1, 320, 7, 405] {
                        let (now, later) = rest.split_at(n * ch);
                        rest = later;
                        let mut bytes = vec![0u8; now.len() * 2 + 1];
                        for (b, s) in bytes[off..].chunks_exact_mut(2).zip(now) {
                            put_i16(b, *s);
                        }
                        let data = &bytes[off..off + now.len() * 2];
                        let block = PcmBlock::new(f, Micros::ZERO, data).unwrap();
                        let mut out = vec![0u8; rs.max_output_bytes(f, data.len()) + 1];
                        let n = rs.process(block, &mut out[off..]).unwrap();
                        got.extend(out[off..off + n].chunks_exact(2).map(get_i16));
                    }
                    assert!(rest.is_empty());
                    let (a, b) = (u128::from(a), u128::from(b));
                    let mut want = Vec::new();
                    // The first frame is `last` as well, so position 0 is it
                    // and a frame needs the one after it to exist.
                    for k in 0u128.. {
                        let i = k * a / b;
                        if i >= 900 {
                            break;
                        }
                        let i = i as usize;
                        let frac = ((k * a % b) << 32) / b;
                        for c in 0..ch {
                            let x0 = i128::from(pcm[i * ch + c]);
                            let x1 = match pcm.get((i + 1) * ch + c) {
                                Some(x) => i128::from(*x),
                                None => break,
                            };
                            want.push((x0 + (((x1 - x0) * frac as i128 + (1 << 31)) >> 32)) as i16);
                        }
                    }
                    assert_eq!(got, want, "{a} -> {b} ch {ch} off {off}");
                }
            }
        }
    }

    #[test]
    fn upsampling_a_ramp_interpolates_exactly() {
        let f = PcmFormat::PCM16_16K_MONO;
        let mut rs = LinearResampler::new(16_000, 48_000).unwrap();
        // 0, 300, 600, 900 → every third output lands on an input; the two
        // outputs after 900 need the next block.
        let out = run(&mut rs, f, &[0, 300, 600, 900]);
        assert_eq!(out, [0, 100, 200, 300, 400, 500, 600, 700, 800]);
        // The next block continues from 900 without a seam.
        let out2 = run(&mut rs, f, &[1200, 1500]);
        assert_eq!(out2, [900, 1000, 1100, 1200, 1300, 1400]);
    }

    #[test]
    fn awkward_ratio_has_no_long_run_drift() {
        // 44.1 k → 16 k reduces to 441 : 160.
        let f = PcmFormat::new(44_100, 1, rusty_esp_core::pcm::SampleFormat::I16).unwrap();
        let mut rs = LinearResampler::new(44_100, 16_000).unwrap();
        let mut total = 0usize;
        let block: Vec<i16> = (0..441).map(|i| (i % 7) as i16).collect();
        for _ in 0..100 {
            total += run(&mut rs, f, &block).len();
        }
        // 44 100 frames in → 16 000 out, minus the tail waiting for more input.
        assert!((15_999..=16_000).contains(&total), "{total}");
    }

    #[test]
    fn downsampling_a_constant_is_constant_and_counts_frames() {
        let f = PcmFormat::PCM16_48K_STEREO;
        let mut rs = LinearResampler::new(48_000, 16_000).unwrap();
        let mut total = 0usize;
        for _ in 0..10 {
            let block: Vec<i16> = (0..96)
                .map(|i| if i % 2 == 0 { 1000 } else { -1000 })
                .collect();
            let out = run(&mut rs, f, &block);
            assert!(out.chunks_exact(2).all(|p| p == [1000, -1000]), "{out:?}");
            total += out.len() / 2;
        }
        assert_eq!(total, 160); // 480 stereo frames in → 160 out, exactly
        assert_eq!(rs.output_format(f).unwrap().sample_rate_hz, 16_000);
    }

    #[test]
    fn same_rate_is_a_copy_and_wrong_rate_is_refused() {
        let f = PcmFormat::PCM16_16K_MONO;
        let mut rs = LinearResampler::new(16_000, 16_000).unwrap();
        assert_eq!(run(&mut rs, f, &[1, -1, 7]), [1, -1, 7]);
        let bad = LinearResampler::new(8_000, 16_000).unwrap();
        assert_eq!(bad.output_format(f).err(), Some(Error::Unsupported));
        assert_eq!(LinearResampler::new(0, 1).err(), Some(Error::InvalidFormat));
    }
}
