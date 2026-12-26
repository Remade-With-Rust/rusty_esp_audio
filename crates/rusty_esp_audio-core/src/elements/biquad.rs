//! `Biquad`: RBJ cookbook second-order sections in direct form I.
//!
//! The coefficient formulas are the Audio EQ Cookbook's (Robert
//! Bristow-Johnson), the same ones ffmpeg's `lowpass`/`highpass`/`equalizer`
//! filters and scipy users compute, which is what makes an external oracle
//! possible: `rusty_esp_audio-esp`'s oracle test runs the same filter in
//! ffmpeg and in scipy over the same samples and records the largest
//! difference in LSBs.

use rusty_esp_core::error::{Error, Result};
use rusty_esp_core::pcm::{PcmBlock, PcmFormat, as_i16, as_i16_mut};

use super::{MAX_CHANNELS, require_i16, require_room};
use crate::pipeline::Element;
use crate::{SOFT_FLOAT, get_i16, put_i16, round_sat16};

/// Which response to design.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BiquadKind {
    /// Second-order low-pass at `f0` with quality `q`.
    LowPass {
        /// Corner frequency in Hz.
        f0: f32,
        /// Quality factor (0.7071 is Butterworth).
        q: f32,
    },
    /// Second-order high-pass at `f0` with quality `q`.
    HighPass {
        /// Corner frequency in Hz.
        f0: f32,
        /// Quality factor (0.7071 is Butterworth).
        q: f32,
    },
    /// Peaking EQ: `gain_db` at `f0`, width set by `q`.
    Peak {
        /// Centre frequency in Hz.
        f0: f32,
        /// Quality factor.
        q: f32,
        /// Boost (positive) or cut (negative) in dB.
        gain_db: f32,
    },
    /// Notch at `f0` with quality `q`.
    Notch {
        /// Centre frequency in Hz.
        f0: f32,
        /// Quality factor.
        q: f32,
    },
}

/// Normalised coefficients (`a0 = 1`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Coefficients {
    /// Feed-forward.
    pub b0: f32,
    /// Feed-forward, one sample back.
    pub b1: f32,
    /// Feed-forward, two samples back.
    pub b2: f32,
    /// Feedback, one sample back.
    pub a1: f32,
    /// Feedback, two samples back.
    pub a2: f32,
}

impl Coefficients {
    /// Unity passthrough.
    pub const IDENTITY: Coefficients = Coefficients {
        b0: 1.0,
        b1: 0.0,
        b2: 0.0,
        a1: 0.0,
        a2: 0.0,
    };

    /// The corner, quality factor and sample rate `design` works from, or the
    /// error it returns for them. This is every way `design` can fail.
    fn in_band(kind: BiquadKind, rate: u32) -> Result<(f64, f64, f64)> {
        let fs = f64::from(rate);
        let (f0, q) = match kind {
            BiquadKind::LowPass { f0, q }
            | BiquadKind::HighPass { f0, q }
            | BiquadKind::Peak { f0, q, .. }
            | BiquadKind::Notch { f0, q } => (f64::from(f0), f64::from(q)),
        };
        if f0.is_nan() || q.is_nan() || f0 <= 0.0 || f0 >= fs / 2.0 || q <= 0.0 {
            return Err(Error::InvalidFormat);
        }
        Ok((f0, q, fs))
    }

    /// Design `kind` for sample rate `rate`. Computed in `f64` and rounded
    /// to `f32` once, so the design matches a double-precision reference
    /// as closely as `f32` allows. `f0` must lie in `(0, rate/2)`.
    pub fn design(kind: BiquadKind, rate: u32) -> Result<Self> {
        let (f0, q, fs) = Self::in_band(kind, rate)?;
        let w0 = core::f64::consts::TAU * f0 / fs;
        let cos_w0 = libm::cos(w0);
        let alpha = libm::sin(w0) / (2.0 * q);
        let (b0, b1, b2, a0, a1, a2) = match kind {
            BiquadKind::LowPass { .. } => (
                (1.0 - cos_w0) / 2.0,
                1.0 - cos_w0,
                (1.0 - cos_w0) / 2.0,
                1.0 + alpha,
                -2.0 * cos_w0,
                1.0 - alpha,
            ),
            BiquadKind::HighPass { .. } => (
                (1.0 + cos_w0) / 2.0,
                -(1.0 + cos_w0),
                (1.0 + cos_w0) / 2.0,
                1.0 + alpha,
                -2.0 * cos_w0,
                1.0 - alpha,
            ),
            BiquadKind::Peak { gain_db, .. } => {
                let a = libm::pow(10.0, f64::from(gain_db) / 40.0);
                (
                    1.0 + alpha * a,
                    -2.0 * cos_w0,
                    1.0 - alpha * a,
                    1.0 + alpha / a,
                    -2.0 * cos_w0,
                    1.0 - alpha / a,
                )
            }
            BiquadKind::Notch { .. } => (
                1.0,
                -2.0 * cos_w0,
                1.0,
                1.0 + alpha,
                -2.0 * cos_w0,
                1.0 - alpha,
            ),
        };
        Ok(Coefficients {
            b0: (b0 / a0) as f32,
            b1: (b1 / a0) as f32,
            b2: (b2 / a0) as f32,
            a1: (a1 / a0) as f32,
            a2: (a2 / a0) as f32,
        })
    }
}

/// The middle feed-forward tap of a section whose outer two are equal.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Mid {
    /// `b1 = 2 b0`: a low-pass.
    Plus,
    /// `b1 = -2 b0`: a high-pass.
    Minus,
    /// Anything else, multiplied out: a notch.
    Free,
}

impl Coefficients {
    /// Whether `b0 == b2`, and what `b1` is to them.
    ///
    /// Low-pass, high-pass and notch all have the shape, and then each sample
    /// is multiplied by the same number twice, two frames apart. For the
    /// first two `b1` is that number doubled, and doubling commutes with
    /// rounding as long as nothing is subnormal or overflows, which the
    /// range below rules out for a 16-bit input.
    fn mirrored(&self) -> Option<Mid> {
        let b0 = self.b0;
        if b0.to_bits() != self.b2.to_bits() {
            return None;
        }
        let tame = (1e-30..1e30).contains(&b0.abs());
        Some(if tame && self.b1 == 2.0 * b0 {
            Mid::Plus
        } else if tame && self.b1 == -2.0 * b0 {
            Mid::Minus
        } else {
            Mid::Free
        })
    }
}

impl Coefficients {
    /// Two samples of one channel; `s` is `[x1, x2, y1, y2]`.
    ///
    /// The second sample's history is the first one's written out: its `x1`
    /// is `a`, its `x2` the old `x1`, and likewise for `y`. The arithmetic
    /// per sample is the same. One sample a trip shifts four values along the
    /// history every time; here each is read where it already is.
    #[inline(always)]
    fn pair(&self, s: &mut [f32; 4], a: i16, b: i16) -> (i16, i16) {
        let [x1, x2, y1, y2] = *s;
        let a = f32::from(a);
        let ya = self.b0 * a + self.b1 * x1 + self.b2 * x2 - self.a1 * y1 - self.a2 * y2;
        let b = f32::from(b);
        let yb = self.b0 * b + self.b1 * a + self.b2 * x1 - self.a1 * ya - self.a2 * y1;
        *s = [b, a, yb, ya];
        (round_sat16(ya), round_sat16(yb))
    }
}

/// `2 v` for a `v` that is zero or normal: one more in the exponent.
#[inline(always)]
fn twice(v: f32) -> f32 {
    let b = v.to_bits();
    f32::from_bits(if b << 1 == 0 { b } else { b + (1 << 23) })
}

/// A biquad section over up to [`MAX_CHANNELS`] channels of i16.
///
/// Direct form I in `f32`: `y = b0·x + b1·x1 + b2·x2 − a1·y1 − a2·y2`; output
/// rounded ties-away and saturated. The design is redone when the input rate
/// changes.
#[derive(Debug, Clone)]
pub struct Biquad {
    kind: BiquadKind,
    rate: u32,
    coef: Coefficients,
    x1: [f32; MAX_CHANNELS],
    x2: [f32; MAX_CHANNELS],
    y1: [f32; MAX_CHANNELS],
    y2: [f32; MAX_CHANNELS],
}

impl Biquad {
    /// A section of `kind`; designed on the first block.
    #[must_use]
    pub fn new(kind: BiquadKind) -> Self {
        Biquad {
            kind,
            rate: 0,
            coef: Coefficients::IDENTITY,
            x1: [0.0; MAX_CHANNELS],
            x2: [0.0; MAX_CHANNELS],
            y1: [0.0; MAX_CHANNELS],
            y2: [0.0; MAX_CHANNELS],
        }
    }

    /// The coefficients in use (identity until the first block).
    #[must_use]
    pub fn coefficients(&self) -> Coefficients {
        self.coef
    }

    /// Filter one sample of channel `c`.
    #[inline]
    fn tick(&mut self, c: usize, x: f32) -> f32 {
        let k = &self.coef;
        let y = k.b0 * x + k.b1 * self.x1[c] + k.b2 * self.x2[c]
            - k.a1 * self.y1[c]
            - k.a2 * self.y2[c];
        self.x2[c] = self.x1[c];
        self.x1[c] = x;
        self.y2[c] = self.y1[c];
        self.y1[c] = y;
        y
    }

    /// One channel of a section with `b0 == b2`: `b0·x` is formed once per
    /// sample and used three times, as itself, doubled one frame later and
    /// as `b2·x2` two frames later.
    ///
    /// Taken where a multiplication is a library call. An FPU multiplies in
    /// one instruction and is better off without the extra state.
    fn mirrored_channel(&mut self, c: usize, ch: usize, mid: Mid, src: &[i16], dst: &mut [i16]) {
        let k = self.coef;
        let (mut x1, x2) = (self.x1[c], self.x2[c]);
        let (mut y1, mut y2) = (self.y1[c], self.y2[c]);
        let (mut p1, mut p2) = (k.b0 * x1, k.b0 * x2);
        let frames = src[c..]
            .iter()
            .step_by(ch)
            .zip(dst[c..].iter_mut().step_by(ch));
        macro_rules! each {
            (|$x1:ident, $p1:ident| $mid:expr) => {
                for (i, o) in frames {
                    let x = f32::from(*i);
                    let p = k.b0 * x;
                    let ($x1, $p1) = (x1, p1);
                    let y = p + $mid + p2 - k.a1 * y1 - k.a2 * y2;
                    x1 = x;
                    p2 = p1;
                    p1 = p;
                    y2 = y1;
                    y1 = y;
                    *o = round_sat16(y);
                }
            };
        }
        match mid {
            Mid::Plus => each!(|_x, p| twice(p)),
            Mid::Minus => each!(|_x, p| -twice(p)),
            Mid::Free => each!(|x, _p| k.b1 * x),
        }
        // The state between blocks stays samples, not products: a new rate
        // brings new coefficients for the same history.
        self.x2[c] = match src.len() / ch {
            0 => x2,
            1 => self.x1[c],
            n => f32::from(src[(n - 2) * ch + c]),
        };
        self.x1[c] = x1;
        self.y1[c] = y1;
        self.y2[c] = y2;
    }

    fn state(&self, c: usize) -> [f32; 4] {
        [self.x1[c], self.x2[c], self.y1[c], self.y2[c]]
    }

    fn set_state(&mut self, c: usize, s: [f32; 4]) {
        [self.x1[c], self.x2[c], self.y1[c], self.y2[c]] = s;
    }

    fn retune(&mut self, rate: u32) -> Result<()> {
        if self.rate != rate {
            self.coef = Coefficients::design(self.kind, rate)?;
            self.rate = rate;
        }
        Ok(())
    }
}

impl Element for Biquad {
    fn output_format(&self, input: PcmFormat) -> Result<PcmFormat> {
        require_i16(input)?;
        // `Pipeline::process` asks this once per block. The answer needs the
        // band check, not the design: running `design` here cost an f64 sine,
        // cosine and five divisions per block, all thrown away. And once the
        // section is tuned to this rate the check has already passed.
        if input.sample_rate_hz != self.rate || self.rate == 0 {
            Coefficients::in_band(self.kind, input.sample_rate_hz)?;
        }
        Ok(input)
    }

    fn process(&mut self, input: PcmBlock<'_>, out: &mut [u8]) -> Result<usize> {
        require_i16(input.format)?;
        require_room(out, input.data.len())?;
        self.retune(input.format.sample_rate_hz)?;
        let ch = input.format.channels as usize;
        let k = self.coef;
        // `tick` carries FOUR state words per channel through `self`, so the
        // generic form is eight memory round trips a sample plus five
        // coefficient loads. Resolving `ch` once holds all of it in registers.
        // FAST ARM: native halfword loads; the recurrence is untouched and
        // the byte arms below stay the oracle.
        let n = input.data.len();
        if let (Some(src), Some(dst)) = (as_i16(input.data), as_i16_mut(&mut out[..n])) {
            if let Some(mid) = k.mirrored().filter(|_| SOFT_FLOAT) {
                // Only the feed-forward half changes, and only in how the
                // three products are come by; the additions are the same
                // ones in the same order.
                for c in 0..ch.min(MAX_CHANNELS) {
                    self.mirrored_channel(c, ch, mid, src, dst);
                }
                return Ok(n);
            }
            if ch == 1 {
                let mut s = self.state(0);
                let whole = src.len() / 2 * 2;
                let (src, src_rest) = src.split_at(whole);
                let (dst, dst_rest) = dst.split_at_mut(whole);
                for (i, o) in src.chunks_exact(2).zip(dst.chunks_exact_mut(2)) {
                    (o[0], o[1]) = k.pair(&mut s, i[0], i[1]);
                }
                self.set_state(0, s);
                if let ([x], [o]) = (src_rest, dst_rest) {
                    *o = round_sat16(self.tick(0, f32::from(*x)));
                }
                return Ok(n);
            }
            if ch == 2 {
                let (mut left, mut right) = (self.state(0), self.state(1));
                let whole = src.len() / 4 * 4;
                let (src, src_rest) = src.split_at(whole);
                let (dst, dst_rest) = dst.split_at_mut(whole);
                for (i, o) in src.chunks_exact(4).zip(dst.chunks_exact_mut(4)) {
                    (o[0], o[2]) = k.pair(&mut left, i[0], i[2]);
                    (o[1], o[3]) = k.pair(&mut right, i[1], i[3]);
                }
                self.set_state(0, left);
                self.set_state(1, right);
                if let ([a, b], [oa, ob]) = (src_rest, dst_rest) {
                    *oa = round_sat16(self.tick(0, f32::from(*a)));
                    *ob = round_sat16(self.tick(1, f32::from(*b)));
                }
                return Ok(n);
            }
        }

        if ch == 1 {
            let (mut x1, mut x2) = (self.x1[0], self.x2[0]);
            let (mut y1, mut y2) = (self.y1[0], self.y2[0]);
            // Two samples a trip. The second sample's state is the first's
            // written out by hand -- x1 becomes `a`, x2 becomes the old x1,
            // and likewise for y -- so the arithmetic per sample is unchanged
            // and only the counter and the pointer bumps are amortised. Same
            // shape that paid on `DcBlock`.
            let n = input.data.len();
            let mut ci = input.data.chunks_exact(4);
            let mut co = out[..n].chunks_exact_mut(4);
            for (fi, fo) in ci.by_ref().zip(co.by_ref()) {
                let a = f32::from(get_i16(fi));
                let ya = k.b0 * a + k.b1 * x1 + k.b2 * x2 - k.a1 * y1 - k.a2 * y2;
                put_i16(fo, round_sat16(ya));
                let b = f32::from(get_i16(&fi[2..]));
                let yb = k.b0 * b + k.b1 * a + k.b2 * x1 - k.a1 * ya - k.a2 * y1;
                put_i16(&mut fo[2..], round_sat16(yb));
                x2 = a;
                x1 = b;
                y2 = ya;
                y1 = yb;
            }
            for (fi, fo) in ci
                .remainder()
                .chunks_exact(2)
                .zip(co.into_remainder().chunks_exact_mut(2))
            {
                let x = f32::from(get_i16(fi));
                let y = k.b0 * x + k.b1 * x1 + k.b2 * x2 - k.a1 * y1 - k.a2 * y2;
                x2 = x1;
                x1 = x;
                y2 = y1;
                y1 = y;
                put_i16(fo, round_sat16(y));
            }
            self.x1[0] = x1;
            self.x2[0] = x2;
            self.y1[0] = y1;
            self.y2[0] = y2;
            return Ok(input.data.len());
        }
        if ch == 2 {
            let (mut lx1, mut lx2) = (self.x1[0], self.x2[0]);
            let (mut ly1, mut ly2) = (self.y1[0], self.y2[0]);
            let (mut rx1, mut rx2) = (self.x1[1], self.x2[1]);
            let (mut ry1, mut ry2) = (self.y1[1], self.y2[1]);
            for (fi, fo) in input.data.chunks_exact(4).zip(out.chunks_exact_mut(4)) {
                let x = f32::from(get_i16(fi));
                let y = k.b0 * x + k.b1 * lx1 + k.b2 * lx2 - k.a1 * ly1 - k.a2 * ly2;
                lx2 = lx1;
                lx1 = x;
                ly2 = ly1;
                ly1 = y;
                put_i16(fo, round_sat16(y));
                let x = f32::from(get_i16(&fi[2..]));
                let y = k.b0 * x + k.b1 * rx1 + k.b2 * rx2 - k.a1 * ry1 - k.a2 * ry2;
                rx2 = rx1;
                rx1 = x;
                ry2 = ry1;
                ry1 = y;
                put_i16(&mut fo[2..], round_sat16(y));
            }
            self.x1[0] = lx1;
            self.x2[0] = lx2;
            self.y1[0] = ly1;
            self.y2[0] = ly2;
            self.x1[1] = rx1;
            self.x2[1] = rx2;
            self.y1[1] = ry1;
            self.y2[1] = ry2;
            return Ok(input.data.len());
        }
        // Unreachable today (MAX_CHANNELS is 2); kept as the oracle.
        for (fi, fo) in input
            .data
            .chunks_exact(ch * 2)
            .zip(out.chunks_exact_mut(ch * 2))
        {
            for c in 0..ch {
                let y = self.tick(c, f32::from(get_i16(&fi[c * 2..])));
                put_i16(&mut fo[c * 2..], round_sat16(y));
            }
        }
        Ok(input.data.len())
    }

    fn reset(&mut self) {
        self.x1 = [0.0; MAX_CHANNELS];
        self.x2 = [0.0; MAX_CHANNELS];
        self.y1 = [0.0; MAX_CHANNELS];
        self.y2 = [0.0; MAX_CHANNELS];
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rms_dbfs_i16;
    use crate::source::{AudioSource, SineSource};

    fn steady_level(kind: BiquadKind, tone_hz: f32) -> f32 {
        let f = PcmFormat::PCM16_16K_MONO;
        let mut bq = Biquad::new(kind);
        let mut src = SineSource::new(f, tone_hz, 10_000).unwrap();
        let mut buf = [0u8; 640];
        let mut out = [0u8; 640];
        let mut level = 0.0;
        for _ in 0..50 {
            let blk = src.read(&mut buf).unwrap();
            bq.process(blk, &mut out).unwrap();
            level = rms_dbfs_i16(&out);
        }
        level - rms_dbfs_i16(&buf)
    }

    #[test]
    fn butterworth_corner_is_minus_three_db() {
        let lp = BiquadKind::LowPass {
            f0: 1000.0,
            q: core::f32::consts::FRAC_1_SQRT_2,
        };
        let at_corner = steady_level(lp, 1000.0);
        assert!((at_corner + 3.01).abs() < 0.15, "{at_corner}");
        let far_below = steady_level(lp, 100.0);
        assert!(far_below.abs() < 0.05, "{far_below}");
        let far_above = steady_level(lp, 4000.0);
        assert!(far_above < -23.0, "{far_above}"); // 2 octaves up: -24 dB
        let hp = BiquadKind::HighPass {
            f0: 300.0,
            q: core::f32::consts::FRAC_1_SQRT_2,
        };
        assert!(steady_level(hp, 75.0) < -23.0);
        assert!(steady_level(hp, 3000.0).abs() < 0.05);
    }

    #[test]
    fn peak_and_notch_do_what_they_say() {
        let peak = BiquadKind::Peak {
            f0: 1000.0,
            q: 1.0,
            gain_db: 6.0,
        };
        let g = steady_level(peak, 1000.0);
        assert!((g - 6.0).abs() < 0.1, "{g}");
        let notch = BiquadKind::Notch { f0: 1000.0, q: 2.0 };
        assert!(steady_level(notch, 1000.0) < -40.0);
        assert!(steady_level(notch, 250.0).abs() < 0.2);
    }

    /// `output_format` no longer runs `design`; it must still say what
    /// `design` says, before the first block, after a tuned one and after a
    /// block at a rate the section cannot take.
    #[test]
    fn output_format_agrees_with_design() {
        let odd = [f32::NAN, f32::INFINITY, -1.0, -0.0, 0.0, 1e-40];
        let f0s = [20.0, 80.0, 3_999.9, 4_000.0, 8_000.0, 23_999.0, 24_000.0];
        let rates = [0u32, 1, 8_000, 16_000, 48_000, u32::MAX];
        for f0 in f0s.into_iter().chain(odd) {
            for q in [0.5f32, 0.7, 8.0].into_iter().chain(odd) {
                for kind in [
                    BiquadKind::LowPass { f0, q },
                    BiquadKind::HighPass { f0, q },
                    BiquadKind::Notch { f0, q },
                    BiquadKind::Peak {
                        f0,
                        q,
                        gain_db: 3.0,
                    },
                ] {
                    let mut bq = Biquad::new(kind);
                    for tuned in rates {
                        for rate in rates {
                            let mut f = PcmFormat::PCM16_16K_MONO;
                            f.sample_rate_hz = rate;
                            assert_eq!(
                                bq.output_format(f).err(),
                                Coefficients::design(kind, rate).err(),
                                "{kind:?} at {rate}, tuned to {}",
                                bq.rate
                            );
                        }
                        let _ = bq.retune(tuned);
                    }
                }
            }
        }
    }

    /// The five-product recurrence as the oracle, over every kind, corners
    /// from far below the band to its top, both arms, odd block sizes and a
    /// change of rate halfway.
    #[test]
    fn mirrored_sections_match_the_plain_recurrence() {
        let mut lcg = 99u32;
        let mut noise = |i: usize| {
            lcg = lcg.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            match (i / 500) % 5 {
                0 => (lcg >> 16) as i16,
                1 => 0,
                2 if i % 3 == 0 => i16::MIN,
                2 => i16::MAX,
                3 => ((lcg >> 16) as i16) >> 12,
                _ => -1,
            }
        };
        let pcm: Vec<i16> = (0..5_000).map(&mut noise).collect();
        for f0 in [1e-20f32, 1e-3, 1.0, 80.0, 1_000.0, 3_999.0] {
            for q in [1e-6f32, core::f32::consts::FRAC_1_SQRT_2, 30.0] {
                for kind in [
                    BiquadKind::LowPass { f0, q },
                    BiquadKind::HighPass { f0, q },
                    BiquadKind::Notch { f0, q },
                    BiquadKind::Peak {
                        f0,
                        q,
                        gain_db: 6.0,
                    },
                ] {
                    for ch in [1usize, 2] {
                        let mut bq = Biquad::new(kind);
                        let mut plain = Biquad::new(kind);
                        let mut fast = Biquad::new(kind);
                        for (b, part) in pcm.chunks(ch * 77).enumerate() {
                            let rate = if b < 20 { 16_000 } else { 8_000 };
                            let f =
                                PcmFormat::new(rate, ch as u8, PcmFormat::PCM16_16K_MONO.sample)
                                    .unwrap();
                            let part = if b % 5 == 0 { &part[..ch] } else { part };
                            let bytes: Vec<u8> =
                                part.iter().flat_map(|s| s.to_le_bytes()).collect();
                            let mut out = vec![0u8; bytes.len()];
                            bq.process(
                                PcmBlock::new(f, rusty_esp_core::time::Micros::ZERO, &bytes)
                                    .unwrap(),
                                &mut out,
                            )
                            .unwrap();
                            plain.retune(rate).unwrap();
                            // The walk itself, which `process` takes on no host.
                            fast.retune(rate).unwrap();
                            let mut quick = vec![0i16; part.len()];
                            let mid = fast.coef.mirrored();
                            for c in 0..ch {
                                if let Some(mid) = mid {
                                    fast.mirrored_channel(c, ch, mid, part, &mut quick);
                                }
                            }
                            for (i, s) in part.iter().enumerate() {
                                let y = plain.tick(i % ch, f32::from(*s));
                                assert_eq!(get_i16(&out[i * 2..]), round_sat16(y), "{kind:?}");
                                if mid.is_some() {
                                    assert_eq!(quick[i], round_sat16(y), "{kind:?}");
                                }
                            }
                            for c in 0..ch {
                                let bits = |b: &Biquad| {
                                    [b.x1[c], b.x2[c], b.y1[c], b.y2[c]].map(f32::to_bits)
                                };
                                assert_eq!(bits(&bq), bits(&plain), "{kind:?} ch {ch} block {b}");
                                if mid.is_some() {
                                    assert_eq!(bits(&fast), bits(&plain), "{kind:?} ch {ch} {b}");
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    /// The claim the fast form rests on, for the kinds that make it.
    #[test]
    fn pass_filters_are_mirrored() {
        for f0 in [20.0f32, 80.0, 1_000.0, 7_000.0] {
            let of = |k| Coefficients::design(k, 16_000).unwrap().mirrored();
            assert_eq!(of(BiquadKind::LowPass { f0, q: 0.7 }), Some(Mid::Plus));
            assert_eq!(of(BiquadKind::HighPass { f0, q: 0.7 }), Some(Mid::Minus));
            assert_eq!(of(BiquadKind::Notch { f0, q: 0.7 }), Some(Mid::Free));
        }
    }

    #[test]
    fn design_rejects_out_of_band() {
        assert_eq!(
            Coefficients::design(BiquadKind::LowPass { f0: 9000.0, q: 1.0 }, 16_000).err(),
            Some(Error::InvalidFormat)
        );
        assert_eq!(
            Coefficients::design(BiquadKind::LowPass { f0: 100.0, q: 0.0 }, 16_000).err(),
            Some(Error::InvalidFormat)
        );
        let bq = Biquad::new(BiquadKind::LowPass { f0: 9000.0, q: 1.0 });
        assert_eq!(
            bq.output_format(PcmFormat::PCM16_16K_MONO).err(),
            Some(Error::InvalidFormat)
        );
    }
}
