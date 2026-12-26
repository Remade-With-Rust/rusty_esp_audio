//! `DcBlock`: a one-pole high-pass that removes the offset a PDM or I2S
//! front end leaves on the signal.

use rusty_esp_core::error::Result;
use rusty_esp_core::pcm::{PcmBlock, PcmFormat, as_i16, as_i16_mut};

use super::{MAX_CHANNELS, require_i16, require_room};
use crate::pipeline::Element;
use crate::{SOFT_FLOAT, get_i16, put_i16, round_sat16};

/// `y[n] = x[n] - x[n-1] + r·y[n-1]`, per channel, in `f32`.
///
/// `r = 1 - 2π·fc/fs`; the default corner is 20 Hz. The response at fc is
/// −3 dB; above ~5·fc the gain is within 1 % of unity. State is two floats
/// per channel. Output is rounded (ties away from zero) and saturated.
#[derive(Debug, Clone)]
pub struct DcBlock {
    corner_hz: f32,
    r: f32,
    rate: u32,
    x1: [f32; MAX_CHANNELS],
    y1: [f32; MAX_CHANNELS],
}

impl DcBlock {
    /// A blocker with a 20 Hz corner; the pole is set from the first block's rate.
    #[must_use]
    pub fn new() -> Self {
        Self::with_corner(20.0)
    }

    /// A blocker with the given corner frequency.
    #[must_use]
    pub fn with_corner(corner_hz: f32) -> Self {
        DcBlock {
            corner_hz,
            r: 0.0,
            rate: 0,
            x1: [0.0; MAX_CHANNELS],
            y1: [0.0; MAX_CHANNELS],
        }
    }

    /// The pole radius `r` for `rate`.
    #[must_use]
    pub fn pole(corner_hz: f32, rate: u32) -> f32 {
        1.0 - core::f32::consts::TAU * corner_hz / rate as f32
    }

    /// The recurrence for a core with no FPU, over aligned samples.
    ///
    /// `x[n] - x[n-1]` is taken between integers and converted once: both are
    /// 16-bit samples, so the difference fits 17 bits and is exact in `f32`
    /// either way. That trades a float subtraction, a library call here, for
    /// an integer one.
    fn integer_walk(&mut self, ch: usize, src: &[i16], dst: &mut [i16]) {
        let r = self.r;
        for c in 0..ch.min(MAX_CHANNELS) {
            // `x1` is zero or the last sample: an `i16` in an `f32`.
            let (mut x1, mut y1) = (self.x1[c] as i32, self.y1[c]);
            for (i, o) in src[c..]
                .iter()
                .step_by(ch)
                .zip(dst[c..].iter_mut().step_by(ch))
            {
                let x = i32::from(*i);
                let y = (x - x1) as f32 + r * y1;
                x1 = x;
                y1 = y;
                *o = round_sat16(y);
            }
            self.x1[c] = x1 as f32;
            self.y1[c] = y1;
        }
    }

    fn retune(&mut self, rate: u32) {
        if self.rate != rate {
            self.rate = rate;
            self.r = Self::pole(self.corner_hz, rate);
        }
    }
}

/// One sample of the recurrence; `s` is `(x[n-1], y[n-1])`.
#[inline(always)]
fn one(r: f32, s: &mut (f32, f32), x: i16) -> i16 {
    let x = f32::from(x);
    let y = x - s.0 + r * s.1;
    *s = (x, y);
    round_sat16(y)
}

/// Two samples of one channel. The first one's `x` and `y` ARE the second
/// one's state, so they are read where they are; one sample a trip copies
/// both into the state's registers for the next trip to find.
#[inline(always)]
fn pair(r: f32, s: &mut (f32, f32), a: i16, b: i16) -> (i16, i16) {
    let a = f32::from(a);
    let ya = a - s.0 + r * s.1;
    let b = f32::from(b);
    let yb = b - a + r * ya;
    *s = (b, yb);
    (round_sat16(ya), round_sat16(yb))
}

impl Default for DcBlock {
    fn default() -> Self {
        Self::new()
    }
}

impl Element for DcBlock {
    fn output_format(&self, input: PcmFormat) -> Result<PcmFormat> {
        require_i16(input)?;
        Ok(input)
    }

    fn process(&mut self, input: PcmBlock<'_>, out: &mut [u8]) -> Result<usize> {
        require_i16(input.format)?;
        require_room(out, input.data.len())?;
        self.retune(input.format.sample_rate_hz);
        let ch = input.format.channels as usize;
        let r = self.r;
        // `ch` is fixed for the whole call, so resolving it once lets the state
        // live in REGISTERS for the block. The generic form re-reads `x1[c]`
        // and `y1[c]` out of the struct and writes them back every frame --
        // four memory round trips a sample to carry two floats.
        // FAST ARM: native halfword loads. The recurrence is untouched --
        // only how each sample is fetched and stored changes -- so the byte
        // arms below stay the oracle, bit for bit.
        let n = input.data.len();
        if let (Some(src), Some(dst)) = (as_i16(input.data), as_i16_mut(&mut out[..n])) {
            if SOFT_FLOAT {
                self.integer_walk(ch, src, dst);
                return Ok(n);
            }
            if ch == 1 {
                let mut s = (self.x1[0], self.y1[0]);
                let whole = src.len() / 2 * 2;
                let (src, src_rest) = src.split_at(whole);
                let (dst, dst_rest) = dst.split_at_mut(whole);
                for (i, o) in src.chunks_exact(2).zip(dst.chunks_exact_mut(2)) {
                    (o[0], o[1]) = pair(r, &mut s, i[0], i[1]);
                }
                if let ([x], [o]) = (src_rest, dst_rest) {
                    *o = one(r, &mut s, *x);
                }
                (self.x1[0], self.y1[0]) = s;
                return Ok(n);
            }
            if ch == 2 {
                let mut left = (self.x1[0], self.y1[0]);
                let mut right = (self.x1[1], self.y1[1]);
                let whole = src.len() / 4 * 4;
                let (src, src_rest) = src.split_at(whole);
                let (dst, dst_rest) = dst.split_at_mut(whole);
                for (i, o) in src.chunks_exact(4).zip(dst.chunks_exact_mut(4)) {
                    (o[0], o[2]) = pair(r, &mut left, i[0], i[2]);
                    (o[1], o[3]) = pair(r, &mut right, i[1], i[3]);
                }
                if let ([a, b], [oa, ob]) = (src_rest, dst_rest) {
                    *oa = one(r, &mut left, *a);
                    *ob = one(r, &mut right, *b);
                }
                (self.x1[0], self.y1[0]) = left;
                (self.x1[1], self.y1[1]) = right;
                return Ok(n);
            }
        }

        if ch == 1 {
            let (mut x1, mut y1) = (self.x1[0], self.y1[0]);
            // Two samples a trip. The recurrence is serial and stays serial --
            // nothing here breaks the dependency -- so this only amortises the
            // counter and the two pointer bumps over twice the work.
            let n = input.data.len();
            let mut ci = input.data.chunks_exact(4);
            let mut co = out[..n].chunks_exact_mut(4);
            for (fi, fo) in ci.by_ref().zip(co.by_ref()) {
                let a = f32::from(get_i16(fi));
                let ya = a - x1 + r * y1;
                put_i16(fo, round_sat16(ya));
                let b = f32::from(get_i16(&fi[2..]));
                let yb = b - a + r * ya;
                put_i16(&mut fo[2..], round_sat16(yb));
                x1 = b;
                y1 = yb;
            }
            for (fi, fo) in ci
                .remainder()
                .chunks_exact(2)
                .zip(co.into_remainder().chunks_exact_mut(2))
            {
                let x = f32::from(get_i16(fi));
                let y = x - x1 + r * y1;
                x1 = x;
                y1 = y;
                put_i16(fo, round_sat16(y));
            }
            self.x1[0] = x1;
            self.y1[0] = y1;
            return Ok(input.data.len());
        }
        if ch == 2 {
            let (mut xl, mut yl) = (self.x1[0], self.y1[0]);
            let (mut xr, mut yr) = (self.x1[1], self.y1[1]);
            for (fi, fo) in input.data.chunks_exact(4).zip(out.chunks_exact_mut(4)) {
                let l = f32::from(get_i16(fi));
                let ly = l - xl + r * yl;
                xl = l;
                yl = ly;
                put_i16(fo, round_sat16(ly));
                let rr = f32::from(get_i16(&fi[2..]));
                let ry = rr - xr + r * yr;
                xr = rr;
                yr = ry;
                put_i16(&mut fo[2..], round_sat16(ry));
            }
            self.x1[0] = xl;
            self.y1[0] = yl;
            self.x1[1] = xr;
            self.y1[1] = yr;
            return Ok(input.data.len());
        }
        // MAX_CHANNELS is 2 and `require_i16` rejects more, so nothing reaches
        // here today; it stays as the oracle the two arms above must match.
        for (fi, fo) in input
            .data
            .chunks_exact(ch * 2)
            .zip(out.chunks_exact_mut(ch * 2))
        {
            for c in 0..ch {
                let x = f32::from(get_i16(&fi[c * 2..]));
                let y = x - self.x1[c] + r * self.y1[c];
                self.x1[c] = x;
                self.y1[c] = y;
                put_i16(&mut fo[c * 2..], round_sat16(y));
            }
        }
        Ok(input.data.len())
    }

    fn reset(&mut self) {
        self.x1 = [0.0; MAX_CHANNELS];
        self.y1 = [0.0; MAX_CHANNELS];
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rms_dbfs_i16;
    use crate::source::{AudioSource, SineSource};
    use rusty_esp_core::time::Micros;

    #[test]
    fn removes_dc_within_a_quarter_second() {
        let f = PcmFormat::PCM16_16K_MONO;
        let mut dc = DcBlock::new();
        let mut input = [0u8; 320];
        for s in input.chunks_exact_mut(2) {
            put_i16(s, 8000);
        }
        let mut out = [0u8; 320];
        let mut last = 0i16;
        for _ in 0..25 {
            // 25 × 10 ms
            let blk = PcmBlock::new(f, Micros::ZERO, &input).unwrap();
            dc.process(blk, &mut out).unwrap();
            last = get_i16(&out[318..]);
        }
        assert!(last.abs() < 400, "residual {last}");
    }

    /// The all-float recurrence this element used to run, as the oracle, over
    /// full-scale steps, a held level and noise, in both arms.
    #[test]
    fn integer_difference_is_the_float_one() {
        for ch in [1usize, 2] {
            let f = PcmFormat::new(16_000, ch as u8, PcmFormat::PCM16_16K_MONO.sample).unwrap();
            let r = DcBlock::pole(20.0, 16_000);
            let mut lcg = 7u32;
            let mut bytes = vec![0u8; 4_801 * ch * 2 + 1];
            for (i, b) in bytes[1..].chunks_exact_mut(2).enumerate() {
                lcg = lcg.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                put_i16(
                    b,
                    match (i / 600) % 4 {
                        0 => (lcg >> 16) as i16,
                        1 if i % 2 == 0 => i16::MAX,
                        1 => i16::MIN,
                        2 => 8_000,
                        _ => ((lcg >> 16) as i16) >> 9,
                    },
                );
            }
            let (mut x1, mut y1) = ([0.0f32; 2], [0.0f32; 2]);
            let want: Vec<u8> = bytes[1..]
                .chunks_exact(2)
                .enumerate()
                .flat_map(|(i, b)| {
                    let c = i % ch;
                    let x = f32::from(get_i16(b));
                    let y = x - x1[c] + r * y1[c];
                    (x1[c], y1[c]) = (x, y);
                    round_sat16(y).to_le_bytes()
                })
                .collect();
            let aligned = bytes[1..].to_vec();
            let mut out = vec![0u8; want.len() + 1];
            for (src, at) in [(&aligned[..], 0), (&bytes[1..], 1)] {
                let mut dc = DcBlock::new();
                for (s, o) in src
                    .chunks(640 * ch + 2 * ch)
                    .zip(out[at..].chunks_mut(640 * ch + 2 * ch))
                {
                    let n = dc
                        .process(PcmBlock::new(f, Micros::ZERO, s).unwrap(), o)
                        .unwrap();
                    assert_eq!(n, s.len());
                }
                assert_eq!(&out[at..at + want.len()], &want[..], "ch={ch} at={at}");
                for c in 0..ch {
                    assert_eq!(dc.y1[c].to_bits(), y1[c].to_bits());
                }
            }
            // The integer walk itself, which `process` takes on no host.
            let src: Vec<i16> = aligned.chunks_exact(2).map(get_i16).collect();
            let mut dst = vec![0i16; src.len()];
            let mut dc = DcBlock::new();
            dc.retune(16_000);
            for (s, o) in src.chunks(322 * ch).zip(dst.chunks_mut(322 * ch)) {
                dc.integer_walk(ch, s, o);
            }
            let got: Vec<u8> = dst.iter().flat_map(|s| s.to_le_bytes()).collect();
            assert_eq!(got, want, "ch={ch}");
            for c in 0..ch {
                assert_eq!(dc.x1[c].to_bits(), x1[c].to_bits());
                assert_eq!(dc.y1[c].to_bits(), y1[c].to_bits());
            }
        }
    }

    #[test]
    fn passes_a_1khz_tone_within_one_percent() {
        let f = PcmFormat::PCM16_16K_MONO;
        let mut dc = DcBlock::new();
        let mut src = SineSource::new(f, 1000.0, 10_000).unwrap();
        let mut buf = [0u8; 640];
        let mut out = [0u8; 640];
        let mut level_in = 0.0;
        let mut level_out = 0.0;
        for _ in 0..20 {
            let blk = src.read(&mut buf).unwrap();
            dc.process(blk, &mut out).unwrap();
            level_in = rms_dbfs_i16(&buf);
            level_out = rms_dbfs_i16(&out);
        }
        assert!(
            (level_in - level_out).abs() < 0.09,
            "{level_in} vs {level_out}"
        );
    }
}
