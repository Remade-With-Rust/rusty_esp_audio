//! `Agc`: block-wise automatic gain control, the lite stand-in for ESP-SR's.

use rusty_esp_core::error::Result;
use rusty_esp_core::pcm::{PcmBlock, PcmFormat, as_i16, as_i16_mut};

use super::{require_i16, require_room};
use crate::pipeline::Element;
use crate::{SOFT_FLOAT, get_i16, put_i16, rms_dbfs_i16, round_sat16};

/// How the AGC behaves.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AgcConfig {
    /// Level the output settles to, in dBFS (RMS).
    pub target_dbfs: f32,
    /// The gain never exceeds this many dB.
    pub max_gain_db: f32,
    /// The gain never goes below this many dB (negative = allowed to attenuate).
    pub min_gain_db: f32,
    /// How fast the gain comes DOWN when the input is too loud, in dB per second.
    pub attack_db_per_s: f32,
    /// How fast the gain goes UP when the input is too quiet, in dB per second.
    pub release_db_per_s: f32,
    /// Below this input level the gain is frozen, so silence and room noise
    /// are not pumped up to the target.
    pub noise_floor_dbfs: f32,
}

impl AgcConfig {
    /// Voice defaults: −20 dBFS target, +30/−24 dB gain range, 60 dB/s
    /// attack, 6 dB/s release, −55 dBFS floor.
    pub const VOICE: AgcConfig = AgcConfig {
        target_dbfs: -20.0,
        max_gain_db: 30.0,
        min_gain_db: -24.0,
        attack_db_per_s: 60.0,
        release_db_per_s: 6.0,
        noise_floor_dbfs: -55.0,
    };
}

impl Default for AgcConfig {
    fn default() -> Self {
        Self::VOICE
    }
}

/// One sample times the block's linear gain.
#[inline(always)]
fn scaled(lin: f32, x: i16) -> i16 {
    round_sat16(f32::from(x) * lin)
}

/// [`scaled`] for a core with no FPU, with the factor taken apart once.
///
/// The float form converts, multiplies, adds the rounding bias, tests the
/// result three times and converts back, for every sample, when the only
/// thing that varies is a 16-bit integer. `lin` is `mant * 2^-s` with a 24-bit
/// `mant`, so the exact product is one widening integer multiply, and with
/// the operands shifted so the binary point falls between the two halves of
/// it, rounding half away from zero is a carry out of the low half.
///
/// The float form rounds TWICE: the product to 24 significant bits (ties to
/// even), then to an integer. The two agree with one rounding unless the
/// first lands a fraction just under one half exactly on it. Any product
/// that keeps 16 integer bits or fewer moves by at most `2^-9` in that first
/// step, so a fraction within `2^-9` under the half goes to the float form,
/// which stays the definition. That is about one sample in 512.
#[derive(Debug, Clone, Copy)]
struct Factor {
    lin: f32,
    mant: u32,
    shl: u32,
}

impl Factor {
    /// `None` when `lin` is outside `[2^-9, 2^16)`, negative or not a number;
    /// the caller keeps the float loop for those.
    fn new(lin: f32) -> Option<Self> {
        let bits = lin.to_bits();
        // Biased exponent 118 is 2^-9, and 142 is 2^15.
        let e = bits >> 23;
        if !(118..=142).contains(&e) {
            return None;
        }
        let mant = (bits & 0x7F_FFFF) | 0x80_0000;
        // The product must move right by `150 - e` in all. A fixed 32 of it
        // is taking the high word; the rest goes back in as left shifts.
        Some(if e >= 126 {
            Factor {
                lin,
                mant: mant << 8,
                shl: e - 126,
            }
        } else {
            Factor {
                lin,
                mant: mant << (e - 118),
                shl: 0,
            }
        })
    }

    #[inline(always)]
    fn apply(self, x: i16) -> i16 {
        let v = i32::from(x);
        let sign = v >> 31;
        let a = ((v ^ sign) - sign) as u32;
        let p = u64::from(a << self.shl) * u64::from(self.mant);
        let (hi, lo) = ((p >> 32) as u32, p as u32);
        let (frac, up) = lo.overflowing_add(1 << 31);
        if frac >= 0xFF80_0000 {
            return self.apply_float(x);
        }
        let r = (hi + u32::from(up)).min((32_767 - sign) as u32) as i32;
        ((r ^ sign) - sign) as i16
    }

    #[cold]
    #[inline(never)]
    fn apply_float(self, x: i16) -> i16 {
        round_sat16(f32::from(x) * self.lin)
    }
}

/// One gain per block, moved toward the target at the attack or release
/// rate, applied in `f32` with rounding and saturation.
///
/// The block level is its RMS in dBFS; the correction is
/// `target − (level + gain)`, limited to what the rate allows in one block
/// duration and to the gain range. Because the whole block gets one gain,
/// blocks should be 10–30 ms.
#[derive(Debug, Clone)]
pub struct Agc {
    cfg: AgcConfig,
    gain_db: f32,
    /// The linear factor for `factor_db`, kept because the gain holds still
    /// for every frozen block and at either end of its range.
    factor: f32,
    factor_db: f32,
    /// Blocks processed.
    pub blocks: u64,
    /// Blocks whose level was below the noise floor (gain frozen).
    pub frozen_blocks: u64,
    /// Level of the last input block in dBFS.
    pub last_level_dbfs: f32,
}

impl Agc {
    /// An AGC starting at 0 dB gain.
    #[must_use]
    pub fn new(cfg: AgcConfig) -> Self {
        Agc {
            cfg,
            gain_db: 0.0,
            factor: 1.0,
            factor_db: 0.0,
            blocks: 0,
            frozen_blocks: 0,
            last_level_dbfs: -120.0,
        }
    }

    /// The gain being applied, in dB.
    #[must_use]
    pub fn gain_db(&self) -> f32 {
        self.gain_db
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &AgcConfig {
        &self.cfg
    }

    /// `10^(gain_db / 20)`, recomputed only when the gain has moved.
    fn factor(&mut self) -> f32 {
        if self.factor_db.to_bits() != self.gain_db.to_bits() {
            self.factor = libm::powf(10.0, self.gain_db / 20.0);
            self.factor_db = self.gain_db;
        }
        self.factor
    }

    /// Update the gain for a block of `level_dbfs`. How long the block lasts
    /// is asked only when the gain may move: a frozen block never needs it.
    fn update(&mut self, level_dbfs: f32, block_secs: impl FnOnce() -> f32) {
        self.last_level_dbfs = level_dbfs;
        if level_dbfs < self.cfg.noise_floor_dbfs {
            self.frozen_blocks += 1;
            return;
        }
        let block_secs = block_secs();
        let want = self.cfg.target_dbfs - (level_dbfs + self.gain_db);
        let step = if want < 0.0 {
            -(self.cfg.attack_db_per_s * block_secs).min(-want)
        } else {
            (self.cfg.release_db_per_s * block_secs).min(want)
        };
        self.gain_db = (self.gain_db + step).clamp(self.cfg.min_gain_db, self.cfg.max_gain_db);
    }
}

impl Default for Agc {
    fn default() -> Self {
        Self::new(AgcConfig::VOICE)
    }
}

impl Element for Agc {
    fn output_format(&self, input: PcmFormat) -> Result<PcmFormat> {
        require_i16(input)?;
        Ok(input)
    }

    fn process(&mut self, input: PcmBlock<'_>, out: &mut [u8]) -> Result<usize> {
        require_i16(input.format)?;
        require_room(out, input.data.len())?;
        self.blocks += 1;
        let level = rms_dbfs_i16(input.data);
        self.update(level, || input.duration_micros() as f32 / 1_000_000.0);
        let lin = self.factor();
        // FAST ARM: native halfword loads; the byte path below is the oracle.
        let n = input.data.len();
        if let (Some(src), Some(dst)) = (as_i16(input.data), as_i16_mut(&mut out[..n])) {
            if let (true, Some(g)) = (SOFT_FLOAT, Factor::new(lin)) {
                for (i, o) in src.iter().zip(dst.iter_mut()) {
                    *o = g.apply(*i);
                }
                return Ok(n);
            }
            let mut ci = src.chunks_exact(8);
            let mut co = dst.chunks_exact_mut(8);
            for (i, o) in ci.by_ref().zip(co.by_ref()) {
                // Written out: a size build keeps `for k in 0..8` as a loop,
                // and it costs a counter and an address a sample.
                o[0] = scaled(lin, i[0]);
                o[1] = scaled(lin, i[1]);
                o[2] = scaled(lin, i[2]);
                o[3] = scaled(lin, i[3]);
                o[4] = scaled(lin, i[4]);
                o[5] = scaled(lin, i[5]);
                o[6] = scaled(lin, i[6]);
                o[7] = scaled(lin, i[7]);
            }
            for (i, o) in ci.remainder().iter().zip(co.into_remainder().iter_mut()) {
                *o = scaled(lin, *i);
            }
            return Ok(n);
        }

        // Four samples a trip. The gain is resolved once per block already;
        // what was left per sample was a dependent load-store pair wrapped in
        // loop overhead, which an in-order core cannot overlap.
        let n = input.data.len();
        let mut ci = input.data.chunks_exact(16);
        let mut co = out[..n].chunks_exact_mut(16);
        for (i, o) in ci.by_ref().zip(co.by_ref()) {
            for k in 0..8 {
                let y = round_sat16(f32::from(get_i16(&i[k * 2..])) * lin);
                put_i16(&mut o[k * 2..], y);
            }
        }
        for (i, o) in ci
            .remainder()
            .chunks_exact(2)
            .zip(co.into_remainder().chunks_exact_mut(2))
        {
            put_i16(o, round_sat16(f32::from(get_i16(i)) * lin));
        }
        Ok(n)
    }

    fn reset(&mut self) {
        self.gain_db = 0.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::source::{AudioSource, SineSource};

    /// Run `secs` seconds of a tone at `amplitude` through a voice AGC and
    /// return the output level of the last block.
    fn settle(amplitude: i16, secs: u32) -> (f32, Agc) {
        let f = PcmFormat::PCM16_16K_MONO;
        let mut agc = Agc::default();
        let mut src = SineSource::new(f, 440.0, amplitude).unwrap();
        let mut buf = [0u8; 640]; // 20 ms
        let mut out = [0u8; 640];
        let mut level = 0.0;
        for _ in 0..secs * 50 {
            let blk = src.read(&mut buf).unwrap();
            agc.process(blk, &mut out).unwrap();
            level = rms_dbfs_i16(&out);
        }
        (level, agc)
    }

    #[test]
    fn quiet_input_is_raised_to_target() {
        // 328 peak ≈ -43 dBFS RMS: 23 dB below target, 6 dB/s release → ~4 s.
        let (level, agc) = settle(328, 6);
        assert!(
            (level + 20.0).abs() < 0.6,
            "{level} at gain {}",
            agc.gain_db()
        );
    }

    #[test]
    fn loud_input_is_pulled_down_fast() {
        // 30000 peak ≈ -3.7 dBFS RMS: 16 dB above target at 60 dB/s → <0.5 s.
        let (level, _) = settle(30_000, 1);
        assert!((level + 20.0).abs() < 0.6, "{level}");
    }

    /// Every sample value, over factors that cover the range, its edges and
    /// the products that sit next to a half.
    #[test]
    fn integer_factor_is_the_float_one() {
        let mut lins: Vec<f32> = vec![0.5, 1.0, 2.0, 0.25, 3.0, 1.5, 31.622_776, 0.063_095_73];
        for e in 118..=142u32 {
            lins.push(f32::from_bits(e << 23));
            lins.push(f32::from_bits((e << 23) | 0x7F_FFFF));
            lins.push(f32::from_bits((e << 23) | 1));
        }
        let mut r = 1u32;
        for _ in 0..120 {
            r = r.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            lins.push(f32::from_bits(((118 + (r >> 8) % 25) << 23) | (r >> 9)));
        }
        // Odd halves: n + 0.5 over an odd x, rounded to f32 from both sides.
        for (n, x) in [(1u32, 3u32), (100, 7), (9_999, 32_767), (32_766, 32_765)] {
            let b = ((f64::from(n) + 0.5) / f64::from(x)) as f32;
            for d in 0..5u32 {
                lins.push(f32::from_bits(b.to_bits() + d - 2));
            }
        }
        for lin in lins {
            let g = Factor::new(lin).unwrap();
            for x in i16::MIN..=i16::MAX {
                let want = round_sat16(f32::from(x) * lin);
                assert_eq!(g.apply(x), want, "x={x} lin={lin:e}");
            }
        }
        let out = [
            0.0f32,
            -1.0,
            f32::NAN,
            f32::INFINITY,
            1.0 / 1024.0,
            65_536.0,
        ];
        assert!(out.iter().all(|l| Factor::new(*l).is_none()));
    }

    /// The kept factor is always the one the current gain asks for, through
    /// speech, frozen silence, the +30 dB cap and a reset.
    #[test]
    fn kept_factor_matches_the_gain() {
        let f = PcmFormat::PCM16_16K_MONO;
        let mut agc = Agc::default();
        assert_eq!(agc.factor.to_bits(), libm::powf(10.0, 0.0f32).to_bits());
        let mut out = [0u8; 640];
        let mut buf = [0u8; 640];
        for amp in [10i16, 120, 30_000, 10, 328, 5, 120] {
            let mut src = SineSource::new(f, 440.0, amp).unwrap();
            for i in 0..300 {
                let blk = src.read(&mut buf).unwrap();
                agc.process(blk, &mut out).unwrap();
                let want = libm::powf(10.0, agc.gain_db / 20.0);
                assert_eq!(agc.factor.to_bits(), want.to_bits());
                if amp == 328 && i == 150 {
                    agc.reset();
                }
            }
        }
    }

    #[test]
    fn gain_is_capped_and_silence_freezes_it() {
        // 10 peak ≈ -73 dBFS: below the noise floor, gain must stay at 0 dB.
        let (_, agc) = settle(10, 1);
        assert_eq!(agc.gain_db(), 0.0);
        assert_eq!(agc.frozen_blocks, 50);
        // 60 peak ≈ -57 dBFS: still under the floor; 120 peak ≈ -51 dBFS: over
        // it but 31 dB below target, so the gain saturates at +30 dB.
        let (_, agc) = settle(120, 8);
        assert!((agc.gain_db() - 30.0).abs() < 1e-3, "{}", agc.gain_db());
    }
}
