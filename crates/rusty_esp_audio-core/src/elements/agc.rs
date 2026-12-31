//! `Agc`: block-wise automatic gain control, the lite stand-in for ESP-SR's.

use rusty_esp_core::error::Result;
use rusty_esp_core::pcm::{PcmBlock, PcmFormat, as_i16, as_i16_mut};

use super::{require_i16, require_room};
use crate::pipeline::Element;
use crate::{get_i16, put_i16, rms_dbfs_i16, round_sat16};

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

/// `block.duration_micros()` in seconds, as an `f32`.
///
/// The product fits 32 bits up to 4 294 frames, and then the division is an
/// instruction and so is the conversion; in 64 bits each is a library call.
fn seconds(block: &PcmBlock<'_>) -> f32 {
    let us = match u32::try_from(block.frames()) {
        // A rate of zero, which `PcmFormat::new` refuses, panics either way.
        Ok(n) if n <= u32::MAX / 1_000_000 => (n * 1_000_000 / block.format.sample_rate_hz) as f32,
        _ => block.duration_micros() as f32,
    };
    us / 1_000_000.0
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
        self.update(level, || seconds(&input));
        let lin = self.factor();
        // FAST ARM: native halfword loads; the byte path below is the oracle.
        let n = input.data.len();
        if let (Some(src), Some(dst)) = (as_i16(input.data), as_i16_mut(&mut out[..n])) {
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
    use rusty_esp_core::time::Micros;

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
    fn seconds_are_the_blocks_duration() {
        let data = vec![0u8; 5_000 * 4];
        for rate in [
            1u32,
            7,
            8_000,
            11_025,
            16_000,
            44_100,
            48_000,
            192_000,
            u32::MAX,
        ] {
            for ch in [1u8, 2] {
                let f = PcmFormat::new(rate, ch, PcmFormat::PCM16_16K_MONO.sample).unwrap();
                for n in (1..=5_000).filter(|n| n % 7 == 1 || (4_290..4_300).contains(n)) {
                    let b = PcmBlock::new(f, Micros::ZERO, &data[..n * f.frame_bytes()]).unwrap();
                    let want = b.duration_micros() as f32 / 1_000_000.0;
                    assert_eq!(seconds(&b).to_bits(), want.to_bits(), "{n} at {rate}");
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
