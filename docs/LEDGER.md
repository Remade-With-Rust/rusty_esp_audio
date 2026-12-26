# rusty_esp_audio — ledger

Every number a README or plan claims lives here first, with how it was taken.
Discipline: external oracle before self-metric; byte-identity where the maths
is exact, a stated tolerance where it is not; nothing on a chip is claimed
until a chip ran it.

## A0 — the pipeline on the host (2026-09-01)

Machine: Windows 11, Rust 1.98.0 stable, ffmpeg/ffprobe 8.1, scipy 1.17.1 on
numpy 2.4.6 (`python` on `PATH`). Tests: `cargo test --workspace` and
`cargo test -p rusty_esp_audio-esp --features std`.

| gate | result |
|---|---|
| unit tests, `rusty_esp_audio-core` | **45** pass |
| unit tests, `rusty_esp_audio-esp` (`std`: UDP loopback, WAV file) | **3** pass |
| external-oracle tests, `tests/audio_oracle.rs` | **6** pass (below) |
| clippy `--all-targets -D warnings`, `cargo fmt --check` | clean |
| `riscv32imac-unknown-none-elf` core-only, `riscv32imafc-unknown-none-elf` + `alloc` | check green |

### IMA ADPCM against ffmpeg (`adpcm_ima_wav`)

Signal: two tones plus LCG noise, 16 kHz, 8 blocks of ffmpeg's 1024-byte
blocks (2041 frames mono, 1017 frames stereo).

| claim | mono | stereo |
|---|---|---|
| `Encoder::ffmpeg_compatible` output == `ffmpeg -c:a adpcm_ima_wav` data chunk | **byte-identical**, 16 328 frames | **byte-identical**, 8 136 frames |
| `Decoder` over ffmpeg's blocks == ffmpeg's own decode | **byte-identical** | **byte-identical** |
| ffmpeg decodes our WAV (our header + default `Encoder` blocks) == our `Decoder` | **byte-identical** | **byte-identical** |
| decoded SNR, default closed-loop encoder vs ffmpeg's encoder | 27.52 dB vs 27.48 dB | 21.84 dB vs 21.78 dB |

What the probe found: ffmpeg's *decoder* expands with the IMA reference
shift-sum (`step>>3 + …`) while its *encoder* predicts with
`((2n+1)·step)>>3`, so ffmpeg's encoder drifts a unit or two from every
decoder. Our default encoder tracks the decoder's rule (closed loop); the
ffmpeg rule is one call away for byte parity. The SNR gain is small and
positive on this signal (+0.04 / +0.06 dB) — recorded, not headlined.

### PCM conversions against ffmpeg (`swresample`)

s16→s32, s32→s16, s16→f32, f32→s16 over 16 000 samples, plus 8 000 random
floats in ±1.3 (rounding ties-even and clipping): **byte-identical**.

### Biquads against ffmpeg and scipy

Signal: 1 s of the tone-plus-noise mix at 16 kHz. Ours: RBJ design in f64
rounded to f32, direct form I in f32, output rounded ties-away. ffmpeg:
`highpass`/`lowpass`/`equalizer` with `a=di:r=f64`. scipy: the same RBJ
coefficients in f64 through `signal.lfilter`, rounded and clipped the same way.

| filter | vs ffmpeg (f64 DF1) | vs scipy (f64) |
|---|---|---|
| high-pass 300 Hz, Q 0.7071 | max 1 LSB, 269 / 16 000 samples differ | max 1 LSB, 269 differ |
| low-pass 3400 Hz, Q 0.7071 | max 1 LSB, 5 differ | max 1 LSB, 5 differ |
| peak +6 dB at 1 kHz, Q 1 | max 1 LSB, 45 differ | max 1 LSB, 45 differ |

The f32 state costs at most one LSB against a double reference on this
material. Frequency-response checks (unit tests): Butterworth corner at
−3.01 ± 0.15 dB, two octaves out at least −23 dB, peak +6 ± 0.1 dB, notch
below −40 dB.

### Transport

| claim | result |
|---|---|
| `ffmpeg -f s16le -i udp://…` captures 0.5 s from `UdpPcmSender` | **pass**: the 8 000 captured samples are a contiguous run of the stream |
| `UdpPcmReceiver` → `WavWriter` → `ffprobe` | **pass**: `pcm_s16le,16000,1,8000` for 25 datagrams / 16 000 bytes |
| loopback: 640-byte block → 3 datagrams at a 301-byte ceiling; 3 840-byte stereo block → 4 datagrams at 1 200 | pass |

### VAD and AGC on recorded speech, against ffmpeg `silencedetect`

`tests/audio_oracle.rs::recorded_speech_vad_agrees_with_ffmpeg_silencedetect`
takes any recording through `JANUS_SPEECH_WAV` (ffmpeg normalises it to
16 kHz mono first; nothing is vendored). ffmpeg's `silencedetect=noise=-45dB:d=0.2`
gives the reference speech fraction; ours is `EnergyVad` at −45 dBFS with a
200 ms hangover over 20 ms blocks; the AGC runs the voice defaults from 0 dB.

| clip (local, FFai bench fixtures) | ffmpeg speech fraction | `EnergyVad` | AGC speech-block level, median / p90 |
|---|---:|---:|---:|
| real speech, 9.1 s (mistral.rs `sample_speech.wav`, 44.1 k) | 0.973 | 0.998 (452/453) | −25.9 / **−20.0** dBFS |
| espeak Harvard sentence `hvd-01-01`, 2.2 s (22.05 k) | 1.000 | 0.972 (106/109) | −28.2 / **−20.0** dBFS |
| espeak Harvard sentence `hvd-02-06`, 2.0 s (22.05 k) | 1.000 | 0.970 (98/101) | −28.4 / **−20.0** dBFS |

The VAD agrees with ffmpeg within 3 points on every clip. The AGC holds the
loud blocks (p90) at the target to within 0.05 dB on every clip; the median
sits 6–8 dB under it because per-block speech levels swing 20 dB and the
release is a deliberate 6 dB/s — on the 2 s clips it has not finished
settling, which is why the test judges p90 only on clips of 6 s or more.

### Elements measured by property tests

| element | measured |
|---|---|
| `Gain` | Q15 rounding: half rounds up, unity byte-exact, +20 dB saturates |
| `DcBlock` (20 Hz) | 8 000 DC → residual under 400 after 250 ms; 1 kHz tone level change < 0.09 dB |
| `Agc` (voice defaults) | −43 dBFS tone reaches −20 ± 0.6 dBFS in 6 s (6 dB/s release); −3.7 dBFS tone reaches −20 ± 0.6 in 1 s (60 dB/s attack); −73 dBFS input freezes the gain; +30 dB cap holds |
| `EnergyVad` | −24 dBFS tone → speech; 3-block hangover exact; −53 dBFS → silence |
| `LinearResampler` | 16 k→48 k ramp interpolated exactly; 48 k→16 k of 480 frames gives exactly 160; 44.1 k→16 k over 100 blocks gives 15 999–16 000 (no drift) |
| `StereoToMono` / `MonoToStereo` / `mix_i16` | floor average, byte-exact duplication, saturating sum |
| `RingBuffer` | wrap, drop counting on full (`Busy`), overwrite of oldest, high-water mark |

### FLAC through `rusty_flac` (feature `flac`), against ffmpeg

`rusty_flac` on its `no-std` branch (PR #8: `no_std` + `alloc`, `libm`
feature for deterministic math), through `codec::flac::FlacEncoder`: 2 s
chunks of the tone-plus-noise signal, 20 ms blocks pushed one at a time.

| chunk | PCM → FLAC | ffmpeg decode == source | our decode == source | two encodes identical | ffprobe |
|---|---:|---|---|---|---|
| mono, level 5 | 64 000 B → 52 503 B (82.0 %) | **byte-identical** | byte-identical | yes | `flac,16000,1,32000` |
| stereo, level 8 | 128 000 B → 110 348 B (86.2 %) | **byte-identical** | byte-identical | yes | `flac,16000,2,32000` |

The ratios are poor because the test signal is a third noise by amplitude;
FLAC is lossless and this is what noise costs. `riscv32imac` check with
`--features alloc,flac`: green. `rff` was not run (not built on this machine);
ffmpeg is the stronger oracle anyway. This is the host half of the J2 FLAC
kill test; the chip half (a chunk from the board byte-identical to the host
encoder's, both with `libm`) needs the board.

## First Track A firmware build (2026-09-01)

`firmware/xiao-s3-sense-idf-pdm-udp` (`PdmIn` → `Pipeline[DcBlock]` →
`EnergyVad` → `UdpPcmSender`, Wi-Fi via esp-idf-svc 0.52) builds for
`xtensa-esp32s3-espidf` with ESP-IDF **v5.5.1**, `cargo build --release` on
this Windows box (esp toolchain from `espup`, cargo 1.97 nightly):

| quantity | value |
|---|---:|
| app image (`espflash save-image --chip esp32s3`) | **986,688 B** |
| factory partition, `partitions_singleapp_large.csv` (8 MB flash) | 1,536,000 B → **64.2 %** used |
| `.flash.text` / `.flash.rodata` | 738,900 B / 141,320 B |
| `.iram0.text` | 84,323 B |
| static DRAM (`.dram0.data` + `.dram0.bss`) | 20,744 B + 17,000 B |
| rebuild after the IDF is configured (Rust crates + link) | 27 s |

No PSRAM configured (audio does not need it). Not measured at the time: RAM
at run time, blocks per second, dropped datagrams, the VAD ratio — all needed
the board. All but the dropped datagrams were measured on 2026-09-06, below.
The first build attempt exposed two more Windows walls (mission plan §8):
the fresh project had no `Cargo.lock` yet, so esp-idf-sys fell back to its
defaults and cloned a second IDF into the project; and git hit the 260-char
path limit checking out IDF submodules under `~/.espressif`.

## Not yet measured

- **Dropped datagrams (A1).** The only part of that row still open: it needs
  a network, and this bench has no 2.4 GHz access point. Blocks per second and
  the VAD ratio over ten minutes were measured on the board on 2026-09-06.
- `LinearResampler` aliasing (it is linear interpolation; a sinc resampler is
  a later element when a rate change matters for quality).
- `Agc`/`EnergyVad` on a *corpus* of speech (three clips so far, above).
- FLAC on the chip (A3, waits on `rusty_flac` `no_std`); Opus (A4 gate).

## A2 host half: codec chips as data (host, 2026-09-02)

| Gate | Result |
|---|---|
| ES8311 bring-up (`Config::slave(16_000)`) against a fake I²C bus: the 28 register writes of Espressif's `es8311_codec_init` in its order with its values, including the 16 kHz / 4.096 MHz clock row expanded through the driver's arithmetic | **pass** |
| ES8311 master mode, MCLK from BCLK, both clocks inverted, PDM mic at 8 kHz: the bits the driver sets (`REG00` 0xC0, `REG01` 0xFF, `REG02` multiplier ×4, `REG06` bit 5) | pass |
| ES8311 format / width / start / stop / mute / mic gain / volume: `SDPIN`/`SDPOUT` bit fields, the start's power-up writes, the suspend sequence, `DAC_REG31` mute bits, `ADC_REG16`, the half-dB volume map (`0xBF` = 0 dB, `0x5B` = −50 dB as the vendor comment says) | pass |
| ES8311 unsupported (MCLK, rate) pair refused before any write; chip id read from `REGFD/REGFE` | pass |
| ES7210 bring-up (`Config::slave(16_000)`): the vendor `es7210_adc_init` head verbatim, then mic select (inputs 1 + 2 powered, PGA on at 24 dB, ADC12 clocks on, no TDM) | pass |
| ES7210 four mics in master mode from the doubler: TDM on, every PGA at 30 dB, both ADC pairs powered | pass |
| ES7210 format / width / start / stop / mute; `Module::Dac` refused (no DAC); the clock register the stop replaces with `0x7F` restored by the next start | pass |
| Clock tables: 75 ES8311 rows and 25 ES7210 rows, every row's dividers in range | pass |
| ES8388 bring-up (`Config::slave()`): the 30 register writes of Espressif's `es8388_init` in its order with its values, ADC volume 0 dB included | **pass** |
| ES8388 master mode, output pair 2, microphone 1: `MASTERMODE`, `DACPOWER`, `ADCCONTROL2` | pass |
| ES8388 start / stop: the `CHIPPOWER` state-machine pulse only when `DACCONTROL21` changes (none after init, one after a stop), ADC and DAC power, mute bit; the DAC-only start leaves the ADC down | pass |
| ES8388 format and width on both converters, the MCLK : LRCK ratio codes (256 → 2, 384 → 3, 1500 → 27, 300 refused before any write), volume (`0x64` = −50 dB as the vendor comment says), mic PGA (24 dB → `0x88`, 10 dB refused), output and input selects, line bypass on and off with its pulse | pass |
| ES8156 (S3-BOX-Lite DAC): the 16-write bring-up, the 8-write resume and 10-write standby applied in the vendor's order; mute bits; the volume map; every framing but I²S/16-bit refused before any write; a slave's `set_sample_rate` writes nothing | pass |
| ES7243E (S3-BOX-Lite ADC): the 37-write bring-up, 9-write start and 13-write stop applied in the vendor's order; PGA codes; DAC start, mute and other framings refused before any write | pass |

Unit tests: **62 pass** in the core (18 of them for `chip`), esp 3 + 7 oracle
unchanged; clippy `-D warnings`, `riscv32imac` no_std check, `cargo deny`.
No latency number: the loopback needs the board.

## The no-panic gate (host, 2026-09-02)

Every parser that takes bytes from a wire, a store or a bus must return an
error on bad input, never panic — the house rule made a test:
`tests/no_panic.rs` feeds each one random inputs from an LCG (the same corpus
on every machine) and mutations of a valid encoding (bit flips, overwrites,
truncation, extension, insertion, removal), under `catch_unwind` so a failure
names the parser and prints the input.

| covered | result |
|---|---|
| `WavHeader::parse` (40 000: random and mutations of a valid PCM16 header), `adpcm_ima::Decoder::decode_block` (20 000 blocks across channel and block-size combinations), `flac::decode_pcm16` (4 000, `--features flac`) | **one finding, guarded and filed:** a 42-byte FLAC header claiming billions of samples made `rusty_flac::decode` reserve ~80 GB from `STREAMINFO.total_samples` and abort the process (not a panic — an allocation failure); `decode_pcm16` now refuses a count no stream of that length could hold before calling the decoder, and the decoder's own allocation is [rusty_flac#9](https://github.com/Remade-With-Rust/rusty_flac/issues/9) |

## A1 on the board: the microphone against the chip's own clock (2026-09-06)

`firmware/xiao-s3-sense-idf-pdm-udp` on a Seeed XIAO ESP32-S3 Sense, PDM
microphone (CLK 42, DATA 41) through `PdmIn` → `Pipeline[DcBlock]` →
`EnergyVad`, 16 kHz mono i16, 20 ms blocks.

**The radio is off.** The firmware's network arm is now compile-time optional
(`option_env!` on the SSID, password and destination); with none set it
starts no Wi-Fi at all. That was done so this bench could answer the row
without an access point, and it turned out to be the better measurement
anyway: nothing else is contending for the CPU while the microphone is timed.

Method line: `board=xiao-esp32s3-sense radio=off opt-level=s metric=in-process-us
block=640B/20ms warmup=1-block-discarded work=blocks-and-samples-counted
passes=2-separate`. Two passes, never one loop: the rate pass writes nothing
to the console, so the block rate is the microphone's and not the serial
link's, and the dump is a second pass whose timing is irrelevant
(codec-measurement 13).

| quantity | 10 s | **10 min (the row's soak)** |
|---|---:|---:|
| blocks | 501 | **30 000** |
| samples | 160 320 | 9 600 000 |
| elapsed | 10 020 324 us | 600 000 313 us |
| blocks per second | 49.998 | **50.000** |
| samples per second | 15 999.5 | **16 000.0** |
| measured / nominal rate | 0.99997 | **1.00000** |
| `short_reads` | 0 | **0** |
| read errors | 0 | **0** |
| pipeline empty | 0 | **0** |
| level, min to max | -67.6 to -33.2 dBFS | -70.0 to -32.7 dBFS |
| VAD speech ratio at -45 dBFS | 0.469 | **0.235** |

### The soak's own result: no drift and no drops in ten minutes

30 000 blocks of 640 bytes is 9 600 000 samples, which at a nominal 16 kHz is
exactly 600.000 s of audio. The wall clock measured 600.000313 s. **The audio
clock and the system clock agree to 0.52 parts per million over ten minutes**,
and not one block was short, errored or dropped along the way. A ten-second
run cannot see any of that; this is what the row wanted the ten minutes for.

### And a reason the row wanted them that the row did not say

**The VAD ratio halved between the two windows** — 0.469 over ten seconds,
0.235 over ten minutes, in the same room at the same threshold. The short
window is not a noisy estimate of the long one, it is a different quantity:
ten seconds is comfortably inside the length of a single conversational
event, so it measures whatever was happening at that moment. Any VAD figure
quoted from a short capture is about the minute it was taken in. Nothing in
the pipeline changed between the two runs.

### The oracle

`tools/decode-wav-dump.py` reassembles a two-second capture from the serial
dump into a WAV and hands it to ffprobe and ffmpeg. A WAV rather than raw PCM
on purpose: the rate and channel count travel in the file, so ffprobe reads
back what the firmware **claimed** instead of being told it on the command
line, which a raw-PCM oracle cannot do.

| check | 10 s run | 10 min run |
|---|---|---|
| ffprobe geometry | pcm_s16le 16000 Hz mono, 2.000000 s | same |
| peak, computed here / ffmpeg | -33.68 / -33.70 dBFS | -40.40 / -40.40 dBFS |
| RMS, computed here / ffmpeg | -46.78 / -46.80 dBFS | -51.67 / -51.70 dBFS |
| distinct sample values | 925 | 584 |

The two level columns are the control arm: this script's arithmetic and
ffmpeg's `volumedetect` agree to 0.03 dB, so the numbers are the file's and
not the script's. The distinct-value count is the check that matters most
cheaply — a microphone returning zeros, or a stuck bit, passes every
structural test ever written and fails this one.

### What is still open

Dropped datagrams, which is the rest of the A1 row and needs a network. The
block rate above is what the microphone produces; the datagram loss is a
property of the transport under it, and neither substitutes for the other.

## A1 on the XIAO, from the porch-cam trip: not closed, and two facts (2026-09-11)

The dropped-datagram half of A1 stays open: the laptop received **0** PCM
blocks because it had lost the access point before the PCM listen began (the
600-s group-key rekey; espino ledger). Two things the trip did establish:
the board's PCM sender reports **`dropped: 0`** over 7,950 blocks, so
nothing is lost on the sending side; and it sends **12.0 blocks/s** against a
microphone producing 50, because the sketch's loop is camera-paced and reads
one block per frame. That is a source-side loss of three quarters of the
audio, before any radio — a pacing brick in the sketch, recorded here so the
datagram row is not mistaken for it when it is measured.

## A1, second trip: PCM reaches the laptop; the count is still not a count (2026-09-11)

PCM **arrived**: 819 blocks in 87 s before the receiver was killed. Why it
was killed is the finding. ffmpeg's `-t 60` is 60 s of *audio*, and the
board sends 12 blocks of 20 ms a second — 240 ms of audio per wall second —
so sixty seconds of audio is 250 s of wall; the pass overran its deadline
and died mid-buffer at exactly 524,288 bytes, a 512 KiB boundary. 819 is
therefore a lower bound with an unflushed tail, and 9.45 blocks/s against
the board's 12.0 is not a loss figure. The runner now counts PCM from the
datagrams themselves, like RTP: no decoder, no buffer, no media-time
timeout. The board's side is unchanged: **12.0 blocks/s, dropped 0**. The
row closes on the next trip.

## A1 dropped datagrams, closed: PCM unicast for ten minutes over the board's own AP (2026-09-11)

The porch-cam sketch's `stream::pcm_to` to the laptop's lease
(`192.168.71.2:5006`, unicast) for 600 s, the laptop counting datagrams
from the wire — a raw UDP reader, no decoder, no media clock — with the
board's `TxStats` beside it. Method line: `sender=pcm_to(unicast:5006)
client=killer-be200-802.11n-95% listen=600s metric=raw-udp-datagrams
self_metric=board-TxStats`.

| | laptop | board |
|---|---:|---:|
| datagrams | **7,201** in 600 s | 7,200 expected at its 12.0/s |
| datagrams/s | **12.002** | 12.0 |
| bytes per datagram | 668 | 668.0 (9,615,860 / 14,395) |
| dropped at the sender | — | **0** |
| **loss** | **0 of 7,201** (one more received than the rate predicts: the window's edge) | |

**Zero dropped datagrams**, unicast, at 95 % signal, for the ten minutes the
row asks. The listen began after the runner had re-associated past the AP's
600-s group-key rekey (espino ledger), so it is a clean window.

Two facts to carry. The datagram is **668 bytes, not the 640 of a 20 ms
block**: 640 of audio plus a 28-byte prefix the facade's raw sender adds —
the runner's "blocks = bytes / 640" line is therefore wrong and the datagram
count is the number; the prefix's format is to be documented beside the
sender. And the rate is **12.0 blocks/s against a microphone producing 50**:
the sketch's loop is camera-paced and reads one block per frame, so three
quarters of the audio is discarded at the source. The datagram row is
closed; the pacing brick is open, and it is the sketch's, not the radio's.

## A3: FLAC encoded on the S3 round-trips through ffmpeg (2026-09-18)

The FLAC encoder ran on a XIAO ESP32-S3 and produced a stream a desktop
decoder accepts. Method, serial only: a bench built on the `xiao-s3-probe`
harness (Track B, esp-hal, no_std + alloc) added `rusty_esp_audio-core`
(`flac` feature) and `rusty_flac 0.1.3` with `libm`; both compiled clean for
`xtensa-esp32s3-none-elf`. On the chip: a deterministic 512-sample mono i16
PCM (1,024 B) FLAC-encoded via `flac::encode_pcm16(.., level 0)` to a
**203-byte stream**, dumped as hex over serial. The frame buffers are freed
first — the encoder needs ~63 KB and the 196,608 B heap has no room while the
172,800 B of pixel buffers are held (it OOM'd until they were dropped); after
the encode 195,584 B were free again, no leak.

On the laptop the hex was rebuilt into the exact 203 bytes (header `fLaC`),
`ffmpeg` decoded it to 1,024 bytes of s16le, and those bytes **matched the
source PCM byte-for-byte** — a lossless FLAC produced on silicon that a
standard decoder round-trips. The host suite already checks ffmpeg round-trip
and determinism; this adds that the encoder runs, fits and is correct on the
chip. Speed at level 0: ~91 ms per 512-sample block (177.8 µs/sample), which
is below real time and a place a later pass can look; correctness, memory and
decoder-compatibility are what this row establishes.

## Fewer instructions for the same samples: five veins, four bugs (2026-12-26)

Output is byte-identical throughout. What changed is how many instructions
the same samples take. Counts are exact: the bench runs on an RV32 emulator
that counts retired instructions, and on x86-64 under callgrind. **No
Xtensa core was counted and nothing ran on a board.** RV32IMAFC, which has an
FPU, stands in for the ESP32-S3. The profile is `opt-level = "s"`, as in the
audio firmware, unless said otherwise. A checksum of every output is printed
beside each count and none moved.

Instruments: *stream* is the firmware's own `fn stream` from
`xiao-s3-sense-idf-pdm-udp`, cut from `main.rs`, over 12 s of conversation,
with the microphone, the socket and the console replaced by memory. *voice* is
what it runs per block and nothing else (DC blocker, 80 Hz high-pass, AGC,
level, peak, voice detector; 16 kHz mono, 20 ms). *hex dump* is that
firmware's `fn dump_hex`.

| vein | change | instrument | before | after | change |
|---|---|---|---:|---:|---:|
| 1 setup repeated per block | biquad: no filter design per block (`e8f0aba`) | voice | 6,354,932 | 5,255,534 | -17.30 % |
|  | AGC: keep the linear factor (`b90a339`) | voice | 5,255,534 | 5,246,369 | -0.17 % |
|  | AGC: block length only when needed (`780d4bd`) | voice | 5,246,369 | 5,235,109 | -0.21 % |
| 2 state moves and rolled loops | DC blocker: two samples a trip (`d1a2bc4`) | voice | 5,235,429 | 5,213,829 | -0.41 % |
|  | biquad: two samples a trip (`e0582bf`) | voice | 5,213,829 | 5,087,907 | -2.42 % |
|  | AGC: eight samples written out (`f00ebd6`) | voice | 5,087,907 | 4,895,747 | -3.78 % |
| 3 hex dump | digits from a table (`36c6821`) | hex dump | 19,584,840 | 2,086,082 | -89.35 % |
|  | digits straight into a fixed line (`b29c8fb`) | hex dump | 2,086,082 | 1,547,915 | -25.80 % |
| 4 the level of a block | peak only for the block that is printed (`2eaeb1b`) | stream | 19,513,753 | 16,813,139 | -13.84 % |
|  | three squares per 64-bit addition (`c90763c`) | stream | 16,813,139 | 15,844,739 | -5.76 % |
| 5 64-bit library calls | sum to float in two halves (`84b561a`) | stream | 15,844,739 | 15,775,119 | -0.44 % |
|  | block length in 32 bits (`3d01d49`) | stream | 15,775,119 | 15,744,687 | -0.19 % |

Both changes in vein 3 are in one function; they remove different things. The
second change in vein 5 is 0 near silence, where the gain is held.

Whole instruments, `origin/main` against the branch:

| opt | core | stream | voice | stereo EQ | short quiet | AGC, stereo music | hex dump |
|---|---|---:|---:|---:|---:|---:|---:|
| s | RV32IMAFC | -36.9 % | -27.3 % | -28.9 % | -61.5 % | -23.6 % | -92.1 % |
| s | RV32IMAC | -2.7 % | -1.9 % | -2.5 % | -8.5 % | -2.1 % | -92.1 % |
| s | x86-64 | -11.9 % | -1.3 % | -6.0 % | -2.5 % | -16.1 % | -93.7 % |
| z | RV32IMAFC | -29.2 % | -21.0 % | -21.7 % | -54.2 % | -19.2 % | -91.7 % |
| z | RV32IMAC | -2.2 % | -1.3 % | -2.1 % | -7.8 % | -2.4 % | -91.7 % |
| z | x86-64 | -10.7 % | -0.7 % | -8.1 % | -0.7 % | -23.9 % | -93.2 % |
| 3 | RV32IMAFC | -35.7 % | -30.3 % | -28.9 % | -64.9 % | -11.6 % | -88.4 % |
| 3 | RV32IMAC | -2.4 % | -1.9 % | -1.5 % | -8.7 % | -0.9 % | -88.4 % |
| 3 | x86-64 | -9.6 % | -5.4 % | -4.0 % | -8.3 % | -0.2 % | -91.4 % |

What to know before touching it again:

- The firmware does **not** turn on `pie-s3`, so on the board the level and peak
  loops run as scalar code, as they do in these counts. With `pie-s3` on, the
  level runs on the vector unit and vein 4's second change is not compiled for
  the chip.
- What got worse: the DC blocker alone and the high-pass alone on x86-64 at s
  and z (+4.9 to +10.7 %), since two samples a trip cost more there; the voice
  chain as a whole does not. The sum in threes costs x86-64 +0.2 % of the voice
  chain at s. On RV32IMAC the DC blocker and the high-pass alone cost up to
  1.2 % more, and the sum to float costs the voice chain 0.04 %. No audio
  firmware here is built for either.
- Parsing a WAV header costs 1 % more for the wrap fix below, and 3 to 4 % on a
  header with an extra chunk.
- A size build does not unroll `for k in 0..8`. The firmware builds that way,
  and the hand-unrolled kernels in `channels.rs` and `gain.rs` still have
  that form.

Taken back out, because no firmware in this repository runs it. All were
byte-identical, so they can be picked up again if one does:

- Integer forms for a core with no FPU (`7e24d06`, `6fd15e5`, `3241833`,
  `c95b011`): voice on RV32IMAC 79,907,762 -> 45,214,077 (-43 %). The boards
  with a microphone are the S3 and the classic ESP32 and both have an FPU.
  Taking them out costs the voice chain on RV32IMAFC 0.12 %, a layout effect.
- The ADPCM block walk and state table (`cffd8c8`, `b9e3cac`): 5,001,896 ->
  3,310,358 (-34 %). Nothing here calls the codec outside its tests.
- The resampler's 32-bit position (`ba0b406`, `8705133`, `e55cbb0`): 4,462,786 ->
  2,202,364 (-51 %). Nothing here calls it, and a mono up-sample got 9 % (s) and
  42 % (z) worse on x86-64.

Tried and refused:

- `10^(x/20)` in the AGC with the logarithm of 10 worked out ahead: -0.02 to
  -0.07 % of every whole path.
- `unsigned_abs().pow(2)` for the square in the level: +1 %; the signed product
  is a single instruction.
- The integer AGC on an FPU core: 1,251,052 -> 1,363,492 (+8.99 %) at opt-level 3.
- The one-product biquad on an FPU core: 1,575,861 -> 2,456,487 at s. The extra
  state costs more than the multiply it saves.
- The integer DC blocker on an FPU core: 1,103,531 -> 1,358,041 at s.

Four bugs, each with a test that fails without its fix. The first and the last
only fail on a 32-bit target (`--target i686-pc-windows-msvc` was used); CI
runs 64-bit hosts only and would not see them come back.

- `WavHeader::parse` wrapped its position on a 32-bit chip and panicked on a
  chunk size near 2^32 (`2c7d4c4`).
- `WavWriter::finish` overflowed on a payload over 4 GiB, also from `Drop`
  (`05b6bbd`).
- `WavWriter::finish` left the frame count of a float file at its
  unknown-length value (`fce783a`).
- `LinearResampler` cut its output count to 32 bits on a 32-bit chip and could
  pass a buffer that was too small, then run off its end (`d8c6f44`). It takes a
  ratio near 2^32 to get there.
