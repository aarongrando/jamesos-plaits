# JamesOS Plaits

The 24 Plaits engines and stmlib by Emilie Gillet, adapted for the pi32v2
processor in the FM-1 and SMK-37 Pro. The C interface handles voice state,
integer controls, resampling and 16-bit audio.

[Performance](#performance-on-the-unit) · [By model](#per-engine) · [Engines alone](#engines-on-their-own) · [Sound](#sound) · [Firmware integration](#using-it-in-a-firmware) · [Licence](#licence)

## Performance on the unit

On the M-VAVE FM-1, a complete voice uses **62.11% less render time** on
average than Mutable Instruments Plaits 1.2. The cost fell from 924.06 to
350.14 cycles per sample. At 44.1 kHz, one voice uses **3.90% of a 396 MHz
core**, down from 10.29%.

With the same clock, inputs and random seed, **all 24 models matched
Plaits 1.2 bit for bit** on raw OUT, raw AUX and the 16-bit voice.
The one intentional difference is a [click fix](#sound) in the
first 12 frames when returning to a six-operator FM bank.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="charts/savings-dark.svg">
  <img src="charts/savings-light.svg" width="640" alt="Time saved against Mutable Instruments Plaits 1.2. Work began on 14 November at 0%. Estimated whole-voice savings were 8.8% on 18 November, 13.8% on 22 November and 20.4% on 25 November. Whole voices saved 20.0% on 30 November, 46.8% on 13 December, 61.0% on 22 December and 65.5% on 26 December before the sound correction. On 27 December the first bit-identical version saved 59.9%, then 62.1% after optimisation. Engines alone saved 15.7% on 30 November and 51.4% on 26 December. They now save 42.7%. AI model releases include Fable 5.2 with Opus 5.5 and Sonnet 5.5 on Nov 9, GPT-6.2 Astra with GPT-6.1 Terra on Nov 17, GPT-6.3 Astra on Dec 11, Opus 5.6 on Dec 21.">
</picture>

Speed work began on 14 November 2026. The first jump came overnight on
17–18 November. Hollow points are estimates from the compiled code.
Solid points show FM-1 timings. The shaded area expands 27 December to
show the return to the original sound and the speed gained afterwards.

### Round by round

Each bar shows the change in time saved as a share of the original
voice’s render time. Restoring the sound cost 5.6 percentage points.
Optimisation recovered 2.2 points while keeping the samples identical.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="charts/rounds-dark.svg">
  <img src="charts/rounds-light.svg" width="640" alt="Change in whole-voice savings by round. Nov 18 with GPT-6.2 Astra + GPT-6.1 Terra changed savings by +8.8 percentage points. Nov 22 with Opus 5.5 + Sonnet 5.5 changed savings by +5.0 percentage points. Nov 25 with Fable 5.2 + Opus 5.5 changed savings by +6.1 percentage points. Dec 12–13 with GPT-6.3 Astra changed savings by +26.9 percentage points. Dec 22 with Opus 5.6 changed savings by +14.2 percentage points. Dec 26 with GPT-6.3 Astra + Opus 5.6 changed savings by +4.5 percentage points. Dec 27 · Match Plaits with GPT-6.3 Astra + Opus 5.6 changed savings by −5.6 percentage points. Dec 27 · Optimise with GPT-6.3 Astra + Opus 5.6 changed savings by +2.2 percentage points. Overall, the voice saves 62.1%, from 924 to 350 cycles per sample.">
</picture>

The November steps are estimates anchored to the 30 November timing.
The GPT model names through 13 December are from memory. Figures are
rounded after calculating each change.

### Complete voices

A complete voice includes the engine, envelopes, low-pass gate, limiter,
output mix and 16-bit conversion. The tables show **microseconds per
sample** at 396 MHz and 44.1 kHz. Lower is better.

| Controls | Outputs used | Original Plaits 1.2 | JamesOS Plaits | Time saved |
| --- | --- | ---: | ---: | ---: |
| Swept | OUT + AUX | 2.363 | 0.981 | **58.5%** |
| Swept | OUT only | 2.331 | 0.956 | **59.0%** |
| Held | OUT + AUX | 2.336 | 0.813 | **65.2%** |
| Held | OUT only | 2.304 | 0.787 | **65.8%** |
| **All settings** | | **2.333** | **0.884** | **62.1%** |

OUT and AUX keep advancing at both ends of OSC MIX. With OUT alone,
the voice skips the final mix while keeping AUX ready to fade back in.

### Per engine

Each pair of bars shows the time for a complete voice, averaged over
the four settings. The percentage is the time saved.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="charts/engines-dark.svg">
  <img src="charts/engines-light.svg" width="640" alt="Whole-voice time saved by model. Filter Noise 84.1%, Dual Wave 75.0%, Chip Chord 74.7%, Phase Distortion 71.9%, Formant 69.4%, Harmonic 66.5%, Hi-hat 64.8%, Analog VCF 63.9%, String Machine 63.0%, String 62.5%, Wave Terrain 62.3%, Speech 62.2%, Chords 60.6%, FM Bank 2 60.4%, Snare 59.7%, FM Bank 1 59.6%, Wavefolder 58.6%, FM Bank 3 58.6%, Wavetable 57.9%, 2-op FM 57.1%, Grain Cloud 55.0%, Particles 53.9%, Kick 52.9%, Modal 41.3%.">
</picture>

JamesOS took less time in **all 96 settings**. The table shows the
saving for each combination.

| Engine | Swept · OUT + AUX | Swept · OUT only | Held · OUT + AUX | Held · OUT only |
| --- | ---: | ---: | ---: | ---: |
| Analog VCF | 60.1% | 60.7% | 67.1% | 67.8% |
| Phase Distortion | 69.3% | 69.8% | 74.0% | 74.7% |
| FM Bank 1 | 59.7% | 59.6% | 59.5% | 59.3% |
| FM Bank 2 | 60.2% | 60.0% | 60.8% | 60.7% |
| FM Bank 3 | 56.6% | 56.4% | 60.7% | 60.6% |
| Wave Terrain | 60.3% | 60.9% | 63.8% | 64.5% |
| String Machine | 56.8% | 57.1% | 68.9% | 69.5% |
| Chip Chord | 72.6% | 75.2% | 74.3% | 77.0% |
| Dual Wave | 69.3% | 70.0% | 80.1% | 80.9% |
| Wavefolder | 57.0% | 57.7% | 59.5% | 60.3% |
| 2-op FM | 55.0% | 55.4% | 58.7% | 59.2% |
| Formant | 67.7% | 68.3% | 70.5% | 71.2% |
| Harmonic | 59.7% | 60.1% | 72.8% | 73.5% |
| Wavetable | 43.3% | 43.5% | 72.1% | 72.9% |
| Chords | 44.2% | 44.4% | 74.9% | 75.6% |
| Speech | 63.1% | 64.1% | 58.1% | 60.8% |
| Grain Cloud | 51.4% | 51.7% | 58.1% | 58.6% |
| Filter Noise | 82.7% | 83.4% | 84.8% | 85.4% |
| Particles | 53.5% | 53.9% | 54.0% | 54.4% |
| String | 56.7% | 57.5% | 67.4% | 68.3% |
| Modal | 38.6% | 39.0% | 43.5% | 44.0% |
| Kick | 52.1% | 53.0% | 52.8% | 53.8% |
| Snare | 58.1% | 59.0% | 60.3% | 61.2% |
| Hi-hat | 62.2% | 63.2% | 66.4% | 67.5% |

[Download the 96 complete-voice timings](voice-benchmarks.csv).

### Engines on their own

These figures cover just the engine’s 12-frame render calls, before
the voice applies envelopes, the low-pass gate, limiting and mixing.

The engines alone used **42.66% less time** on average across the same 96 settings.
JamesOS was faster in **94 of 96 settings**. Both slower settings were direct calls to Harmonic.

| Controls | Outputs used | Original Plaits 1.2 | JamesOS Plaits | Time saved |
| --- | --- | ---: | ---: | ---: |
| Swept | OUT + AUX | 1.927 | 1.207 | **37.4%** |
| Swept | OUT only | 1.926 | 1.340 | **30.4%** |
| Held | OUT + AUX | 1.889 | 0.867 | **54.1%** |
| Held | OUT only | 1.890 | 0.963 | **49.1%** |
| **All settings** | | **1.908** | **1.094** | **42.7%** |

| Engine | Controls | Outputs used | Extra time |
| --- | --- | --- | ---: |
| Harmonic | Swept | OUT only | 85.6% |
| Harmonic | Held | OUT only | 19.8% |

In Harmonic, `ENGINE_SKIP_AUX` selects the slower
[single-sample loop](upstream/plaits/dsp/oscillator/harmonic_oscillator.h).
For 12-frame C++ calls, leave `EngineParameters::skip` at zero and pass both
buffers even if you only read OUT. This uses the faster loop that renders
two samples at a time. The complete voice already does this.

[Download the 96 engine timings](benchmarks.csv).

### What the figures cover

Both implementations play the same notes with the same controls.
**Held** fixes the pitch at MIDI note 48 and sets Harmonics, Timbre and
Morph halfway up. **Swept** moves the pitch between notes 36 and 84
while varying all three controls. Wavetable uses a narrower sweep on
both sides. Each model and setting carries equal weight. Savings compare
the mean render times before rounding.

Complete voices render 256-frame requests. OUT + AUX mixes the two signals
equally into one channel. OUT only uses the main signal. Plaits 1.2 renders
in 12-frame blocks. JamesOS can group work across several blocks while
preserving the same 12-frame control timing. This lets a complete voice
use less time per sample than calling the engine alone every 12 frames.

Both CSV files give times in nanoseconds per sample. The voice file also
gives cycles per sample. Its `jamesos_max_tile_us` column records the longest
64-frame interval in microseconds. The first of four intervals includes
rendering the full 256-frame request.

The original uses `-O2` with floating-point contraction disabled.
JamesOS uses its [FM-1 compiler settings](build/pi32v2.json).
The savings include both code and compiler optimisations.

## Sound

**Bit-identical** means every bit of each raw floating-point OUT and AUX
sample matches, including the sign of zero, and every 16-bit voice sample
matches. There is no rounding allowance. The reference is
[Mutable Instruments Plaits 1.2](https://github.com/pichenettes/eurorack/tree/f4cfa7697095a28d292bff758beb51deb49b5a86/plaits)
with [stmlib](https://github.com/pichenettes/stmlib/tree/e3bd7c9cc00e4364166f9905c0509b6ffd0535ec).

The clock, controls, trigger timing and random seed must agree. The FM-1
runs at 44.1 kHz. The same match holds with both sides at the module’s
nominal 48 kHz rate and 47,872.34 Hz tuning correction. The
[clock settings](tools/compare_original.py) apply to both implementations.

Harmonic and Modal follow the original 12-frame control timing. If you
turn OSC MIX all the way to one side and back, the oscillators and
filters on the other side have kept their place.

**Six-operator FM switching** is the one exception. The three banks share
one engine. In the original, another model can overwrite the 12 samples
FM has queued, causing a click when you return. JamesOS preserves them.
Only those first 12 frames can differ when you return from a model
outside the three banks. With that block preserved on both sides, the
switches match bit for bit too.

## Using it in a firmware

JamesOS mounts this source package at `firmware/plaits`. The drum kit lives
in the [JamesOS firmware](https://github.com/aarongrando/JamesOS) and uses
the drum and modal engines through their C++ headers.

1. Compile `plaits_c_api.cc` and all `.cc` files under `upstream/plaits/`
   and `upstream/stmlib/` as C++14. Add the package root and `upstream/` to
   the include path. Define `TEST` and `stmlib=plaits_stmlib`.
2. Include [the device profile](profiles/fm1_smk37.h) before any package
   header in every C and C++ translation unit. The profile reads the product
   flags from JamesOS. For compiler flags, run `python3 build/profile.py fm1` or
   `python3 build/profile.py smk37`.
3. The [default port](port/default/plaits_port.h) supplies a 44.1 kHz
   configuration with polyphony. To use your own, provide
   `plaits_port/plaits_port.h` beside the package directory or define
   `PLAITS_PORT_HEADER` as a quoted include path.
4. Apply the [build manifest](build/manifest.json) for source order,
   per-file optimisation levels, RAM sections and size limits. For R3,
   define `FM1_TOOLCHAIN_PI32V2_LLVM=1` and use the [pi32v2-llvm 23.1.8-4
   settings](build/pi32v2.json). For pi32v2-llvm 23.1.6 with the register
   pair fixes, use the [legacy settings](build/pi32v2-23.1.6.json).
   That compiler lacks `-pi32v2-enable-pair-sched`. Pass each listed
   source option separately after `-mllvm`. Apply the manifest’s `-Os`
   overrides in place of the DSP default `-O3`. Keep the additive engine's
   unroll threshold at 150 on FM-1 and 100 on SMK-37 Pro.
5. For the R3 instruction schedule used by JamesOS, compile each DSP
   source with `-save-temps=obj -mllvm -verify-machineinstrs`. Keep its
   assembly file beside the object, using the source stem for the assembly
   filename. Run the [scheduler](build/r3_schedule.py) before linking.
   For example, with `additive_engine.s` in the object directory, run
   `python3 build/r3_schedule.py /path/to/llvm/bin additive_engine.o additive_engine`.
   The script uses pi32v2 LLVM's Clang and llvm-objdump, checks instruction
   dependencies and replaces the object in place. Leave Python assertions
   enabled. Skip this step for other architectures.
6. After clearing the audio pool, call `fm1_plaits_waves_init(&crc)` once
   with a `uint32_t crc` before starting audio. A zero return indicates
   failure. Use [the C interface](plaits_c_api.h) to initialise each voice,
   start a note and render audio.

On R3, place the eight FM operator callbacks and the two feedback loops
(`RenderLoop<2>` and `RenderLoop<3>`) in audio RAM. Their definitions are in
[operator.h](upstream/plaits/dsp/fm/operator.h). Include `.pool*` in the audio
pool and keep `.pool.fm1_sine_pairs` aligned to 4,096 bytes. The FM-1 profile
uses the space before that boundary for `.pool.fm1_linear`. Initialise these
tables with the other wave data before audio starts.

When calling the C++ engines directly, supply both output buffers even if
you only read one. On other processors, disable floating-point contraction
and reassociation to preserve the original rounding order.

On FM-1 and SMK-37 Pro, `FM1_SIX_OP_PACK_BANKS=1` stores the 96 six-operator factory
patches in three indexed banks and expands each patch when first selected.
Standalone builds default to the original banks. If you edit
the factory patches in `upstream/plaits/resources.cc`, regenerate the index
with `python3 tools/pack_fm_banks.py --write`.

The integrated waves are included in packed form. If you edit the wave
samples in `upstream/plaits/resources.cc`, regenerate the packed data with
`python3 tools/pack_plaits_waves.py --generate`.

## Licence

The package as a whole is distributed under the GNU General Public License,
version 3 only ([LICENSE](LICENSE)), the licence of JamesOS.

Plaits and stmlib retain their MIT notices
([Plaits](upstream/MIT-LICENSE.txt), [stmlib](upstream/stmlib/LICENSE)).
The interface and build files marked MIT retain that licence. Each file's
own notice says which licence applies.
