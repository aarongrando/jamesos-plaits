# JamesOS Plaits

The 24 Plaits engines and stmlib by Emilie Gillet, adapted for the pi32v2
processor in the FM-1 and SMK-37 Pro. The C interface handles voice state,
integer controls, resampling and 16-bit audio.

[Performance](#performance-on-the-unit) · [Sound](#sound) · [Firmware integration](#using-it-in-a-firmware) · [Licence](#licence)

## Performance on the unit

On the M-VAVE FM-1, a complete JamesOS Plaits voice uses **65.5% less
render time** on average than the complete **Mutable Instruments Plaits 1.2**
voice. The 24 engines on their own use **51.4% less**.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="charts/savings-dark.svg">
  <img src="charts/savings-light.svg" width="640" alt="Time saved against the original Plaits 1.2. Speed work begins on Nov 14 at 0%. Whole voice, calculated: 9% on Nov 18, 14% on Nov 22 and 20% on Nov 25. Measured: 20% in JamesOS 1.0 on Nov 30, 47% on Dec 13, 61% on Dec 22 and 65.5% on Dec 26. Engine only: 16% on Nov 30 and 51.4% on Dec 26. Models used: Fable 5.2 with Opus 5.5 and Sonnet 5.5, released Nov 9; GPT-6.2 Astra with GPT-6.1 Terra, released Nov 17; GPT-6.3 Astra, released Dec 11; Opus 5.6, released Dec 21.">
</picture>

Speed work on Plaits began on November 14, 2026, from code about as fast as
the original. The first jump came overnight on November 17–18. Hollow points
are calculated from the compiled code. Solid points are measured on the FM-1.
Here and in the next chart, the GPT models up to December 13 are a best
recollection.

### Round by round

Each bar shows how much of the original's time one round of optimisation
removed, with the AI models used. The rounds add up to the combined saving
before rounding.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="charts/rounds-dark.svg">
  <img src="charts/rounds-light.svg" width="640" alt="What each round removed from the original’s time. Nov 18, GPT-6.2 Astra + GPT-6.1 Terra: 8.8%; Nov 22, Opus 5.5 + Sonnet 5.5: 5.0%; Nov 25, Fable 5.2 + Opus 5.5: 6.1%; Dec 12–13, GPT-6.3 Astra: 26.9%; Dec 22, Opus 5.6: 14.2%; Dec 26, GPT-6.3 Astra + Opus 5.6: 4.5%; combined 65.5%, from 924 to 319 cycles per sample. The steps within November are calculated.">
</picture>

### Complete voices

A complete voice is the engine with its envelopes, low-pass gate, limiter,
output mixing and 16-bit conversion. Both versions run on the FM-1 at
**396 MHz** and **44.1 kHz**. The table shows the mean time for one voice in
**microseconds per sample**. Lower is better.

| Controls | Outputs used | Original Plaits 1.2 | JamesOS Plaits | Time saved |
| --- | --- | ---: | ---: | ---: |
| Swept | OUT + AUX | 2.363 | 1.009 | **57.3%** |
| Swept | OUT only | 2.331 | 0.801 | **65.6%** |
| Held | OUT + AUX | 2.336 | 0.802 | **65.7%** |
| Held | OUT only | 2.304 | 0.611 | **73.5%** |
| **All settings** | | **2.333** | **0.806** | **65.5%** |

Original Plaits computes both signals every time. When OSC MIX uses only
OUT, JamesOS can skip work specific to AUX.

### Per engine

The chart averages the four settings for each engine. Bar length is the time
a complete voice takes.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="charts/engines-dark.svg">
  <img src="charts/engines-light.svg" width="640" alt="Time saved in each engine’s voice. Filter Noise 85%, Dual Wave 84%, Phase Distortion 79%, Snare 73%, Analog VCF 72%, Harmonic 72%, String Machine 69%, Hi-hat 68%, Formant 67%, Particles 67%, Wavefolder 66%, Wavetable 64%, Speech 64%, 2-op FM 63%, Grain Cloud 63%, Chip Chord 63%, Chords 63%, String 62%, Wave Terrain 61%, Kick 58%, Modal 54%, FM Bank 2 50%, FM Bank 1 49%, FM Bank 3 49%.">
</picture>

The table shows the time a complete voice saves over Mutable Instruments
Plaits 1.2 in each setting. JamesOS took less time in all 96 cases.

| Engine | Swept · OUT + AUX | Swept · OUT only | Held · OUT + AUX | Held · OUT only |
| --- | ---: | ---: | ---: | ---: |
| Analog VCF | 66.7% | 72.7% | 71.6% | 78.4% |
| Phase Distortion | 71.0% | 83.1% | 76.4% | 84.9% |
| FM Bank 1 | 49.5% | 49.3% | 49.0% | 48.8% |
| FM Bank 2 | 50.2% | 49.9% | 50.9% | 50.8% |
| FM Bank 3 | 47.4% | 47.2% | 50.5% | 50.2% |
| Wave Terrain | 55.4% | 61.4% | 60.1% | 66.6% |
| String Machine | 56.5% | 61.9% | 77.1% | 82.7% |
| Chip Chord | 54.1% | 70.9% | 55.1% | 71.7% |
| Dual Wave | 74.4% | 87.9% | 84.3% | 91.4% |
| Wavefolder | 55.7% | 73.3% | 58.9% | 75.7% |
| 2-op FM | 53.8% | 68.6% | 58.5% | 71.4% |
| Formant | 53.6% | 76.3% | 61.0% | 78.4% |
| Harmonic | 63.6% | 69.5% | 75.4% | 79.9% |
| Wavetable | 41.1% | 44.5% | 84.1% | 88.2% |
| Chords | 43.8% | 45.8% | 77.4% | 79.7% |
| Speech | 65.7% | 68.2% | 55.3% | 57.9% |
| Grain Cloud | 53.4% | 61.6% | 62.4% | 73.9% |
| Filter Noise | 82.5% | 85.9% | 84.1% | 87.4% |
| Particles | 65.9% | 67.8% | 66.8% | 68.7% |
| String | 57.1% | 57.8% | 65.6% | 66.4% |
| Modal | 45.3% | 45.8% | 63.0% | 63.7% |
| Kick | 42.5% | 73.2% | 42.5% | 72.9% |
| Snare | 61.4% | 80.8% | 64.7% | 83.7% |
| Hi-hat | 54.1% | 81.4% | 56.1% | 82.0% |

[Download both sets of voice timings](voice-benchmarks.csv).

### Engines on their own

These times leave out everything after the engine. JamesOS took less time in
**95 of 96 cases**. With swept controls and both outputs, the Wavefolder
engine took **12.4% longer**.

| Controls | Outputs used | Original Plaits 1.2 | JamesOS Plaits | Time saved |
| --- | --- | ---: | ---: | ---: |
| Swept | OUT + AUX | 1.927 | 1.187 | **38.4%** |
| Swept | OUT only | 1.926 | 0.995 | **48.3%** |
| Held | OUT + AUX | 1.889 | 0.843 | **55.4%** |
| Held | OUT only | 1.890 | 0.682 | **63.9%** |
| **All settings** | | **1.908** | **0.927** | **51.4%** |

[Download both sets of engine timings in nanoseconds per sample](benchmarks.csv).

### What the figures cover

Both implementations run the same notes and control sweeps. **Held** keeps
pitch at MIDI note 48 with Harmonics, Timbre and Morph halfway up. **Swept**
varies all three controls while the pitch moves between MIDI notes 36 and 84.
Each engine and setting has equal weight. Savings compare the mean times
before rounding.

Complete voices are timed over requests of 256 frames, with the same mix of
OUT and AUX to one channel. The original renders in its own 12-frame blocks.
JamesOS can render longer runs between control updates. Engines on their own
are timed in 12-frame intervals.

The original is configured for 44.1 kHz and compiled with `-O2` and
floating-point contraction disabled. JamesOS uses its [FM-1 compiler
settings](build/pi32v2.json). The comparison includes both code and compiler
optimisations.

In the voice timings, `jamesos_max_tile_us` is the longest of the four
64-frame intervals in a request, in microseconds. The first interval includes
rendering all 256 frames.

## Sound

JamesOS uses 24-sample chunks for Harmonic and Modal. Their waveforms
can differ from official Plaits, especially when the controls move. If you
need close agreement with the original, start with those two engines.
The [waveform comparison with official Plaits](https://github.com/aarongrando/jamesos-plaits/blob/b18ebb2646a200a75f39ee1b0c7b5fecd0066d78/README.md#sound)
describes the differences in the earlier JamesOS package.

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

To compare the default DSP settings with a JamesOS checkout, run
`JAMESOS_ROOT=/path/to/JamesOS python3 tools/test_pi32v2.py`. When Plaits
is mounted at `firmware/plaits`, the comparison finds JamesOS automatically.
It reads the firmware's build script and needs no cross-compiler.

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
