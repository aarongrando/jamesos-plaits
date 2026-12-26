# JamesOS Plaits

The 24 Plaits engines and stmlib by Emilie Gillet, adapted for the pi32v2
processor in the FM-1 and SMK-37 Pro. The C interface handles voice state,
integer controls, resampling and 16-bit audio.

[Performance](#performance-on-the-unit) · [Sound](#sound) · [Firmware integration](#using-it-in-a-firmware) · [Licence](#licence)

## Performance on the unit

On the M-VAVE FM-1, JamesOS Plaits uses **51.4% less render time** on
average than the original **Mutable Instruments Plaits 1.2** engines.
With both outputs in use, JamesOS saves **38.4%** while the controls move
and **55.4%** while they stay fixed.

### Render time across all 24 engines

Both versions run on the FM-1 at **396 MHz** and **44.1 kHz**. The table
shows the mean time for one engine in **microseconds per sample**.
Lower is better.

| Controls | Outputs used | Original Plaits 1.2 | JamesOS Plaits | Time saved |
| --- | --- | ---: | ---: | ---: |
| Swept | OUT + AUX | 1.927 | 1.187 | **38.4%** |
| Swept | OUT only | 1.926 | 0.995 | **48.3%** |
| Held | OUT + AUX | 1.889 | 0.843 | **55.4%** |
| Held | OUT only | 1.890 | 0.682 | **63.9%** |
| **All settings** | | **1.908** | **0.927** | **51.4%** |

Original Plaits computes both signals every time. When OSC MIX uses only
OUT, JamesOS can skip work specific to AUX.

### Per engine

The table shows render time saved over Mutable Instruments Plaits 1.2.
JamesOS took less time in **95 of 96 cases**. With swept controls and
both outputs, Wavefolder took **12.4% longer**.

| Engine | Swept · OUT + AUX | Swept · OUT only | Held · OUT + AUX | Held · OUT only |
| --- | ---: | ---: | ---: | ---: |
| Analog VCF | 28.8% | 28.8% | 52.5% | 57.4% |
| Phase Distortion | 47.0% | 66.5% | 67.7% | 78.4% |
| FM Bank 1 | 42.2% | 42.2% | 42.0% | 42.0% |
| FM Bank 2 | 42.9% | 42.9% | 44.1% | 44.1% |
| FM Bank 3 | 40.1% | 40.0% | 43.4% | 43.4% |
| Wave Terrain | 23.9% | 28.1% | 50.0% | 55.2% |
| String Machine | 38.4% | 42.8% | 73.4% | 73.3% |
| Chip Chord | 40.6% | 62.1% | 44.2% | 65.8% |
| Dual Wave | 32.5% | 64.8% | 58.3% | 77.0% |
| Wavefolder | -12.4% | 20.1% | 28.6% | 53.9% |
| 2-op FM | 24.1% | 41.5% | 48.0% | 61.5% |
| Formant | 35.7% | 65.4% | 53.8% | 76.0% |
| Harmonic | 51.4% | 56.5% | 58.6% | 63.6% |
| Wavetable | 28.4% | 29.7% | 78.7% | 80.0% |
| Chords | 24.9% | 24.9% | 65.8% | 65.8% |
| Speech | 46.0% | 45.9% | 16.6% | 16.7% |
| Grain Cloud | 24.4% | 32.4% | 59.0% | 71.2% |
| Filter Noise | 69.1% | 69.1% | 84.9% | 84.9% |
| Particles | 55.2% | 55.2% | 55.7% | 55.7% |
| String | 43.1% | 43.0% | 58.1% | 58.1% |
| Modal | 41.6% | 41.7% | 60.9% | 60.8% |
| Kick | 23.4% | 62.9% | 23.5% | 62.6% |
| Snare | 40.1% | 65.3% | 53.6% | 76.1% |
| Hi-hat | 38.6% | 71.7% | 42.3% | 73.9% |

[Download both sets of engine timings in nanoseconds per sample](benchmarks.csv).

### What the figures cover

Both implementations run the same notes and control sweeps. **Held** keeps
pitch at MIDI note 48 with Harmonics, Timbre and Morph halfway up. **Swept**
varies all three controls while the pitch moves between MIDI notes 36 and 84.
Each engine and setting has equal weight. Savings compare the mean times
before rounding.

The figures cover synthesis in 12-frame intervals. The original engines
are configured for 44.1 kHz and compiled with `-O2` and floating-point
contraction disabled. JamesOS uses its [FM-1 compiler settings](build/pi32v2.json).
The comparison includes both engine and compiler optimisations.

### Complete JamesOS voices

A [complete JamesOS voice](voice-benchmarks.csv) averages **319.1 cycles
per sample** in 256-frame requests. This includes the low-pass gate,
limiting, output mixing and sample conversion. The voice can process
longer runs between control updates. Its timings are separate from the
engine comparison above.

Each request spans four 64-frame intervals. The first includes rendering
all 256 frames. The `max_tile_us` column gives the longest interval in
microseconds.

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
