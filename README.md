# JamesOS Plaits

The 24 Plaits engines and stmlib by Emilie Gillet, adapted for the pi32v2
processor in the FM-1 and SMK-37 Pro. The C interface handles voice state,
integer controls, resampling and 16-bit audio.

[Performance](#performance-on-the-unit) · [Sound](#sound) · [Firmware integration](#using-it-in-a-firmware) · [Licence](#licence)

## Performance on the unit

At **396 MHz** on the FM-1, JamesOS Plaits uses **41.00% less render time**
than original Plaits 1.2 with the controls moving and **51.46% less** with
them held. Both figures include OUT and AUX across all 24 engines.

### Render time across all 24 engines

Both versions run at **396 MHz** with a **44.1 kHz** sample rate. Each total
is the sum of 24 engine times in **µs per output sample**. Lower is better.

| Controls | Outputs used | Original Plaits 1.2 · 396 MHz | JamesOS Plaits · 396 MHz | Time saved |
| --- | --- | ---: | ---: | ---: |
| Swept | Both | 46.250 | **27.287** | 41.00% |
| Swept | Main only | 46.236 | **22.874** | 50.53% |
| Held | Both | 45.341 | **22.009** | 51.46% |
| Held | Main only | 45.356 | **18.346** | 59.55% |

Original Plaits always computes both signals. When a voice uses only OUT,
JamesOS can skip work specific to AUX. These figures cover synthesis.
Voice allocation, resampling, mixing and effects also take processor time.

### Per engine

Render time saved by JamesOS compared with original Plaits 1.2 at 396 MHz.
[Download the times for both versions in ns per sample](benchmarks.csv).

| Engine | Swept · both | Swept · main only | Held · both | Held · main only |
| --- | ---: | ---: | ---: | ---: |
| Analog VCF | 38.1% | 38.1% | 54.5% | 54.5% |
| Phase Distortion | 51.2% | 68.3% | 61.7% | 74.7% |
| FM Bank 1 | 42.4% | 42.4% | 41.6% | 41.6% |
| FM Bank 2 | 42.9% | 42.9% | 44.0% | 44.0% |
| FM Bank 3 | 40.0% | 40.0% | 43.8% | 43.7% |
| Wave Terrain | 45.3% | 50.1% | 49.8% | 55.0% |
| String Machine | 41.9% | 45.4% | 66.3% | 66.1% |
| Chip Chord | 39.9% | 61.9% | 43.5% | 65.6% |
| Dual Wave | 45.5% | 70.5% | 65.1% | 79.4% |
| Wavefolder | 27.2% | 50.5% | 29.7% | 52.5% |
| 2-op FM | 41.4% | 56.3% | 43.8% | 58.2% |
| Formant | 31.3% | 65.8% | 55.0% | 75.8% |
| Harmonic | 45.1% | 53.0% | 64.7% | 71.9% |
| Wavetable | 23.1% | 23.0% | 42.8% | 42.7% |
| Chords | 29.0% | 28.9% | 54.1% | 54.2% |
| Speech | 47.0% | 47.0% | 19.2% | 19.2% |
| Grain Cloud | 35.9% | 43.3% | 37.5% | 44.9% |
| Filter Noise | 67.6% | 67.7% | 84.3% | 84.3% |
| Particles | 48.9% | 48.9% | 48.8% | 48.8% |
| String | 44.0% | 44.0% | 55.3% | 55.3% |
| Modal | 30.7% | 30.7% | 52.5% | 52.5% |
| Kick | 23.0% | 62.4% | 23.0% | 62.1% |
| Snare | 42.5% | 67.3% | 49.4% | 71.2% |
| Hi-hat | 38.9% | 72.3% | 42.7% | 74.5% |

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
