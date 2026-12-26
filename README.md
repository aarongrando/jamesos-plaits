# JamesOS Plaits

The 24 Plaits engines and stmlib by Emilie Gillet, adapted for the pi32v2
processor in the FM-1 and SMK-37 Pro. The C interface handles voice state,
integer controls, resampling and 16-bit audio.

[Performance](#performance-on-the-unit) · [Sound](#sound) · [Firmware integration](#using-it-in-a-firmware) · [Licence](#licence)

## Performance on the unit

On the FM-1 at **396 MHz** and **44.1 kHz**, rendering one Plaits voice
takes **11.8% less time** in `aca766c` than in `a3cda75`. The average
fell from **361.7 to 319.1 cycles per sample** across 24 engines and
four settings per engine. Both the median render time and the longest
timed interval fell in all 96 cases.

### Render time across all 24 engines

The table shows mean CPU cycles per output sample. Lower is better.
With OSC MIX centred, the voice mixes OUT and AUX. With OSC MIX at
zero, it uses OUT alone.

| Controls | Outputs used | [`05905f4`](https://github.com/aarongrando/jamesos-plaits/tree/05905f442f499fa6587dab13fb6f07c934b90766) | [`a3cda75`](https://github.com/aarongrando/jamesos-plaits/tree/a3cda75e9213752ab242a27545dfb8297a8f0f07) | [`aca766c`](https://github.com/aarongrando/jamesos-plaits/tree/aca766cf615820a64138747f82078384f89a7fd5) | Saved vs `a3cda75` |
| --- | --- | ---: | ---: | ---: | ---: |
| Swept | Both | 576.0 | 445.0 | 399.5 | 10.2% |
| Swept | Main only | 455.5 | 355.5 | 317.3 | 10.8% |
| Held | Both | 524.1 | 364.4 | 317.5 | 12.9% |
| Held | Main only | 410.4 | 281.7 | 242.1 | 14.1% |
| **All cases** |  | **491.5** | **361.7** | **319.1** | **11.8%** |

Both `a3cda75` and `aca766c` use pi32v2 LLVM 23.1.8-4. The **35.1%**
saving over `05905f4` includes the change from LLVM 23.1.6 with the
register pair fixes.

### Per engine

Time saved by `aca766c` compared with `a3cda75`. The last column
compares each engine’s mean render time across the four settings.
Dual Wave had the largest percentage drop at **30.3%**.

| Engine | Swept · both | Swept · main only | Held · both | Held · main only | Overall |
| --- | ---: | ---: | ---: | ---: | ---: |
| Analog VCF | 12.1% | 13.8% | 17.5% | 22.0% | **16.0%** |
| Phase Distortion | 12.3% | 11.7% | 15.1% | 13.6% | **13.2%** |
| FM Bank 1 | 2.9% | 2.9% | 3.7% | 3.7% | **3.3%** |
| FM Bank 2 | 3.3% | 3.2% | 3.8% | 4.1% | **3.6%** |
| FM Bank 3 | 2.5% | 2.5% | 3.1% | 3.0% | **2.8%** |
| Wave Terrain | 4.1% | 4.6% | 6.6% | 7.9% | **5.7%** |
| String Machine | 16.2% | 19.4% | 29.2% | 36.6% | **23.2%** |
| Chip Chord | 4.8% | 6.7% | 4.5% | 7.0% | **5.5%** |
| Dual Wave | 24.3% | 25.7% | 37.5% | 37.6% | **30.3%** |
| Wavefolder | 10.7% | 13.6% | 13.4% | 17.1% | **13.2%** |
| 2-op FM | 3.4% | 5.0% | 11.5% | 11.5% | **7.8%** |
| Formant | 10.2% | 7.8% | 6.1% | 10.7% | **8.6%** |
| Harmonic | 17.2% | 14.4% | 24.0% | 18.1% | **18.3%** |
| Wavetable | 1.7% | 1.7% | 16.9% | 21.9% | **5.6%** |
| Chords | 9.4% | 9.6% | 24.6% | 26.6% | **15.0%** |
| Speech | 14.1% | 14.9% | 9.6% | 10.0% | **12.7%** |
| Grain Cloud | 22.0% | 26.1% | 20.0% | 27.6% | **23.6%** |
| Filter Noise | 22.0% | 19.0% | 24.5% | 22.6% | **22.1%** |
| Particles | 21.9% | 22.8% | 23.8% | 24.9% | **23.3%** |
| String | 1.7% | 1.5% | 2.1% | 2.0% | **1.8%** |
| Modal | 13.1% | 13.3% | 10.6% | 10.7% | **12.2%** |
| Kick | 6.7% | 7.4% | 8.2% | 9.1% | **7.7%** |
| Snare | 6.9% | 9.1% | 8.9% | 12.5% | **8.8%** |
| Hi-hat | 6.0% | 11.9% | 7.5% | 14.2% | **8.6%** |

[Download all 96 cases](benchmarks.csv) in cycles and nanoseconds per
sample, with the longest timed interval for each case in microseconds.

### What the figures cover

The timings cover one voice in 256-frame requests, including note events,
synthesis, the low-pass gate, limiting, output mixing and sample conversion.
They exclude track mixing and effects.

- **Held** uses MIDI note 48 with Harmonics, Timbre and Morph halfway up.
- **Swept** varies all three controls while pitch moves between MIDI notes 36 and 84.

Each case uses the median of three runs. Each run starts with 3,072
warm-up samples followed by 24,576 timed samples. The tables weight each
case equally and calculate savings from the unrounded means.

A 24 MHz timer measures four 64-frame intervals per request. The first
interval includes rendering all 256 frames. Each interval also includes
converting 64 samples to floating point. The CSV’s `max_tile_us` columns
give the longest interval across all three runs.

The earlier [comparison with original Plaits 1.2](https://github.com/aarongrando/jamesos-plaits/blob/e1a05337217a17c0892793acca19df44e094c4e7/README.md#performance-on-the-unit)
and its [CSV](https://github.com/aarongrando/jamesos-plaits/blob/e1a05337217a17c0892793acca19df44e094c4e7/benchmarks.csv)
cover the synthesis engines alone. Those times exclude the voice’s output
stage and cannot be compared directly with the figures above.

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
