# JamesOS Plaits

The 24 Plaits engines and stmlib by Emilie Gillet, adapted for the pi32v2
processor in the FM-1 and SMK-37 Pro. The C interface handles voice state,
integer controls, resampling and 16-bit audio.

[Performance](#performance-on-the-unit) · [Sound](#sound) · [Firmware integration](#using-it-in-a-firmware) · [Licence](#licence)

## Performance on the unit

At **396 MHz** on the FM-1, JamesOS Plaits uses **36.38% less render time**
than original Plaits 1.2 with the controls moving and **45.69% less** with
them held. Both figures include OUT and AUX across all 24 engines.

### Render time across all 24 engines

Both versions run at **396 MHz** with a **44.1 kHz** sample rate. Each total
is the sum of 24 engine times in **µs per output sample**. Lower is better.

| Controls | Outputs used | Original Plaits 1.2 · 396 MHz | JamesOS Plaits · 396 MHz | Time saved |
| --- | --- | ---: | ---: | ---: |
| Swept | Both | 46.250 | **29.423** | 36.38% |
| Swept | Main only | 46.236 | **24.781** | 46.40% |
| Held | Both | 45.341 | **24.625** | 45.69% |
| Held | Main only | 45.356 | **20.658** | 54.45% |

Original Plaits always computes both signals. When a voice uses only OUT,
JamesOS can skip work specific to AUX. These figures cover synthesis.
Voice allocation, resampling, mixing and effects also take processor time.

### Per engine

Render time saved by JamesOS compared with original Plaits 1.2 at 396 MHz.
[Download the times for both versions in ns per sample](benchmarks.csv).

| Engine | Swept · both | Swept · main only | Held · both | Held · main only |
| --- | ---: | ---: | ---: | ---: |
| Analog VCF | 34.2% | 34.2% | 46.7% | 46.7% |
| Phase Distortion | 49.2% | 67.2% | 53.7% | 69.6% |
| FM Bank 1 | 36.8% | 36.8% | 35.1% | 35.1% |
| FM Bank 2 | 37.8% | 37.8% | 38.4% | 38.4% |
| FM Bank 3 | 32.8% | 32.8% | 39.2% | 39.1% |
| Wave Terrain | 43.6% | 47.7% | 45.4% | 50.1% |
| String Machine | 35.5% | 39.4% | 57.9% | 57.8% |
| Chip Chord | 26.4% | 57.1% | 30.4% | 60.8% |
| Dual Wave | 42.1% | 69.4% | 57.2% | 76.9% |
| Wavefolder | 22.2% | 45.7% | 24.7% | 47.4% |
| 2-op FM | 36.3% | 54.1% | 38.6% | 56.1% |
| Formant | 26.0% | 63.8% | 48.5% | 73.3% |
| Harmonic | 42.7% | 50.6% | 62.3% | 68.6% |
| Wavetable | 17.5% | 17.4% | 39.4% | 39.1% |
| Chords | 20.5% | 20.4% | 38.2% | 38.2% |
| Speech | 42.9% | 42.9% | 18.1% | 18.0% |
| Grain Cloud | 28.2% | 33.1% | 30.5% | 35.5% |
| Filter Noise | 66.2% | 66.2% | 83.8% | 83.8% |
| Particles | 46.8% | 46.7% | 46.6% | 46.6% |
| String | 39.1% | 39.0% | 45.1% | 45.2% |
| Modal | 22.2% | 22.2% | 45.3% | 45.3% |
| Kick | 21.5% | 61.8% | 21.3% | 61.2% |
| Snare | 37.9% | 64.5% | 45.0% | 68.5% |
| Hi-hat | 38.0% | 71.9% | 42.0% | 74.1% |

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
   header in every C and C++ translation unit. Both products use the same
   profile. For compiler flags, run `python3 build/profile.py fm1` or
   `python3 build/profile.py smk37`.
3. The [default port](port/default/plaits_port.h) supplies a 44.1 kHz
   configuration with polyphony. To use your own, provide
   `plaits_port/plaits_port.h` beside the package directory or define
   `PLAITS_PORT_HEADER` as a quoted include path.
4. Apply the [build manifest](build/manifest.json) for source order,
   per-file optimisation levels, RAM sections and size limits. For
   pi32v2-llvm on R3, define `FM1_TOOLCHAIN_PI32V2_LLVM=1` and use the
   [DSP settings](build/pi32v2.json). Pass each listed source option
   separately after `-mllvm`. Use the manifest’s `-Os` overrides in place
   of the DSP default `-O3`. Keep the additive engine's unroll threshold
   at 150 on FM-1 and 100 on SMK-37 Pro.
5. After clearing the audio pool, call `fm1_plaits_waves_init(&crc)` once
   with a `uint32_t crc` before starting audio. A zero return indicates
   failure. Use [the C interface](plaits_c_api.h) to initialise each voice,
   start a note and render audio.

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
