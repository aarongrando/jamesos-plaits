# JamesOS Plaits

The 24 Plaits engines and stmlib by Emilie Gillet, adapted for the pi32v2
processor in the FM-1 and SMK-37 Pro. The C interface handles voice state,
integer controls, resampling and 16-bit audio.

[Performance](#performance-on-the-unit) · [Sound](#sound) · [Firmware integration](#using-it-in-a-firmware) · [Licence](#licence)

## Performance on the unit

At 396 MHz, the 24 engines together take **36.27% less render time with
controls moving** and **33.99% less with controls held** than the
[previous JamesOS package](https://github.com/aarongrando/jamesos-plaits/tree/68ce7c4f17a94e35aad830a01ccc5660ccb93fbd)
at the same clock, with both outputs active.

### Render time across all 24 engines

Values are sums of per-engine times in **µs per output sample** at 44.1 kHz.
Lower is better. The totals cover synthesis only. Voice allocation, resampling,
mixing and effects also use processor time, so these percentages do not
translate directly into extra voices.

| Controls | Outputs | JamesOS `68ce7c4` · 396 MHz | JamesOS now · 396 MHz | Time saved |
| --- | --- | ---: | ---: | ---: |
| Swept | Both | 46.168 | **29.423** | 36.27% |
| Swept | Main only | 39.058 | **24.781** | 36.55% |
| Held | Both | 37.303 | **24.625** | 33.99% |
| Held | Main only | 31.853 | **20.658** | 35.15% |

With **main only**, the firmware reads OUT and can skip work used solely by
AUX. The largest individual savings with both outputs and moving controls
come from Filter Noise, Harmonic and Modal.

### Comparison with official Plaits 1.2

This comparison includes the clock difference as well as the code changes.
Official Plaits computes both signals even when only OUT is used.

| Controls | Outputs used | Official · 360 MHz | JamesOS · 396 MHz | Time saved |
| --- | --- | ---: | ---: | ---: |
| Swept | Both | 50.840 | 29.423 | 42.13% |
| Swept | Main only | 50.816 | 24.781 | 51.23% |
| Held | Both | 49.823 | 24.625 | 50.58% |
| Held | Main only | 49.832 | 20.658 | 58.55% |

### Per engine

Times below are **ns per output sample**. JamesOS uses 396 MHz. The JamesOS
columns without “Main only” include both outputs. Official Plaits uses
360 MHz and both outputs.
[Download all four comparisons as CSV](benchmarks.csv).

| Engine | Official swept | JamesOS swept | Main only swept | Official held | JamesOS held | Main only held |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Analog VCF | 1,613 | 971 | 972 | 1,590 | 776 | 776 |
| Phase Distortion | 2,261 | 1,047 | 674 | 2,234 | 941 | 618 |
| FM Bank 1 | 2,426 | 1,388 | 1,388 | 2,445 | 1,437 | 1,436 |
| FM Bank 2 | 2,457 | 1,382 | 1,382 | 2,395 | 1,338 | 1,338 |
| FM Bank 3 | 2,437 | 1,482 | 1,482 | 2,396 | 1,320 | 1,320 |
| Wave Terrain | 2,098 | 1,083 | 1,005 | 1,938 | 977 | 894 |
| String Machine | 2,568 | 1,507 | 1,416 | 2,520 | 965 | 967 |
| Chip Chord | 591 | 394 | 230 | 587 | 370 | 209 |
| Dual Wave | 1,819 | 954 | 503 | 1,764 | 682 | 369 |
| Wavefolder | 1,089 | 771 | 539 | 1,070 | 735 | 513 |
| 2-op FM | 2,072 | 1,199 | 863 | 2,056 | 1,145 | 819 |
| Formant | 1,938 | 1,311 | 642 | 2,027 | 956 | 498 |
| Harmonic | 2,842 | 1,481 | 1,276 | 2,826 | 970 | 807 |
| Wavetable | 1,689 | 1,266 | 1,266 | 1,661 | 916 | 919 |
| Chords | 2,047 | 1,478 | 1,479 | 2,319 | 1,302 | 1,302 |
| Speech | 1,267 | 662 | 663 | 459 | 344 | 345 |
| Grain Cloud | 2,003 | 1,301 | 1,210 | 2,002 | 1,261 | 1,169 |
| Filter Noise | 2,885 | 889 | 889 | 2,867 | 423 | 424 |
| Particles | 2,358 | 1,150 | 1,150 | 2,322 | 1,136 | 1,137 |
| String | 2,642 | 1,471 | 1,471 | 2,674 | 1,337 | 1,338 |
| Modal | 3,198 | 2,266 | 2,265 | 3,181 | 1,586 | 1,586 |
| Kick | 1,899 | 1,354 | 659 | 1,884 | 1,348 | 664 |
| Snare | 2,527 | 1,427 | 816 | 2,528 | 1,262 | 723 |
| Hi-hat | 2,115 | 1,190 | 539 | 2,078 | 1,097 | 489 |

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
