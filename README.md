# JamesOS Plaits

The Plaits sound engines as JamesOS runs them on the FM-1 and the SMK-37 Pro:
Emilie Gillet's Plaits and stmlib, reworked for these units' CPU (pi32v2, two
cores, code run from flash with a small RAM-code area), plus the C interface
JamesOS calls.

This repository is the only place this code is edited. JamesOS mounts it as a
git submodule at `firmware/plaits` and compiles the sources itself, with its
own flags; nothing is prebuilt. Because JamesOS links without link-time
optimisation, compiling from here gives the same machine code as when the
files lived in the JamesOS tree.

## Contents

| Path | What |
| --- | --- |
| `plaits_c_api.h`, `plaits_c_api.cc` | The voice interface: integer controls in, 16-bit audio out, the resampler to the unit's output rate, the compact state used by polyphony. |
| `upstream/plaits/`, `upstream/stmlib/` | The engines (24 models) and their DSP library. |
| `upstream/plaits_config.h` | Compile-time switches and their defaults. |
| `upstream/plaits_host.h` | Selects the port header (below). |
| `port/default/plaits_port.h` | Default port: an FM-1 with polyphony, 44.1 kHz, no diagnostics. |
| `build/manifest.json` | Per-file build policy: which units are compiled for size, RAM-code limits, linker sections. |
| `profiles/fm1_smk37.h` | Device profile: the engine switches the FM-1 and the SMK-37 Pro are built with. |
| `build/profiles.json` | Which profile header each unit uses. |
| `build/profile.py` | Prints a profile as `-D` flags or as `--define` arguments, for build systems that cannot include the header. |

The drum kit (`plaits_kit_c_api`) is not here. It is written against JamesOS's
sound structure and lives in JamesOS at `firmware/plaits_kit/`; it uses the
drum and modal engines of this package through their C++ headers.

## Using it in a firmware

1. Add the repository as a submodule (JamesOS: `firmware/plaits`).
2. Compile `plaits_c_api.cc` and every `.cc` under `upstream/plaits` and
   `upstream/stmlib` as C++ with `-DTEST -Dstmlib=plaits_stmlib`, include
   directories the package root and `upstream/`.
3. Provide a port header if the defaults do not fit: either a directory
   `plaits_port/` beside the mount point holding `plaits_port.h`, or
   `-DPLAITS_PORT_HEADER='"..."'`. `port/default/plaits_port.h` lists what it
   must define.
4. On a device, place the sections named in `build/manifest.json` in RAM and
   apply its per-file optimisation levels. Call `fm1_plaits_waves_init()` once
   at start-up before any voice renders.

5. Include the unit's profile header before any package header in every C
   and C++ unit that uses the package. JamesOS does it in `firmware/product.h`
   for its instrument build. From JamesOS 1.0 the FM-1 and the SMK-37 Pro use
   the same profile, `profiles/fm1_smk37.h`. To change a switch for the units,
   edit that file. `python3 build/profile.py fm1` prints the same set as `-D`
   flags.

## Performance on the unit

Measured on an FM-1 on 30 Nov 2026, package commit 68ce7c4, against official
Plaits 1.2 built for the same unit. Times are nanoseconds per output sample;
lower is better. The percentages compare with official Plaits in the same
test.

Sum over the 24 engines:

| Test | Official Plaits, 360 MHz | JamesOS, 360 MHz | JamesOS, 396 MHz |
| --- | ---: | ---: | ---: |
| Both outputs, controls held | 49,800 | 41,105 (−17.5 %) | 37,353 (−25.0 %) |
| Both outputs, controls swept | 50,818 | 50,810 (0.0 %) | 46,187 (−9.1 %) |
| Main output only, controls held | 49,817 | 35,086 (−29.6 %) | 31,887 (−36.0 %) |
| Main output only, controls swept | 50,790 | 42,972 (−15.4 %) | 39,054 (−23.1 %) |

JamesOS runs the unit at 396 MHz; official Plaits was run at the unit's stock
360 MHz. The 360 MHz column is this package at the same clock as the
reference, so it shows the code alone. "Main output only" is the case where
the firmware does not read the second output, which this package then does
not render.

Per engine, JamesOS at 396 MHz against official Plaits at 360 MHz:

| Engine | Official, held | Official, swept | JamesOS, held | JamesOS, swept | JamesOS main only, held | JamesOS main only, swept |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Analog VCF | 1,590 | 1,612 | 1,035 (−34.9 %) | 1,545 (−4.2 %) | 1,035 (−34.9 %) | 1,544 (−4.2 %) |
| Phase Distortion | 2,233 | 2,261 | 1,219 (−45.4 %) | 1,669 (−26.2 %) | 735 (−67.1 %) | 994 (−56.0 %) |
| FM Bank 1 | 2,444 | 2,425 | 2,140 (−12.4 %) | 2,157 (−11.1 %) | 2,138 (−12.6 %) | 2,156 (−11.1 %) |
| FM Bank 2 | 2,394 | 2,456 | 2,079 (−13.2 %) | 2,207 (−10.1 %) | 2,078 (−13.3 %) | 2,206 (−10.1 %) |
| FM Bank 3 | 2,395 | 2,435 | 2,169 (−9.4 %) | 2,125 (−12.7 %) | 2,167 (−9.6 %) | 2,122 (−12.8 %) |
| Wave Terrain | 1,933 | 2,094 | 1,146 (−40.7 %) | 1,273 (−39.2 %) | 1,056 (−45.6 %) | 1,169 (−44.2 %) |
| String Machine | 2,520 | 2,567 | 2,278 (−9.6 %) | 2,332 (−9.2 %) | 2,280 (−9.5 %) | 2,332 (−9.2 %) |
| Chip Chord | 587 | 591 | 551 (−6.1 %) | 560 (−5.2 %) | 290 (−50.6 %) | 307 (−47.8 %) |
| Dual Wave | 1,760 | 1,814 | 991 (−43.7 %) | 1,887 (+4.0 %) | 561 (−68.3 %) | 915 (−49.6 %) |
| Wavefolder | 1,070 | 1,089 | 965 (−9.8 %) | 985 (−9.6 %) | 618 (−42.2 %) | 636 (−41.3 %) |
| 2-op FM | 2,056 | 2,072 | 1,680 (−18.3 %) | 1,756 (−15.3 %) | 1,195 (−41.9 %) | 1,294 (−37.5 %) |
| Formant | 2,024 | 1,937 | 1,271 (−37.2 %) | 1,659 (−14.4 %) | 716 (−64.7 %) | 825 (−57.3 %) |
| Harmonic | 2,826 | 2,842 | 1,699 (−39.9 %) | 2,941 (+3.5 %) | 1,268 (−55.1 %) | 2,528 (−11.0 %) |
| Wavetable | 1,661 | 1,687 | 1,659 (−0.1 %) | 1,679 (−0.5 %) | 1,660 (0.0 %) | 1,677 (−0.5 %) |
| Chords | 2,318 | 2,047 | 2,048 (−11.6 %) | 1,999 (−2.3 %) | 2,051 (−11.6 %) | 1,997 (−2.4 %) |
| Speech | 459 | 1,266 | 381 (−17.0 %) | 1,127 (−11.0 %) | 381 (−17.0 %) | 1,125 (−11.3 %) |
| Grain Cloud | 2,001 | 2,002 | 2,031 (+1.5 %) | 2,047 (+2.2 %) | 2,027 (+1.4 %) | 2,047 (+2.5 %) |
| Filter Noise | 2,866 | 2,883 | 800 (−72.1 %) | 2,653 (−8.0 %) | 801 (−72.0 %) | 2,655 (−7.8 %) |
| Particles | 2,322 | 2,358 | 2,057 (−11.4 %) | 2,070 (−12.2 %) | 2,057 (−11.3 %) | 2,071 (−12.1 %) |
| String | 2,673 | 2,641 | 2,169 (−18.9 %) | 2,175 (−17.6 %) | 2,170 (−18.7 %) | 2,170 (−17.9 %) |
| Modal | 3,181 | 3,198 | 2,137 (−32.8 %) | 3,599 (+12.5 %) | 2,136 (−32.9 %) | 3,601 (+12.6 %) |
| Kick | 1,883 | 1,899 | 1,666 (−11.5 %) | 1,722 (−9.3 %) | 879 (−53.3 %) | 907 (−52.2 %) |
| Snare | 2,526 | 2,527 | 1,698 (−32.8 %) | 2,094 (−17.1 %) | 1,003 (−60.3 %) | 1,122 (−55.5 %) |
| Hi-hat | 2,077 | 2,114 | 1,485 (−28.5 %) | 1,927 (−8.8 %) | 586 (−71.8 %) | 653 (−69.1 %) |

Slower than official by more than 1 % with both outputs: Dual Wave swept (+4.0 %), Harmonic swept (+3.5 %), Grain Cloud held (+1.5 %), Grain Cloud swept (+2.2 %), Modal swept (+12.5 %).

How it was measured:

- Each engine's `Render` is called directly in 12-sample blocks at 44.1 kHz
  (this package renders Harmonic and Modal in 24-sample chunks, as it does in
  JamesOS). A test is 24,576 samples after a warm-up, with the controls held
  or swept. It is repeated three times and the fastest is taken; each image
  was run twice, and the two runs agree within 0.5 %.
- Time is read from a timer on the unit's 24 MHz crystal.
- Every image is compiled entirely by pi32v2-llvm 23.1.6 (with the two fixes
  JamesOS builds with). Official Plaits is built at `-O2`; this package with
  JamesOS's own flags, per-file levels and RAM placement.
- Sound was compared in the same run: of the 48 tests with both outputs,
  4 give bit-identical audio to official Plaits, 41 differ by less than 0.1 % in
  level, and 3 differ more (Modal held and swept, Harmonic swept). This
  package gives the same audio at both clocks.

Not measured here: the voice interface (`plaits_c_api`) and its resampler,
polyphony, the SMK-37 Pro, and other compilers.

## Sound

How far each engine is from official Plaits 1.2, both rendered at 44.1 kHz
with the same notes and control movements as the timing test above (24,576
samples, controls held or swept, both outputs).

Sixteen engines are bit-identical to official Plaits on both outputs, held and
swept: Analog VCF, Phase Distortion, FM Bank 1, FM Bank 2, FM Bank 3, Wave
Terrain, String Machine, Chip Chord, Wavefolder, 2-op FM, Wavetable, Chords,
Speech, Grain Cloud, String, Hi-hat.

The other eight:

| Engine | Controls | Main output | Second output |
| --- | --- | --- | --- |
| Dual Wave | held | under 0.001 %, peak 1 | identical |
| Dual Wave | swept | under 0.001 %, peak under 1 | identical |
| Formant | held | under 0.001 %, peak 1 | identical |
| Formant | swept | identical | identical |
| Filter Noise | held | under 0.001 %, peak 1 | under 0.001 %, peak 1 |
| Filter Noise | swept | under 0.001 %, peak 1 | under 0.001 %, peak 1 |
| Particles | held | under 0.001 %, peak 1 | identical |
| Particles | swept | 0.004 %, peak 10 | identical |
| Snare | held | identical | 0.070 %, peak 20 |
| Snare | swept | identical | 0.067 %, peak 33 |
| Kick | held | 0.177 %, peak 99 | identical |
| Kick | swept | 0.033 %, peak 50 | identical |
| Harmonic | held | 0.113 %, 6 samples late | 0.113 %, 6 samples late |
| Harmonic | swept | 48.8 %, 11 samples late | 23.5 %, 11 samples late |
| Modal | held | 3.4 %, peak 1,400 | under 0.001 %, peak under 1 |
| Modal | swept | 53.7 %, peak 24,760 | 2.0 %, peak 442 |

How to read it:

- The percentage is the size of the difference signal against the official
  signal (RMS), after the two are matched in level and lined up in time. 0 %
  is the same waveform; near 100 % means the waveforms no longer line up
  sample by sample, which a different phase alone can cause.
- Peak is the largest difference at one sample, in steps of the 16-bit
  output (65,536 steps from bottom to top). It is left out where the output
  is delayed, because it was taken before lining up.
- "Samples late" is the delay at which the two line up best.

What the numbers mean in practice:

- **Dual Wave, Formant, Filter Noise, Particles:** rounding only. The largest
  difference is 10 steps, in Particles with the controls swept; the rest are
  1 step.
- **Snare, Kick:** below 0.2 %, at most 99 steps at one sample (0.15 % of
  full scale). The main output of Snare is identical; the difference is on
  its second output.
- **Harmonic:** the output comes 6 samples late (0.14 ms) on a held note.
  Lined up, it differs by 0.11 %. With the controls swept the waveform does
  not follow official Plaits sample by sample (49 % on the main output, 23 %
  on the second, 11 samples late).
- **Modal:** a held note differs by 3.4 % on the main output and not
  measurably on the second. With the controls swept the main output differs
  by 54 % and the second by 2.0 %.

This package computes Harmonic and Modal in 24-sample chunks and uses faster
paths in both, in Kick and in Snare; those are the deliberate departures from
the official code. Which of them accounts for how much of each figure was not
separated.

Harmonic and Modal are the two engines to listen to if exact agreement with
official Plaits matters. These figures do not say whether a difference is
audible: no listening test is part of this measurement.

The comparison was made on a computer, from the same engine code that the
unit runs. On the unit itself the bench records only a checksum and the level
of each output: there, 4 of the 48 tests have the same checksum as official
Plaits, 41 differ by less than 0.1 % in level and 3 by more (Modal held and
swept, Harmonic swept). Why fewer are bit-identical on the unit than on the
computer was not investigated; a difference in floating-point rounding
between the two builds for the unit is the likely reason.

## Licence

The package as a whole is distributed under the GNU General Public License,
version 3 only (`LICENSE`), the licence of JamesOS.

Upstream Plaits and stmlib are MIT (`upstream/MIT-LICENSE.txt`,
`upstream/stmlib/LICENSE`), and the files taken from them keep their MIT
notices, as do the interface and build files marked MIT. Three files are
GPL-3.0-only: `upstream/plaits_config.h`, `upstream/plaits/wavetable_pack.h`
and `upstream/plaits/dsp/drums/kit_random.h`. Each file's own notice says
which applies to it.
