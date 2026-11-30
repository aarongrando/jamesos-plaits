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

## Sound

With JamesOS's switches the output is not bit-identical to official Plaits in
six engines (Harmonic, Particles, Modal, Kick, Snare, Hi-hat): rate-calibrated
time constants and fast paths. The other eighteen are within 2 steps of the
16-bit output.

## Licence

The package as a whole is distributed under the GNU General Public License,
version 3 only (`LICENSE`), the licence of JamesOS.

Upstream Plaits and stmlib are MIT (`upstream/MIT-LICENSE.txt`,
`upstream/stmlib/LICENSE`), and the files taken from them keep their MIT
notices, as do the interface and build files marked MIT. Three files are
GPL-3.0-only: `upstream/plaits_config.h`, `upstream/plaits/wavetable_pack.h`
and `upstream/plaits/dsp/drums/kit_random.h`. Each file's own notice says
which applies to it.
