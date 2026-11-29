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
| `build/profiles.json` | The switch sets the package is tuned with: `common` for both units, `fm1` and `smk37`. |
| `build/profile.py` | Prints a profile as `-D` flags or as `--define` arguments for JamesOS's build script. |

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

5. Pass the unit's profile to every C and C++ unit that includes a package
   header: `python3 build/profile.py fm1` prints it as `-D` flags. JamesOS's
   `tools/build.py` reads the common set from `build/profiles.json`, and its
   `tools/build_mboot_runtime.sh` takes the FM-1 additions from `profile.py`.
   The SMK-37 Pro profile is the common set only: the FM-1's additions have
   not been measured on it.

## Sound

With JamesOS's switches the output is not bit-identical to official Plaits in
six engines (Harmonic, Particles, Modal, Kick, Snare, Hi-hat): rate-calibrated
time constants and fast paths. The other eighteen are within 2 steps of the
16-bit output.

## Licence

Upstream Plaits and stmlib are MIT (`upstream/MIT-LICENSE.txt`,
`upstream/stmlib/LICENSE`). Three files carry a GPL-3.0-only notice:
`upstream/plaits_config.h`, `upstream/plaits/wavetable_pack.h` and
`upstream/plaits/dsp/drums/kit_random.h`. The licence of the package as a
whole is not yet decided; do not publish it before it is.
