# odji-vr-shim

A small, dependency-free head-tracking pose bridge for **DJI Goggles 2
(ZV900)** and **DJI Goggles 3 (ZV902)**, built as clean-room MIT tooling for
OpenTrack-compatible games and OpenXR through Monado.

It normalizes device-specific pose streams into one output:

* **G2:** root userspace GFLY tailer (`device/g2/gfly_shim.c`) reading the
  M7 `gls_flyctrl` log at **200 Hz** (quaternion + gyro/accel), streamed over
  ADB/TCP. The helper is included here.
* **G3:** OpenTrack UDP input from the existing tinkerglass/`eyepiece-pc`
  path (or any other source producing the same six-double OpenTrack packet).
  Nothing from the AGPL-3.0 G3 projects is bundled or copied.
* **Output:** OpenTrack "UDP over network" packets — six little-endian
  `float64` values `(x, y, z, yaw, pitch, roll)` with positions zero and
  angles in degrees (`+yaw` right, `+pitch` up, `+roll` right ear down),
  default `127.0.0.1:4242`. Point it at `127.0.0.1:4243` to feed
  `eyepiece-xr` into Monado's remote OpenXR driver.

```text
G2: GFLY log -> gfly_shim (root, 200 Hz) --TCP Q lines--> odji-vr-shim --+
G3: tinkerglass/eyepiece-pc --OpenTrack UDP------------> odji-vr-shim --+--> OpenTrack UDP 4242
                                                                        +--> eyepiece-xr/Monado 4243
```

The host bridge also provides quaternion recentering for G2
(`q_rel = conjugate(q_ref) * q_current`), Euler recentering for UDP input,
optional sign inversion (`--invert-yaw`, `--invert-pitch`, `--invert-roll`) and
recentering on `SIGUSR1`.

## Quick start — Goggles 2

Build and run the device helper on a **rooted G2** (see
[`device/g2/README.md`](device/g2/README.md)):

```sh
ANDROID_NDK=/path/to/android-ndk ./device/g2/build.sh

G2=4  # G2 transport id from `adb devices -l`; do not guess if several DJI devices are attached
adb -t "$G2" push device/g2/out/gfly_shim /data/local/tmp/odji-ht/gfly_shim
adb -t "$G2" shell 'chmod 755 /data/local/tmp/odji-ht/gfly_shim'
adb -t "$G2" shell '/data/local/tmp/odji-ht/gfly_shim 39531 0 &'
adb -t "$G2" forward tcp:39531 tcp:39531
```

Then on the PC, from this repository:

```sh
python3 -m odji_vr_shim g2 --g2-port 39531 --output-port 4242
```

The first valid G2 quaternion becomes the zero reference; send `SIGUSR1` to the
bridge to recenter (for example `pkill -USR1 -f 'odji_vr_shim g2'`).

The M7/ICC window on the G2 build tested in OpenDJI auto-disables after about
300 s. An optional keepalive loop (`device/g2/gfly_keepalive.sh`) restarts
`dji_glasses` every ~40 s; OpenDJI verified a continuous 579 s GFLY session
with this approach. It may transiently disturb UI/display state — test before
relying on it for flight.

## Quick start — Goggles 3

G3 support uses the pose already produced by the G3 tinkerglass +
[`eyepiece-pc`](https://github.com/tinkerglass-org/eyepiece-pc) bridge. Start
the bridge on the PC and point its OpenTrack output at this shim's listen port:

```sh
# in another terminal, after starting tinkerglass/eyepiece-pc with head tracking:
#   eyepiece-pc --head-tracking --opentrack 127.0.0.1:4250
python3 -m odji_vr_shim g3 --listen-port 4250 --output-port 4242
```

`g3` and `udp` are aliases. For G3, recentering is off by default because the
G3 bridge already does it; add `--recenter` if you want this shim to subtract
its first pose.

## OpenXR / Monado

On Linux, `eyepiece-pc`'s separate `eyepiece-xr` tool consumes OpenTrack UDP
packets on port 4243 and forwards them to Monado's remote driver. Use the same
output option with this shim:

```sh
python3 -m odji_vr_shim g2 --g2-port 39531 --output-port 4243
# then start eyepiece-xr listening on 4243 and monado-service with the remote config
```

`eyepiece-xr` is AGPL-3.0-or-later and external to this MIT repository.

## Command-line options

Run `python3 -m odji_vr_shim <g2|g3|udp> --help` for the full list. Common
options:

| Option | Meaning |
|---|---|
| `--output-host`, `--output-port` | OpenTrack UDP destination (default `127.0.0.1:4242`; use port 4243 for `eyepiece-xr`) |
| `--recenter` / `--no-recenter` | Auto-zero on first valid sample (default on for G2, off for G3/UDP) |
| `--invert-yaw`, `--invert-pitch`, `--invert-roll` | Flip output signs for axis calibration |
| `--duration SECONDS` | Stop automatically (handy for tests) |
| `--csv PATH` | Record every output pose as `host_s,yaw,pitch,roll` |
| `--print-rate HZ` | Print pose lines to stdout at up to HZ (e.g. `2` for bench readout) |
| `--verbose` | Log connections and periodic sample/rate/pose stats |

For a live bench readout/roll test:

```sh
python3 -m odji_vr_shim g2 --g2-port 39531 --print-rate 2 --csv /tmp/g2_pose.csv --duration 25
```

Send `SIGUSR1` to recenter while running. For G2, `SIGINT`/`SIGTERM` stop
cleanly; the device helper and `adb forward` are separate processes.

## Offline GFLY decoder

`odji_vr_shim.gfly` is the dependency-free GFLY `*.DAT` decoder used during
format analysis: it validates `0x55`/CRC8/CRC16 records, applies the
`tick & 0xff` payload XOR and extracts `0x4A4D`/`0x089C` IMU data, `0x8000`
text logs and summaries.

```sh
python3 -m odji_vr_shim.gfly summary /path/to/GFLY045.DAT
python3 -m odji_vr_shim.gfly last /path/to/GFLY045.DAT -n 5
python3 -m odji_vr_shim.gfly text /path/to/GFLY045.DAT -n 20
```

## Building everything

```sh
ANDROID_NDK=/path/to/android-ndk ./build.sh
```

This builds both G2 device binaries (`device/g2/out/gfly_shim` and
`device/g2/out/gfly_live`) and runs the Python test suite.

## Repository layout

| Path | Role |
|---|---|
| `odji_vr_shim/pose.py` | Quaternion/Euler math, recentering, G2 line and OpenTrack packet codecs |
| `odji_vr_shim/bridge.py` | G2 TCP and OpenTrack UDP input loops, shared UDP output, CSV/print capture |
| `odji_vr_shim/cli.py` | `odji-vr-shim` command-line interface and signals |
| `odji_vr_shim/gfly.py` | Offline GFLY `*.DAT` decoder (`summary`/`last`/`text`) |
| `device/g2/gfly_shim.c` | Root G2 helper: GFLY `0x4A4D` decoder and localhost TCP server |
| `device/g2/gfly_live.c` | Diagnostic G2 helper: tail one GFLY file and print `Q` lines |
| `device/g2/gfly_keepalive.sh` | Optional G2 `dji_glasses` restart keepalive |
| `device/g2/build.sh` | NDK build wrapper for both G2 helpers |
| `build.sh` | Builds the G2 helpers and runs the test suite |
| `tests/` | Offline math, GFLY decoder and end-to-end TCP/UDP bridge tests |

## Tests

```sh
python3 -m unittest discover -s tests -p 'test_*.py' -v
```

## Live verification (2026-12-20)

* **G2** (`ZV900`, build `10.00.81.84`, root ADB): `device/g2/out/gfly_shim`
  was pushed and forwarded on port 39531; `python3 -m odji_vr_shim g2` wrote
  **1,000 OpenTrack UDP packets in 5.00 s (200.0 Hz)**. The first recentered
  pose was `(0, 0, 0)`, positions stayed zero, and the final pose was
  `yaw=-0.006, pitch=0.000, roll=0.031` while the device was stationary.
* **G3 UDP path:** `python3 -m odji_vr_shim g3` was exercised with five
  synthetic OpenTrack UDP packets; all five were forwarded unchanged
  (`yaw=12.50, pitch=-3.25, roll=4.75`). Live G3 hardware was not modified or
  driven by this test.
* **Capture tools:** a second G2 live smoke run with new `--print-rate 2 --csv`
  output delivered 400 UDP packets in 2.01 s (~199.4 Hz), printed 2 Hz pose
  lines and wrote 401 CSV lines (header + 400 samples).
* Offline suite: **15/15 tests pass**, including end-to-end fake G2 TCP,
  G3/OpenTrack UDP input loops, CSV/print capture and the offline GFLY decoder.

## Known limitations and licensing

* **G2 requires root** to read `/blackbox/gls_flyctrl/` and a way to start the
  helper (for example root ADB). The log path is AP-side; no firmware or
  `/system` write is involved.
* M7 auto-disable (~300 s) and optional service-restart keepalive are device
  behavior, not part of the host bridge. A lighter keepalive and rootless G2
  acquisition remain open research topics.
* Quaternion axis/sign mapping was validated from gravity (body-to-world) and
  the ZYX Euler formulas match the G3 eyepiece convention; physical axis
  calibration and long-term drift still need bench testing with each headset.
* G3 device-side code (tinkerglass) and `eyepiece-pc`/`eyepiece-xr` are
  AGPL-3.0(-or-later) and are **not** included or copied here. This project
  interoperates via the documented OpenTrack UDP packet format.
* This is experimental simulator/VR tooling; do not rely on it for flight
  safety.
