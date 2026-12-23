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

The host bridge also provides quaternion recentering for G2 (default
reference-body delta `q_rel = conjugate(q_ref) * q_current`, with
`--recenter-frame world` for the world-frame delta `q_current * conjugate(q_ref)`),
Euler recentering for UDP input, optional sign inversion
(`--invert-yaw`, `--invert-pitch`, `--invert-roll`) and recentering on
`SIGUSR1`.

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
300 s because `dji_glasses` drops its `fg_pm` runtime-PM reference. The optional
lightweight keepalive holds one extra reference without restarting the UI:

```sh
adb -t "$G2" push device/g2/gfly_keepalive.sh /data/local/tmp/odji-ht/
adb -t "$G2" shell 'chmod 755 /data/local/tmp/odji-ht/gfly_keepalive.sh; /data/local/tmp/odji-ht/gfly_keepalive.sh start'
# release when finished (restores power/control=auto)
adb -t "$G2" shell '/data/local/tmp/odji-ht/gfly_keepalive.sh stop'
```

The older `dji_glasses` restart loop kept GFLY alive for 579 s in earlier tests
but tears down display/input state on every restart and leaks one `fg_pm`
reference per SIGKILL; prefer the single-reference keepalive.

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
| `--recenter-frame body\|world` | G2 quaternion delta frame (default `body`: `conj(q_ref)*q`; `world`: `q*conj(q_ref)`) |
| `--tick-paced`, `--jitter-ms MS` | G2 only: pace output on the 3.84 MHz device-tick timeline with a jitter buffer (default 60 ms) to smooth bursty ADB arrivals |
| `--invert-yaw`, `--invert-pitch`, `--invert-roll` | Flip output signs for axis calibration |
| `--duration SECONDS` | Stop automatically (handy for tests) |
| `--csv PATH` | Record every output pose as `host_s,yaw,pitch,roll` |
| `--print-rate HZ` | Print pose lines to stdout at up to HZ (e.g. `2` for bench readout) |
| `--verbose` | Log connections and periodic sample/rate/pose stats |

For a live bench readout/roll test:

```sh
python3 -m odji_vr_shim g2 --g2-port 39531 --print-rate 2 --csv /tmp/g2_pose.csv --duration 25
```

ADB/file flushes deliver G2 samples in bursts (up to ~47 ms in bench testing)
while device ticks stay clean 200 Hz. Add `--tick-paced --jitter-ms 60` to
schedule output on the device-tick timeline with a 60 ms jitter buffer; this
reduces packet-timing variance at the cost of that buffer latency. Tune the
buffer to cover observed host burst lateness.

Send `SIGUSR1` to recenter while running. For G2, `SIGINT`/`SIGTERM` stop
cleanly; the device helper and `adb forward` are separate processes.

## G2 physical axis calibration

`python3 -m odji_vr_shim.axis_calibrate` connects to the G2 TCP Q-line stream
and prompts for still, yaw-right (~30°), pitch-up (~20°) and roll-right
(right ear down ~20°) holds. It records raw quaternions/gyro/accel to CSV and
reports gravity consistency plus world/body-frame delta angles, flagging signs
and suggesting `--invert-*` if a commanded axis is reversed:

```sh
python3 -m odji_vr_shim.axis_calibrate --port 39531 --out /tmp/g2_calib.csv
```

Wear the goggles upright for meaningful signs. If an axis is swapped rather
than inverted, code changes are needed.

## G2 Virtual Flight video protocol codec (offline)

`odji_vr_shim.g2_vf` is a clean-room, dependency-free codec for the G2 stock
Virtual Flight PC video protocol over USB MI04: DUML v1 framing/CRC, heartbeat
/identity/simulator-mode handshake, the 32-byte video fragment header, 978-byte
fragments and the tested 56,000-byte frame safety cap. It has **no USB
transport or sender** yet; live video injection still requires the stock-like
USB composition (`rndis,mass_storage,bulk,acm,adb`, currently untested on the
rooted diagnostic unit) and a keepalive that does not interrupt Virtual Flight.

## Rootless G2 acquisition status (offline survey)

No verified rootless G2 pose path exists yet. The offline survey found that
G2 `dji_blackbox` creates a generic DUSS file-transfer server `0x00/0x2A`
(`FILE_TRANS_OP_SEND_REQUEST`) reachable from stock MI04:

* Plaintext requests are restricted to six allowlisted paths; `/blackbox/gls_flyctrl/GFLY*.DAT` is **not** allowlisted.
* Setting the extension flag `0x04` passes the broad `/blackbox/` filter, but on production builds (`mp_state=production`, `secure_debug=0`) it triggers LOGH/AES export encryption; no public G2 key/decrypt is known.
* G2 has no `log_export` config/trans-mode, so it uses untested normal DUSS sender/ack events rather than G3's raw `0x2112adde` TRANS stream.
* The server returns a whole-file snapshot, not a tail/live 200 Hz pose stream; the 300 s M7 window still applies.

`odji_vr_shim.g2_file` provides the clean-room request builder, stock path-filter
model, export classifier (`LOGH` vs plaintext/JSON/GFLY) and PC ack helpers for
offline tests and a future read-only stock-MI04 bench check. **Do not remove
`/data/enable_uvc`** on a rooted bench G2 (build 10.00.81.84) to test stock
mode; that would likely lose root permanently.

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
| `odji_vr_shim/pace.py` | Optional G2 device-tick output pacer (`G2TickPacer`) for burst smoothing |
| `odji_vr_shim/cli.py` | `odji-vr-shim` command-line interface and signals |
| `odji_vr_shim/gfly.py` | Offline GFLY `*.DAT` decoder (`summary`/`last`/`text`) |
| `odji_vr_shim/axis_calibrate.py` | Guided physical axis/sign calibration over the G2 Q-line stream |
| `odji_vr_shim/g2_vf.py` | Clean-room G2 Virtual Flight DUML/video protocol codec (offline; no USB transport) |
| `odji_vr_shim/g2_file.py` | Rootless-survey helper: G2 blackbox `0x00/0x2A` request builder, path-filter model, LOGH classifier |
| `device/g2/gfly_shim.c` | Root G2 helper: GFLY `0x4A4D` decoder and localhost TCP server |
| `device/g2/gfly_live.c` | Diagnostic G2 helper: tail one GFLY file and print `Q` lines |
| `device/g2/gfly_keepalive.sh` | Optional single-reference `fg_pm` M7 keepalive (`start`/`stop`/`status`) |
| `device/g2/build.sh` | NDK build wrapper for both G2 helpers |
| `build.sh` | Builds the G2 helpers and runs the test suite |
| `tests/` | Offline math/codec, GFLY decoder, calibration and end-to-end TCP/UDP tests |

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
* **G2 characterization (bench, 2026-12-20/21):** 20 s bridge capture gave
  3,999 samples (199.9 Hz); direct Q-line capture showed 199.9998 Hz device
  ticks, quaternion norm `0.99999906..1.00000095`, gravity error mean 0.053° /
  max 0.164°, and raw stationary drift 0.841° over 15 s. A 330 s run with one
  held `fg_pm` reference (`power/control=on`) produced 66,001 samples /
  199.9998 Hz with no tick gap >6 ms and ~0.47°/min raw yaw drift, while
  `runtime_usage` stayed at 2 and ICC stayed OPEN. A further 95 s live capture
  across the real 300 s `dji_glasses` timer with one extra fg_pm reference
  observed `runtime_usage` drop 2 -> 1 at uptime 580-584 s while status stayed
  active, ICC stayed OPEN, `GFLY048.DAT` grew continuously (same file index),
  and the bridge delivered 19,001 samples (200.0 Hz, no host gap >47.2 ms).
  Host arrival is bursty despite clean device ticks.
* **Tick pacing live test (G2, 18 s per mode):** raw output had interval
  stdev 5.54 ms, p99 18.58 ms, max 25.70 ms and 1,677/3,602 gaps <1 ms;
  `--tick-paced --jitter-ms 60` gave stdev 0.606 ms, p99 5.14 ms, one 37.9 ms
  gap; `--tick-paced --jitter-ms 100` gave stdev 0.332 ms, p99 5.14 ms,
  max 18.36 ms and no gap >20 ms, all at ~200.0 Hz.
* **Physical axis/sign calibration (G2, 2026-12-23):** a 85 s live capture
  (16,966 samples, 200.03 Hz, quaternion norms 1.0) with the headset at a
  ~70° reference yaw gave body-frame deltas of **yaw +56.8°** for turning
  right, **pitch +38.1°** for looking up and **roll +27.2°** for right-ear-down
  tilt. The signs match the OpenTrack convention (`+yaw` right, `+pitch` up,
  `+roll` right ear down); no `--invert-*` needed. The same data showed the
  world-frame delta mixes a pure look-up into yaw/roll when reference yaw is
  non-zero (pitch +38.1° became yaw -7.9°, pitch +15.4°, roll -35.2° in world
  delta), so body-frame recentering is now the default.
* **G3 host loop (2026-12-20):** a clean-room fake protocol-v4 bridge drove the
  real `eyepiece-pc 0.4.0` -> `odji-vr-shim g3` at 100.0 Hz (503 poses / 5.020 s)
  and `odji-vr-shim` -> `eyepiece-xr` emitted valid 376-byte Monado packets.
  Actual G3 hardware remains stock/read-only and was not driven.
* Offline suite: **30/30 tests pass**, including end-to-end fake G2 TCP,
  G3/OpenTrack UDP input loops, CSV/print capture, the offline GFLY decoder,
  axis-calibration math, the G2 Virtual Flight protocol codec, the G2
  blackbox file-request/path-filter model and the tick pacer.

## Known limitations and licensing

* **G2 requires root** to read `/blackbox/gls_flyctrl/` and a way to start the
  helper (for example root ADB). The log path is AP-side; no firmware or
  `/system` write is involved.
* M7 auto-disable (~300 s) is avoided by holding one `fg_pm` reference
  (`gfly_keepalive.sh`); a clean exclusive run crossing the real 300 s timer
  with the held reference and visual UI assessment remain open.
* Rootless G2 pose is unsolved: stock MI04 file export is blocked by the
  plaintext allowlist + production LOGH encryption and is snapshot-only; a
  live read-only stock-MI04 test and G2 key/stream work would be required.
* Quaternion axis/sign mapping was validated from gravity (body-to-world) and
  the ZYX Euler formulas match the G3 eyepiece convention; physical axis
  calibration is provided by `axis_calibrate.py` but still needs a human bench
  run. Stationary drift was ~0.5°/min yaw on the tilted bench unit; host
  arrival has 20–47 ms bursts even though device ticks are clean at 200 Hz.
* G2 stock Virtual Flight video over MI04 requires a composition with MI04 +
  root ADB (currently `uvc,adb` on the rooted diagnostic unit) and a
  non-UI-restarting keepalive; the offline protocol codec is included, but live
  video injection is not implemented/tested here. G2 UVC is outbound debug
  capture only, not a PC-to-goggles display sink.
* G3 live hardware pose requires tinkerglass/PC Display to be installed or
  booted on the G3 (currently stock `adb`-only); host-loop validation used a
  fake bridge and real `eyepiece-pc`, not G3 hardware.
* G3 device-side code (tinkerglass) and `eyepiece-pc`/`eyepiece-xr` are
  AGPL-3.0(-or-later) and are **not** included or copied here. This project
  interoperates via the documented OpenTrack UDP packet format.
* This is experimental simulator/VR tooling; do not rely on it for flight
  safety.
