# G2 device-side GFLY tools

`gfly_shim.c` is the root userspace helper for **DJI Goggles 2 (ZV900)**. It
follows `/blackbox/gls_flyctrl/latest`, tails the current `GFLY*.DAT` log,
decodes the 200 Hz `0x4A4D` IMU records and serves newline-delimited `Q` pose
lines on `127.0.0.1:<port>` for the host bridge in this repository.

`gfly_live.c` is a standalone diagnostic variant: it tails a named `GFLY*.DAT`
file and prints `Q` lines to stdout for a bounded number of seconds (no TCP
server). Use it when debugging the GFLY decoder without `adb forward`:

```sh
adb -t "$G2" shell '/data/local/tmp/odji-ht/gfly_live /blackbox/gls_flyctrl/GFLY045.DAT 3'
```

The G2 M7 `gls_flyctrl` log record format was reverse engineered in OpenDJI;
see `findings/protocol/g2-headtracking.md` in the OpenDJI repository.

## Build

```sh
ANDROID_NDK=/path/to/android-ndk ./device/g2/build.sh
```

`build.sh` builds both `gfly_shim` and `gfly_live` into `device/g2/out/`.
Direct build:

```sh
aarch64-linux-android28-clang -O2 -o gfly_shim device/g2/gfly_shim.c -lm
aarch64-linux-android28-clang -O2 -o gfly_live device/g2/gfly_live.c -lm
```

## Install and run (rooted G2)

The helper needs root to read `/blackbox/gls_flyctrl/GFLY*.DAT`. Select the G2
ADB transport explicitly when another DJI device is also connected.

```sh
G2=4   # replace with the G2 transport id from: adb devices -l
adb -t "$G2" push device/g2/out/gfly_shim /data/local/tmp/odji-ht/gfly_shim
adb -t "$G2" shell 'chmod 755 /data/local/tmp/odji-ht/gfly_shim'
adb -t "$G2" shell '/data/local/tmp/odji-ht/gfly_shim 39531 0 &'
adb -t "$G2" forward tcp:39531 tcp:39531
```

The stream starts with a line such as:

```text
Q 4260000000 1109.375 g -0.003 -0.001 -0.005 a -0.541 0.147 -0.830 q 0.783684 0.098404 -0.276054 0.547677 e -10.141 -32.715 72.879 t 30.29
```

The G2 M7/ICC window auto-disables after ~300 s on the bench. `dji_glasses`
holds an `fg_pm` runtime-PM reference and calls `fg_rpm_off_sync_suspend()` when
its ~300 s timer expires; when the last reference drops, M7/ICC suspends and
GFLY stops. The optional lightweight keepalive holds one extra reference via
the standard sysfs runtime-PM knob, without restarting `dji_glasses`:

```sh
adb -t "$G2" push device/g2/gfly_keepalive.sh /data/local/tmp/odji-ht/
adb -t "$G2" shell 'chmod 755 /data/local/tmp/odji-ht/gfly_keepalive.sh; /data/local/tmp/odji-ht/gfly_keepalive.sh start'
adb -t "$G2" shell '/data/local/tmp/odji-ht/gfly_keepalive.sh status'
# release when finished (restores power/control=auto)
adb -t "$G2" shell '/data/local/tmp/odji-ht/gfly_keepalive.sh stop'
```

A 330 s bench capture with one held reference delivered 66,001 samples at
199.9998 Hz with no tick gap >6 ms, keeping ICC OPEN and GFLY growing while
the `fg_pm` usage count stayed at 2. The real 300 s timer-crossing run still
needs an exclusive G2 session. The older approach of restarting `dji_glasses`
every ~40 s kept GFLY alive for 579 s but SIGKILLs the UI each cycle (VOP/input
teardown ~1.1–1.5 s, likely display blank/flicker and UI reset) and leaks one
`fg_pm` reference per restart, so avoid it except as a fallback.

The helper polls the GFLY file at EOF every 5 ms; host arrival shows bursts
(up to ~47 ms without extra ADB load) even though device tick timestamps are
clean 200 Hz. Keep ADB load low for best jitter.
