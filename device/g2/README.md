# G2 device-side GFLY tailer

`gfly_shim.c` is the root userspace helper for **DJI Goggles 2 (ZV900)**. It
follows `/blackbox/gls_flyctrl/latest`, tails the current `GFLY*.DAT` log,
decodes the 200 Hz `0x4A4D` IMU records and serves newline-delimited `Q` pose
lines on `127.0.0.1:<port>` for the host bridge in this repository.

The G2 M7 `gls_flyctrl` log record format was reverse engineered in OpenDJI;
see `findings/protocol/g2-headtracking.md` in the OpenDJI repository.

## Build

```sh
ANDROID_NDK=/path/to/android-ndk ./device/g2/build.sh
```

or directly:

```sh
aarch64-linux-android28-clang -O2 -o gfly_shim device/g2/gfly_shim.c -lm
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

The G2 M7/ICC window auto-disables after ~300 s on the bench. To keep the log
active, an optional root loop restarts `dji_glasses` every ~40 s:

```sh
adb -t "$G2" push device/g2/gfly_keepalive.sh /data/local/tmp/odji-ht/
adb -t "$G2" shell 'chmod 755 /data/local/tmp/odji-ht/gfly_keepalive.sh; /data/local/tmp/odji-ht/gfly_keepalive.sh 40 &'
```

This keepalive was verified in OpenDJI to keep the same GFLY session growing
for 579 s with 200 Hz records and no sample gaps; it may transiently affect
UI/display state and was not visually assessed. Stop the helper/keepalive via
`adb shell` process management when finished; it writes nothing to firmware or
`/system`.
