#!/bin/sh
# Build the G2 device-side GFLY tailer with the Android NDK.
set -eu
cd "$(dirname "$0")"
OUT="${OUT:-$PWD/out}"
mkdir -p "$OUT"
CLANG="${ANDROID_NDK_CLANG:-aarch64-linux-android28-clang}"
if ! command -v "$CLANG" >/dev/null 2>&1; then
    for root in "${ANDROID_NDK:-}" "${ANDROID_NDK_HOME:-}" "${ANDROID_NDK_ROOT:-}" \
                "${ANDROID_HOME:-}/ndk"*; do
        [ -n "$root" ] && [ -d "$root" ] || continue
        for candidate in \
            "$root"/toolchains/llvm/prebuilt/*/bin/aarch64-linux-android28-clang \
            "$root"/*/toolchains/llvm/prebuilt/*/bin/aarch64-linux-android28-clang \
            "$root"/toolchains/llvm/prebuilt/*/bin/aarch64-linux-android*-clang; do
            if [ -x "$candidate" ]; then
                CLANG="$candidate"
                break 2
            fi
        done
    done
fi
if ! command -v "$CLANG" >/dev/null 2>&1 && [ ! -x "$CLANG" ]; then
    echo "error: aarch64-linux-android28-clang not found; set ANDROID_NDK or ANDROID_NDK_CLANG" >&2
    exit 1
fi
"$CLANG" -O2 -Wall -Wextra -o "$OUT/gfly_shim" gfly_shim.c -lm
"$CLANG" -O2 -Wall -Wextra -o "$OUT/gfly_live" gfly_live.c -lm
file "$OUT/gfly_shim" "$OUT/gfly_live"
