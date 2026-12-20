#!/bin/sh
# Build the device tools and run the host test suite.
set -eu
cd "$(dirname "$0")"
./device/g2/build.sh
python3 -m unittest discover -s tests -p 'test_*.py' "$@"
