#!/bin/bash
# Fetch EuRoC MAV V1_02_medium.bag (1.25 GB) into ${1:-/data}.
# The old ETH server (robotics.ethz.ch/~asl-datasets) is gone; EuRoC now lives in the ETH
# Research Collection only as one 6 GB vicon_room1.zip. remote_zip.py extracts just the bag
# with HTTP range requests, so only ~1.2 GB is downloaded.
set -e
OUT=${1:-/data}
mkdir -p "$OUT"
URL="https://www.research-collection.ethz.ch/server/api/core/bitstreams/02ecda9a-298f-498b-970c-b7c44334d880/content"
SIZE=6042263426
if [ -s "$OUT/V1_02_medium.bag" ]; then echo "already present: $OUT/V1_02_medium.bag"; exit 0; fi
python3 -I "$(dirname "$0")/remote_zip.py" "$URL" $SIZE vicon_room1/V1_02_medium/V1_02_medium.bag "$OUT/V1_02_medium.bag.part"
mv "$OUT/V1_02_medium.bag.part" "$OUT/V1_02_medium.bag"
ls -la "$OUT/V1_02_medium.bag"
