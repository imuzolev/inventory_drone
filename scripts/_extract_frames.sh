#!/usr/bin/env bash
cd /mnt/c/CORTEXIS/inventory_drone
mkdir -p /tmp/test_frames
rm -f /tmp/test_frames/*.png
SRC=recordings/triptych_20260408_111517.mp4
for t in 60 80 100 120 140; do
  ffmpeg -loglevel error -ss "${t}" -i "${SRC}" -vframes 1 "/tmp/test_frames/frame_t${t}s.png" 2>&1
done
ls -la /tmp/test_frames/
