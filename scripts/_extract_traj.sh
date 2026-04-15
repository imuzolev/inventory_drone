#!/usr/bin/env bash
# Extract trajectory frames from latest triptych recording.
cd /mnt/c/CORTEXIS/Drone_new_method
SRC=$(ls -t recordings/triptych_*.mp4 | head -1)
echo "src=${SRC}"
ffprobe -v error -show_entries format=duration -of default=nw=1:nk=1 "${SRC}"
mkdir -p /tmp/traj_frames
rm -f /tmp/traj_frames/*.png
DUR=$(ffprobe -v error -show_entries format=duration -of default=nw=1:nk=1 "${SRC}" | cut -d. -f1)
echo "duration=${DUR}s"
# Extract one frame per ~5s, last 60s of recording (mission window)
START=$((DUR > 60 ? DUR - 60 : 0))
echo "extracting from ${START}s..."
for off in 0 5 10 15 20 25 30 35 40 45 50 55; do
  T=$((START + off))
  if [ "${T}" -lt "${DUR}" ]; then
    ffmpeg -loglevel error -ss "${T}" -i "${SRC}" -vframes 1 "/tmp/traj_frames/frame_${T}s.png" 2>&1
  fi
done
ls -la /tmp/traj_frames/
