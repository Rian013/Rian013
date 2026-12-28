#!/bin/bash
set -eo pipefail
python3 replay.py | ffmpeg -loglevel error -y -f rawvideo -pix_fmt bgr24 -s 1280x720 -r 20 -i - -c:v libx264 -threads 3 -crf 17 -pix_fmt yuv420p -movflags +faststart results/landing.mp4
