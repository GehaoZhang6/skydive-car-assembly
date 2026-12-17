#!/bin/bash
# Inside WSL: record the invisible display :99 (with the mouse pointer) to an MKV until killed.
# MKV survives an abrupt stop; remux to MP4 afterwards. Usage: wsl_record.sh <out.mkv> [fps]
OUT="$1"; FPS="${2:-10}"
export DISPLAY=:99
exec ffmpeg -hide_banner -loglevel warning -y -f x11grab -draw_mouse 1 -framerate "$FPS" \
  -video_size 2048x1280 -i :99 -c:v libx264 -preset veryfast -crf 26 -pix_fmt yuv420p \
  -g $((FPS*2)) "$OUT"
