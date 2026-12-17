#!/bin/bash
# Inside WSL: hand the task to Skydive (freefall --mode linux) on the invisible display :99
# started by tools/wsl_display.sh. Records freefall stdout/stderr, a JSONL trace, and a
# JPEG of the display every SHOT_EVERY seconds into the run folder.
# Usage: wsl_skydive.sh <run_dir as /mnt/c/...> <prompt_file> [timeout_s]
set -u
RUN="$1"; PROMPT_FILE="$2"; TIMEOUT="${3:-1800}"
SHOT_EVERY=${SHOT_EVERY:-5}
FF=~/freefall/freefall-v0.8.1-linux-x86_64/freefall
export DISPLAY=:99 XDG_SESSION_TYPE=x11
unset WAYLAND_DISPLAY

mkdir -p "$RUN/screens"
PROMPT="$(tr -d '\r' < "$PROMPT_FILE")"

(
  i=0
  while true; do
    xwd -root -silent | convert xwd:- -quality 80 "$RUN/screens/$(printf %04d $i)_$(date +%H%M%S).jpg" 2>/dev/null
    i=$((i+1)); sleep "$SHOT_EVERY"
  done
) &
SHOOTER=$!

echo "freefall start $(date -Is)" | tee "$RUN/freefall_stdout.txt"
"$FF" --mode linux --monitors primary --no-mic --no-overlay --no-planner \
  --timeout "$TIMEOUT" --trace "$RUN/freefall_trace.jsonl" --prompt "$PROMPT" \
  >> "$RUN/freefall_stdout.txt" 2> "$RUN/freefall_stderr.txt"
CODE=$?
echo "freefall exit $CODE $(date -Is)" | tee -a "$RUN/freefall_stdout.txt"
kill $SHOOTER 2>/dev/null
xwd -root -silent | convert xwd:- -quality 90 "$RUN/screens/final.jpg" 2>/dev/null
exit $CODE
