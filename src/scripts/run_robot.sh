#!/bin/bash
cd "$(dirname "$0")"

# On Ctrl+C or when either program exits, stop everything in this script's group
trap 'trap - INT TERM EXIT; kill 0' INT TERM EXIT

python camera_broadcaster.py --host 10.142.41.30 &
./control_listener &

wait -n
