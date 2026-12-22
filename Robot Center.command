#!/bin/sh
cd "$(dirname "$0")" || exit 1
./robot-center "$@" || { echo "Launch failed. Check Python 3.12 or uv, and Node.js with npm."; read -r answer; exit 1; }
