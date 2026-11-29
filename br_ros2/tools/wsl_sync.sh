#!/usr/bin/env bash
# Mirror the Windows source tree into the WSL workspace (building on /mnt/c is slow and breaks symlinks).
set -euo pipefail
SRC_WIN="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="${BR_WS:-$HOME/br_ws}"
mkdir -p "$WS/src"
rsync -a --delete --exclude '__pycache__' --exclude '*.pyc' "$SRC_WIN/src/" "$WS/src/"
echo "synced $SRC_WIN/src -> $WS/src"
