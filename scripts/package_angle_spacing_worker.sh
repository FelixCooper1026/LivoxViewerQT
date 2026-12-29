#!/usr/bin/env bash
set -Eeuo pipefail

source_dir="$1"
work_dir="$2"
destination="$3"
python="${LIVOX_ANGLE_SPACING_PYTHON:-python3}"

"$python" -m PyInstaller --noconfirm --onedir --name angle-spacing-worker \
    --exclude-module tkinter --collect-submodules scipy._lib.array_api_compat.numpy \
    --workpath "$work_dir" --specpath "$work_dir" --distpath "$destination" \
    "$source_dir/tools/AngleSpacingTool/angle_spacing.py"

if [[ ! -x "$destination/angle-spacing-worker/angle-spacing-worker" ]]; then
    echo "Error: packaged angle spacing worker is missing in $destination" >&2
    exit 1
fi
