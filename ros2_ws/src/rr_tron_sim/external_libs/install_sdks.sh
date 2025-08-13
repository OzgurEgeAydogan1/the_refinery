#!/usr/bin/env bash
set -e  # Exit on any error

DRY_RUN=false
if [[ "$1" == "--dry-run" ]]; then
    DRY_RUN=true
    echo "Dry run: showing which SDKs would be installed..."
fi

# Get the directory of this script, no matter where it's called from
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Iterate over all subdirectories of SCRIPT_DIR
for sdk_dir in "$SCRIPT_DIR"/*/; do
    if [[ -f "$sdk_dir/install_sdk.sh" ]]; then
        if $DRY_RUN; then
            echo "[DRY RUN] Would install SDK in: $sdk_dir"
        else
            echo "Installing SDK in: $sdk_dir"
            pushd "$sdk_dir"
            sudo ./install_sdk.sh
            popd
        fi
    fi
done

if $DRY_RUN; then
    echo "Dry run complete. No SDKs were installed."
else
    echo "All available SDKs installed."
fi
