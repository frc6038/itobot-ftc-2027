#!/usr/bin/env bash
set -euo pipefail
[[ $(adb -d shell getprop ro.product.model | tr -d '\r') == 'Control Hub'* ]] || {
    echo 'USB Control Hub required' >&2
    exit 1
}
if [[ ${1:-} == --measure ]]; then
    # Ignore later SAFE AUTO rejections and INIT/STOP sessions without a trial.
    latest=$(adb -d shell '
        cd /sdcard/FIRST/itobot-auto || exit 1
        for f in $(ls -t *.log 2>/dev/null); do
            if grep -q "^start .* segment=MEASURE " "$f" || grep -q "^mode=MEASURE .* confirmed=true" "$f"; then
                echo "/sdcard/FIRST/itobot-auto/$f"
                break
            fi
        done' | tr -d '\r')
else
    latest=$(adb -d shell 'ls -t /sdcard/FIRST/itobot-auto/*.log 2>/dev/null | head -1' | tr -d '\r')
fi
[[ $latest == /sdcard/FIRST/itobot-auto/*.log ]] || { echo 'No session found' >&2; exit 1; }
adb -d pull "$latest" "./${latest##*/}"
if [[ ${1:-} == --measure ]]; then
    tail -n 1 "./${latest##*/}"
fi
