#!/usr/bin/env bash
set -euo pipefail
[[ $(adb -d shell getprop ro.product.model | tr -d '\r') == 'Control Hub'* ]] || {
    echo 'USB Control Hub required' >&2
    exit 1
}
latest=$(adb -d shell 'ls -t /sdcard/FIRST/itobot-auto/*.log 2>/dev/null | head -1' | tr -d '\r')
[[ $latest == /sdcard/FIRST/itobot-auto/*.log ]] || { echo 'No session found' >&2; exit 1; }
adb -d pull "$latest" "./${latest##*/}"
