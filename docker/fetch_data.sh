#!/bin/bash
# Download the two public TURTLMap logs (docs/data_preparation.md) with resume.
# Usage: bash docker/fetch_data.sh <data dir> [with_zed]
set -euo pipefail
data=${1:?usage: fetch_data.sh <data dir> [with_zed]}
zed=${2:-}

fetch() { # <file> <Google Drive id> <bytes>
    local out="$data/$1" size try
    mkdir -p "$(dirname "$out")"
    for try in $(seq 1 40); do
        size=$(stat -c %s "$out" 2>/dev/null || echo 0)
        if [ "$size" = "$3" ]; then echo "$1: complete ($size bytes)"; return 0; fi
        echo "$1: attempt $try, $size of $3 bytes"
        curl -sSL -C - --connect-timeout 30 --speed-limit 1000 --speed-time 60 -o "$out" \
            "https://drive.usercontent.google.com/download?id=$2&export=download&confirm=t" || true
        sleep 3
    done
    echo "$1: INCOMPLETE" >&2
    return 1
}

fetch log1/stamped_groundtruth.txt 1UGTbRn1FMqpWul4HzUaV7Vq2to0KzKm2 1798650
fetch log2/stamped_groundtruth.txt 14YmGnjPPWR0B8fKOx0wmSIjrJ4fmu29_ 932073
fetch log1/log1_imu.bag 1I8Yw4UvD2aexwaW_wN64V9rNYgIAxJ_C 100073733
fetch log2/log2_imu.bag 1bR5fDeL2UboAKEXnlLT8VyVRlxdp4lGE 79442317
fetch log1/log1.bag 1q1MENTtd6DU-_9BeP7lonTFY7WOQ_OEi 381570095
fetch log2/log2.bag 1lIR6KfDXPAf6iC3uRz7Jx7juPawHZXAF 554494665
if [ "$zed" = with_zed ]; then
    fetch log1/log1_zed.bag 1iCFw19_r11nTliZvmmsrKnMeB_KYX995 3618962826
    fetch log2/log2_zed.bag 1qn-Lz0-f3BPkimnjtXnOjtxaGhBDqH47 2942173597
fi
