#!/usr/bin/env bash
# Render all six preset responses into plots/.
set -e
mkdir -p plots
for p in underdamped overdamped aggressive; do
    cargo run --release --quiet -- --controller pid --preset "$p" --out "plots/pid-$p.png"
done
for p in gentle balanced aggressive; do
    cargo run --release --quiet -- --controller lqr --preset "$p" --out "plots/lqr-$p.png"
done
echo "All plots written to plots/"
