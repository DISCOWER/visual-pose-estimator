#!/usr/bin/env bash
# pack_results.sh -- zip an omega_sweep session for the analysis notebook (Colab):
# run_info.yaml, params.yaml and all CSVs, without the bags.
#
# Usage
#   scripts/pack_results.sh ~/camera_compare/20261020            # -> ~/camera_compare/20261020_results.zip
# Then upload the zip in analysis/camera_compare.ipynb (or put it on Google Drive).
set -euo pipefail
SESSION=$(realpath "${1:?usage: pack_results.sh <session_dir>}")
OUT="${SESSION%/}_results.zip"
cd "$(dirname "$SESSION")"
rm -f "$OUT"
zip -qr "$OUT" "$(basename "$SESSION")" -x '*/bag/*' -x '*.log'
echo "$OUT ($(du -h "$OUT" | cut -f1))"
