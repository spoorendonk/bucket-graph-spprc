#!/usr/bin/env bash
set -euo pipefail

# Download the three instance sets and their reference optima from
# rcspp-dataset, at the pinned ref below, into benchmarks/instances/ at project
# root, or into $INSTANCES_DIR (a fresh copy to compare with, run_comparison.py):
#
#   rcspp/ng8|ng16|ng24/   .graph files, optimal-ng<k>.csv
#   spprclib/              .sppcc files, optimal.csv, optimal-ng{8,16,24}.csv
#   roberti/               .vrp files, optimal.csv
#
# roberti's ng tables are not in the dataset yet (#304): they are tracked here,
# in benchmarks/instances/roberti/. A copy whose recorded ref is the pinned one
# is kept; any other is downloaded again.
# Requires: curl, tar

# A commit until the dataset's first tag (spoorendonk/rcspp-dataset#1).
REF=7919ccf19e53d5227c5f0086582af03db7199561
URL="https://github.com/spoorendonk/rcspp-dataset/archive/$REF.tar.gz"

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
DATA_DIR="${INSTANCES_DIR:-$ROOT_DIR/benchmarks/instances}"
STAMP="$DATA_DIR/.rcspp-dataset-ref"

has_files() { compgen -G "$1" >/dev/null; }

present() {
    [[ -f "$STAMP" && "$(cat "$STAMP")" == "$REF" ]] || return 1
    local k
    for k in 8 16 24; do
        has_files "$DATA_DIR/rcspp/ng$k/*.graph" || return 1
        [[ -f "$DATA_DIR/rcspp/ng$k/optimal-ng$k.csv" ]] || return 1
    done
    for k in "" -ng8 -ng16 -ng24; do
        [[ -f "$DATA_DIR/spprclib/optimal$k.csv" ]] || return 1
    done
    has_files "$DATA_DIR/spprclib/*.sppcc" &&
        has_files "$DATA_DIR/roberti/*.vrp" && [[ -f "$DATA_DIR/roberti/optimal.csv" ]]
}

if present; then
    echo "rcspp-dataset ${REF:0:7}: already present, skipping"
else
    echo "rcspp-dataset ${REF:0:7}: downloading..."
    TMP="$(mktemp -d)"
    trap 'rm -rf "$TMP"' EXIT
    curl -sfL "$URL" -o "$TMP/dataset.tar.gz"
    tar xzf "$TMP/dataset.tar.gz" -C "$TMP"
    SRC="$TMP/rcspp-dataset-$REF"
    # A copy of another ref goes first, so nothing it had and this one has not
    # stays behind; roberti's ng tables are tracked here and stay as they are.
    rm -f "$STAMP"
    rm -rf "$DATA_DIR/rcspp/ng8" "$DATA_DIR/rcspp/ng16" "$DATA_DIR/rcspp/ng24" "$DATA_DIR/spprclib"
    rm -f "$DATA_DIR"/roberti/*.vrp "$DATA_DIR/roberti/optimal.csv"
    mkdir -p "$DATA_DIR/rcspp" "$DATA_DIR/spprclib" "$DATA_DIR/roberti"
    cp -r "$SRC"/rcspp/ng8 "$SRC"/rcspp/ng16 "$SRC"/rcspp/ng24 "$DATA_DIR/rcspp/"
    cp "$SRC"/spprclib/* "$DATA_DIR/spprclib/"
    cp "$SRC"/roberti/*.vrp "$SRC"/roberti/optimal.csv "$DATA_DIR/roberti/"
    echo "$REF" >"$STAMP"
    rm -rf "$TMP"
    trap - EXIT
    echo "rcspp-dataset ${REF:0:7}: done"
fi

echo "All instances in $DATA_DIR"
