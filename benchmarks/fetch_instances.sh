#!/usr/bin/env bash
set -euo pipefail

# Download the three instance sets, their reference optima and the optimal
# paths from rcspp-dataset, at the pinned ref below, into benchmarks/instances/
# at project root, or into $INSTANCES_DIR (a fresh copy to compare with,
# run_comparison.py):
#
#   rcspp/ng8|ng16|ng24/   .graph files, optimal.csv, optimal-ng<k>.csv, solutions/
#   spprclib/              .sppcc files, optimal.csv, optimal-ng{8,16,24}.csv, solutions/
#   roberti/               .vrp files, optimal.csv, optimal-ng{8,16,24}.csv, solutions/
#
# solutions/ holds a .sol file per table value, <instance>.elementary.sol or
# <instance>.ng<k>.sol, but not for every one: the dataset's README lists the
# values without a path. A copy whose recorded ref is the pinned one is kept;
# any other is downloaded again.
# Requires: curl, tar

# A commit until the dataset's first tag (spoorendonk/rcspp-dataset#1).
REF=891ef2d85200d53c0b662648cd2aa9b3cbbd848e
URL="https://github.com/spoorendonk/rcspp-dataset/archive/$REF.tar.gz"

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
DATA_DIR="${INSTANCES_DIR:-$ROOT_DIR/benchmarks/instances}"
STAMP="$DATA_DIR/.rcspp-dataset-ref"

has_files() { compgen -G "$1" >/dev/null; }

# A set's directory holds its instance files, the tables named and solutions.
set_present() {
    local dir="$1" pattern="$2" table
    shift 2
    has_files "$dir/$pattern" && has_files "$dir/solutions/*.sol" || return 1
    for table in "$@"; do
        [[ -f "$dir/$table" ]] || return 1
    done
}

present() {
    [[ -f "$STAMP" && "$(cat "$STAMP")" == "$REF" ]] || return 1
    local k set
    for k in 8 16 24; do
        set_present "$DATA_DIR/rcspp/ng$k" "*.graph" optimal.csv "optimal-ng$k.csv" || return 1
    done
    for set in spprclib:sppcc roberti:vrp; do
        set_present "$DATA_DIR/${set%:*}" "*.${set#*:}" \
            optimal.csv optimal-ng8.csv optimal-ng16.csv optimal-ng24.csv || return 1
    done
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
    # stays behind. Each set's directory is copied whole, solutions/ included.
    rm -f "$STAMP"
    rm -rf "$DATA_DIR/rcspp/ng8" "$DATA_DIR/rcspp/ng16" "$DATA_DIR/rcspp/ng24" \
        "$DATA_DIR/spprclib" "$DATA_DIR/roberti"
    mkdir -p "$DATA_DIR/rcspp"
    cp -r "$SRC"/rcspp/ng8 "$SRC"/rcspp/ng16 "$SRC"/rcspp/ng24 "$DATA_DIR/rcspp/"
    cp -r "$SRC"/spprclib "$SRC"/roberti "$DATA_DIR/"
    echo "$REF" >"$STAMP"
    rm -rf "$TMP"
    trap - EXIT
    echo "rcspp-dataset ${REF:0:7}: done"
fi

echo "All instances in $DATA_DIR"
