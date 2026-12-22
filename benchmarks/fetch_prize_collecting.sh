#!/usr/bin/env bash
set -euo pipefail

# Download the prize-collecting RCESPP instances of Basso, Minoli and Salani
# (#319) by the record's DOI, check each file's md5 against the record, and
# convert the instances to .sppg, into benchmarks/instances/prize_collecting/
# at project root, or into $INSTANCES_DIR/prize_collecting/:
#
#   PC_results.csv  pathwyse.set   the record's optima and PathWyse settings
#   pathwyse/       the 96 instances, in PathWyse's text format
#   sppg/           each as <name>.sppg (pathwyse_to_sppg.py --main $PC_MAIN)
#
# Basso, Minoli and Salani, "Prize Collecting instances for the Resource
# Constrained Elementary Shortest Path Problem", Zenodo, version 1.0,
# doi:10.5281/zenodo.22097942, CC BY 4.0. Nothing of it is committed here:
# it has its own DOI and licence, and is cited.
#
# PC_MAIN picks the main resource of the .sppg files: binding (the default:
# the first capacity and the node limit as two main resources, the one that
# allows fewer nodes first, which proved every instance both did and two more
# in #334), both (the two, capacity first, #319), cap or nodelim; see
# pathwyse_to_sppg.py, whose own default is cap. A copy whose stamp names this
# record and choice is kept; any other is downloaded again.
# Requires: curl, unzip, md5sum or md5, python3 (or $PYTHON)

DOI=10.5281/zenodo.22097942
RECORD=22097942
# The md5 of each file, as the record lists them.
FILES=(
    "PC_instances.zip 505bd7536b5c27b3416494ede934c306"
    "PC_results.csv 864c004d38d945a259e276fc0e39c970"
    "pathwyse.set 28f8b842deb539a1894fc790c7cf9a59"
)
MAIN="${PC_MAIN:-binding}"
PYTHON="${PYTHON:-python3}"

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
DATA_DIR="${INSTANCES_DIR:-$ROOT_DIR/benchmarks/instances}/prize_collecting"
STAMP="$DATA_DIR/.record"
WANT="$RECORD main=$MAIN"

md5_of() {
    if command -v md5sum >/dev/null; then
        md5sum "$1" | cut -d' ' -f1
    else
        md5 -q "$1"
    fi
}

if [[ -f "$STAMP" && "$(cat "$STAMP")" == "$WANT" ]] &&
    compgen -G "$DATA_DIR/sppg/*.sppg" >/dev/null; then
    echo "prize_collecting ($DOI, main $MAIN): already present, skipping"
    exit 0
fi

# The DOI resolves to the record's page; its last component is the record id.
resolved="$(curl -sfIL -o /dev/null -w '%{url_effective}' "https://doi.org/$DOI")"
if [[ "${resolved##*/}" != "$RECORD" ]]; then
    echo "error: $DOI resolves to $resolved, not record $RECORD" >&2
    exit 1
fi

echo "prize_collecting ($DOI): downloading..."
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
for entry in "${FILES[@]}"; do
    read -r name sum <<<"$entry"
    curl -sfL "https://zenodo.org/api/records/$RECORD/files/$name/content" -o "$TMP/$name"
    got="$(md5_of "$TMP/$name")"
    if [[ "$got" != "$sum" ]]; then
        echo "error: $name has md5 $got, the record lists $sum" >&2
        exit 1
    fi
done
mkdir -p "$TMP/pathwyse"
unzip -q "$TMP/PC_instances.zip" -d "$TMP/pathwyse"
"$PYTHON" "$SCRIPT_DIR/pathwyse_to_sppg.py" convert --main "$MAIN" \
    --outdir "$TMP/sppg" "$TMP"/pathwyse/*

rm -rf "$DATA_DIR"
mkdir -p "$DATA_DIR"
mv "$TMP/pathwyse" "$TMP/sppg" "$TMP/PC_results.csv" "$TMP/pathwyse.set" "$DATA_DIR/"
echo "$WANT" >"$STAMP"
echo "prize_collecting: $(find "$DATA_DIR/sppg" -name '*.sppg' | wc -l | tr -d ' ') instances in $DATA_DIR"
