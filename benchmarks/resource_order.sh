# shellcheck shell=bash
# resource_order.sh — sourced by the run scripts: which resource a .graph file's
# solve lists first, time or capacity (`--first-resource`), and the CSV column
# that records it.
#
# A bidirectional search splits on the first resource, so rows of two orders do
# not compare: a CSV holds .graph rows of one order, and each run says which.
# The column, first_resource, is the last one, and empty on .sppcc and .vrp.

# check_first_resource ORDER — exit 1 on anything but time or capacity.
check_first_resource() {
  case "$1" in
    time|capacity) ;;
    *) echo "Error: --first-resource must be time or capacity, not $1" >&2; exit 1 ;;
  esac
}

# add_columns CSV HEADER CELLS — give a CSV from before HEADER's last columns
# CELLS (such as ",,", after each row's last cell) and first_resource. Both
# scripts listed capacity first until #291, so that is what the rows of the
# rcspp sets, named ngK, get.
add_columns() {
  local csv="$1" header="$2" cells="$3" tmp
  tmp="$(mktemp "$csv.XXXXXX")"
  awk -F, -v header="$header" -v cells="$cells" '
    NR == 1 {print header; next}
    NF == 0 {next}
    {print $0 cells "," ($2 ~ /^ng[0-9]+$/ ? "capacity" : "")}' "$csv" > "$tmp"
  mv "$tmp" "$csv"
}

# refuse_other_order CSV ORDER FILE... — exit 1 when FILE... has a .graph file
# and the CSV a row of the other order.
refuse_other_order() {
  local csv="$1" order="$2" file graphs=0
  shift 2
  for file in "$@"; do
    if [[ "$file" == *.graph ]]; then graphs=1; fi
  done
  if [[ $graphs -eq 1 ]] &&
    awk -F, -v o="$order" 'NR > 1 && $NF != "" && $NF != o {found = 1} END {exit !found}' "$csv"; then
    echo "Error: $csv has .graph rows with another resource first than $order." >&2
    echo "Write to another CSV, remove those rows, or give --first-resource as they have it." >&2
    exit 1
  fi
}
