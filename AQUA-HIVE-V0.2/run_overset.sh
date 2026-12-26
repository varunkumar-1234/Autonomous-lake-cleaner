#!/usr/bin/env bash
set -o pipefail
if [[ $# -ne 2 ]]; then
    echo "Usage: bash run_overset.sh INPUT NEW_OUTPUT" >&2
    exit 2
fi
project=$(cd "$(dirname "$0")" && pwd)
input=$(realpath "$1")
output=$(realpath -m "$2")
[[ ! -e "$output" && -f "$input/case.json" ]] || exit 2
if [[ -r /usr/lib/openfoam/openfoam2606/etc/bashrc ]]; then
    source /usr/lib/openfoam/openfoam2606/etc/bashrc
fi
set -e
command -v overInterDyMFoam >/dev/null
limit=${AQUAHIVE_CASE_LIMIT_S:-0}
if [[ ! "$limit" =~ ^[0-9]+$ ]]; then
    echo "AQUAHIVE_CASE_LIMIT_S must be a non-negative integer." >&2
    exit 2
fi
solver=(overInterDyMFoam)
if [[ "$limit" != 0 ]]; then
    solver=(timeout "$limit" "${solver[@]}")
fi
work=$(mktemp -d)
driver_pid=""
mkdir -p "$output"
publish() {
    status=$?
    trap - EXIT
    if [[ -n "$driver_pid" ]]; then
        touch "$work/background/bridge/finished"
        if ! wait "$driver_pid" && [[ $status -eq 0 ]]; then
            status=1
        fi
    fi
    cp -R "$work/." "$output/"
    printf '%s\n' "$status" > "$output/exit-status"
    if [[ $status == 0 && "$work" == /tmp/tmp.* ]]; then
        rm -r -- "$work"
    fi
    exit "$status"
}
trap publish EXIT
trap 'exit 124' TERM
trap 'exit 130' INT
cp -R "$input/." "$work/"
for zone in "$work"/zone-*; do
    cd "$zone"
    blockMesh > log.blockMesh 2>&1
    snappyHexMesh -overwrite > log.snappyHexMesh 2>&1
    checkMesh > log.checkMesh 2>&1
    grep -q 'Mesh OK' log.checkMesh
done
cd "$work/background"
blockMesh > log.blockMesh 2>&1
if [[ -f system/snappyHexMeshDict ]]; then
    snappyHexMesh -overwrite > log.snappyHexMesh 2>&1
fi
for zone in "$work"/zone-*; do
    mergeMeshes . "$zone" -overwrite > "log.merge.$(basename "$zone")" 2>&1
done
topoSet > log.topoSet 2>&1
if grep -Eq 'cellSet boatCells[0-9]+ now size 0' log.topoSet; then
    echo "At least one moving hull has an empty cell set." >&2
    exit 1
fi
setFields > log.setFields 2>&1
if [[ -f system/setAlphaFieldDict ]]; then
    setAlphaField -lib liboverset.so -time 0 > log.setAlphaField 2>&1
fi
if grep -q '"coupled": true' ../case.json; then
    [[ -r "$FOAM_USER_LIBBIN/libaquaActuation.so" ]]
    python3 -B "$project/coupled_driver.py" "$work/background" "$work/case.json" > log.driver 2>&1 &
    driver_pid=$!
    for attempt in {1..100}; do
        [[ -f bridge/points ]] && break
        sleep .1
    done
    [[ -f bridge/points ]]
fi
/usr/bin/time -v -o solver-resources.txt "${solver[@]}" > log.overInterDyMFoam 2>&1
grep -q '^End$' log.overInterDyMFoam
