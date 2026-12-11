#!/usr/bin/env bash
set -o pipefail

if [[ $# -ne 2 ]]; then
    echo "Usage: bash run_cfd.sh INPUT_CASE NEW_OUTPUT_DIRECTORY" >&2
    exit 2
fi
input=$(realpath "$1")
output=$(realpath -m "$2")
[[ -f "$input/case.json" ]] || { echo "Missing case manifest" >&2; exit 2; }
[[ ! -e "$output" ]] || { echo "Output already exists: $output" >&2; exit 2; }

if [[ -r /usr/lib/openfoam/openfoam2606/etc/bashrc ]]; then
    source /usr/lib/openfoam/openfoam2606/etc/bashrc
elif [[ -r /opt/openfoam2606/etc/bashrc ]]; then
    source /opt/openfoam2606/etc/bashrc
fi
set -e
command -v interFoam >/dev/null
command -v blockMesh >/dev/null
if [[ $WM_PROJECT_VERSION != *2606* ]]; then
    echo "Expected OpenCFD OpenFOAM v2606." >&2
    exit 2
fi

work=$(mktemp -d)
mkdir -p "$(dirname "$output")"
mkdir "$output"
publish() {
    status=$?
    trap - EXIT
    cp -R "$work/." "$output/"
    printf '%s\n' "$status" >"$output/exit-status"
    if [[ $status -eq 0 ]]; then
        rm -r -- "$work"
    else
        echo "Preserved failed run in $output and $work" >&2
    fi
    exit "$status"
}
trap publish EXIT
trap 'exit 124' TERM
trap 'exit 130' INT
cp -R "$input/." "$work/"
cd "$work"
printf "%s\n" "$WM_PROJECT_VERSION" > solver-version
dpkg-query -W openfoam2606 >> solver-version 2>/dev/null || true
blockMesh > log.blockMesh 2>&1
if [[ -f system/snappyHexMeshDict ]]; then
    snappyHexMesh -overwrite > log.snappyHexMesh 2>&1
fi
checkMesh -allTopology -allGeometry > log.checkMesh.strict 2>&1 || true
checkMesh > log.checkMesh 2>&1
grep -q 'Mesh OK' log.checkMesh
setFields > log.setFields 2>&1
if [[ -f system/setAlphaFieldDict ]]; then
    setAlphaField -time 0 > log.setAlphaField 2>&1
fi
/usr/bin/time -v -o solver-resources.txt interFoam > log.interFoam 2>&1
grep -q '^End$' log.interFoam
