#!/usr/bin/env bash
set -o pipefail
if [[ -r /usr/lib/openfoam/openfoam2606/etc/bashrc ]]; then
    source /usr/lib/openfoam/openfoam2606/etc/bashrc
fi
set -e
[[ "$WM_PROJECT_VERSION" == *2606* ]]
root=$(cd "$(dirname "$0")" && pwd)
build=$(mktemp -d)
cp -R "$root/foam/." "$build/"
cd "$build"
wmake libso
if [[ "$build" == /tmp/tmp.* ]]; then
    cd /
    rm -r -- "$build"
fi
