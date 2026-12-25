#!/usr/bin/env bash
# Run on trusted, completed step-33 directories only. E.g.:
# bash tools/agg_early_route.sh NEW_DIR BASE/reset BASE/resetbus OTHER/resetwide
set -euo pipefail
repo=$(cd "$(dirname "$0")/.." && pwd)
image=$(awk -F= '/^export image=/{print $2}' "$repo/tools/ihp.sh")
result=$1
shift
mkdir "$result"
result=$(realpath "$result")
cp "$repo/tools/agg_early_route.tcl" "$result/"
for item in "$@"; do
    dir=$(realpath "$item")
    name=$(basename "$dir")
    [[ $name =~ ^[a-zA-Z0-9_-]+$ && ! -e "$result/$name.log" ]]
    files=("$dir"/*.odb)
    [[ ${#files[@]} == 1 && -s ${files[0]} ]]
    sha256sum "${files[0]}" >> "$result/inputs.sha256"
    podman run --rm --network=none --memory=850m --cpu-shares=128 \
        -v "$dir:$dir:ro" -v "$result:$result:ro" -w /tmp -e ODB_PATH="${files[0]}" \
        "$image" openroad -no_splash -exit -threads 2 "$result/agg_early_route.tcl" \
        > "$result/$name.log" 2>&1
    echo "$name"
    grep -E 'Global adjustment:|^Total +[0-9]+|Total wirelength:' "$result/$name.log"
done
sha256sum --quiet -c "$result/inputs.sha256"
