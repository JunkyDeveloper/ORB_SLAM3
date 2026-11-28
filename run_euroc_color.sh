#!/usr/bin/env bash
# Run ORB-SLAM3 on the first N sequences of dataset_euroc_color.
# Usage: ./run_euroc_color.sh [-m mode] [-g gt_dir] [dataset_dir] [num_seqs] [results_dir]
#   mode:   stereo | stereo_inertial (default) | mono_inertial
#   gt_dir: folder with <seq>/trajectory.txt (default: ../dataset_extracted)
# Results land in <results_dir>/<mode>/<seq>/ (see README.md written there).
set -u

usage() {
    sed -n '2,6p' "$0" | sed 's/^# \{0,1\}//'
    exit "${1:-0}"
}

ROOT="$(cd "$(dirname "$0")" && pwd)"
MODE="stereo_inertial"
GT_DIR="$ROOT/../dataset_extracted"
while getopts "m:g:h" opt; do
    case "$opt" in
        m) MODE="$OPTARG" ;;
        g) GT_DIR="$OPTARG" ;;
        h) usage 0 ;;
        *) usage 1 ;;
    esac
done
shift $((OPTIND - 1))

DATASET="$(realpath "${1:-$ROOT/../dataset_euroc_color}")"
NUM="${2:-10}"
RESULTS="$(realpath -m "${3:-$ROOT/../rs-hackatum-2026/results/results_euroc_color}")/$MODE"
GT_DIR="$(realpath -m "$GT_DIR")"

case "$MODE" in
    stereo)          BIN="$ROOT/Examples/Stereo/stereo_euroc" ;;
    stereo_inertial) BIN="$ROOT/Examples/Stereo-Inertial/stereo_inertial_euroc" ;;
    mono_inertial)   BIN="$ROOT/Examples/Monocular-Inertial/mono_inertial_euroc" ;;
    *) echo "Unknown mode: $MODE"; usage 1 ;;
esac
YAML_NAME="orbslam3_$MODE.yaml"
VOC="$ROOT/Vocabulary/ORBvoc.txt"

# Pangolin is installed to ~/.local/lib, which the loader doesn't search by default
export LD_LIBRARY_PATH="$HOME/.local/lib:$ROOT/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

echo "Mode: $MODE | dataset: $DATASET | gt: $GT_DIR | results: $RESULTS"
mkdir -p "$RESULTS"

cat > "$RESULTS/README.md" <<EOF
# ORB-SLAM3 results: $MODE

One folder per sequence:

| File | Content |
|------|---------|
| \`f_<seq>.txt\`  | Pose of **every tracked frame** (full trajectory). Frames tracked while lost or in a discarded map are missing. |
| \`kf_<seq>.txt\` | Pose of **keyframes only** (sparse subset, after local BA / loop closure refinement). |
| \`gt.txt\`       | Ground truth, copied unchanged from \`dataset_extracted/<seq>/trajectory.txt\`. Timestamps in **milliseconds**. |
| \`gt_s.txt\`     | Same ground truth with timestamps converted to **seconds**, matching f_/kf_ files. Use this one for evaluation. |
| \`<seq>.yaml\`   | Exact settings file used for the run. |
| \`<seq>.log\`    | Full ORB-SLAM3 console output. |

All trajectory files are TUM format: \`timestamp[s] tx ty tz qx qy qz qw\`.

- Estimated poses (f_, kf_) and ground truth are both the **left camera** pose (T_world_cam).
- ORB-SLAM3 world frame = first frame of the biggest map, so the trajectory starts at identity.
  For stereo the scale is metric; still align before comparing (SE3, or Sim3 for mono).
- Only the **biggest map** is saved. If tracking was lost and a new map started, poses of the
  smaller maps are dropped, so f_ can have fewer lines than there are frames.

Example evaluation with evo:

    evo_ape tum seq01/gt_s.txt seq01/f_seq01.txt -a --plot
    evo_ape tum seq01/gt_s.txt seq01/kf_seq01.txt -a
EOF

failed=()
skipped=()
summary=()

for i in $(seq 1 "$NUM"); do
    s=$(printf "seq%02d" "$i")
    dir="$DATASET/$s"
    out="$RESULTS/$s"
    if [[ ! -f "$dir/$YAML_NAME" ]]; then
        echo "[$s] missing $dir/$YAML_NAME, skipped"
        skipped+=("$s")
        continue
    fi

    echo "===== [$s] running ====="
    rm -rf "$out"
    mkdir -p "$out"

    yaml="$out/$s.yaml"
    cp "$dir/$YAML_NAME" "$yaml"
    if [[ "$MODE" != "stereo" ]]; then
        # Generated yaml has IMU.fastInit: 0 -> init waits for an acceleration jump
        # that never comes ("not enough acceleration"). Force fast init.
        sed -i 's/^IMU\.fastInit:.*/IMU.fastInit: 1/' "$yaml"
        grep -q '^IMU\.fastInit:' "$yaml" || echo 'IMU.fastInit: 1' >> "$yaml"
    fi

    gt="$GT_DIR/$s/trajectory.txt"
    if [[ -f "$gt" ]]; then
        cp "$gt" "$out/gt.txt"
        # ms -> s so timestamps match ORB-SLAM3 output
        LC_ALL=C awk '/^#/ || NF==0 {print; next} {$1=sprintf("%.6f", $1/1000); print}' "$gt" > "$out/gt_s.txt"
    else
        echo "[$s] warning: no ground truth at $gt"
    fi

    # Binary writes f_<name>.txt / kf_<name>.txt into the cwd, so run inside the seq folder
    (cd "$out" && "$BIN" "$VOC" "$yaml" "$dir" "$dir/timestamps.txt" "$s") > "$out/$s.log" 2>&1
    rc=$?

    if [[ $rc -eq 0 && -s "$out/f_$s.txt" ]]; then
        poses=$(grep -cv '^#' "$out/f_$s.txt")
        kfs=$(grep -cv '^#' "$out/kf_$s.txt" 2>/dev/null || echo 0)
        frames=$(wc -l < "$dir/timestamps.txt")
        echo "[$s] ok: $poses/$frames frames tracked, $kfs keyframes"
        summary+=("$s $poses/$frames frames, $kfs KFs")
    else
        echo "[$s] FAILED (exit $rc), see $out/$s.log"
        failed+=("$s")
        summary+=("$s FAILED (exit $rc)")
    fi
done

printf '%s\n' "${summary[@]}" > "$RESULTS/summary.txt"

echo
echo "Done. Results in $RESULTS"
[[ ${#skipped[@]} -gt 0 ]] && echo "Skipped: ${skipped[*]}"
[[ ${#failed[@]} -gt 0 ]] && echo "Failed: ${failed[*]}" && exit 1
exit 0
