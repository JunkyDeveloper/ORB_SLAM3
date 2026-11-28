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
RESULTS="$(realpath -m "${3:-$ROOT/../rs-hackatum-2026/results/results_euroc_color_patch3}")/$MODE"
GT_DIR="$(realpath -m "$GT_DIR")"

case "$MODE" in
    stereo)          BIN="$ROOT/Examples/Stereo/stereo_euroc" ;;
    stereo_inertial) BIN="$ROOT/Examples/Stereo-Inertial/stereo_inertial_euroc" ;;
    mono_inertial)   BIN="$ROOT/Examples/Monocular-Inertial/mono_inertial_euroc" ;;
    *) echo "Unknown mode: $MODE"; usage 1 ;;
esac
YAML_NAME="orbslam3_$MODE.yaml"
VOC="$ROOT/Vocabulary/ORBvoc.txt"

# IMU overrides for inertial modes (env vars win). Floats must keep a '.' or 'e'
# so OpenCV FileStorage reads them as real.
IMU_NOISE_GYRO="${IMU_NOISE_GYRO:-1.8e-3}"
IMU_NOISE_ACC="${IMU_NOISE_ACC:-5.5e-3}"
IMU_GYRO_WALK="${IMU_GYRO_WALK:-1.9e-4}"
IMU_ACC_WALK="${IMU_ACC_WALK:-3.0e-3}"
IMU_INIT_MIN_MOTION="${IMU_INIT_MIN_MOTION:-0.002}"
IMU_INIT_MIN_TIME="${IMU_INIT_MIN_TIME:-3.0}"
IMU_INIT_RESET_TIME="${IMU_INIT_RESET_TIME:-10.0}"
IMU_INIT_DEBUG="${IMU_INIT_DEBUG:-1}"
# Inertial BA 1/2 fire at 5 s / 15 s of moving time in stock ORB-SLAM3; our sequences
# are ~20 s with mTinit ending at 3-7 s, so VIBA 2 never ran. Fire them earlier.
IMU_VIBA_TIME1="${IMU_VIBA_TIME1:-1.5}"
IMU_VIBA_TIME2="${IMU_VIBA_TIME2:-3.0}"
# Visual overrides (all modes). Empty -> keep per-sequence generated value.
# 3000 features: stereo-inertial mean ATE 2.31 -> ~2.18 mm vs ~1900 (generated).
ORB_N_FEATURES="${ORB_N_FEATURES-3000}"
STEREO_THDEPTH="${STEREO_THDEPTH:-}"
ORB_INI_FAST="${ORB_INI_FAST:-}"
ORB_MIN_FAST="${ORB_MIN_FAST:-}"

# set_key KEY VALUE FILE: replace "KEY: ..." line or append it
set_key() {
    local k="${1//./\\.}"
    if grep -q "^$k:" "$3"; then
        sed -i "s|^$k:.*|$1: $2|" "$3"
    else
        echo "$1: $2" >> "$3"
    fi
}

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
        set_key IMU.fastInit 1 "$yaml"
        # Generated noise is a EuRoC placeholder; ZED X Mini quiet-window estimate is
        # ~10x (gyro) / ~3x (acc) higher -> IMU was over-trusted at init.
        set_key IMU.NoiseGyro "$IMU_NOISE_GYRO" "$yaml"
        set_key IMU.NoiseAcc  "$IMU_NOISE_ACC"  "$yaml"
        set_key IMU.GyroWalk  "$IMU_GYRO_WALK"  "$yaml"
        set_key IMU.AccWalk   "$IMU_ACC_WALK"   "$yaml"
        # Handheld moves ~0.1 m/s: stock 2 cm / 10 s "Not enough motion" check resets
        # the map right after every IMU init. Relax it and give init a longer window.
        set_key IMU.initMinMotion "$IMU_INIT_MIN_MOTION" "$yaml"
        set_key IMU.initMinTime   "$IMU_INIT_MIN_TIME"   "$yaml"
        set_key IMU.initResetTime "$IMU_INIT_RESET_TIME" "$yaml"
        set_key IMU.initDebug     "$IMU_INIT_DEBUG"      "$yaml"
        set_key IMU.vibaTime1     "$IMU_VIBA_TIME1"      "$yaml"
        set_key IMU.vibaTime2     "$IMU_VIBA_TIME2"      "$yaml"
    fi
    [[ -n "$ORB_N_FEATURES" ]] && set_key ORBextractor.nFeatures "$ORB_N_FEATURES" "$yaml"
    [[ -n "$STEREO_THDEPTH" ]] && set_key Stereo.ThDepth         "$STEREO_THDEPTH" "$yaml"
    [[ -n "$ORB_INI_FAST"   ]] && set_key ORBextractor.iniThFAST "$ORB_INI_FAST"   "$yaml"
    [[ -n "$ORB_MIN_FAST"   ]] && set_key ORBextractor.minThFAST "$ORB_MIN_FAST"   "$yaml"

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
