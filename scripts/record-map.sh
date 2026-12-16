#!/usr/bin/env bash

set -o pipefail

state_dir=${RMCS_RECORD_STATE_DIR:-/tmp/rmcs-navigation}
bag_state="$state_dir/last-record-bag"
status_file="$state_dir/record-map.status"
log_file="$state_dir/record-map.log"
point_lio_log="$state_dir/point-lio.log"
loc_log="$state_dir/rmcs-localization.log"
clean_log="$state_dir/clean-map-bundle.log"
work_dir=""

lio_pid=""
loc_pid=""
play_pid=""
map_result=1
map_path=""

mkdir -p "$state_dir"
exec >>"$log_file" 2>&1

log() {
    printf '[record-map %s] %s\n' "$(date '+%F %T')" "$*"
}

set_status() {
    printf '%s\n' "$*" >"$status_file"
}

if [ -n "${RMCS_RECORD_ENV_FILE:-}" ]; then
    env_file=$RMCS_RECORD_ENV_FILE
elif [ -f "$HOME/env_setup.bash" ]; then
    env_file="$HOME/env_setup.bash"
elif [ -f /root/env_setup.bash ]; then
    env_file=/root/env_setup.bash
else
    log "env_setup.bash not found"
    set_status "failed: env_setup.bash not found"
    exit 1
fi

source "$env_file"
export RCUTILS_COLORIZED_OUTPUT=0

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

stop_proc() {
    local pid="$1"
    if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
        kill -INT "$pid" 2>/dev/null || true
        for _ in $(seq 1 5); do
            kill -0 "$pid" 2>/dev/null || break
            sleep 1
        done
        kill -KILL "$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
    fi
}

cleanup() {
    if [ -n "$play_pid" ] && kill -0 "$play_pid" 2>/dev/null; then
        kill -TERM "$play_pid" 2>/dev/null || true
    fi
    stop_proc "$loc_pid"
    loc_pid=""
    stop_proc "$lio_pid"
    lio_pid=""
    if [ -n "$work_dir" ]; then
        rm -rf "$work_dir"
    fi
    if ! bash "$script_dir/stop-navigation.sh"; then
        set_status "failed: navigation shutdown failed (saved map: ${map_path:-none})"
        exit 1
    fi
    if [ "$map_result" -eq 0 ]; then
        set_status "success $map_path"
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

set_status "running"
log "record-map started"

bag_dir="${RMCS_RECORD_BAG:-$(cat "$bag_state" 2>/dev/null || true)}"
if [ -z "$bag_dir" ] && tmux has-session -t record-livox 2>/dev/null; then
    for _ in $(seq 1 10); do
        sleep 1
        bag_dir="$(cat "$bag_state" 2>/dev/null || true)"
        [ -n "$bag_dir" ] && break
    done
fi
if [ -z "$bag_dir" ] || [ ! -d "$bag_dir" ]; then
    log "no record bag found (state: $bag_state)"
    set_status "failed: no record bag"
    exit 1
fi
bag_name="$(basename "$bag_dir")"

if tmux has-session -t record-livox 2>/dev/null; then
    log "stopping recorder: $bag_dir"
    tmux send-keys -t record-livox:bag C-c 2>/dev/null || true
fi

for _ in $(seq 1 30); do
    [ -f "$bag_dir/metadata.yaml" ] && break
    sleep 1
done
tmux kill-session -t record-livox 2>/dev/null || true

if [ ! -f "$bag_dir/metadata.yaml" ]; then
    log "bag metadata not found: $bag_dir"
    set_status "failed: bag metadata not found"
    exit 1
fi

bag_info="$(ros2 bag info "$bag_dir" 2>&1)"
bag_info_status=$?
if [ "$bag_info_status" -ne 0 ]; then
    log "ros2 bag info failed: $bag_info"
    set_status "failed: ros2 bag info failed"
    exit 1
fi

message_count="$(printf '%s\n' "$bag_info" | awk '/^Messages:/ {print $2; exit}')"
if ! [[ "${message_count:-}" =~ ^[0-9]+$ ]] || [ "$message_count" -eq 0 ]; then
    log "bag has no messages: $bag_dir"
    set_status "failed: empty bag"
    exit 1
fi

lid_topic="$(printf '%s\n' "$bag_info" | grep -oE '/livox/lidar_[^ |]+' | head -n 1)"
imu_topic="$(printf '%s\n' "$bag_info" | grep -oE '/livox/imu_[^ |]+' | head -n 1)"
if [ -z "$lid_topic" ] || [ -z "$imu_topic" ]; then
    log "livox lidar/imu topics not found in bag: $bag_dir"
    set_status "failed: livox topics not found"
    exit 1
fi
for topic in "$lid_topic" "$imu_topic"; do
    if ! awk -v topic="$topic" '
        /Topic:/ && index($0, "Topic: " topic " |") {
            for (i = 1; i <= NF; i++)
                if ($i == "Count:" && $(i + 1) + 0 > 0) found = 1
        }
        END {exit !found}
    ' <<<"$bag_info"; then
        set_status "failed: no messages on $topic"
        exit 1
    fi
done

log "bag=$bag_dir messages=$message_count lidar=$lid_topic imu=$imu_topic"

bash "$script_dir/stop-navigation.sh"

mapper_ns="/record_mapper_$$"

point_lio_prefix="$(ros2 pkg prefix point_lio 2>/dev/null || true)"
config_file="$point_lio_prefix/share/point_lio/config/mid360.yaml"
if [ ! -f "$config_file" ]; then
    log "point_lio config not found: $config_file"
    set_status "failed: point_lio config not found"
    exit 1
fi

point_lio_exe="$point_lio_prefix/lib/point_lio/pointlio_mapping"
if [ ! -x "$point_lio_exe" ]; then
    log "point_lio executable not found: $point_lio_exe"
    set_status "failed: point_lio executable not found"
    exit 1
fi

loc_prefix="$(ros2 pkg prefix rmcs_localization 2>/dev/null || true)"
loc_config="$loc_prefix/share/rmcs_localization/config/localization.yaml"
if [ ! -f "$loc_config" ]; then
    log "rmcs_localization config not found: $loc_config"
    set_status "failed: rmcs_localization config not found"
    exit 1
fi

loc_exe="$loc_prefix/lib/rmcs_localization/rmcs_localization"
if [ ! -x "$loc_exe" ]; then
    log "rmcs_localization executable not found: $loc_exe"
    set_status "failed: rmcs_localization executable not found"
    exit 1
fi

clean_exe="$loc_prefix/lib/rmcs_localization/clean_map_bundle"
if [ ! -x "$clean_exe" ]; then
    log "clean_map_bundle executable not found: $clean_exe"
    set_status "failed: clean_map_bundle executable not found"
    exit 1
fi

log "starting point_lio in namespace $mapper_ns"
RCUTILS_COLORIZED_OUTPUT=0 "$point_lio_exe" --ros-args \
    -r __ns:="$mapper_ns" \
    --params-file "$config_file" \
    -p common.lid_topic:="$lid_topic" \
    -p common.imu_topic:="$imu_topic" \
    >"$point_lio_log" 2>&1 &
lio_pid=$!

service_ready=0
for _ in $(seq 1 60); do
    services="$(ros2 service list --no-daemon --spin-time 1 2>/dev/null || true)"
    if grep -qx "$mapper_ns/save_pcd_map" <<<"$services"; then
        service_ready=1
        break
    fi
    if ! kill -0 "$lio_pid" 2>/dev/null; then
        break
    fi
    sleep 1
done
if [ "$service_ready" -ne 1 ]; then
    log "point_lio save service not ready"
    set_status "failed: point_lio not ready"
    exit 1
fi

work_dir="$(mktemp -d /tmp/record-map-work.XXXXXX)"
loc_params="$work_dir/localization.yaml"
sed '1s/^rmcs_localization:/\/**:/' "$loc_config" >"$loc_params"

# Offline mapping uses denser keyframes than online mapless localization.
map_kf_voxel="${RMCS_MAP_KEYFRAME_VOXEL:-0.05}"
map_kf_distance="${RMCS_MAP_KEYFRAME_DISTANCE:-0.5}"
map_kf_angle="${RMCS_MAP_KEYFRAME_ANGLE:-15.0}"

log "starting mapless rmcs_localization in namespace $mapper_ns (kf_voxel=$map_kf_voxel kf_dist=$map_kf_distance kf_angle=$map_kf_angle)"
RCUTILS_COLORIZED_OUTPUT=0 "$loc_exe" --ros-args \
    -r __ns:="$mapper_ns" \
    --params-file "$loc_params" \
    -p use_prior_map:=false \
    -p frontend.pointcloud_topic:="$mapper_ns/cloud_registered_undistort" \
    -p frontend.odometry_topic:="$mapper_ns/odom" \
    -p frontend.pose_source:="odometry" \
    -p 'frontend.reset_service:=""' \
    -p odometry.stream_timeout:=0.0 \
    -p loop_closure.keyframe.voxel:="$map_kf_voxel" \
    -p loop_closure.keyframe.distance:="$map_kf_distance" \
    -p loop_closure.keyframe.angle:="$map_kf_angle" \
    -p debug.publish_registration_clouds:=false \
    >"$loc_log" 2>&1 &
loc_pid=$!

loc_ready=0
reloc_service="$mapper_ns/rmcs_localization/relocalize"
save_bundle_service="$mapper_ns/rmcs_localization/save_map_bundle"
for _ in $(seq 1 60); do
    services="$(ros2 service list --no-daemon --spin-time 1 2>/dev/null || true)"
    if grep -qx "$reloc_service" <<<"$services" && grep -qx "$save_bundle_service" <<<"$services"; then
        loc_ready=1
        break
    fi
    if ! kill -0 "$loc_pid" 2>/dev/null; then
        break
    fi
    sleep 1
done
if [ "$loc_ready" -ne 1 ]; then
    log "rmcs_localization services not ready (see $loc_log)"
    set_status "failed: rmcs_localization not ready"
    exit 1
fi

log "triggering mapless mapping session"
reloc_out="$(timeout 30 ros2 service call "$reloc_service" \
    rmcs_localization/srv/Relocalize "{mode: 'red'}" 2>&1)"
reloc_status=$?
if [ "$reloc_status" -ne 0 ] || ! grep -qi 'accepted=True' <<<"$reloc_out"; then
    log "relocalize trigger failed (status=$reloc_status): $reloc_out"
    set_status "failed: localization mapping trigger failed"
    exit 1
fi
sleep 0.5

log "playing bag: $bag_dir"
ros2 bag play "$bag_dir" &
play_pid=$!
wait "$play_pid"
play_status=$?
play_pid=""
if [ "$play_status" -ne 0 ]; then
    log "bag playback failed with status $play_status"
    set_status "failed: bag playback failed"
    exit 1
fi
sleep 5

if ! kill -0 "$loc_pid" 2>/dev/null; then
    log "rmcs_localization exited prematurely during playback (see $loc_log)"
    set_status "failed: rmcs_localization exited prematurely"
    exit 1
fi

raw_bundle="$work_dir/raw-bundle"
clean_bundle="$work_dir/clean-bundle"

log "requesting keyframe bundle save: $raw_bundle"
save_out="$(timeout 120 ros2 service call "$save_bundle_service" \
    rmcs_localization/srv/SaveMapBundle "{directory: '$raw_bundle', map_voxel: -1.0}" 2>&1)"
save_status=$?
if [ "$save_status" -ne 0 ] || ! grep -qi 'success=True' <<<"$save_out" || [ ! -f "$raw_bundle/keyframes.txt" ]; then
    log "save_map_bundle failed (status=$save_status): $save_out"
    set_status "failed: save_map_bundle failed"
    exit 1
fi
log "keyframe bundle saved: $save_out"

# Release SLAM / localization processes before raycast cleanup to free CPU & memory.
stop_proc "$loc_pid"
loc_pid=""
stop_proc "$lio_pid"
lio_pid=""

set_status "cleaning"
cleanup_voxel="${RMCS_CLEANUP_VOXEL_RESOLUTION:-0.2}"
cleanup_range="${RMCS_CLEANUP_RAYCAST_RANGE:-20.0}"
cleanup_free_obs="${RMCS_CLEANUP_FREE_OBSERVATIONS:-3}"
cleanup_threads="${RMCS_CLEANUP_THREADS:-4}"
cleanup_map_voxel="${RMCS_CLEANUP_MAP_VOXEL:-0.05}"
default_lidar_origin="$(
    awk '
        /^[[:space:]]*init_pose:[[:space:]]*$/ { in_init = 1; next }
        in_init && /^[[:space:]]*translation:[[:space:]]*\[/ {
            gsub(/.*\[|\].*/, "")
            gsub(/,/, " ")
            print
            exit
        }
        in_init && /^[^[:space:]]/ { in_init = 0 }
    ' "$config_file" 2>/dev/null || true
)"
read -r -a cleanup_lidar_origin <<<"${RMCS_CLEANUP_LIDAR_ORIGIN:-${default_lidar_origin:-0 0 0}}"
if [ "${#cleanup_lidar_origin[@]}" -ne 3 ]; then
    log "invalid RMCS_CLEANUP_LIDAR_ORIGIN: ${RMCS_CLEANUP_LIDAR_ORIGIN:-$default_lidar_origin}"
    set_status "failed: invalid cleanup lidar origin"
    exit 1
fi

log "running clean_map_bundle: in=$raw_bundle out=$clean_bundle lidar_origin=(${cleanup_lidar_origin[*]}) voxel=$cleanup_voxel range=$cleanup_range free_obs=$cleanup_free_obs threads=$cleanup_threads map_voxel=$cleanup_map_voxel"
if ! "$clean_exe" \
    --in "$raw_bundle" \
    --out "$clean_bundle" \
    --lidar-origin "${cleanup_lidar_origin[0]}" "${cleanup_lidar_origin[1]}" "${cleanup_lidar_origin[2]}" \
    --voxel-resolution "$cleanup_voxel" \
    --raycast-range "$cleanup_range" \
    --free-observations "$cleanup_free_obs" \
    --threads "$cleanup_threads" \
    --map-voxel "$cleanup_map_voxel" \
    >"$clean_log" 2>&1; then
    log "clean_map_bundle failed (see $clean_log)"
    set_status "failed: clean_map_bundle failed"
    exit 1
fi

saved_pcd="$clean_bundle/map.pcd"
if [ -f "$saved_pcd" ] && [ -s "$saved_pcd" ]; then
    maps_dir="$(dirname "$bag_dir")/maps"
    if ! mkdir -p "$maps_dir"; then
        set_status "failed: cannot create maps directory"
        exit 1
    fi
    dest="$maps_dir/$bag_name.pcd"
    if ! cp -f "$saved_pcd" "$dest.tmp.$$" || ! mv -f "$dest.tmp.$$" "$dest"; then
        set_status "failed: cannot copy map to $dest"
        exit 1
    fi
    log "cleaned map saved: $dest"
    map_path=$dest
    map_result=0
    set_status "saved $dest"
else
    log "no valid cleaned pcd produced (expected: $saved_pcd)"
    set_status "failed: no valid pcd produced"
    exit 1
fi
