#!/usr/bin/env bash
# run.sh
# One-shot entry point for the SEM_ROBOT demo.
#
# Usage:
#   bash run.sh             # build + launch everything
#   bash run.sh --no-build  # skip colcon build (faster if already built)
#   bash run.sh --help
#
# Workspace layout this script supports:
#
#   Option A (recommended): script lives at the workspace root, with the
#   package in <root>/src/SEM_ROBOT/ :
#       <ws_root>/
#       ├── run.sh
#       └── src/
#           └── SEM_ROBOT/
#               ├── package.xml
#               ├── CMakeLists.txt
#               ├── src/*.py
#               ├── launch/, config/, pddl/, Maps/, ...
#
#   Option B (current repo layout): script lives inside the package itself,
#   and the package directory IS the colcon "src/" entry. The script
#   auto-detects this case and builds a temporary workspace one level up.
#       <repo>/
#       ├── run.sh
#       ├── package.xml
#       ├── CMakeLists.txt
#       └── src/*.py
#
# What it does:
#   1. Sources ROS 2 Humble (with set +e around source: ROS scripts sometimes
#      return non-zero from internal checks even on success)
#   2. Verifies the ros2 command is available
#   3. Sets TURTLEBOT3_MODEL and Gazebo/log env vars
#   4. Detects workspace layout and chooses the correct colcon root
#   5. Runs colcon build --packages-select SEM_ROBOT (unless --no-build)
#   6. Sources the install overlay
#   7. Pre-flight package checks
#   8. exec ros2 launch SEM_ROBOT simulation.launch.py
#
# github : adityawardhanm
# ──────────────────────────────────────────────────────────────────────────────

# NOTE: deliberately NOT using `set -e`. ROS setup scripts and colcon both
# return non-zero from harmless internal checks; we handle each step's exit
# code explicitly instead.
set -u
set -o pipefail

# ── constants ─────────────────────────────────────────────────────────────────
ROS_DISTRO="humble"
ROS_SETUP="/opt/ros/${ROS_DISTRO}/setup.bash"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# ── colours / helpers ─────────────────────────────────────────────────────────
RED='\033[0;31m'; GRN='\033[0;32m'; YLW='\033[0;33m'
CYN='\033[0;36m'; WHT='\033[1;37m'; RST='\033[0m'

info()  { echo -e "${CYN}[SEM-ROBOT]${RST} $*"; }
ok()    { echo -e "${GRN}[SEM-ROBOT]${RST} $*"; }
warn()  { echo -e "${YLW}[SEM-ROBOT]${RST} $*" >&2; }
die()   { echo -e "${RED}[SEM-ROBOT] ERROR:${RST} $*" >&2; exit 1; }

usage() {
    cat <<'EOF'
Usage: bash run.sh [OPTIONS]

Options:
  --no-build   Skip colcon build (use if already compiled)
  --help, -h   Show this message

Examples:
  bash run.sh             # full build then launch
  bash run.sh --no-build  # skip build, just launch
EOF
    exit 0
}

# ── argument parsing ──────────────────────────────────────────────────────────
DO_BUILD=true
for arg in "$@"; do
    case "$arg" in
        --no-build) DO_BUILD=false ;;
        --help|-h)  usage ;;
        *) die "Unknown argument: $arg (try --help)" ;;
    esac
done

# ── 1. Source ROS 2 ───────────────────────────────────────────────────────────
info "Sourcing ROS 2 ${ROS_DISTRO} ..."
[[ -f "$ROS_SETUP" ]] || die "ROS 2 setup not found at ${ROS_SETUP}. Is ros-humble-* installed?"

# ROS setup.bash references vars like $AMENT_TRACE_SETUP_FILES without defaults;
# temporarily disable set -u so it doesn't blow up under our strict mode.
# shellcheck source=/dev/null
set +u
source "$ROS_SETUP" || true
set -u

command -v ros2 >/dev/null 2>&1 || die "ros2 command not found after sourcing ${ROS_SETUP}"
ok "ROS 2 ${ROS_DISTRO} sourced."

# ── 2. Environment variables ──────────────────────────────────────────────────
info "Setting environment variables ..."
export TURTLEBOT3_MODEL="${TURTLEBOT3_MODEL:-burger}"

# Compose GAZEBO_MODEL_PATH carefully — avoid leading colon when unset.
_TB3_MODELS="/opt/ros/${ROS_DISTRO}/share/turtlebot3_gazebo/models"
if [[ -z "${GAZEBO_MODEL_PATH:-}" ]]; then
    export GAZEBO_MODEL_PATH="${_TB3_MODELS}"
else
    export GAZEBO_MODEL_PATH="${GAZEBO_MODEL_PATH}:${_TB3_MODELS}"
fi

# Stability flags (no-op outside WSL2)
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-0}"
export SVGA_VGPU10="${SVGA_VGPU10:-0}"

# Keep dashboard readable
export RCUTILS_LOGGING_SEVERITY_THRESHOLD="${RCUTILS_LOGGING_SEVERITY_THRESHOLD:-WARN}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

ok "TURTLEBOT3_MODEL=${TURTLEBOT3_MODEL}"

# ── 3. Detect colcon workspace layout ─────────────────────────────────────────
# We support two layouts (see header). Detect which one we're in.
WS_ROOT=""

if [[ -d "${SCRIPT_DIR}/src/SEM_ROBOT" && -f "${SCRIPT_DIR}/src/SEM_ROBOT/package.xml" ]]; then
    # Option A: script is at workspace root, package lives in src/SEM_ROBOT/
    WS_ROOT="${SCRIPT_DIR}"
    info "Workspace layout: Option A (script at ws root)"
elif [[ -f "${SCRIPT_DIR}/package.xml" && -f "${SCRIPT_DIR}/CMakeLists.txt" ]]; then
    # Option B: script lives inside the package; parent dir is the ws root
    # whose 'src/' must contain a symlink/copy of this package.
    PARENT_DIR="$(dirname "${SCRIPT_DIR}")"
    PARENT_NAME="$(basename "${SCRIPT_DIR}")"

    # If parent looks like a colcon ws already (has src/), use it
    if [[ -d "${PARENT_DIR}/src" ]]; then
        WS_ROOT="${PARENT_DIR}"
        # Ensure our package is reachable from <ws>/src/
        if [[ ! -e "${PARENT_DIR}/src/SEM_ROBOT" ]]; then
            info "Linking package into ${PARENT_DIR}/src/SEM_ROBOT ..."
            ln -sfn "${SCRIPT_DIR}" "${PARENT_DIR}/src/SEM_ROBOT" \
                || die "Could not create symlink ${PARENT_DIR}/src/SEM_ROBOT"
        fi
        info "Workspace layout: Option B (script in package, ws = parent)"
    else
        # No usable ws — synthesise one alongside the repo
        WS_ROOT="${SCRIPT_DIR}/.ros2_ws"
        mkdir -p "${WS_ROOT}/src"
        if [[ ! -e "${WS_ROOT}/src/SEM_ROBOT" ]]; then
            info "Synthesising colcon workspace at ${WS_ROOT}"
            ln -sfn "${SCRIPT_DIR}" "${WS_ROOT}/src/SEM_ROBOT" \
                || die "Could not link package into synthetic ws"
        fi
        info "Workspace layout: synthesised at ${WS_ROOT}"
    fi
else
    die "Could not locate SEM_ROBOT package. Expected either:
       ${SCRIPT_DIR}/src/SEM_ROBOT/package.xml , or
       ${SCRIPT_DIR}/package.xml  (script inside package)"
fi

INSTALL_SETUP="${WS_ROOT}/install/setup.bash"

# ── 4. colcon build ───────────────────────────────────────────────────────────
cd "$WS_ROOT" || die "Could not cd to ${WS_ROOT}"

if [[ "$DO_BUILD" == "true" ]]; then
    info "Building workspace (${WS_ROOT}) with colcon ..."
    # Run colcon directly — don't pipe to grep, that would mask its exit code.
    if ! colcon build \
            --symlink-install \
            --cmake-args -DCMAKE_BUILD_TYPE=Release \
            --packages-select SEM_ROBOT; then
        die "colcon build failed. See output above."
    fi
    ok "Build complete."
else
    warn "--no-build: skipping colcon build."
fi

# ── 5. Source install overlay ─────────────────────────────────────────────────
[[ -f "$INSTALL_SETUP" ]] \
    || die "Install overlay not found at ${INSTALL_SETUP}. Run without --no-build first."

info "Sourcing install overlay ..."
# shellcheck source=/dev/null
# colcon-generated setup.bash references $COLCON_TRACE without a default;
# temporarily disable set -u so it doesn't blow up under our strict mode.
set +u
source "$INSTALL_SETUP" || true
set -u
ok "Overlay sourced."

# ── 6. Pre-flight checks ──────────────────────────────────────────────────────
info "Checking required packages ..."

check_pkg() {
    local pkg="$1"
    if ros2 pkg list 2>/dev/null | grep -qx "$pkg"; then
        return 0
    else
        warn "Package '${pkg}' not found — launch may fail."
        return 1
    fi
}

check_pkg SEM_ROBOT          || true
check_pkg turtlebot3_gazebo  || true
check_pkg nav2_bringup       || true
check_pkg plansys2_bringup   || true

# Map file lives inside the package
MAP_CANDIDATES=(
    "${SCRIPT_DIR}/Maps/house_explored.yaml"
    "${WS_ROOT}/src/SEM_ROBOT/Maps/house_explored.yaml"
)
MAP_FOUND=""
for m in "${MAP_CANDIDATES[@]}"; do
    [[ -f "$m" ]] && { MAP_FOUND="$m"; break; }
done
[[ -n "$MAP_FOUND" ]] || warn "house_explored.yaml not found — Nav2 localisation will fail."

# ── 7. Kill stale Gazebo processes from previous run ─────────────────────────
# gzserver exit code 255 = port 11345 still held, or stale POSIX SHM / temp
# files from a session that wasn't fully torn down.
# Use SIGKILL (-9) so orphan gzserver can't ignore the signal.
info "Cleaning up any stale Gazebo processes ..."
pkill -9 -f gzserver 2>/dev/null || true
pkill -9 -f gzclient 2>/dev/null || true

# Release Gazebo master port (11345) if anything still holds it.
if command -v fuser >/dev/null 2>&1; then
    fuser -k 11345/tcp 2>/dev/null || true
fi

# Remove Gazebo temp / shared-memory files.
rm -f /tmp/gazebo-*   2>/dev/null || true
rm -f /tmp/.gazebo-*  2>/dev/null || true

sleep 2   # give the kernel time to release the port and SHM segments

# ── 9. Banner ─────────────────────────────────────────────────────────────────
echo ""
echo -e "${WHT}════════════════════════════════════════════════════════════════════════${RST}"
echo -e "${WHT}  SEM-ROBOT Smart Energy Management — Full System Launch               ${RST}"
echo -e "${WHT}════════════════════════════════════════════════════════════════════════${RST}"
echo -e "  ${CYN}Gazebo${RST}    TurtleBot3 house world (${TURTLEBOT3_MODEL})"
echo -e "  ${CYN}Nav2${RST}      AMCL + DWB controller + costmaps"
echo -e "  ${CYN}RViz2${RST}     Visualisation (logged to file)"
echo -e "  ${CYN}PlanSys2${RST}  PDDL planner               [+5 s delay]"
echo -e "  ${CYN}OccSim${RST}    Occupancy + energy table   [+5 s delay]"
echo -e "  ${CYN}EnergyMgr${RST} Patrol controller          [+15 s delay]"
echo -e "${WHT}════════════════════════════════════════════════════════════════════════${RST}"
echo -e "  Press ${RED}Ctrl+C${RST} to stop everything."
echo ""

# ── 10. Launch ────────────────────────────────────────────────────────────────
info "Launching ..."
exec ros2 launch SEM_ROBOT simulation.launch.py use_sim_time:=true
