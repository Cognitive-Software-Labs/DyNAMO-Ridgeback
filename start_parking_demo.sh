#!/bin/bash
# One owned simulation launch; Ctrl-C shuts down its process tree.
set -e
PARKING_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PARKING_BACKEND="${1:-}"
case "$PARKING_BACKEND" in
    gz|isaac) shift ;;
    *) echo "Usage: $0 gz|isaac [--parallel] [--plan-only|--planning-only] [name:=value ...]" >&2; exit 2 ;;
esac
PARKING_PARALLEL=false
PARKING_OPTIONS=()
for PARKING_OPTION in "$@"; do
    if [ "$PARKING_OPTION" = --parallel ]; then
        PARKING_PARALLEL=true
    else
        PARKING_OPTIONS+=("$PARKING_OPTION")
    fi
done
set -- "${PARKING_OPTIONS[@]}"
if $PARKING_PARALLEL && [ "$PARKING_BACKEND" != gz ]; then
    echo '--parallel is supported only for Gazebo.' >&2; exit 2
fi
PARKING_PLAN_ONLY=false
PARKING_EXPLORE=true
PARKING_MOCK=false
PARKING_DRIVE=true
if [ "${1:-}" = --plan-only ]; then
    shift
    PARKING_PLAN_ONLY=true
    PARKING_EXPLORE=false
    PARKING_MOCK=true
    PARKING_DRIVE=false
elif [ "${1:-}" = --planning-only ]; then
    shift
    # Existing exploration (including G1 mapping/observation return) may move;
    # the pre-parking/final/wait/return-to-start execution remains disabled.
    PARKING_DRIVE=false
fi

# No broad cleanup: refuse another simulator rather than touching its owner.
if ! $PARKING_PARALLEL; then
    exec 9>"${XDG_RUNTIME_DIR:-/tmp}/ridgeback-parking-${UID}.lock"
    flock -n 9 || { echo 'Another parking demo owns this workstation lock.' >&2; exit 1; }
    if pgrep -u "$(id -u)" -f '(^|/)(isaac_runner\.py|gzserver)( |$)|[/ ]gz sim( |$)' >/dev/null; then   # dev copy: own simulators only (shared machine, as Phase 2)
        echo 'A simulator is already running. Stop it in its owning terminal before this demo.' >&2
        exit 1
    fi
fi
source "$PARKING_ROOT/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=83 ROS_LOCALHOST_ONLY=1
export CYCLONEDDS_URI="file://$PARKING_ROOT/install/ridgeback_autonomy/share/ridgeback_autonomy/config/parking_demo_cyclonedds.xml"
PARKING_EXEC=()
PARKING_EXTRA_ARGS=()
if $PARKING_PARALLEL; then
    for PARKING_OPTION in "$@"; do
        case "$PARKING_OPTION" in
            backend:=*|demo_domain_id:=*|demo_scene_enabled:=*|setup_path:=*)
                echo "Parallel parking reserves the isolation argument: $PARKING_OPTION" >&2; exit 2 ;;
        esac
    done
    for PARKING_TOOL in unshare ip timeout xdpyinfo glxinfo nvidia-smi rg; do
        command -v "$PARKING_TOOL" >/dev/null || {
            echo "Parallel parking refused: missing $PARKING_TOOL" >&2; exit 1;
        }
    done
    # Inspect only; no ROS discovery or simulator traffic on the host network.
    PARKING_DOMAINS="$(python3 - "$PARKING_ROOT" <<'PY'
import os, shutil, subprocess, sys
from pathlib import Path
import xml.etree.ElementTree as ET
from urllib.parse import unquote, urlsplit
from ament_index_python.packages import get_package_share_directory

try:
    mem = dict(line.split(':', 1) for line in Path('/proc/meminfo').read_text().splitlines())
    available_gib = int(mem['MemAvailable'].split()[0]) / 1024**2
    cpus, load = len(os.sched_getaffinity(0)), max(os.getloadavg()[:2])
    if available_gib < 16 or cpus < 8 or load > cpus - 4:
        raise RuntimeError(f'insufficient headroom: {available_gib:.1f} GiB RAM, load {load:.1f}/{cpus} CPUs')
    if shutil.disk_usage(sys.argv[1]).free < 2 * 1024**3:
        raise RuntimeError('less than 2 GiB free for run files')
    gpu = subprocess.check_output(['nvidia-smi', '--query-gpu=memory.free,utilization.gpu',
        '--format=csv,noheader,nounits'], text=True, timeout=5)
    if not any(int(free) >= 6144 and int(util) < 85
               for free, util in (line.split(',') for line in gpu.splitlines())):
        raise RuntimeError('need an NVIDIA GPU with 6 GiB free and utilization below 85%')
    # Private networking cannot download missing Fuel assets. Check the demo
    # world's existing cache before admitting the launch; shared assets stay read-only.
    cache = Path(os.environ.get('GZ_FUEL_CACHE_PATH',
                 os.environ.get('IGN_FUEL_CACHE_PATH', str(Path.home()/'.gz/fuel'))))
    world = Path(get_package_share_directory('clearpath_gz'))/'worlds/warehouse.sdf'
    for entry in ET.parse(world).findall('.//include/uri'):
        uri = urlsplit(entry.text.strip())
        model = cache/uri.netloc/unquote(uri.path.split('/1.0/', 1)[1]).lower()
        if not any(model.glob('*/model.sdf')):
            raise RuntimeError(f'offline Gazebo model missing: {entry.text.strip()}')
    profile = ET.parse(os.environ['CYCLONEDDS_URI'].removeprefix('file://'))
    if ([n.get('name') for n in profile.findall('.//{*}NetworkInterface')] != ['lo']
            or profile.find('.//{*}AllowMulticast').text != 'false'
            or [n.get('Address') for n in profile.findall('.//{*}Peer')] != ['127.0.0.1']):
        raise RuntimeError('DDS profile is not the verified loopback-only profile')
    used = set()
    for protocol in ('udp', 'udp6', 'tcp', 'tcp6'):
        used.update(int(line.split()[1].rsplit(':', 1)[1], 16)
                    for line in Path('/proc/net', protocol).read_text().splitlines()[1:])
    # Normal mode uses 83. Include Cyclone's highest participant index (120),
    # whose unicast ports extend two ports into the next 250-port block.
    ephemeral_start = int(Path('/proc/sys/net/ipv4/ip_local_port_range').read_text().split()[0])
    domains = [d for d in range(84, 101)
               if 7400 + 250*d + 251 < ephemeral_start
               and not used.intersection(range(7400 + 250*d, 7400 + 250*d + 252))]
    if not domains:
        raise RuntimeError('no unused ROS domain available')
    print(f'Parallel preflight: {available_gib:.1f} GiB RAM; load {load:.1f}/{cpus}; '
          'GPU headroom and offline assets OK', file=sys.stderr)
    print(*domains)
except Exception as exc:
    sys.exit(f'Parallel parking refused: {exc or "no unused ROS domain available"}')
PY
)"
    ROS_DOMAIN_ID=''
    for PARKING_DOMAIN in $PARKING_DOMAINS; do
        exec 9>"${XDG_RUNTIME_DIR:-/tmp}/ridgeback-parking-${UID}-${PARKING_DOMAIN}.lock"
        if flock -n 9; then ROS_DOMAIN_ID="$PARKING_DOMAIN"; break; fi
    done
    [ -n "$ROS_DOMAIN_ID" ] || { echo 'Parallel parking refused: all private domains are locked.' >&2; exit 1; }
    export ROS_DOMAIN_ID
fi
export GZ_PARTITION="ridgeback-parking-${UID}-${ROS_DOMAIN_ID}" GZ_IP=127.0.0.1
# Environments can live outside this checkout; never guess a physical service.
export ISAAC_PYTHON="${ISAAC_PYTHON:-$PARKING_ROOT/isaac_venv/bin/python3}"
if [ -z "${RIDGEBACK_PERCEPTION_VENV:-}" ] && [ -d "$PARKING_ROOT/perception_venv" ]; then
    export RIDGEBACK_PERCEPTION_VENV="$PARKING_ROOT/perception_venv"
fi
if [ -z "${RIDGEBACK_PERCEPTION_VENV:-}" ] || [ ! -x "$RIDGEBACK_PERCEPTION_VENV/bin/python3" ]; then
    echo 'Set RIDGEBACK_PERCEPTION_VENV to the existing perception_venv before launching.' >&2
    exit 1
fi
cd "$PARKING_ROOT"
export RIDGEBACK_WORKSPACE="$PARKING_ROOT"
# One non-clobbering run directory, as in start_exploration.sh. LOG_DIR moves
# the root; an explicit ROS_LOG_DIR stays authoritative.
LOG_DIR="${LOG_DIR:-$PARKING_ROOT/artifacts/exploration}"
mkdir -p "$LOG_DIR"
PARKING_RUN_DIR="$(mktemp -d "$LOG_DIR/parking_$(date +%Y-%m-%d_%H-%M-%S)_${PARKING_BACKEND}.XXXXXX")"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$PARKING_RUN_DIR/ros}"
mkdir -p "$ROS_LOG_DIR"
echo "ROS logs: $ROS_LOG_DIR"
if $PARKING_PARALLEL; then
    # Generators must never write into a setup directory another launch uses.
    mkdir -p "$PARKING_RUN_DIR/clearpath" "$PARKING_RUN_DIR/tmp"
    cp "$PARKING_ROOT/clearpath/robot.yaml" "$PARKING_RUN_DIR/clearpath/robot.yaml"
    export TMPDIR="$PARKING_RUN_DIR/tmp" QT_X11_NO_MITSHM=1
    export PARKING_HOST_NETNS="$(readlink /proc/self/ns/net)"
    export PARKING_RUN_DIR
    PARKING_EXTRA_ARGS=("demo_domain_id:=$ROS_DOMAIN_ID" "setup_path:=$PARKING_RUN_DIR/clearpath/")
    # No fork, PID namespace, traps or broad cleanup: exec preserves normal
    # ros2 launch ownership and Ctrl-C reaches only this foreground job.
    PARKING_EXEC=(unshare --user --map-current-user --keep-caps --net --ipc bash -c '
        set -e
        refuse() { echo "Parallel parking refused: $*" >&2; exit 1; }
        ip link set lo up || refuse "cannot bring up private loopback"
        timeout 5 xdpyinfo -display "${DISPLAY:-}" >/dev/null 2>&1 || refuse "private X display is unavailable"
        timeout 10 glxinfo -B > "$PARKING_RUN_DIR/glxinfo.txt" 2>&1 || refuse "private OpenGL probe failed"
        if rg -qi "llvmpipe|softpipe|software rasterizer" "$PARKING_RUN_DIR/glxinfo.txt"; then
            refuse "software rendering would overload the shared workstation"
        fi
        rg -qi "Accelerated: yes|OpenGL vendor string: NVIDIA" "$PARKING_RUN_DIR/glxinfo.txt" || refuse "cannot verify accelerated graphics"
        python3 - <<"PY"
import os, socket, time
import rclpy

if (os.readlink("/proc/self/ns/net") == os.environ["PARKING_HOST_NETNS"]
        or [name for _, name in socket.if_nameindex()] != ["lo"]):
    raise SystemExit("Parallel parking refused: network namespace is not private loopback")
# Gazebo discovery and DDS ports are private, even if the teammate uses the
# same world, /clock, /gzserver services or native discovery ports 10317/10318.
ports = [10317, 10318, 7400 + 250*int(os.environ["ROS_DOMAIN_ID"]) + 10]
for port in ports:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(("127.0.0.1", port))
rclpy.init(args=[])
node = rclpy.create_node("parking_parallel_isolation_check")
try:
    until = time.monotonic() + 1.0
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.get_node_names_and_namespaces() != [(node.get_name(), node.get_namespace())]:
        raise SystemExit("Parallel parking refused: unexpected ROS endpoints in private namespace")
finally:
    node.destroy_node()
    rclpy.shutdown()
print("Parallel isolation OK: private network/IPC, no ROS peers or fixed-port conflicts", flush=True)
PY
        echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID GZ_PARTITION=$GZ_PARTITION"
        exec "$@"
    ' parking-private)
fi
exec "${PARKING_EXEC[@]}" ros2 launch ridgeback_autonomy ridgeback_mission.launch.py \
    backend:="$PARKING_BACKEND" demo_scene_enabled:=true \
    mission_management_enabled:=true exploration_enabled:="$PARKING_EXPLORE" \
    stationary_mock_handoff_enabled:="$PARKING_MOCK" \
    parking_navigation_enabled:="$PARKING_DRIVE" demo_plan_only:="$PARKING_PLAN_ONLY" \
    headless:=false "${PARKING_EXTRA_ARGS[@]}" "$@"
