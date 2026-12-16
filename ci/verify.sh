#!/usr/bin/env bash
# Invoked in a new loopback-only container with the base ROS dependencies.
set -eo pipefail
export PYTHONDONTWRITEBYTECODE=1
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
scratch=$(mktemp -d)
trap 'rm -rf -- "$scratch"' EXIT
root="$scratch/overlay"
mkdir "$root"
python3 -B /ci/pack.py --verify "$root"

for package in clover_msgs clover_core aruco_pose clover_peripherals clover_compat; do
    COLCON_CURRENT_PREFIX="$root/$package"
    # shellcheck disable=SC1090
    source "$COLCON_CURRENT_PREFIX/share/$package/package.bash"
    unset COLCON_CURRENT_PREFIX AMENT_CURRENT_PREFIX
done

test -x "$root/clover_core/lib/clover_core/simple_offboard"
test -x "$root/clover_peripherals/lib/clover_peripherals/selfcheck"
"$root/aruco_pose/lib/aruco_pose/genmap" 0.20 2 2 1 1 1 -o "$scratch/synthetic.txt"
export ROS_DOMAIN_ID=73 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General>
<Interfaces><NetworkInterface name="lo" multicast="false"/></Interfaces>
<AllowMulticast>false</AllowMulticast></General>
<Discovery><Peers><Peer address="localhost"/></Peers><ParticipantIndex>auto</ParticipantIndex></Discovery>
</Domain></CycloneDDS>'

cd "$scratch"
python3 -B - "$root" <<'PY'
from pathlib import Path
import signal
import subprocess
import sys

from ament_index_python.packages import get_package_prefix
from composition_interfaces.srv import LoadNode
import rclpy
from rclpy.parameter import Parameter
from rclpy.serialization import serialize_message

from clover_msgs.msg import MarkerArray
from clover_peripherals import selfcheck


root = Path(sys.argv[1])
import rospy
import clever.srv
import clover.srv
import deprecated
import image_geometry
import wrapt
from cv_bridge import CvBridge
from image_geometry import PinholeCameraModel
CvBridge()
PinholeCameraModel()
modules = [rospy, clever.srv, clover.srv, image_geometry, deprecated, wrapt]
if any(Path(wrapt.__file__).parent.glob("_wrappers*.so")):
    import wrapt._wrappers
    modules.append(wrapt._wrappers)
if str(wrapt.ObjectProxy("camera")) != "camera":
    raise RuntimeError("Python proxy check failed")
for mod in modules:
    if not Path(mod.__file__).resolve().is_relative_to(root / "clover_compat"):
        raise RuntimeError("Compatibility module loaded from the wrong prefix")
if clever.srv.GetTelemetry is not clover.srv.GetTelemetry:
    raise RuntimeError("The historical module must expose the same generated service types")
for package in ("clover_msgs", "clover_core", "aruco_pose", "clover_peripherals", "clover_compat"):
    if Path(get_package_prefix(package)).resolve() != root / package:
        raise RuntimeError(f"Incorrect ament prefix for {package}")
if not Path(selfcheck.__file__).resolve().is_relative_to(root / "clover_peripherals"):
    raise RuntimeError("Peripheral module loaded from the wrong prefix")
if not serialize_message(MarkerArray()):
    raise RuntimeError("Generated message type support unavailable")

for path in root.rglob("*"):
    if not path.is_file() or path.is_symlink():
        continue
    with path.open("rb") as stream:
        if stream.read(4) != b"\x7fELF":
            continue
    result = subprocess.run(["ldd", str(path)], text=True, capture_output=True, check=True)
    if "not found" in result.stdout + result.stderr:
        raise RuntimeError(f"Unsatisfied ELF dependency in {path.name}")

plugins = (
    ("clover_core", "CameraSplitterNode", {}),
    ("clover_core", "OpticalFlowNode", {}),
    ("clover_core", "VpePublisherNode", {"force_init": False}),
    ("aruco_pose", "ArucoMapNode", {"map": str(Path("synthetic.txt").resolve())}),
    ("aruco_pose", "ArucoDetectNode", {}),
)
manager = Path(get_package_prefix("rclcpp_components")) / "lib/rclcpp_components/component_container_mt"
rclpy.init()
node = rclpy.create_node("bench_relocation_check")
client = node.create_client(LoadNode, "/bench_manager/_container/load_node")
process = subprocess.Popen([str(manager), "--ros-args", "-r", "__node:=bench_manager"])
try:
    if not client.wait_for_service(timeout_sec=10.0):
        raise RuntimeError("No component manager on loopback")
    for package, plugin, parameters in plugins:
        request = LoadNode.Request(package_name=package, plugin_name=f"{package}::{plugin}")
        request.parameters = [Parameter(k, value=v).to_parameter_msg() for k, v in parameters.items()]
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        if not future.done() or not future.result().success:
            raise RuntimeError(f"Unable to load {plugin} in the relocated prefix")
    mapped = Path(f"/proc/{process.pid}/maps").read_text()
    for lib in ("clover_core/lib/libcamera_splitter_node.so",
                "clover_core/lib/liboptical_flow_node.so",
                "clover_core/lib/libvpe_publisher_node.so",
                "aruco_pose/lib/libaruco_pose_components.so"):
        if str(root / lib) not in mapped:
            raise RuntimeError(f"Library not mapped from the relocated prefix: {lib}")
finally:
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()
    node.destroy_node()
    rclpy.try_shutdown()
print("Verified relocated ARM64 binaries, ament prefixes, Python, typesupport and five ROS components.")
PY
PYTHONPATH="/checks:$PYTHONPATH" python3 -B -m unittest \
    test_legacy_names.LegacyNameTests.test_camera_imports_and_projection
