"""The rear lidar's stop on a simulated drive: scan_synth -> trolley_node -> cmd_mux -> fake_base, each the real
node. Opt-in (AMR_SIM_TESTS=1), about 40 s. A mechanism check: that the chain stops and goes on, not how fast."""

import os
import signal
import subprocess
import sys
import time

import pytest

if os.environ.get("AMR_SIM_TESTS") != "1":
    pytest.skip("rear stop simulation; set AMR_SIM_TESTS=1", allow_module_level=True)
os.environ["ROS_DOMAIN_ID"] = "67"

import rclpy  # noqa: E402
from agv_core import config  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from amr_base.qos import LATCHED, RELIABLE_1, SENSOR_DATA  # noqa: E402
from amr_interfaces.msg import MotionPermit, MuxState, PanelState, RearField  # noqa: E402
from amr_interfaces.srv import AddObstacle  # noqa: E402

NODES = (
    ("amr_sim.fake_base_node", {}),
    ("amr_base.diff_drive_odom_node", {}),
    ("amr_sim.scan_synth_node", {"rear": "true", "trolley": "A"}),
    ("amr_base.trolley_node", {}),
    ("amr_base.cmd_mux_kinematics_node", {"rear_stop": "true", "field_source": "assume_clear",
                                          "require_supervisor": "false"}),
)


@pytest.fixture(scope="module")
def drive(tmp_path_factory):
    if config.REAR_FIELD_CHECK == "off":
        pytest.skip("this profile does not evaluate the rear field")
    logs = tmp_path_factory.mktemp("rear_sim")
    procs = []
    for module, params in NODES:
        args = [x for k, v in params.items() for x in ("-p", f"{k}:={v}")]
        procs.append(subprocess.Popen([sys.executable, "-m", module, *(["--ros-args", *args] if args else [])],
                                      stdout=open(logs / f"{module}.log", "wb"), stderr=subprocess.STDOUT,
                                      start_new_session=True))
    rclpy.init()
    d = Drive()
    yield d
    d.node.destroy_node()
    rclpy.shutdown()
    for p in procs:
        p.send_signal(signal.SIGINT)
    for p in procs:
        try:
            p.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)


class Drive:
    def __init__(self):
        n = self.node = rclpy.create_node("rear_sim_probe")
        self.rear = self.mux = self.truth = None
        self.seq = 0
        n.create_subscription(RearField, "/amr/rear/field", lambda m: setattr(self, "rear", m), RELIABLE_1)
        n.create_subscription(MuxState, "/amr/mux_state", lambda m: setattr(self, "mux", m), RELIABLE_1)
        n.create_subscription(Odometry, "/sim/ground_truth", lambda m: setattr(self, "truth", m), SENSOR_DATA)
        self.cmd = n.create_publisher(Twist, "/cmd_vel", RELIABLE_1)
        self.permit = n.create_publisher(MotionPermit, "/amr/motion_permit", RELIABLE_1)
        self.panel = n.create_publisher(PanelState, "/amr/panel_state", LATCHED)
        self.put = n.create_client(AddObstacle, "/sim/add_obstacle")
        self.clear = n.create_client(Trigger, "/sim/clear_obstacles")

    def run(self, secs, until=lambda: False):
        """Drive straight ahead in AUTO for `secs`, or until the condition holds: did it?"""
        end = time.monotonic() + secs
        while time.monotonic() < end:
            self.seq += 1
            p = MotionPermit(seq=self.seq, source=MotionPermit.FOLLOW, enabled=True)
            p.header.stamp = self.node.get_clock().now().to_msg()
            self.permit.publish(p)
            self.panel.publish(PanelState(valid=True, mode_auto=True, seq=self.seq, estop_ok=True))
            t = Twist()
            t.linear.x = 0.4
            self.cmd.publish(t)
            tick = time.monotonic() + 0.04
            while time.monotonic() < tick:
                rclpy.spin_once(self.node, timeout_sec=0.01)
            if until():
                return True
        return False

    def call(self, client, req):
        assert client.wait_for_service(timeout_sec=10.0)
        f = client.call_async(req)
        assert self.run(5.0, f.done)
        return f.result()

    @property
    def v(self):
        return self.truth.twist.twist.linear.x if self.truth else 0.0


def test_it_stops_for_an_object_beside_it_and_goes_on_after_the_horn(drive):
    d = drive
    assert d.run(20.0, lambda: d.rear is not None and d.rear.data_ok and d.v > 0.3), "driving, field clear"
    assert not d.rear.occupied and d.mux.warning_level == 0
    p = d.truth.pose.pose
    assert abs(p.orientation.z) < 0.1, "still heading along x"
    assert d.call(d.put, AddObstacle.Request(x_m=p.position.x + 2.0, y_m=p.position.y + 0.55, size_m=0.2)).ok
    assert d.run(15.0, lambda: d.mux.warning_level == 3 and abs(d.v) < 0.01), "stopped by the rear field"
    assert d.rear.occupied and d.rear.data_ok and 45.0 < d.rear.bearing_deg < 135.0, "seen on the left"
    at = d.truth.pose.pose.position.x
    assert not d.run(3.0, lambda: d.v > 0.01), "it stays while the object is there"
    assert d.call(d.clear, Trigger.Request()).success
    assert d.run(5.0, lambda: not d.rear.occupied)
    assert not d.run(1.6, lambda: d.v > 0.01) and d.mux.warning_active, "clear, but the horn first"
    assert d.run(5.0, lambda: d.v > 0.3 and d.mux.warning_level == 0)
    assert abs(d.truth.pose.pose.position.x - at) < 2.0
