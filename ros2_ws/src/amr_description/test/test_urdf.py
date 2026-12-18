"""The xacro expands for every hardware mode and the TF tree has the required shape."""

import os
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

xacro = pytest.importorskip("xacro")

SRC = Path(os.environ.get("AMR_DESCRIPTION_SRC", Path(__file__).parents[1]))
MAIN = SRC / "urdf" / "amr.urdf.xacro"


def expand(**args) -> ET.Element:
    # $(find amr_description) must resolve to the source tree when run from colcon test.
    doc = xacro.process_file(str(MAIN), mappings={k: str(v) for k, v in args.items()})
    return ET.fromstring(doc.toxml())


def parents(root: ET.Element) -> dict[str, str]:
    # Only kinematic joints: <ros2_control> also has <joint> elements.
    return {
        j.find("child").get("link"): j.find("parent").get("link") for j in root.findall("joint")
    }


@pytest.mark.parametrize("hw", ["mock", "gz", "can"])
def test_expands_with_single_tree(hw):
    root = expand(hw=hw)
    links = {link.get("name") for link in root.findall("link")}
    par = parents(root)
    roots = links - set(par)
    assert roots == {"base_footprint"}, roots


def test_required_frames_and_chain():
    par = parents(expand(hw="mock"))
    assert par["base_link"] == "base_footprint"
    assert par["laser"] == "base_link"
    assert par["imu_link"] == "base_link"
    assert par["left_wheel_link"] == "base_link"
    assert par["right_wheel_link"] == "base_link"


def test_wheel_joints_continuous_about_y_and_separation():
    root = expand(hw="mock")
    joints = {j.get("name"): j for j in root.findall("joint")}
    ys = []
    for side in ("left", "right"):
        j = joints[f"{side}_wheel_joint"]
        assert j.get("type") == "continuous"
        assert j.find("axis").get("xyz") == "0 1 0"
        ys.append(float(j.find("origin").get("xyz").split()[1]))
    assert ys[0] - ys[1] == pytest.approx(0.40)
    # base_link sits at axle height above base_footprint
    z = float(joints["base_joint"].find("origin").get("xyz").split()[2])
    assert z == pytest.approx(0.075)


@pytest.mark.parametrize(
    "hw,plugin",
    [
        ("mock", "mock_components/GenericSystem"),
        ("gz", "gz_ros2_control/GazeboSimSystem"),
        ("can", "amr_can_hw/CanSystem"),
    ],
)
def test_ros2_control_plugin_and_interfaces(hw, plugin):
    rc = expand(hw=hw).find("ros2_control")
    assert rc.find("hardware/plugin").text == plugin
    for name in ("left_wheel_joint", "right_wheel_joint"):
        j = rc.find(f"joint[@name='{name}']")
        assert [c.get("name") for c in j.findall("command_interface")] == ["velocity"]
        assert {s.get("name") for s in j.findall("state_interface")} == {"position", "velocity"}
    has_gpio = rc.find("gpio[@name='ecu']") is not None
    assert has_gpio == (hw == "can")


def test_can_parameters_passed_through():
    rc = expand(hw="can", can_interface="vcan7", heartbeat_timeout_ms=150).find("ros2_control")
    params = {p.get("name"): p.text for p in rc.find("hardware").findall("param")}
    assert params["can_interface"] == "vcan7"
    assert params["heartbeat_timeout_ms"] == "150"
    assert params["encoder_cpr"] == "16384"
