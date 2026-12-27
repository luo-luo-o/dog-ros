"""比对两个独立工作区的模型、标定表与舵机响应参数，不依赖 ROS 或训练环境。"""
import argparse
import csv
import xml.etree.ElementTree as ET
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def check(train: Path):
    robots = train / "src/supermimic/robots"
    sim = ROOT / "src/dog_sim"
    controller = ROOT / "src/dog_controller"
    docs = ROOT / "docs/htd45h"
    for source, copy in (
        (robots / "htd45h.py", sim / "dog_sim/htd45h.py"),
        (docs / "parameters.json", robots / "htd45h_parameters.json"),
        (docs / "parameters.json", sim / "dog_sim/htd45h_parameters.json"),
        (docs / "parameters.json", controller / "dog_controller/htd45h_parameters.json"),
        (docs / "joints.csv", robots / "htd45h_joints.csv"),
        (docs / "joints.csv", controller / "dog_controller/htd45h_joints.csv"),
        (robots / "assets/dog/dog.urdf", controller / "model/dog/dog.urdf"),
    ):
        if source.read_text("utf8") != copy.read_text("utf8"):
            raise ValueError(f"Outdated copy: {copy}")
    ros = ET.parse(sim / "model/dog.xml")
    training = ET.parse(robots / "assets/dog/dog.xml")
    for tag in ("body", "inertial", "joint"):
        key = f"./worldbody//{tag}"
        if [x.attrib for x in ros.findall(key)] != [x.attrib for x in training.findall(key)]:
            raise ValueError(f"Different MJCF {tag}")
    names = [j.get("name") for j in ros.findall("./worldbody//joint")]
    with (docs / "joints.csv").open(encoding="utf8") as stream:
        calibration = list(csv.DictReader(stream))
    if len(names) != 12 or names != [x["joint_name"] for x in calibration]:
        raise ValueError("Invalid calibration order")
    for model in (ros, training):
        if model.find("compiler").get("angle") != "radian":
            raise ValueError("Expected radians")
    for row, joint in zip(calibration, ros.findall("./worldbody//joint")):
        if joint.get("axis") != {"X": "1 0 0", "Y": "0 1 0"}[row["axis"]]:
            raise ValueError(row["joint_name"])
    for leg in ("FL", "FR", "RL", "RR"):
        key = f".//geom[@name='{leg}_foot_collision']"
        for attr in ("pos", "size", "friction", "condim"):
            if ros.find(key).get(attr) != training.find(key).get(attr):
                raise ValueError(f"Different {leg} foot {attr}")
    print("Calibration, response model, URDF and MJCF checks passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("training", type=Path, nargs="?", default=ROOT.parent / "supermimic-quadruped")
    check(parser.parse_args().training)
