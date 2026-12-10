from glob import glob

from setuptools import find_packages, setup


package_name = "robotending"

setup(
    name=package_name,
    version="0.1.0",
    python_requires=">=3.10",
    packages=find_packages(include=["robotending", "robotending.*"]),
    package_data={
        "robotending.simulation": ["*-controller.yaml"],
    },
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/robotending"]),
        ("share/robotending", ["package.xml"]),
        ("share/robotending/config", ["robotending/approach/real-tag-params.yaml"]),
        ("share/robotending/models", sorted(glob("models/*"))),
        ("share/robotending/launchers", sorted(glob("launchers/*.sh") + glob("launchers/*.py"))),
        ("share/robotending/desktop", sorted(glob("desktop/*.desktop"))),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    entry_points={
        "console_scripts": [
            "operator_gateway = robotending.operator:main",
            "apriltag_node = robotending.vision.apriltag_node:main",
            "yolo_node = robotending.vision.yolo_node:main",
            "control_mode = robotending.simulation.control_mode:main",
            "leader_bridge = robotending.teleop.leader_bridge:main",
            "real_arm = robotending.arm.real_arm:main",
            "real_arm102 = robotending.teleop.real_arm102:main",
            "tag_tracking = robotending.approach.tag_tracking:main",
            "verify_ik_sim = robotending.simulation.verify_ik_sim:main",
        ],
    },
)
