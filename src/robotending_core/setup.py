from pathlib import Path

from setuptools import find_packages, setup


assets = Path("robotending_core/arm/assets")
setup(
    name="robotending_core",
    version="0.1.0",
    python_requires=">=3.10",
    packages=find_packages(include=["robotending_core", "robotending_core.*"]),
    package_data={
        "robotending_core.arm": [p.relative_to(assets.parent).as_posix()
                                 for p in sorted(assets.rglob("*")) if p.is_file()],
    },
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/robotending_core"]),
        ("share/robotending_core", ["package.xml"]),
    ],
    install_requires=["setuptools", "numpy"],
    extras_require={"camera": ["opencv-contrib-python"]},
    zip_safe=False,
)
