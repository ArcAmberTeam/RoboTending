from setuptools import find_packages, setup


setup(
    name="robotending_operator",
    version="0.1.0",
    python_requires=">=3.10",
    packages=find_packages(include=["robotending_operator", "robotending_operator.*"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/robotending_operator"]),
        ("share/robotending_operator", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": ["real_control_ui = robotending_operator.real_control_ui:main"]},
    zip_safe=False,
)
