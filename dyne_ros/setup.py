from setuptools import find_packages, setup

package_name = "dyne_ros"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="The Physical-Edge Native contributors",
    maintainer_email="noreply@physical-edge-native.invalid",
    description="Bridge from Dyne's MQTT messages to ROS 2 topics and services (PC side only).",
    license="MIT OR Apache-2.0",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "bridge = dyne_ros.bridge_node:main",
            "plan_monitor = dyne_ros.plan_monitor_node:main",
        ],
    },
)
