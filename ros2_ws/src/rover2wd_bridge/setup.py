from setuptools import find_packages, setup

package_name = "rover2wd_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="rover2wd",
    maintainer_email="dev@rover2wd.local",
    description="UDP telemetry/control bridge, VL53L5CX projector, fallback mapper, and room simulator.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "udp_bridge_node = rover2wd_bridge.udp_bridge_node:main",
            "fallback_mapper_node = rover2wd_bridge.fallback_mapper_node:main",
            "sim_rover_node = rover2wd_bridge.sim_rover_node:main",
            "mock_rover_sim = rover2wd_bridge.mock_rover_sim:main",
        ],
    },
)
