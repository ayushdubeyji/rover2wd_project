from glob import glob
import os
from setuptools import find_packages, setup

package_name = "rover2wd_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "urdf"), glob("urdf/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="rover2wd",
    maintainer_email="dev@rover2wd.local",
    description="URDF, EKF, SLAM, Nav2, and bringup launch files for rover2wd.",
    license="MIT",
)
