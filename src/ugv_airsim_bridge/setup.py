from glob import glob
from setuptools import find_packages, setup

package_name = "ugv_airsim_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="th1rt3en",
    maintainer_email="th1rt3en@example.com",
    description="Bridge ugv cmd_vel/odom/imu/scan topics to AirSim Car RPC.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "bridge_node = ugv_airsim_bridge.bridge_node:main",
        ],
    },
)
