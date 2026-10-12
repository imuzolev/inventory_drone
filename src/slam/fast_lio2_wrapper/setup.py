from setuptools import find_packages, setup

package_name = "fast_lio2_wrapper"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="inventory_drone",
    maintainer_email="dev@inventory-drone.local",
    description="FAST-LIO2 Python wrapper nodes (IMU adapter, SLAM pose bridge)",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "imu_adapter_node = fast_lio2_wrapper.imu_adapter_node:main",
            "slam_pose_bridge_node = fast_lio2_wrapper.slam_pose_bridge_node:main",
        ],
    },
)
