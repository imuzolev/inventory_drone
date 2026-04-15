from setuptools import setup

package_name = "aruco_detector"

setup(
    name=package_name,
    version="0.0.1",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages",
         ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/aruco_detector.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="drone_new_method",
    maintainer_email="dev@drone-new-method.local",
    description="OpenCV ArUco detector for dock marker landing.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "aruco_detector_node = aruco_detector.aruco_detector_node:main",
        ],
    },
)
