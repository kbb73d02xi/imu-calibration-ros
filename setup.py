from glob import glob

from setuptools import find_packages, setup

package_name = "imu_calib"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
        (f"share/{package_name}/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="Nina Berg",
    maintainer_email="nina@kbb73d02xi.github.io",
    description="Static IMU bias and gravity-scale calibration",
    license="MIT",
    entry_points={
        "console_scripts": [
            "calibrate = imu_calib.calibrate_node:main",
            "apply_calibration = imu_calib.apply_calibration:main",
        ],
    },
)
