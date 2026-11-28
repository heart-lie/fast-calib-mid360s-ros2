from glob import glob
from setuptools import find_packages, setup

setup(
    name="fast_calib_mid360s",
    version="0.1.0",
    packages=find_packages(exclude=("tests",)),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/fast_calib_mid360s"]),
        ("share/fast_calib_mid360s", ["package.xml", "README_zh.md", "UPSTREAM.md", "LICENSE"]),
        ("share/fast_calib_mid360s/config", glob("config/*.json")),
    ],
    install_requires=["setuptools", "numpy", "scipy"],
    zip_safe=True,
    maintainer="Local adaptation maintainer",
    maintainer_email="maintainer@example.invalid",
    description="Dual MID-360S calibration with FAST-Calib first-generation circular-hole target",
    license="GPL-2.0",
    entry_points={"console_scripts": [
        "calibrate = fast_calib_mid360s.cli:main",
        "make_driver_config = fast_calib_mid360s.driver:main",
        "make_demo = fast_calib_mid360s.demo:main",
    ]},
)
