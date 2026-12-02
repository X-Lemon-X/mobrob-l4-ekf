from setuptools import find_packages, setup

package_name = "ekf_localization"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="student",
    maintainer_email="student@example.com",
    description="EKF localization: wheel odometry fused with Decawave UWB.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "ekf_node = ekf_localization.node:main",
            "live_plot = ekf_localization.live_plot:main",
            "analyze = ekf_localization.analyze:main",
            "sweep = ekf_localization.sweep:main",
        ],
    },
)
