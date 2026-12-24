from setuptools import find_packages, setup

package_name = "quadruped_state_estimation"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Omar Mwafy",
    maintainer_email="omarmwafy2006@gmail.com",
    description=(
        "Acceleration-gated complementary IMU attitude filter with online gyro-bias "
        "tracking and state estimation node for the Dingo-X 12-DOF adaptive quadruped."
    ),
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "imu_estimator_node = quadruped_state_estimation.imu_estimator_node:main",
        ],
    },
)
