from setuptools import find_packages, setup

package_name = "quadruped_kinematics"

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
        "Analytical 3-DOF leg FK/IK, Jacobian, SE(3) body-pose kinematics, and "
        "coaxial 4-bar pushrod mapping for the Dingo-X 12-DOF adaptive quadruped."
    ),
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "ik_solver_node = quadruped_kinematics.ik_solver_node:main",
        ],
    },
)
