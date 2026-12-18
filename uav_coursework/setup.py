from setuptools import find_packages, setup

package_name = "uav_coursework"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config", ["config/variant16.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Student LPNU",
    maintainer_email="student@lpnu.ua",
    description="Autonomous UAV mission and Dijkstra path planner (Variant 16)",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mission_node = uav_coursework.mission_node:main",
            "ardupilot_bridge = uav_coursework.ardupilot_bridge:main",
        ],
    },
)