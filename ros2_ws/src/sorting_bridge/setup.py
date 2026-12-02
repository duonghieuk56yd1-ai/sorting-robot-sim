from glob import glob

from setuptools import setup

package_name = "sorting_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="duong-12a",
    description="Cầu nối MuJoCo <-> ROS 2 cho kho phân loại",
    license="MIT",
    entry_points={"console_scripts": ["sim_bridge = sorting_bridge.sim_bridge:main"]},
)
