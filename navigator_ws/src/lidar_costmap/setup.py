from setuptools import setup

package_name = "lidar_costmap"

setup(
    name=package_name,
    version="0.0.1",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/configs", ["configs/lidar_costmap.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="user",
    maintainer_email="user@example.com",
    description="Simple lidar obstacle costmap with inflation and visualization.",
    license="Apache-2.0",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "lidar_costmap = lidar_costmap.lidar_costmap:main",
            "road_mask_debug = lidar_costmap.road_mask_debug:main",
        ],
    },
)
