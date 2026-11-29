from glob import glob
from setuptools import find_packages, setup

package_name = "br_gz"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/worlds", glob("worlds/*.sdf")),
        ("share/" + package_name + "/meshes/cad_v9", glob("meshes/cad_v9/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="BR software team",
    maintainer_email="you@example.com",
    description="Gazebo Harmonic port: URDF/world generators, leg-motor + latch model, state estimator",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "gz_hw_bridge = br_gz.gz_hw_bridge:main",
            "body_estimator = br_gz.body_estimator:main",
            "print_world = br_gz.world_gen:main",
            "print_gz_urdf = br_gz.gz_urdf:main",
        ],
    },
)
