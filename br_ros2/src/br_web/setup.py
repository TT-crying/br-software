from glob import glob
from setuptools import find_packages, setup

package_name = "br_web"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/web", glob("web/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="BR software team",
    maintainer_email="you@example.com",
    description="Interactive web dashboard (HTTP + server-sent events, no extra dependencies)",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "web_bridge = br_web.web_bridge:main",
        ],
    },
)
