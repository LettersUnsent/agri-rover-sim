from glob import glob
import os
from setuptools import find_packages, setup

package_name = "agri_rover_web"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "web"), glob("web/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="LettersUnsent",
    maintainer_email="lettersunsent@users.noreply.github.com",
    description="Zero-dependency HTTP/SSE bridge and browser monitor for agri-rover-sim.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "web_bridge_node = agri_rover_web.web_bridge_node:main",
        ],
    },
)
