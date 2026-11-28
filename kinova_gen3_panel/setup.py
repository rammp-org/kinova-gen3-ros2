import os
from glob import glob

from setuptools import setup

package_name = "kinova_gen3_panel"


def tree(src):
    """data_files entries installing src/ (walked now, at build time) under share/."""
    out = []
    for root, dirs, files in os.walk(src):
        dirs.sort()
        if files:
            dest = os.path.join("share", package_name, root)
            out.append((dest, sorted(os.path.join(root, f) for f in files)))
    return out


setup(
    name=package_name,
    version="2.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        *tree("web"),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=True,
    maintainer="Swapnil Pande",
    maintainer_email="swapnil.pande98@gmail.com",
    description="Web test panel for the Kinova Gen3 arm.",
    license="Proprietary",
    entry_points={"console_scripts": ["arm_panel = kinova_gen3_panel.node:main"]},
)
