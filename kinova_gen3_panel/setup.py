from setuptools import setup

package_name = "kinova_gen3_panel"

setup(
    name=package_name,
    version="2.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Swapnil Pande",
    maintainer_email="swapnil.pande98@gmail.com",
    description="Web test panel for the Kinova Gen3 arm.",
    license="Proprietary",
)
