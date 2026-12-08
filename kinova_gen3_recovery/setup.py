from setuptools import setup

package_name = "kinova_gen3_recovery"

setup(
    name=package_name,
    version="2.3.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Swapnil Pande",
    maintainer_email="swapnil.pande98@gmail.com",
    description="Arm recovery system engine for the Kinova Gen3",
    license="Proprietary",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "arm_recovery_engine = kinova_gen3_recovery.node:main",
        ],
    },
)
