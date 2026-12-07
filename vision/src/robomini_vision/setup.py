from setuptools import setup

package_name = "robomini_vision"

setup(
    name=package_name,
    version="0.1.0",
    packages=[
        package_name,
        f"{package_name}.common",
        f"{package_name}.hal",
        f"{package_name}.camera",
        f"{package_name}.detector",
        f"{package_name}.solver",
        f"{package_name}.ballistic",
        f"{package_name}.predictor",
        f"{package_name}.controller",
        f"{package_name}.fire_control",
    ],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="robomini-algorithm",
    maintainer_email="13160835701@163.com",
    description="ROBOMINI 发射架自瞄算法",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "camera_node = robomini_vision.camera.camera_node:main",
            "detector_node = robomini_vision.detector.detector_node:main",
            "aimer_node = robomini_vision.aimer_node:main",
        ],
    },
)
