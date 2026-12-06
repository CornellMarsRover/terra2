from setuptools import setup

package_name = "moveit_servo"

setup(
    name=package_name,
    version="3.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (
            "share/" + package_name + "/launch",
            ["launch/hardware_servo.launch.py", "launch/servo_example.launch.py"],
        ),
        ("share/" + package_name + "/config", ["config/arm.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="CMR",
    maintainer_email="team@cornellmarsrover.org",
    description="CMR arm position IK",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "servo_node_main = moveit_servo.servo_node:main",
            "sim_arm = moveit_servo.sim_arm:main",
            "test_ik = moveit_servo.test_ik:main",
        ],
    },
)
