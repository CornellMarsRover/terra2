from setuptools import find_packages, setup

package_name = "autonomous_typing_package"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(include=[package_name, package_name + ".tests"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ('share/' + package_name, ['key_position.json']),
        ("share/" + package_name + "/launch", ["launch/node.launch.py", "launch/typing.launch.py", "launch/camera.launch.py"]),
        ("share/" + package_name + "/config", ["config/typing.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="CMR",
    maintainer_email="team@cornellmarsrover.org",
    description="CMR autonomous typing challenge",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            'autonomous_typing = autonomous_typing_package.autonomous_typing:main',
            'typing_mission_old = autonomous_typing_package.typing_mission_ros:main',
            'wrist_camera = autonomous_typing_package.wrist_camera:main',
            'sim_keyboard = autonomous_typing_package.sim_keyboard:main',
            'arm_coordinator   = autonomous_typing_package.arm_coordinator:main',
            'manual_key_pose_pub = autonomous_typing_package.tests.manual_key_pose_pub:main',
            'fake_near_ee_key_pose_pub = autonomous_typing_package.tests.fake_near_ee_key_pose_pub:main',
            'direct_joint_nudge_pub = autonomous_typing_package.tests.direct_joint_nudge_pub:main',
            'direct_moteus_nudge = autonomous_typing_package.tests.direct_moteus_nudge:main',
            'ik_cartesian_nudge = autonomous_typing_package.tests.ik_cartesian_nudge:main',
            'moteus_joint_state_pub = autonomous_typing_package.moteus_joint_state_pub:main',
        ],
    },
)
