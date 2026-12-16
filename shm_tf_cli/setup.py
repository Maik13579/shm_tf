# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0

from setuptools import setup

package_name = 'shm_tf_cli'

setup(
    name=package_name,
    version='0.6.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    maintainer='Maik Knof',
    maintainer_email='knofm@rwu.de',
    description='ROS 2 command-line tools for inspecting shared-memory transforms.',
    license='Apache-2.0',
    url='https://github.com/Maik13579/shm_tf',
    entry_points={
        'ros2cli.command': ['shm_tf = shm_tf_cli.command:ShmTfCommand'],
    },
)
