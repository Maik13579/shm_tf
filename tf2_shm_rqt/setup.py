# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

from setuptools import setup

package_name = 'tf2_shm_rqt'

setup(
    name=package_name,
    version='0.5.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml', 'plugin.xml']),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    maintainer='Maik Knof',
    maintainer_email='knofm@rwu.de',
    description='rqt viewer for shared-memory TF trees and frame histories.',
    license='Apache-2.0',
    url='https://github.com/Maik13579/tf2_shm',
)
