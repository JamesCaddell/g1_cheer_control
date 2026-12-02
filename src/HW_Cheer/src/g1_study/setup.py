from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'g1_study'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'prompts'), glob('prompts/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='UNCW G1 HCD Team',
    maintainer_email='jpc5858@uncw.edu',
    description='Session launch, cue console and analysis for the G1 cheer interface study.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'cue_console = g1_study.cue_console:main',
            'analyze = g1_study.analyze:main',
        ],
    },
)
