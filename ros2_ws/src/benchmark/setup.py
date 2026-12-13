import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'benchmark'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'formulas'), glob('formulas/*')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Andrew',
    maintainer_email='you@example.com',
    description='Single and decentralized STL benchmark runners',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'single_runner = benchmark.cpp_single_benchmark_runner:main',
            'decentralized_runner = benchmark.cpp_decentralized_benchmark_runner:main',
        ],
    },
)