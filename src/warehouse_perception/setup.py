from glob import glob

from setuptools import find_packages, setup

package_name = 'warehouse_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='warehouse-robot-dev',
    maintainer_email='dev@example.com',
    description='RGB-D 视觉感知与目标 3D 定位（PDF §6）：HSV 检箱 → 深度 → base_link 位姿，预留 YOLO 开关',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'object_perception_node = warehouse_perception.object_perception_node:main',
        ],
    },
)
