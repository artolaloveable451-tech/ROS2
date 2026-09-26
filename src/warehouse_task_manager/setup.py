import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'warehouse_task_manager'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # ament_python 不会自动安装 launch/config —— 必须显式列出，否则
        # ros2 launch 找不到文件、节点读不到参数（症状是"装上了但起不来"）。
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='warehouse-robot-dev',
    maintainer_email='dev@example.com',
    description='高级任务调度（PDF §9）：接收 WMS 指令，编排 Nav2 导航与机械臂抓取，形成业务闭环',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # 节点入口按里程碑补齐：
            #   M2 -> warehouse_imu     : imu_node = warehouse_imu.imu_node:main
            #   M5 -> warehouse_perception : object_perception_node = ...
            'task_manager_node = warehouse_task_manager.task_manager_node:main',
        ],
    },
)
