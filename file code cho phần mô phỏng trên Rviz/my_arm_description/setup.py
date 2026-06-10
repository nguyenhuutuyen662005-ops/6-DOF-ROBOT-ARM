from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'my_arm_description'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # 3 dòng ma thuật này giúp ROS 2 mang file của bạn vào hệ thống khi Build
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nht',
    maintainer_email='nht@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            # ĐÂY CHÍNH LÀ NƠI KHAI BÁO CÁC FILE CHẠY CỦA BẠN
            'pen_tracker = my_arm_description.pen_tracker:main',
            'serial_bridge = my_arm_description.serial_bridge:main',
            'auto_draw = my_arm_description.auto_draw:main',
        ],
    },
)