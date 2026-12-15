from setuptools import find_packages, setup

package_name = 'laya_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='delchik',
    maintainer_email='hadievadel@gmail.com',
    description='Camera-based observation of the forward path using Laya Vision',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'laya_control = laya_control.laya_node:main',
            'floor_observer = laya_control.floor_observer:main',
            'floor_motion_check = laya_control.floor_motion_check:main',
            'floor_velocity_preview = laya_control.floor_velocity_preview:main',
        ],
    },
)
