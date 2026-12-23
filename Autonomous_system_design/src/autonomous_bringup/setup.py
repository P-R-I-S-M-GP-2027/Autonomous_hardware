from setuptools import find_packages, setup

package_name = 'autonomous_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
            [
                'launch/physical_camera.launch.py',
                'launch/laptop_camera.launch.py',
                'launch/physical_robot.launch.py',
            ]),
        ('share/' + package_name + '/config',
            ['config/config.yaml', 'config/ekf.yaml', 'config/sensors.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nouran',
    maintainer_email='mohamednouran771@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mpu6050 = autonomous_bringup.sensors:imu',
            'vl53l0x = autonomous_bringup.sensors:tof',
            'ultrasonic = autonomous_bringup.sensors:sonar',
        ],
    },
)
