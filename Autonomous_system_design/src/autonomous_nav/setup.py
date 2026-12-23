from setuptools import find_packages, setup

package_name = 'autonomous_nav'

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
            'lane_vision = autonomous_nav.lane_vision:main',
            'lane_driver = autonomous_nav.lane_driver:main',
            'twist_to_stamped = autonomous_nav.twist_to_stamped:main',
        ],
    },
)
