from setuptools import find_packages, setup

package_name = 'warehouse_behavior'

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
    maintainer='lucaschmid27',
    maintainer_email='lucaschmid27@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'aruco_detector = warehouse_behavior.arucotag_detection:main',
            'warehouse_manager = warehouse_behavior.warehouse_manager:main',
            'line_follower = warehouse_behavior.line_follower:main',
            'line_sensor_eval = warehouse_behavior.line_sensor_eval:main',
        ],
    },
)
