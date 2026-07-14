from setuptools import find_packages, setup

package_name = 'start_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/start_pkg/launch', ['launch/start.launch.py']),
        ('share/start_pkg/launch', ['launch/dataset.launch.py']),
        ('share/start_pkg/config', ['config/nav2_params.yaml'])
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jetson',
    maintainer_email='jetson@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'connect = start_pkg.connect:main',
            'ros_cv = start_pkg.ros_cv:main',
            'cmd = start_pkg.cmd:main'
        ],
    },
)
