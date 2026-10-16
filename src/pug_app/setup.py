from setuptools import find_packages, setup

package_name = 'pug_app'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='laveesh',
    maintainer_email='laveesh@todo.todo',
    description='Gait controller application for the pug quadruped',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pug_gait_controller = pug_app.pug_gait_controller:main',
            'odom_to_tf = pug_app.odom_to_tf:main',
            'p_controller = pug_app.p_controller:main',
            'simple_p_controller = pug_app.simple_p_controller:main'
        ],
    },
)