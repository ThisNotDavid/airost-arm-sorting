from setuptools import setup

package_name = 'panda_move_to_xyz'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        # Register the package with the ament index so `ros2 run` can find it.
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='David Chang Gum Wai',
    maintainer_email='92664381+ThisNotDavid@users.noreply.github.com',
    description='Moves the Panda end effector to an XYZ target with MoveIt 2.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'move_to_xyz = panda_move_to_xyz.move_to_xyz:main',
        ],
    },
)
