from setuptools import find_packages, setup

package_name = 'joint_angle_player'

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
    maintainer='thor',
    maintainer_email='thor@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'playback_joint_angles = joint_angle_player.playback_joint_angles:main',
            'playback_joint_angles_client = joint_angle_player.playback_joint_angles_client:main'


        ],
    },
)
