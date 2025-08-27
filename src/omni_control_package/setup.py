from setuptools import find_packages, setup

package_name = 'omni_control_package'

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
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'omni_control_node = omni_control_package.omni_control_node:main',
            'position_controller_node = omni_control_package.position_controller_node:main',
        ],
    },
)
