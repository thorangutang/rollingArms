from setuptools import find_packages, setup

package_name = 'dwm1001_position_report'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=[
        'setuptools',
        'pyserial',  # Added for Serial communication
    ],
    zip_safe=True,
    maintainer='thor',
    maintainer_email='thorangutano@gmail.com',
    description='Read and report a dwm1001 active tag position',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dwm1001_position_report = dwm1001_position_report.dwm1001_active_tag:main',
        ],
    },
)
