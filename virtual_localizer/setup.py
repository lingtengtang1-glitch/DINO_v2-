from setuptools import find_packages, setup

package_name = 'zs_virtual_localizer'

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
    maintainer='lz',
    maintainer_email='lz@todo.todo',
    description='DINOv2 visual localization node: /image_raw -> /virtual_pose',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dinov2_localizer = zs_virtual_localizer.dinov2_localizer:main',
        ],
    },
)
