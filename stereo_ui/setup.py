from setuptools import setup

package_name = 'stereo_ui'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hong',
    maintainer_email='hong@todo.todo',
    description='PyQt5 UI for Cyperstereo stereo+IMU driver management, '
                'image/IMU display and rosbag2 dataset recording',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'stereo_ui = stereo_ui.main:main',
            'mock_publisher = stereo_ui.mock_publisher:main',
        ],
    },
)
