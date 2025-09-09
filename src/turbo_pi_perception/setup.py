from setuptools import setup
import os
from glob import glob

package_name = 'turbo_pi_perception'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), 
         glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), 
         glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='your_email@example.com',
    description='Complete OpenCV vision system for Turbo Pi robot',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'turbo_pi_vision = turbo_pi_perception.turbo_pi_vision:main',
            'camera_simulator = turbo_pi_perception.camera_simulator:main',
            'vision_mode_controller = turbo_pi_perception.vision_mode_controller:main',
        ],
    },
)
