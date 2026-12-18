from setuptools import find_packages, setup

package_name = 'patient_fall_detector'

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
    maintainer='Jenith Immanuel R',
    maintainer_email='jenith@example.com',
    description='Vision-based patient fall and activity detection in ROS 2 Jazzy using MediaPipe Pose and Bayesian belief filtering.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'video_publisher = patient_fall_detector.video_publisher:main',
            'fall_detector = patient_fall_detector.fall_detector:main',
        ],
    },
)
