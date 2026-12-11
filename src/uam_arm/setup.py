from setuptools import setup

setup(
    name='uam_arm', version='0.1.0', packages=['uam_arm'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/uam_arm']),
        ('share/uam_arm', ['package.xml']),
        ('share/uam_arm/config', ['config/arm.yaml', 'config/ax12a.yaml']),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': ['arm_node = uam_arm.node:main']},
)
