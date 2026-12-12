from setuptools import find_packages, setup

package_name = 'dual_arm_kinematics'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Sarath',
    maintainer_email='sarath@example.com',
    description='Dual-arm analytical FK/IK.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'kinematics_demo = dual_arm_kinematics.demo:main',
        ],
    },
)
