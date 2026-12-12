from setuptools import find_packages, setup

package_name = 'dual_arm_coordinator'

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
    description='Dual-arm cooperative manipulation coordinator.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'arm_agent = dual_arm_coordinator.arm_agent:main',
            'coordinator = dual_arm_coordinator.coordinator_node:main',
            'transport_cli = dual_arm_coordinator.transport_cli:main',
            'record_demo = dual_arm_coordinator.record_demo:main',
        ],
    },
)
