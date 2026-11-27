import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'gate_runner_sim'


def kumpulkan(folder):
    """Ambil semua file di dalam folder (termasuk subfolder) untuk di-install."""
    hasil = []
    for root, _, files in os.walk(folder):
        if files:
            tujuan = os.path.join('share', package_name, root)
            hasil.append((tujuan, [os.path.join(root, f) for f in files]))
    return hasil


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ] + kumpulkan('models'),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lacaw',
    maintainer_email='lacaw@todo.todo',
    description='Simulasi robot melewati gerbang bola hijau-merah',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'aruco_pose = gate_runner_sim.aruco_pose:main',
            'kuning_pose = gate_runner_sim.kuning_pose:main',
            'gate_detector = gate_runner_sim.gate_detector:main',
            'gate_controller = gate_runner_sim.gate_controller:main',
            'zona_led = gate_runner_sim.zona_led:main',
        ],
    },
)
