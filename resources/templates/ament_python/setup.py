import os
from glob import glob
from setuptools import find_packages, setup

package_name = '{package_name}'


def package_files(directory: str) -> list[tuple[str, list[str]]]:
    """Collect data_files tuples recursively so subdirectories (e.g. meshes/) are preserved."""
    entries: list[tuple[str, list[str]]] = []
    if not os.path.isdir(directory):
        return entries
    for root, _dirs, files in os.walk(directory):
        if files:
            install_dir = os.path.join('share', package_name, root)
            entries.append((install_dir, [os.path.join(root, f) for f in files]))
    return entries


data_files = [
    ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
    (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
    (os.path.join('share', package_name, 'config'), glob('config/*')),
    (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
] + package_files('meshes')

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=data_files,
    scripts=['scripts/scan_merger.py'],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TODO',
    maintainer_email='TODO@todo.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={{
        'console_scripts': [
        ],
    }},
)
