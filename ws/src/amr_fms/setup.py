from glob import glob

from setuptools import setup

package_name = 'amr_fms'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Krishna Pandit',
    maintainer_email='krishna.pandit.career@gmail.com',
    description='Lightweight fleet management system for the warehouse AMRs',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'fms_node = amr_fms.fms_node:main',
        'submit_tasks = amr_fms.submit_tasks:main',
    ]},
)
