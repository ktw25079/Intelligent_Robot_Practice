from glob import glob
from setuptools import setup

name = 'ire_final_project'
setup(
    name=name, version='0.1.0', packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/config', glob('config/*.yaml')),
        ('share/' + name + '/maps', glob('maps/*.yaml') + glob('maps/*.pgm')),
        ('share/' + name + '/maps/field_125840', ['maps/field_125840/map.yaml', 'maps/field_125840/map.pgm',
                                                 'maps/field_125840/nav.yaml']),
        ('share/' + name + '/launch', glob('launch/*.launch.py')),
        ('share/' + name + '/sim', glob('sim/*.py')),
        ('share/' + name + '/ai', glob('ai/*.py')),
    ],
    install_requires=['setuptools'], zip_safe=False,
    maintainer='IRE project team', maintainer_email='ktw25079@users.noreply.github.com',
    description='Perception-guided home service final project', license='Apache-2.0',
    entry_points={'console_scripts': [
        'mission = ire_final_project.mission:main',
        'tracker = ire_final_project.tracker:main',
        'start = ire_final_project.commands:main',
    ]},
)
