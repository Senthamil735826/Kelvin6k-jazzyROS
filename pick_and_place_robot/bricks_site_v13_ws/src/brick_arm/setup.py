from glob import glob

from setuptools import setup

package_name = 'brick_arm'

setup(
    name=package_name,
    version='13.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.config')),
        ('share/' + package_name + '/media/textures', glob('media/textures/*.png')),
        ('share/' + package_name + '/media/meshes', glob('media/meshes/*.obj')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='Simulated 5-axis brick-laying arm on a wheeled base',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'brick_place = brick_arm.brick_place:main',
            'start_physics = brick_arm.start_physics:main',
            'wall_inspector = brick_arm.wall_inspector:main',
            'wall_input = brick_arm.wall_input:main',
            'wall_gui = brick_arm.wall_gui:main',
            'make_site_world = brick_arm.site_world:main',
            'make_site_textures = brick_arm.site_textures:main',
            'move_base = brick_arm.move_base:main',
        ],
    },
)
