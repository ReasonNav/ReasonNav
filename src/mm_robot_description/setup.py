from setuptools import setup
import os
from glob import glob

package_name = 'mm_robot_description'

def find_dir_files(dir_name):
    """ Finds and returns a list of files in the given directory RECURSIVELY in the data_files format
    Example list element:  
    (   
        'share/basic_sim/models/arena_walls', 
        ['models/arena_walls/model.config', 'models/arena_walls/model.sdf']
    )
    """
    file_list = []
    for filename in os.listdir(dir_name):
        filepath = os.path.join(dir_name, filename)
        glob_path = filepath
        target_dir = os.path.dirname(filepath)
        if os.path.isdir(filepath):
            file_list.extend(find_dir_files(filepath)) #recursive step
            # glob_path = os.path.join(filepath, '*')
            # target_dir = filepath
        else:
            file_list.append(
                (os.path.join('share', package_name, target_dir), glob(f"{glob_path}"))
            )
    return file_list

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*', recursive=True)),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ] + find_dir_files('worlds'),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='author',
    maintainer_email='todo@todo.com',
    description='The ' + package_name + ' package',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'odom_to_tf = mm_robot_description.odom_to_tf_node:main',
        ],
    },
)

