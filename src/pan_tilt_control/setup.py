import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'pan_tilt_control'
def get_data_files():
    """ Returns the list of files that need to be copied to the install folder """
    files = [
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ]
    # files.extend(find_dir_files('hook'))
    # files.extend(find_dir_files('launch'))
    # files.extend(find_dir_files('urdf'))
    # files.extend(find_dir_files('meshes'))
    # files.extend(find_dir_files('worlds'))
    # files.extend(find_dir_files('models'))
    files.extend(find_dir_files('config'))

    return files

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
    packages=find_packages(exclude=['test']),
    data_files=get_data_files(),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bchan',
    maintainer_email='todo@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'control = pan_tilt_control.control:main',
            'configure = pan_tilt_control.set_motor_id:main',
        ],
    },
)
