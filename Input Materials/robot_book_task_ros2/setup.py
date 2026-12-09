from setuptools import setup
from glob import glob

package_name = 'robot_book_task'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/models', glob('models/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'validate_inputs = robot_book_task.validate_inputs:main',
            'normalize_image_frame = robot_book_task.normalize_image_frame:main',
            'detect_target_book = robot_book_task.detect_target_book:main',
            'file_image_publisher = robot_book_task.file_image_publisher:main',
            'transform_target_pose = robot_book_task.transform_target_pose:main',
            'plan_panda_trajectory = robot_book_task.plan_panda_trajectory:main',
            'validate_outputs = robot_book_task.validate_outputs:main',
            'resolve_slot_pose = robot_book_task.resolve_slot_pose:main',
            'execute_gz_trajectory = robot_book_task.execute_gz_trajectory:main',
            'verify_physical_placement = robot_book_task.verify_physical_placement:main',
            'runtime_attachment_driver = robot_book_task.runtime_attachment_driver:main',
            'collision_audit = robot_book_task.collision_audit:main',
            'plan_place_trajectory = robot_book_task.plan_place_trajectory:main',
        ],
    },
)
