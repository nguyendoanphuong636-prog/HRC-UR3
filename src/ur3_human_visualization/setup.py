from setuptools import setup

package_name = 'ur3_human_visualization'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='HRC Research Team',
    maintainer_email='research@example.invalid',
    description='Human skeleton visualization for UR3',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'human_skeleton_visualizer = ur3_human_visualization.visualizer:main',
            'demo_human = ur3_human_visualization.demo_human:main',
        ],
    },
)
