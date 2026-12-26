from setuptools import find_packages, setup

package_name = 'argos_mission'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Paramètres Nav2, SLAM et garde du mode Manuel (lus par autonomie.launch.py ;
        # nav2_robot.yaml et slam_robot.yaml : réglages du vrai robot et de son jumeau)
        ('share/' + package_name + '/config',
            ['config/nav2_params.yaml', 'config/nav2_robot.yaml',
             'config/nav2_suivi.yaml', 'config/slam_robot.yaml',
             'config/garde_manuel.yaml']),
        ('share/' + package_name + '/launch',
            ['launch/argos.launch.py', 'launch/robot.launch.py',
             'launch/autonomie.launch.py']),
        # Monde Gazebo de la simulation (lu par argos.launch.py)
        ('share/' + package_name + '/worlds', ['worlds/warehouse.sdf']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='serge',
    maintainer_email='serge@todo.todo',
    description=('Missions du robot : répartiteur à rôles (Service, Cartographie, Manuel, '
                 'Suivi), lancements (simulation et robot réel) et réglages de Nav2 et '
                 'SLAM Toolbox'),
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            # nom de la commande = module:fonction à appeler
            'repartiteur = argos_mission.repartiteur:main',
        ],
    },
)
