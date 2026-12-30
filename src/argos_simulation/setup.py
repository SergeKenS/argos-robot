from glob import glob

from setuptools import find_packages, setup

package_name = 'argos_simulation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/modeles/argos', glob('modeles/argos/*')),
        ('share/' + package_name + '/modeles/mannequin', glob('modeles/mannequin/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Serge K.',
    maintainer_email='212627271+SergeKenS@users.noreply.github.com',
    description=("Jumeau d'Argos et personne simulée dans Gazebo, banc de mesure du suivi "
                 "d'une personne (PC seulement, jamais sur le Pi)"),
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'essai = argos_simulation.essai:main',
        ],
    },
)
