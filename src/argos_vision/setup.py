from setuptools import find_packages, setup

package_name = 'argos_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Réglages du nœud « regard » (lus par robot.launch.py)
        ('share/' + package_name + '/config', ['config/regard.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Serge K.',
    maintainer_email='212627271+SergeKenS@users.noreply.github.com',
    description=('Vision du robot : nœud « regard » (détecte les personnes, reconnaît '
                 'celle choisie sur la page, la tête la garde au centre)'),
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'regard = argos_vision.regard:main',
        ],
    },
)
