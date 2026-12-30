from setuptools import find_packages, setup

package_name = 'argos_base'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Paramètres mesurés du robot réel (lus par pont_moteurs et tourelle)
        ('share/' + package_name + '/config', ['config/base.yaml', 'config/tourelle.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Serge K.',
    maintainer_email='212627271+SergeKenS@users.noreply.github.com',
    description=('Pilotes du robot réel : moteurs (carte Yahboom YB-ESF01), '
                 'tête (tourelle à ESP32) et sa caméra'),
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'pont_moteurs = argos_base.pont_moteurs:main',
            'camera = argos_base.camera:main',
            'tourelle = argos_base.tourelle:main',
        ],
    },
)
