import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'sensores_ros'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.*')),
        (os.path.join('share', package_name, 'rviz'),   glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'mapas'), glob('mapas/*/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gabriel',
    maintainer_email='gabriel@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'lidar_distancia = sensores_ros.LiDARDistancia:main',
            'uwb = sensores_ros.UWB:main',
            'EKF = sensores_ros.EKF:main',
            'publicar_mapa = sensores_ros.PublicarMapa:main',
            'fusaoSensores = sensores_ros.FusaoSensorial:main',
            'imprimirValoresTabela = sensores_ros.ImprimirValores:main',
            'motores = sensores_ros.ControleMotores:main',
        ],
    },
)
