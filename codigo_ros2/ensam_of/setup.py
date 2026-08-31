import os
from glob import glob
from setuptools import setup # Eliminamos find_packages y usamos el nombre directo

package_name = 'ensam_of'

setup(
    name=package_name,
    version='0.0.0',
    # CAMBIO CLAVE: Declaramos el paquete manualmente
    packages=[package_name], 
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # ↓ Estas líneas son las que instalan los meshes y urdf
        (os.path.join('share', package_name, 'meshes'),
            glob('meshes/*')),
        (os.path.join('share', package_name, 'urdf'),
            glob('urdf/*')),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='Validación DH Kuka',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'publicar_marcador = mi_robot_description.validador_marker_seguidor:main'
        ],
    },
)