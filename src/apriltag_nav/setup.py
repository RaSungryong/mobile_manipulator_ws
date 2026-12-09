from distutils.core import setup
from catkin_pkg.python_setup import generate_distutils_setup

d = generate_distutils_setup(
    packages=['apriltag_nav', 'apriltag_nav.plate_calib'],
    package_dir={'': 'src'}
)

setup(**d)
