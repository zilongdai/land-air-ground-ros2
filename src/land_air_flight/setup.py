from setuptools import setup
from glob import glob

name = "land_air_flight"
setup(name=name, version="1.0.0", packages=[name],
      data_files=[("share/ament_index/resource_index/packages", ["resource/"+name]),
                  ("share/"+name, ["package.xml"]),
                  ("share/"+name+"/launch", glob("launch/*.launch.py")),
                  ("share/"+name+"/rviz", glob("rviz/*.rviz"))],
      install_requires=["setuptools", "numpy", "Pillow"], zip_safe=True,
      maintainer="Land-air platform research", maintainer_email="maintainer@example.com",
      description="3D voxel planning and flight time allocation experiments",
      license="MIT",
      entry_points={"console_scripts": ["flight_demo = land_air_flight.node:main",
                                       "benchmark = land_air_flight.benchmark:main"]})
