from glob import glob

from setuptools import setup

setup(
    name="station_keeper",
    version="0.1.0",
    packages=["station_keeper"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/station_keeper"]),
                ("share/station_keeper", ["package.xml"]),
                ("share/station_keeper/launch", glob("launch/*.launch.py")),
                ("share/station_keeper/config", glob("config/*.yaml"))],
    install_requires=["setuptools"],
    entry_points={"console_scripts": ["keeper = station_keeper.node:main"]},
)
