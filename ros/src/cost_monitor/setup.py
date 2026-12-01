from glob import glob

from setuptools import setup

setup(
    name="cost_monitor",
    version="0.1.0",
    packages=["cost_monitor"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/cost_monitor"]),
                ("share/cost_monitor", ["package.xml"]),
                ("share/cost_monitor/launch", glob("launch/*.launch.py"))],
    install_requires=["setuptools"],
    entry_points={"console_scripts": ["monitor = cost_monitor.monitor:main"]},
)
