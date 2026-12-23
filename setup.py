from glob import glob

from setuptools import setup

setup(
    name="scout",
    version="1.0.0",
    packages=["scout"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/scout"]),
        ("share/scout", ["package.xml"]),
        ("share/scout/launch", glob("launch/*.py")),
        ("share/scout/config", glob("config/*.yaml")),
        ("share/scout/urdf", glob("urdf/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="SanskaarUndale21",
    maintainer_email="noreply@example.com",
    description="A rover that explores and maps an unknown building by itself",
    license="MIT",
    entry_points={"console_scripts": [
        "explorer = scout.explorer_node:main",
        "recorder = scout.recorder_node:main",
        "make_world = scout.world:main",
    ]},
)
