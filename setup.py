from glob import glob

from setuptools import find_packages, setup

NODES = ["mav_link", "mapper", "planner", "follower", "guard", "mission", "scene", "camcorder"]

setup(
    name="kvadro",
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/kvadro"]),
        ("share/kvadro", ["package.xml"]),
        ("share/kvadro/launch", glob("launch/*.py")),
        ("share/kvadro/config", glob("config/*.yaml") + glob("config/*.parm")),
        ("share/kvadro/config/routes", glob("config/routes/*.csv")),
        ("share/kvadro/config/scenes", glob("config/scenes/*.yaml")),
        ("share/kvadro/models/kvadro_iris", glob("models/kvadro_iris/*")),
        ("share/kvadro/models/overhead_cam", glob("models/overhead_cam/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": [f"{n} = kvadro.nodes.{n}:main" for n in NODES]},
)
