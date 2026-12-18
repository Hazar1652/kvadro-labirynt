import os
import shutil
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, Shutdown, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = [
    ("run", "base", "назва запуску; журнал у <results>/<run>"),
    ("results", "results", "куди писати журнали"),
    ("route", "R03", "маршрут з config/routes"),
    ("scene", "clear", "сценарій з config/scenes"),
    ("smoothing", "full", "off | once | full"),
    ("algorithm", "A", "A | B | C | D (таблиця 10 методички)"),
    ("clearance", "0.5", "безпечний відступ, м"),
    ("max_speed", "0.8", "гранична швидкість, м/с"),
    ("tolerance", "0.2", "допустима помилка точки, м"),
    ("dynamic_at", "", "x,y динамічної перешкоди замість автоматичного вибору"),
    ("video", "false", "писати відео верхньої камери"),
    ("gui", "false", "вікно Gazebo"),
]


def setup(context):
    a = {name: LaunchConfiguration(name).perform(context) for name, _, _ in ARGS}
    share = Path(get_package_share_directory("kvadro"))
    gz_desc = Path(get_package_share_directory("ardupilot_gz_description"))
    gz_world = Path(get_package_share_directory("ardupilot_gz_gazebo")) / "worlds" / "maze.sdf"
    sitl = Path(get_package_prefix("ardupilot_sitl"))
    sitl_params = sitl / "share" / "ardupilot_sitl" / "config" / "default_params"

    out = Path(a["results"]).expanduser().resolve() / a["run"]
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    scratch = tempfile.mkdtemp(prefix="kvadro_sitl_")

    params = str(share / "config" / "params.yaml")
    video = a["video"] == "true"

    def ours(executable, critical=False, **extra):
        extra.setdefault("use_sim_time", executable != "mav_link")
        return Node(package="kvadro", executable=executable, output="screen",
                    parameters=[params, extra],
                    on_exit=Shutdown(reason=f"{executable} завершився") if critical else None)

    resource = os.pathsep.join(filter(None, [
        str(share / "models"), str(gz_desc / "models"),
        str(Path(get_package_share_directory("ardupilot_gazebo")) / "models"),
        os.environ.get("GZ_SIM_RESOURCE_PATH", "")]))

    mission = ours("mission", route_file=str(share / "config" / "routes" / f"{a['route']}.csv"),
                   tolerance=float(a["tolerance"]))
    actions = [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", resource),
        ExecuteProcess(cmd=["gz", "sim", "-r", "-v1"] + ([] if a["gui"] == "true" else ["-s"])
                       + [str(gz_world)], name="gazebo",
                       on_exit=Shutdown(reason="Gazebo завершився")),
        TimerAction(period=3.0, actions=[Node(
            package="ros_gz_sim", executable="create", output="log",
            arguments=["-world", "maze", "-name", "kvadro_iris", "-z", "0.2",
                       "-file", str(share / "models" / "kvadro_iris" / "model.sdf")])]),
        ExecuteProcess(cmd=[str(sitl / "bin" / "arducopter"), "--model", "JSON", "--speedup", "1",
                            "--sim-address", "127.0.0.1", "--defaults",
                            f"{sitl_params / 'copter.parm'},{sitl_params / 'gazebo-iris.parm'},"
                            f"{share / 'config' / 'sitl.parm'}"],
                       cwd=scratch, name="arducopter", output="log",
                       on_exit=Shutdown(reason="SITL завершився")),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="log",
             arguments=["/lidar@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan"],
             remappings=[("/lidar", "/scan")]),
        ours("mav_link", critical=True),
        ours("mapper", critical=True),
        ours("planner", critical=True, algorithm=a["algorithm"], smoothing=a["smoothing"],
             clearance=float(a["clearance"])),
        ours("follower", max_speed=float(a["max_speed"])),
        ours("guard"),
        ours("scene", scene_file=str(share / "config" / "scenes" / f"{a['scene']}.yaml"),
             dynamic_at=a["dynamic_at"]),
        mission,
        ExecuteProcess(cmd=["ros2", "bag", "record", "-o", str(out / "bag"), "-s", "sqlite3", "--use-sim-time",
                            "/kv/odom", "/kv/path", "/kv/goal", "/kv/plan_info", "/kv/event",
                            "/kv/fc", "/kv/alarm", "/kv/obstacle", "/kv/scene", "/kv/cmd_vel",
                            "/kv/clearance", "/kv/map"],
                       name="bag", output="log"),
        RegisterEventHandler(OnProcessExit(target_action=mission, on_exit=[
            TimerAction(period=2.0, actions=[Shutdown(reason="місію завершено")])])),
    ]
    if video:
        actions += [
            TimerAction(period=3.0, actions=[Node(
                package="ros_gz_sim", executable="create", output="log",
                arguments=["-world", "maze", "-name", "overhead_cam", "-z", "24", "-P", "1.5708",
                           "-file", str(share / "models" / "overhead_cam" / "model.sdf")])]),
            Node(package="ros_gz_bridge", executable="parameter_bridge", name="camera_bridge",
                 output="log", arguments=["/overhead@sensor_msgs/msg/Image[gz.msgs.Image"]),
            ours("camcorder", file=str(out / "overhead.mp4")),
        ]
    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=v, description=d) for n, v, d in ARGS]
        + [SetEnvironmentVariable("GZ_PARTITION", f"kvadro_{os.getpid()}"),
           OpaqueFunction(function=setup)])
