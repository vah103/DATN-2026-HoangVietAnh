"""Headless GĐ2 3 Doors simulation with an isolated ROS 2 domain."""
import os
from pathlib import Path
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            SetEnvironmentVariable, AppendEnvironmentVariable,
                            IncludeLaunchDescription, RegisterEventHandler, EmitEvent)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC, Command
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

G=Path(__file__).resolve().parents[1]
ROOT=G.parent


def setup(ctx):
    if os.environ.get("ROS_DOMAIN_ID")!="98" or os.environ.get("ROS_LOCALHOST_ONLY")!="1":
        raise RuntimeError("Use ROS_DOMAIN_ID=98 and ROS_LOCALHOST_ONLY=1; simulation only")
    if os.environ.get("GZ_IP")!="127.0.0.1" or not os.environ.get("GZ_PARTITION"):
        raise RuntimeError("Set a local GZ_IP and unique GZ_PARTITION")
    val=lambda k:LC(k).perform(ctx)
    method=val("method")
    if method not in ("mapex","mtp","set"):raise ValueError("Unsupported method")
    output=Path(val("output")).expanduser().resolve()
    python=Path(val("planner_python")).expanduser().absolute()
    lama=Path(val("lama_root")).expanduser().resolve()
    models=Path(val("models")).expanduser().resolve()
    if not python.is_file() or not os.access(python,os.X_OK):raise ValueError("Invalid planner_python")
    if not (lama/"saicinpainting").is_dir():raise ValueError("Invalid lama_root")
    for i in (1,2,3):
        p=models/("train_%d"%i)
        if not (p/"config.yaml").is_file() or not (p/"models/best.ckpt").is_file():
            raise ValueError("Missing ensemble checkpoint: "+str(p))
    # Validate required ROS package locations before spawning any processes.
    slam_share=Path(get_package_share_directory("slam_toolbox"))
    description_share=get_package_share_directory("nav2_minimal_tb4_description")
    output.mkdir(parents=True,exist_ok=False)
    session=output/"planner_exchange";session.mkdir()
    sim={"use_sim_time":True}
    params=str(G/"config/nav2.yaml")
    urdf=str(G/"urdf/turtlebot4.urdf.xacro")
    # Keep ROS Jazzy and the separate ML interpreter isolated.
    planner_path=os.pathsep.join([str(ROOT),str(lama)]+([val("planner_extra_pythonpath")] if val("planner_extra_pythonpath") else []))
    ml_env=os.environ.copy()
    for key in ("PYTHONHOME","VIRTUAL_ENV"):
        ml_env.pop(key,None)
    ml_env.update({"PYTHONPATH":planner_path,"PYTHONNOUSERSITE":"1","PYTHONDONTWRITEBYTECODE":"1",
                   "OMP_NUM_THREADS":"2","MKL_NUM_THREADS":"2","OPENBLAS_NUM_THREADS":"1","NUMBA_NUM_THREADS":"2"})
    ml_env["LD_LIBRARY_PATH"]=val("planner_ld_library_path")
    worker=ExecuteProcess(cmd=[str(python),"-m","gazebo.planner_worker","--method",method,
                              "--models",str(models),"--device",val("device"),"--session",str(session)],
                          cwd=str(ROOT),env=ml_env,output="screen",name="shared_planner_worker")
    policy=ExecuteProcess(cmd=["/usr/bin/python3",str(G/"planner_node.py"),"--method",method,
                              "--session",str(session),"--output",str(output)],
                          output="screen",name="exploration_planner")
    server=ExecuteProcess(cmd=["gz","sim","-r","-s","--headless-rendering",str(G/"worlds/gd2_3doors.sdf")],
                          output="screen",name="gz_server")
    gate=ExecuteProcess(cmd=["/usr/bin/python3",str(G/"nodes/sim_gate.py")],output="screen",name="sim_gate")
    bag=ExecuteProcess(cmd=["ros2","bag","record","-s","sqlite3","-o",str(output/"rosbag"),
                           "/clock","/scan","/scan_slam","/odom","/tf","/tf_static","/map","/mapex/map",
                           "/cmd_vel","/fleet_preview_cmd_vel","/gd2_cmd_vel_raw","/sim_gate/cmd",
                           "/sim_gate/status","/gd2/physics_truth_poses"],
                       output="log",name="recorder")
    container=ComposableNodeContainer(
        name="fleet_nav2_container",namespace="",package="rclcpp_components",
        executable="component_container_isolated",parameters=[params,sim],output="screen",
        composable_node_descriptions=[
            ComposableNode(package="nav2_controller",plugin="nav2_controller::ControllerServer",name="controller_server",
                           parameters=[params,sim],remappings=[("cmd_vel","/gd2_cmd_vel_raw")]),
            ComposableNode(package="nav2_planner",plugin="nav2_planner::PlannerServer",name="planner_server",parameters=[params,sim]),
            ComposableNode(package="nav2_bt_navigator",plugin="nav2_bt_navigator::BtNavigator",name="bt_navigator",
                           parameters=[params,sim,{"default_nav_to_pose_bt_xml":str(G/"config/nav_to_pose.xml")}]),
            ComposableNode(package="nav2_behaviors",plugin="behavior_server::BehaviorServer",name="behavior_server",
                           parameters=[params,sim],remappings=[("cmd_vel","/gd2_cmd_vel_raw")]),
            ComposableNode(package="nav2_smoother",plugin="nav2_smoother::SmootherServer",name="smoother_server",parameters=[params,sim]),
            ComposableNode(package="nav2_velocity_smoother",plugin="nav2_velocity_smoother::VelocitySmoother",
                           name="velocity_smoother",parameters=[params,sim],
                           remappings=[("cmd_vel","/gd2_cmd_vel_raw"),("cmd_vel_smoothed","/fleet_preview_cmd_vel")]),
            ComposableNode(package="nav2_lifecycle_manager",plugin="nav2_lifecycle_manager::LifecycleManager",
                           name="lifecycle_manager_navigation",parameters=[sim,{"autostart":True,"bond_timeout":20.,
                           "node_names":["controller_server","planner_server","bt_navigator","behavior_server","smoother_server","velocity_smoother"]}])
        ])
    actions=[
        SetEnvironmentVariable("GD2_NAV_PROFILE","stock"),
        SetEnvironmentVariable("GD2_MAP_INPUT","/map"),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH",str(Path(description_share).parent)),
        server,
        Node(package="robot_state_publisher",executable="robot_state_publisher",parameters=[sim,
             {"robot_description":Command(["xacro ",urdf," gazebo:=ignition"])}],output="screen"),
        Node(package="ros_gz_bridge",executable="parameter_bridge",name="bridge_ros_gz",parameters=[sim,
             {"config_file":str(G/"config/bridge.yaml")}],output="screen"),
        Node(package="ros_gz_sim",executable="create",
             arguments=["-entity","turtlebot4","-topic","robot_description","-x","14.3","-y","-7.8","-z","0.01","-Y","0.0"],
             parameters=[sim],output="screen"),
        ExecuteProcess(cmd=["/usr/bin/python3",str(G/"nodes/scan_adapter.py")],output="screen"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(slam_share/"launch/online_async_launch.py")),
            launch_arguments={"slam_params_file":str(G/"config/slam.yaml"),"use_sim_time":"true","autostart":"true"}.items()),
        gate,
        ExecuteProcess(cmd=["/usr/bin/python3",str(G/"nodes/map_adapter.py")],output="screen"),
        container,bag,worker,policy]
    # Any critical process exit shuts down the launch-owned simulation stack.
    handlers=[RegisterEventHandler(OnProcessExit(target_action=a,on_exit=[EmitEvent(event=Shutdown(reason="Simulation component exited"))]))
              for a in (server,gate,container,policy)]
    return handlers+actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("method",default_value="mapex"),
        DeclareLaunchArgument("output"),
        DeclareLaunchArgument("planner_python"),
        DeclareLaunchArgument("lama_root"),
        DeclareLaunchArgument("models",default_value=str(ROOT/"pretrained_models/weights/lama_ensemble")),
        DeclareLaunchArgument("device",default_value="cpu"),
        DeclareLaunchArgument("planner_extra_pythonpath",default_value=""),
        DeclareLaunchArgument("planner_ld_library_path",default_value=""),
        OpaqueFunction(function=setup)])
