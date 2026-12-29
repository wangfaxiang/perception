"""Debug launch: start patchworkpp_node under gdbserver so breakpoints can be hit.

用法
----
1) 带调试符号重新编译（只需一次）::

       conda deactivate
       source /opt/ros/galactic/setup.bash
       colcon build --packages-select patchworkpp \
           --cmake-args -DUSE_SYSTEM_EIGEN3=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo

2) 用 gdbserver 起节点（节点会停在启动处等调试器连上来）::

       ros2 launch patchworkpp patchworkpp_debug.launch.py

3) 连接调试器，二选一：

   * 若想省掉 gdbserver：直接运行 .vscode/launch.json 里的
     "Run: patchworkpp_node (direct launch)"（它自己拉起节点，不用本 launch 文件）；
   * 命令行::

       gdb -q -ex "target remote localhost:12345" \
           install/patchworkpp/lib/patchworkpp/patchworkpp_node

OverThr（整块 patch 判非地面）的断点，文件 cpp/patchworkpp/src/patchworkpp.cpp
（以下行号在当前 RelWithDebInfo 构建下已验证含可执行代码）：
  * 319  } else if (is_not_elevated || is_flat)    条件 !is_not_elevated && !is_flat → 该 patch 进候选
  * 501  if (revert) {                              紧跟 498 行的判定，条件 !revert → 被否决
  * 525  recordRejectedPatch(..., Thresholds)       OverThr 标记真正写进 rejected_patches_

注意：节点本体只是个 rclcpp_components 壳（node_main），真正带符号的是运行时 dlopen 的
install/patchworkpp/lib/libgseg_component.so；而 gdbserver 在程序入口就把它停住了，
所以 attach 时该 .so 尚未加载 → 需要在调试器里 `set breakpoint pending on`（.vscode/launch.json
已经配好了）。嫌麻烦也可以先正常跑 patchworkpp.launch.py 再 `gdb -p <节点pid>`，
那时 .so 已经加载，断点可直接解析。

debug_mode 可选值：
  gdbserver（默认）  用 `gdbserver <gdbserver_endpoint> patchworkpp_node ...` 启动
  gdb                 在当前终端里直接跑 `gdb -ex run --args patchworkpp_node ...`
  none                普通启动（不挂调试器，用于对比/回归）

参数与 ros/launch/patchworkpp.launch.py 保持一致（调参时两处都要改）。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    # ---- debugger ----
    debug_mode = LaunchConfiguration("debug_mode")
    gdbserver_endpoint = LaunchConfiguration("gdbserver_endpoint")  # host:port

    # ---- lidar: front / rear（话题默认值按它推导）----
    lidar = LaunchConfiguration("lidar")

    # ---- topics (same as patchworkpp.launch.py) ----
    cloud_topic = LaunchConfiguration("cloud_topic")
    ground_topic = LaunchConfiguration("ground_topic")
    nonground_topic = LaunchConfiguration("nonground_topic")
    noise_topic = LaunchConfiguration("noise_topic")
    czm_grid_topic = LaunchConfiguration("czm_grid_topic")
    rvpf_topic = LaunchConfiguration("rvpf_topic")
    seeds_v_topic = LaunchConfiguration("seeds_v_topic")
    rejected_patches_topic = LaunchConfiguration("rejected_patches_topic")
    rejected_labels_topic = LaunchConfiguration("rejected_labels_topic")
    input_cloud_topic = LaunchConfiguration("input_cloud_topic")
    patch_planes_topic = LaunchConfiguration("patch_planes_topic")
    threshold_patches_topic = LaunchConfiguration("threshold_patches_topic")
    base_frame = LaunchConfiguration("base_frame")

    # ---- logging / publishing ----
    verbose = LaunchConfiguration("verbose")
    log_every_n_frames = LaunchConfiguration("log_every_n_frames")
    publish_czm_grid = LaunchConfiguration("publish_czm_grid")
    publish_seeds = LaunchConfiguration("publish_seeds")
    publish_seeds_steps = LaunchConfiguration("publish_seeds_steps")
    seeds_step_topic_prefix = LaunchConfiguration("seeds_step_topic_prefix")
    seeds_v_step_topic_prefix = LaunchConfiguration("seeds_v_step_topic_prefix")

    # ---- a few algorithmic params kept as launch args for OverThr experiments ----
    th_dist = LaunchConfiguration("th_dist")
    uprightness_thr = LaunchConfiguration("uprightness_thr")
    num_rings_of_interest = LaunchConfiguration("num_rings_of_interest")
    sensor_height = LaunchConfiguration("sensor_height")
    min_range = LaunchConfiguration("min_range")
    max_range = LaunchConfiguration("max_range")
    fov_deg = LaunchConfiguration("fov_deg")

    def make_node(prefix=None, condition=None):
        return Node(
            package="patchworkpp",
            executable="patchworkpp_node",
            name="patchworkpp_node",
            namespace=lidar,
            output="screen",
            emulate_tty=True,
            prefix=prefix,
            condition=condition,
            parameters=[
                {
                    # ROS node configuration
                    "base_frame": base_frame,  # "" = keep the incoming frame_id
                    "use_sim_time": False,
                    "algorithm": "patchworkpp",
                    "cloud_topic": cloud_topic,
                    "ground_topic": ground_topic,
                    "nonground_topic": nonground_topic,
                    "noise_topic": noise_topic,
                    "czm_grid_topic": czm_grid_topic,
                    "publish_czm_grid": publish_czm_grid,
                    "rvpf_topic": rvpf_topic,
                    "publish_rvpf": True,
                    "seeds_v_topic": seeds_v_topic,
                    "publish_seeds": publish_seeds,
                    "publish_seeds_steps": publish_seeds_steps,
                    "seeds_step_topic_prefix": seeds_step_topic_prefix,
                    "seeds_v_step_topic_prefix": seeds_v_step_topic_prefix,
                    "rejected_patches_topic": rejected_patches_topic,
                    "rejected_labels_topic": rejected_labels_topic,
                    "publish_rejected_patches": True,
                    "reject_text_height": 0.3,
                    "publish_patch_planes": True,
                    "patch_planes_topic": patch_planes_topic,
                    "patch_plane_color": [0, 200, 255, 60],
                    "patch_normal_color": [255, 128, 0],
                    "patch_normal_length": 1.0,
                    "publish_threshold_patches": True,
                    "threshold_patches_topic": threshold_patches_topic,
                    "threshold_patch_colors": [255, 128, 0, 160, 0, 255, 255, 0, 51],
                    "input_cloud_topic": input_cloud_topic,
                    "publish_input_cloud": False,
                    "log_every_n_frames": log_every_n_frames,
                    "ground_color": [0, 255, 0],     # green
                    "nonground_color": [255, 0, 0],  # red
                    "noise_color": [255, 255, 0],    # yellow
                    "czm_grid_color": [255, 255, 255],
                    "czm_grid_line_width": 0.05,
                    "rvpf_color": [0, 255, 255],
                    "seeds_v_color": [255, 0, 255],
                    # Patchwork++ parameters, tuned for /rear/rslidar_points_leveled
                    "sensor_height": sensor_height,
                    "num_iter": 3,
                    "num_lpr": 10,
                    "num_min_pts": 10,
                    "th_seeds": 0.125,
                    "th_dist": th_dist,
                    "th_seeds_v": 0.25,
                    "th_dist_v": 0.1,
                    "max_range": max_range,
                    "min_range": min_range,
                    "uprightness_thr": uprightness_thr,
                    "adaptive_seed_selection_margin": -1.4,
                    "num_zones": 4,
                    # sector grid laid out over the horizontal FOV (front: az -63.9..+65.1 deg, rear: +-73 deg)
                    "fov_deg": fov_deg,
                    "num_rings_each_zone": [2, 3, 4, 5],
                    "num_sectors_each_zone": [8, 12, 18, 18],
                    "num_rings_of_interest": num_rings_of_interest,  # <= 4 (upstream buffers)
                    "enable_RNR": False,  # raw 0..110 intensity, not normalised
                    "enable_RVPF": True,
                    "enable_TGR": True,
                    "enable_patch_merge": True,
                    "patch_merge_max_aspect": 2.0,
                    "patch_merge_sliver_ratio": 0.45,
                    "verbose": verbose,
                }
            ],
        )

    is_gdbserver = IfCondition(PythonExpression(["'", debug_mode, "' == 'gdbserver'"]))
    is_gdb = IfCondition(PythonExpression(["'", debug_mode, "' == 'gdb'"]))
    is_none = IfCondition(PythonExpression(["'", debug_mode, "' == 'none'"]))

    # NOTE: `prefix` is joined into ONE string and then shlex.split() by launch, so the
    # space between the command and its argument has to be part of the substitution.
    # `prefix` is prepended to the node command line:
    #   gdbserver localhost:12345 <patchworkpp_node> --ros-args ...
    gdbserver_node = make_node(
        prefix=["gdbserver ", gdbserver_endpoint], condition=is_gdbserver
    )

    #   gdb -q -ex run --args <patchworkpp_node> --ros-args ...
    gdb_node = make_node(
        prefix=["gdb -q -ex run --args"], condition=is_gdb
    )

    plain_node = make_node(condition=is_none)

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "debug_mode",
                default_value="gdbserver",
                description="debugger wrapper: 'gdbserver' (default), 'gdb' (interactive in this terminal), or 'none'",
            ),
            DeclareLaunchArgument(
                "gdbserver_endpoint",
                default_value="localhost:12345",
                description="host:port that gdbserver listens on (must match miDebuggerServerAddress in launch.json)",
            ),
            DeclareLaunchArgument(
                "lidar",
                default_value="rear",
                description="Which LiDAR to debug: 'rear' (default) or 'front'; all topic defaults derive from it",
            ),
            DeclareLaunchArgument(
                "cloud_topic",
                default_value=PythonExpression(["'/", lidar, "/rslidar_points_leveled'"]),
                description="Input PointCloud2 topic (levelled LiDAR cloud)",
            ),
            DeclareLaunchArgument(
                "ground_topic",
                default_value=PythonExpression(["'/", lidar, "/ground_segmentation/ground'"]),
                description="Output ground cloud topic (green)",
            ),
            DeclareLaunchArgument(
                "nonground_topic",
                default_value=PythonExpression(["'/", lidar, "/ground_segmentation/nonground'"]),
                description="Output non-ground cloud topic (red)",
            ),
            DeclareLaunchArgument(
                "noise_topic",
                default_value=PythonExpression(["'/", lidar, "/ground_segmentation/noise'"]),
                description="Output RNR-removed (reflected noise) cloud topic (yellow)",
            ),
            DeclareLaunchArgument(
                "czm_grid_topic",
                default_value=PythonExpression(["'/", lidar, "/ground_segmentation/czm_grid'"]),
                description="Output CZM patch grid (cell boundaries as lines) topic",
            ),
            DeclareLaunchArgument(
                "rvpf_topic",
                default_value=PythonExpression(["'/", lidar, "/ground_segmentation/rvpf'"]),
                description="Output R-VPF-removed (vertical plane) cloud topic (cyan)",
            ),
            DeclareLaunchArgument(
                "seeds_v_topic",
                default_value=PythonExpression(["'/", lidar, "/ground_segmentation/seeds_v'"]),
                description="Output per-patch R-VPF seeds cloud topic (magenta)",
            ),
            DeclareLaunchArgument(
                "rejected_patches_topic",
                default_value=PythonExpression(["'/", lidar, "/ground_segmentation/rejected_patches'"]),
                description="PointCloud2 topic with every point of every fully rejected patch, coloured by rejection reason (RGB8)",
            ),
            DeclareLaunchArgument(
                "rejected_labels_topic",
                default_value=PythonExpression(["'/", lidar, "/ground_segmentation/rejected_patch_labels'"]),
                description="MarkerArray topic with an ASCII label + dot per fully rejected patch",
            ),
            DeclareLaunchArgument(
                "patch_planes_topic",
                default_value=PythonExpression(["'/", lidar, "/ground_segmentation/patch_planes'"]),
                description="MarkerArray topic: transparent quad of every patch's fitted plane + normal arrows",
            ),
            DeclareLaunchArgument(
                "threshold_patches_topic",
                default_value=PythonExpression(["'/", lidar, "/ground_segmentation/threshold_patches'"]),
                description="PointCloud2 topic of patches exceeding the elevation/flatness threshold",
            ),
            DeclareLaunchArgument(
                "input_cloud_topic",
                default_value=PythonExpression(["'/", lidar, "/ground_segmentation/input'"]),
                description="Output topic for a copy of the input cloud (only if publish_input_cloud:=true)",
            ),
            DeclareLaunchArgument(
                "base_frame",
                default_value="",
                description="frame_id of the published clouds; empty = keep the incoming frame_id",
            ),
            DeclareLaunchArgument(
                "publish_czm_grid",
                default_value="true",
                description="Publish the CZM patch grid (cell boundaries as lines)",
            ),
            DeclareLaunchArgument(
                "publish_seeds",
                default_value="true",
                description="Publish the per-patch seed clouds",
            ),
            DeclareLaunchArgument(
                "publish_seeds_steps",
                default_value="true",
                description="Publish one cloud per seed stage (num_iter R-VPF + num_iter+1 R-GPF topics per frame)",
            ),
            DeclareLaunchArgument(
                "seeds_step_topic_prefix",
                default_value=PythonExpression(["'/", lidar, "/ground_segmentation/seeds_step'"]),
                description="Topic prefix of the per-stage R-GPF seed clouds: <prefix>_0_init, <prefix>_<i>_refine<i>, <prefix>_<num_iter>_final",
            ),
            DeclareLaunchArgument(
                "seeds_v_step_topic_prefix",
                default_value=PythonExpression(["'/", lidar, "/ground_segmentation/seeds_v_step'"]),
                description="Topic prefix of the per-iteration R-VPF seed clouds: <prefix>_<i>",
            ),
            DeclareLaunchArgument(
                "verbose",
                default_value="true",
                description="Print per-patch TGR candidate info (flatness / line_variable / ground_num) to the terminal",
            ),
            DeclareLaunchArgument(
                "log_every_n_frames",
                default_value="1",
                description="Print the per-frame statistics every N frames (1 = every frame)",
            ),
            DeclareLaunchArgument(
                "th_dist",
                default_value="0.08",
                description="Ground thickness threshold (same value as patchworkpp.launch.py)",
            ),
            DeclareLaunchArgument(
                "uprightness_thr",
                default_value="0.9",
                description="GLE uprightness threshold (same value as patchworkpp.launch.py)",
            ),
            DeclareLaunchArgument(
                "num_rings_of_interest",
                default_value="4",
                description="Number of rings checked with elevation/flatness thresholds (must be <= 4)",
            ),
            DeclareLaunchArgument(
                "sensor_height",
                default_value="2.6",
                description="sensor mounting height [m] (same value as patchworkpp.launch.py)",
            ),
            DeclareLaunchArgument(
                "min_range",
                default_value=PythonExpression(["'0.9' if '", lidar, "' == 'front' else '1.4'"]),
                description="CZM inner radius [m]: r <= min_range goes straight to nonground (front 0.9, rear 1.4)",
            ),
            DeclareLaunchArgument(
                "max_range",
                default_value="20.5",
                description="CZM outer radius [m]: r > max_range goes straight to nonground",
            ),
            DeclareLaunchArgument(
                "fov_deg",
                default_value=PythonExpression(["'136.0' if '", lidar, "' == 'front' else '146.0'"]),
                description="CZM horizontal FOV [deg]: front 136 (+-68, cloud spans -63.9..+65.1), rear 146 (+-73)",
            ),
            gdbserver_node,
            gdb_node,
            plain_node,
        ]
    )
