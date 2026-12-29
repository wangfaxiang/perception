# 感知链路启动说明（perception）

前后雷达各一路，整条链路按「驱动 → 调平 → 预处理 → 边坡/障碍物检测 → 报警融合」编排。

## 环境准备

```bash
cd /home/promote/wfx/work/lin_gong/perception
source /opt/ros/galactic/setup.bash
source install/setup.bash
```

> 提示：若使用 miniconda，需先 `conda deactivate`，确保 `colcon` / `ros2` 用系统 `/usr/bin/python3`。

---

## 1. 启动镭神雷达驱动

```bash
ros2 launch lslidar_driver lslidar_ls_double_launch.py
```

- 前后两颗雷达各一个驱动实例，并附带 `lidar_status_monitor` 数据流监测。
- 输出话题：`/front/rslidar_points`、`/rear/rslidar_points`（`sensor_msgs/PointCloud2`）。

## 2. 启动调平节点

```bash
ros2 launch lidar_leveling lidar_leveling.launch.py
```

- 输入：`/front|rear/rslidar_points`
- 输出：`/front|rear/rslidar_points_leveled`

## 3. 启动预处理节点

```bash
ros2 launch pointcloud_preprocess pointcloud_preprocess.launch.py
```

- 输入：`/front|rear/rslidar_points_leveled`
- 输出：`/front|rear/leveled_filtered_smoothed`（全量扬尘过滤 + 降采样 + 高度平滑）
- **GPU 加速（CUDA，默认开启）**：`pointcloud_preprocess` 的「强度连通过滤 + 扬尘网格密度过滤 + 体素降采样 + 统计离群点过滤(SOR) + 双边高度平滑」整条链路都在 GPU 上执行（RTX 3060 实测 4~9 ms/帧，原纯 CPU 约 55~115 ms/帧）。
  - `use_gpu:=false` 可切回 CPU 路径（该路径的 SOR/平滑用 OpenMP 并行，`omp_threads:=4` 最优；线程开太多会因抢占反而变慢）。
  - GPU 路径要求：开启降采样与扬尘过滤、`enable_ground_cluster_filter:=false`、`dust_filter_history_frames:=0`；订阅了 `leveled_dust_filtered` 调试话题时会自动回退 CPU，并给出提示。
  - 构建需要 CUDA Toolkit（`find_package(CUDAToolkit)`，架构默认 `sm_86`，换卡改 `CMakeLists.txt` 里的 `CUDA_ARCHITECTURES`）；无 CUDA 环境会自动编译成纯 CPU 版本。
  - 调参：`ros2 param get/set` 或直接改 `src/pointcloud_preprocess/config/params.yaml` 的 `use_gpu` / `omp_threads`；调试耗时可临时设 `profile_timing:=true`（每 `profile_log_every` 帧打印一次各阶段均耗时）。

## 4. 启动边坡检测节点（range_image_segmentation）

```bash
ros2 launch range_image_segmentation range_image_segmentation.launch.py
```

- 输入：`/front|rear/all_filter`（或 `/front/leveled_filtered_smoothed`）
- 输出：`/front|rear/ditch_cloud`、`/front|rear/ditch_line`，以及单雷达原始告警 `~/edge_warning_raw`

## 5. 启动障碍物检测节点（elevation_obstacle_detection）

```bash
ros2 launch elevation_obstacle_detection elevation_obstacle_detection.launch.py
```

- 输入：`/front|rear/leveled_filtered_smoothed`
- 输出：`/front|rear/elevation_obstacle/{cloud, boxs, marker, ground_grid}`，以及单雷达原始告警 `~/obstacle_warning_raw`

## 6. 启动检测信息发布节点

```bash
ros2 launch perception_common warning_fusion.launch.py
```

- 输入：障碍物 `boxs`（elevation_obstacle_detection）+ 边坡 `cliff_edge_points_raw`（range_image_segmentation）
- 输出（消抖后，前/后雷达分路，唯一发布者；不再发布停车信号）：
  - `/perception/object_recognition/detection/front/objects`（`autoware_perception_msgs/DetectedObjects`）
  - `/perception/object_recognition/detection/rear/objects`（`autoware_perception_msgs/DetectedObjects`）
  - `/perception/cliff_edge/front/points`（`autodth_perception_msgs/CliffEdgePoints`）
  - `/perception/cliff_edge/rear/points`（`autodth_perception_msgs/CliffEdgePoints`）
  - `/perception/stop_command`（`dth_messages/StopCommand`，消抖后的障碍物达到停车阈值时发布）

## 7. 一键启动以上所有节点


```bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
ros2 launch perception_common perception_bringup_v2.launch.py use_bag:=false

-----------------------------------------------------------------------------------
#文件路径
/etc/systemd/system/perception.service

# 相关命令
systemctl status perception.service   # 看状态
journalctl -u perception.service -f   # 看日志
sudo systemctl stop perception.service    # 停止
sudo systemctl restart perception.service # 重启
sudo systemctl disable perception.service # 取消开机自启

#cpu分析
ps -eo pid,pcpu,pmem,args --sort=-pcpu | \
  grep -E 'install/(lslidar|lidar|pointcloud|range_image|elevation|perception)' | \
  grep -v grep | \
  awk '{pid=$1; cpu=$2; mem=$3; node="?"; for(i=1;i<=NF;i++){if($i ~ /^__node:=/){node=substr($i,9); break}} printf "%-8s %6s %5s  %s\n", pid, cpu, mem, node}'
-----------------------------------------------------------------------------------
```
整个流程按算力占用排序，分析每一步的计算量有哪些，什么情况下会发生cpu占用凸升的情况

等价于按顺序启动：镭神雷达驱动 → 调平 → 预处理 → 边坡检测 → 障碍物检测 → 报警融合，并拉起 `front.rviz` / `rear.rviz`。

> 旧链路（无预处理/高程障碍物检测）仍保留在 `perception_bringup.launch.py`。

常用变体：

```bash
# 回放 rosbag（离线调试，默认 --loop），不启动真实雷达
ros2 launch perception_common perception_bringup_v2.launch.py

# 切速腾 rslidar_sdk
ros2 launch perception_common perception_bringup_v2.launch.py use_bag:=false lidar_driver:=rslidar

# 只跑链路、不启动 rviz
ros2 launch perception_common perception_bringup_v2.launch.py use_bag:=false start_rviz:=false

# 需要 lidar_leveling 调平节点时（驱动未做安装角补偿）
ros2 launch perception_common perception_bringup_v2.launch.py use_bag:=false start_leveling:=true

# 换 bag / 不循环
ros2 launch perception_common perception_bringup_v2.launch.py \
  front_bag:=rosbag2_obstacle_front rear_bag:=rosbag2_obstacle_rear bag_loop:=false
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `use_bag` | `true` | `true` 回放 bag；`false` 启动真实雷达驱动 |
| `lidar_driver` | `lslidar` | `use_bag:=false` 时的驱动：`lslidar`=镭神（默认）；`rslidar`=速腾 |
| `front_bag` / `rear_bag` | `rosbag2_stone_front` / `rosbag2_stone_rear` | 回放的 bag 目录 |
| `bag_loop` | `true` | bag 是否 `--loop` 循环 |
| `bag_delay_s` | `3.0` | 延迟多久开始回放（等下游节点就位） |
| `start_leveling` | `false` | 是否启动 `lidar_leveling` 调平节点（`/<side>/rslidar_points` → `/<side>/rslidar_points_leveled`）；`false` 时依赖雷达驱动内置旋转补偿，预处理直接取 `/<side>/rslidar_points` |
| `workspace_dir` | 空（=当前目录） | bag 与 `.rviz` 的相对路径基准 |
| `start_rviz` | `true` | 是否启动 `front.rviz` / `rear.rviz` |
| `front_rviz_config` / `rear_rviz_config` | `front.rviz` / `rear.rviz` | rviz 配置文件名 |
| `rviz_delay_s` | `3.0` | 延迟多久启动 rviz2 |
| `rslidar_config_path` | 空 | 速腾驱动配置；留空用 `rslidar_sdk` 包内 `config/config.yaml` |

> 请在工作区根目录执行：`rosbag2_*` 与 `front.rviz`/`rear.rviz` 都在根目录，相对路径按当前目录解析（也可用 `workspace_dir:=` 显式指定）。

====================================================================================================
cd /home/promote/wfx/work/lin_gong/perception
source /opt/ros/galactic/setup.bash
source install/setup.bash

# 终端 1：启动可视化桥接脚本
python3 tools/perception_viz_bridge.py

# 终端 2：前雷达 rviz
rviz2 -d perception_viz_front.rviz

# 终端 3：后雷达 rviz
rviz2 -d perception_viz_rear.rviz






