# bag_cloud_dumper

回放 bag 时把**调平后的点云**逐帧保存成本地 PCD，前/后雷达分目录，方便离线分析。

## 功能

1. 自动检测当前正在执行的 `ros2 bag play <bag>` 进程（读 `/proc/<pid>/cmdline` 与 `cwd`），得到 bag 目录绝对路径；
2. 订阅调平后的点云话题（默认 `/front/rslidar_points_leveled`、`/rear/rslidar_points_leveled`）；
3. 每帧保存一个二进制 PCD（字段 `x y z intensity`），文件名用**录制数据时的时间**（消息 `header.stamp`，不是当前系统时间）转成的可读日期时间（本地时区），默认存到**被回放 bag 的所在目录**（即 `rosbag2_xxx` 的上一级），前/后雷达分目录：
   ```
   <bag所在目录>/front/2026-11-30_18-01-10.418489600.pcd
   <bag所在目录>/rear/2026-11-30_18-01-10.381023488.pcd
   ```
   例：回放 `/home/promote/data/.../lin_gong_data/1218/rosbag2_2026_12_18-15_55_12`，
   则存到 `/home/promote/data/.../lin_gong_data/1218/{front,rear}/`。
   也能用 `output_root` 参数指定其它固定目录；
4. 文件名用 `header.stamp`（原 bag 时间戳），**按时间戳去重** —— bag 是 `--loop` 循环播放也不会重复保存；
   可用 `save_every_n` 抽帧：每 N 帧只保存 1 帧（1=全存，2=隔一帧取一帧，3=每三帧取一帧）；
5. 读 bag 的 `metadata.yaml` 得到每路原始话题总帧数，某路**收到的去重帧数** == 总帧数即该路完成
   （完成判定不受抽帧影响；抽帧后保存数约为 `ceil(总帧数 / save_every_n)`）；
   两路都完成（或 bag 内没有该路话题）时打印「采集完成」，并在输出目录写 `DONE.txt`；
6. 检测到**新的** `ros2 bag play` 进程（换包 / 重新起回放）会自动切换到新 bag 的子目录重新开始统计，
   节点不用重启即可连续处理下一个包。

## 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `front_topic` | `/front/rslidar_points_leveled` | 前端调平点云话题 |
| `rear_topic` | `/rear/rslidar_points_leveled` | 后端调平点云话题 |
| `front_bag_topic` | `/front/rslidar_points` | bag 内前雷达原始话题（用于读 metadata 总帧数） |
| `rear_bag_topic` | `/rear/rslidar_points` | bag 内后雷达原始话题 |
| `output_root` | `""`（= 被回放 bag 的所在目录） | 输出目录（非空时直接存到这里，下建 front/rear） |
| `bag_path` | `""` | 手动指定 bag 目录（空 = 自动检测） |
| `bag_poll_period_s` | `1.0` | 检测 bag 进程的周期（秒） |
| `save_every_n` | `1` | 每 N 帧保存 1 帧（1=全存；2=隔一帧取一帧，即 1/2；3=每三帧取一帧） |

## 构建与运行

```bash
colcon build --packages-select bag_cloud_dumper --symlink-install
source install/setup.bash

# 运行（建议在 bag 回放前启动）
ros2 launch bag_cloud_dumper bag_cloud_dumper.launch.py
# 抽帧：每 3 帧保存 1 帧
ros2 launch bag_cloud_dumper bag_cloud_dumper.launch.py save_every_n:=3
# 或
ros2 run bag_cloud_dumper bag_cloud_dumper_node --ros-args -p save_every_n:=3
```

依赖：`rclpy`、`sensor_msgs`、系统 `python3` 的 `numpy` 与 `PyYAML`（Ubuntu 自带）。

## 输出示例

```
~/data/home/promote/wfx/lin_gong_data/1218/           # 被回放 bag 的所在目录
├── DONE.txt
├── front/                  # 包里没有前雷达话题时为空
└── rear/
    ├── 2026-12-18_15-55-12.381023488.pcd
    ├── 2026-12-18_15-55-12.480221000.pcd
    └── ...
```
