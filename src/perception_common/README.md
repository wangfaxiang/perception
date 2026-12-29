# perception_common

感知侧**共用件**：把「只能有一份」的东西集中到这里，供边坡检测
（`range_image_segmentation`）与障碍物检测（`elevation_obstacle_detection`）等包共用。

| 共用件 | 位置 | 谁用 |
| --- | --- | --- |
| 运动方向判定 / 定向检测门控 | `include/perception_common/motion_state.hpp` | 各检测包的每个雷达实例 |
| 检测信息发布（消抖）+ 唯一发布者 | `src/warning_fusion_node.cpp` | 全系统唯一的 `/perception/*` 输出发布者 |
| 共享阈值参数（唯一真源） | `config/params.yaml` 顶部 `/**` 段 | 所有感知节点（launch 里一并加载） |

## 输出话题

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/perception/object_recognition/detection/front/objects` | `autoware_perception_msgs/DetectedObjects` | 前雷达消抖后障碍物检测信息 |
| `/perception/object_recognition/detection/rear/objects` | `autoware_perception_msgs/DetectedObjects` | 后雷达消抖后障碍物检测信息 |
| `/perception/cliff_edge/front/points` | `autodth_perception_msgs/CliffEdgePoints` | 前雷达消抖后边坡边沿点 |
| `/perception/cliff_edge/rear/points` | `autodth_perception_msgs/CliffEdgePoints` | 后雷达消抖后边坡边沿点 |
| `/perception/stop_command` | `dth_messages/StopCommand` | 消抖后障碍物中任一目标最近距离 ≤ `obstacle_danger_dist` 时 `stop=true` |

- 旧的 `/perception/edge_warning`、`/perception/obstacle_warning` 由标准检测消息替代。
- 每路按 `heartbeat_hz`（默认 10Hz）周期发布，无目标时发布空消息心跳
  （`objects` / `points` 为空数组）。
- 前/后分路输出话题的 `header.frame_id` 由 `front_objects_frame_id` /
  `rear_objects_frame_id` / `front_cliff_frame_id` / `rear_cliff_frame_id`
  （默认 `front_lidar_link` / `rear_lidar_link`）统一覆盖（源检测的 `front_rslidar` /
  `rear_rslidar` 与它们是同一物理坐标系，仅名称不同），空心跳消息也用同一帧。
- `/perception/stop_command` 的 `header.frame_id` 用 `frame_id` 参数（默认 `base_link`）。

## 输入

| 类型 | 话题（默认） | 消息 |
| --- | --- | --- |
| 障碍物包围盒 | `/front|rear/elevation_obstacle/boxs` | `box_msg/Boxs` |
| 障碍物类别映射 | `/elevation_obstacle_detection_{front,rear}/obstacle_warning_raw` | `dth_messages/ObstacleWarning` |
| 边坡边沿点 | `/range_image_segmentation_{front,rear}/cliff_edge_points_raw` | `autodth_perception_msgs/CliffEdgePoints` |

## 消抖规则

前/后雷达各自独立消抖。

### 障碍物（目标级 IoU 匹配）

连续两帧的所有包围盒做 BEV 旋转矩形 IoU 匹配，按 IoU 降序贪心一对一匹配：

1. `IoU ≥ iou_match_threshold`（默认 0.3）且两帧包围盒中心点三维距离
   `≤ center_match_max_dist`（默认 0.5m）→ 视为同一个障碍物，轨迹 `hit+1`；
2. 新目标需连续匹配 `debounce_frames`（默认 2）帧才确认输出；
3. 已确认目标连续 `release_debounce_frames`（默认 2）帧未匹配才删除；
4. 原始检测断流超过 `source_timeout_s`（默认 0.5s）清空全部轨迹。

### 边坡（帧级存在性）

1. 连续 `debounce_frames` 个新的非空检测帧才置为有效；
2. 连续 `release_debounce_frames` 个无有效检测周期才清空，解除窗口内保持上一帧内容；
3. 原始检测断流超过 `source_timeout_s` 按无检测处理。

## 障碍物消息映射

`box_msg/Box`（`x,y,z` 中心，`w` 主轴跨度、`l` 次轴跨度、`h` 高、`rt` 绕 z 朝向）：

- `header`：透传源包围盒 header（stamp/frame_id）；
- `objects[i].kinematics.pose_with_covariance.pose`：位置 `(x,y,z)`，
  姿态四元数由 `rt` 生成（`orientation_availability = SIGN_UNKNOWN`）；
- `objects[i].shape`：`BOUNDING_BOX`，`dimensions=(w, l, h)`；
- `classification[0].label`：由 `ObstacleWarning.obstacle_type` 映射
  （1→`PEDESTRIAN`，2→`CAR`，其余→`UNKNOWN`）；
- `existence_probability`：`Box.score > 0` 时取 `score`，否则 1.0。

## 参数

见 `config/params.yaml`：`warning_fusion` 段配置输出/输入话题、`frame_id`、
`front_objects_frame_id`、`rear_objects_frame_id`、
`front_cliff_frame_id`、`rear_cliff_frame_id`、
`heartbeat_hz`、`source_timeout_s`、`iou_match_threshold`、`center_match_max_dist`、
`debounce_frames`、`release_debounce_frames`。

## 编译与运行

```bash
colcon build --packages-select perception_common
source install/setup.bash
ros2 launch perception_common warning_fusion.launch.py
```

依赖上游标准消息包 `autoware_perception_msgs`（`ros-humble-autoware-perception-msgs`）。
