# autodth_perception_msgs

AutoDTH 感知扩展消息包，承载系统侧与独立部署的感知模块之间的自定义消息。
接口契约见 `docs/dth_perception_interface.md`（§4.4、§5.4、附录 A）。

## 消息列表

| 消息 | 用途 |
|---|---|
| `autodth_perception_msgs/msg/CliffEdgePoints` | 激光雷达检测到的悬崖/边坡边沿三维点序列（前/后雷达分路 + 合并路） |

## `autodth_perception_msgs/msg/CliffEdgePoints`

```
std_msgs/Header header        # stamp = 检测时间; frame_id = 坐标系 (base_link / front_lidar_link / rear_lidar_link)
geometry_msgs/Point[] points  # 沿边沿走向排序的三维边沿点; 无检测时为空数组
```

- 合并路 `/perception/cliff_edge/points`：`header.frame_id = base_link`（车体系，x 前 y 左 z 上，单位 m）。
- 前/后分路 `/perception/cliff_edge/front/points`、`/perception/cliff_edge/rear/points`：`header.frame_id` 分别为 `front_lidar_link`、`rear_lidar_link`（单雷达坐标系）。
- `points` 保留三维高程（不压平），无检测时为空数组心跳；QoS / 频率 / 坐标约定详见契约 §4.4、§5.4。

## 依赖

- 构建：`ament_cmake`、`rosidl_default_generators`、`std_msgs`、`geometry_msgs`
