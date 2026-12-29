# 激光雷达检测到的悬崖/边坡边沿点序列。
# 坐标系由 header.frame_id 声明 (base_link 或对应雷达坐标系), 单位 m。

std_msgs/Header header        # stamp = 检测时间; frame_id = 坐标系 (base_link / front_lidar_link / rear_lidar_link)
geometry_msgs/Point[] points  # 沿边沿走向排序的三维边沿点; 无检测时为空数组
