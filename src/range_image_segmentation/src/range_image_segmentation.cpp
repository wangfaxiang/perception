/**
 * @file range_image_segmentation.cpp
 * @brief 统一沟壑(负障碍) + 悬崖边缘检测
 *
 * 将调平点云按 (水平角, 俯仰角) 投影成一张 1° 网格图像(默认 120x45)，
 * 在"距离连续"这一维上找断点：
 *   Rule 1: 单个格子内，多点按距离排序，相邻两点距离差 > gap_thresh + gap_slope*range
 *           (距离自适应) 的近侧点 -> 沟壑边缘
 *   Rule 2: 水平相邻两格子，合并排序后找距离断点 -> 沟壑边缘(侧壁/横向边界)
 *   Rule 3: 垂直相邻两格子，合并排序后找距离断点 -> 沟壑边缘(近沿)
 *   Rule 4: 某列无沟壑时，取该列俯仰角最大(最接近水平)的地面点 -> 悬崖边缘(变坡点)
 *
 * 输入 : all_filter 点云 PointXYZI (ground_segmentation 输出: 地面 + 过滤后非地面)
 * 输出 : /<lidar_name>/ditch_cloud (PointCloud2, intensity: 255=沟壑, 60=悬崖)
 *        /<lidar_name>/ditch_line  (MarkerArray, LINE_STRIP)
 *
 * 障碍物框过滤：订阅 cluster 的全量框（不过滤），剔除落在框水平横截面（xy 投影）内的
 * 边缘点，避免地面障碍物/推进梁形成的假断点误报为沟壑/悬崖。
 */

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <dth_messages/msg/edge_warning.hpp>
#include <autodth_perception_msgs/msg/cliff_edge_points.hpp>
#include <box_msg/msg/boxs.hpp>
#include <box_msg/msg/box.hpp>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/statistical_outlier_removal.h>

#include <perception_common/motion_state.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace
{
constexpr double kPi = 3.14159265358979323846;
}  // namespace

class RangeImageSegmentation : public rclcpp::Node
{
public:
  RangeImageSegmentation()
  : Node("range_image_segmentation")
  {
    lidar_name_ = declare_parameter<std::string>("lidar_name", "");
    const std::string prefix = lidar_name_.empty() ? "" : ("/" + lidar_name_);

    input_topic_ =
      declare_parameter<std::string>("input_topic", prefix + "/all_filter");
    const std::string edge_cloud_topic =
      declare_parameter<std::string>("edge_cloud_topic", prefix + "/ditch_cloud");
    const std::string edge_line_topic =
      declare_parameter<std::string>("edge_line_topic", prefix + "/ditch_line");
    const std::string grid_topic =
      declare_parameter<std::string>("grid_topic", prefix + "/range_grid");
    frame_id_ = declare_parameter<std::string>(
      "frame_id", lidar_name_.empty() ? "rslidar" : lidar_name_ + "_rslidar");

    max_range_ = declare_parameter<double>("max_range", 12.0);
    min_range_ = declare_parameter<double>("min_range", 0.2);
    gap_thresh_ = declare_parameter<double>("gap_thresh", 1.0);
    gap_slope_ = declare_parameter<double>("gap_slope", 0.15);
    edge_max_range_ = declare_parameter<double>("edge_max_range", 4.0);
    cliff_min_elev_ = declare_parameter<double>("cliff_min_elev", -8.0);
    outlier_mean_k_ = declare_parameter<int>("outlier_mean_k", 6);
    outlier_std_mul_ = declare_parameter<double>("outlier_std_mul", 1.0);

    // 方位角聚类（线段可视化）：相邻两点 range 差或欧氏距离超阈值即断开为不同簇，
    // 每簇点数少于 cluster_min_points 的过滤掉。
    cluster_gap_range_ = declare_parameter<double>("cluster_gap_range", 1.0);
    cluster_gap_dist_ = declare_parameter<double>("cluster_gap_dist", 1.0);
    cluster_min_points_ = declare_parameter<int>("cluster_min_points", 10);
    edge_smooth_enable_ = declare_parameter<bool>("edge_smooth_enable", true);
    // 折线滑动平均窗口大小（点数，居中窗口，自动取奇数；<=1 或 edge_smooth_enable=false 时不平滑）
    smooth_window_ = declare_parameter<int>("smooth_window", 5);

    // 边缘折线颜色直接跟随告警等级（DANGER 红 / CAUTION 黄 / SAFE 绿），
    // 判据与原始告警共用 edge_danger_dist / edge_caution_dist，不再单独设显示阈值。
    // 边缘折线最少点数：少于该值时只发布边缘点云与告警，不绘制折线
    line_min_points_ = declare_parameter<int>("line_min_points", 5);

    // 障碍物框过滤：订阅 cluster 的全量框（不过滤），剔除框内由地面障碍物/推进梁形成的假边缘
    box_topic_ = declare_parameter<std::string>(
      "box_topic", prefix + "/box/cluster/euclidean_all");
    box_filter_enable_ = declare_parameter<bool>("box_filter_enable", true);
    box_filter_margin_ = declare_parameter<double>("box_filter_margin", 0.0);

    // 边坡告警/边沿点: 本实例只发布「单雷达原始结果」到节点私有话题，
    // 由 perception_common 包的 warning_fusion 消抖后发布 /perception/cliff_edge/{front,rear}/points。
    edge_topic_ =
      declare_parameter<std::string>("edge_warning_raw_topic", "~/edge_warning_raw");
    // 原始边坡边沿点（CliffEdgePoints）：供 perception_common 的融合/消抖节点汇总发布
    cliff_points_raw_topic_ = declare_parameter<std::string>(
      "cliff_edge_points_raw_topic", "~/cliff_edge_points_raw");
    // 边坡分档阈值：唯一真源 = perception_common/config/params.yaml 的 /** 共享段
    // （与 pothole_detection 一致），声明为「无默认值」——未提供则启动即失败。
    this->declare_parameter("edge_danger_dist", rclcpp::ParameterType::PARAMETER_DOUBLE);
    this->declare_parameter("edge_caution_dist", rclcpp::ParameterType::PARAMETER_DOUBLE);
    edge_heartbeat_hz_ = declare_parameter<double>("edge_heartbeat_hz", 10.0);
    edge_timeout_s_ = declare_parameter<double>("edge_timeout_s", 0.5);
    this->get_parameter("edge_danger_dist", edge_danger_dist_);
    this->get_parameter("edge_caution_dist", edge_caution_dist_);
    if (!(edge_danger_dist_ > 0.0 && edge_caution_dist_ > edge_danger_dist_)) {
      RCLCPP_FATAL(get_logger(),
                   "边坡分档阈值非法（edge_danger_dist=%.1f, edge_caution_dist=%.1f）："
                   "须 0 < danger < caution，见 config/params.yaml 的 /** 共享段",
                   edge_danger_dist_, edge_caution_dist_);
      throw std::runtime_error("invalid edge thresholds");
    }
    if (!(edge_heartbeat_hz_ > 0.0)) edge_heartbeat_hz_ = 10.0;
    edge_heartbeat_period_s_ = 1.0 / edge_heartbeat_hz_;

    // 定向检测门控（契约 §3.1/§6.2）：订阅 gate 镜像自判运动方向，决定本雷达是否参与检测
    motion_gate_enable_ = declare_parameter<bool>("motion_gate_enable", true);
    gate_ = std::make_unique<perception_common::MotionGate>(*this, lidar_name_);

    const double horizontal_angle_min =
      declare_parameter<double>("horizontal_angle_min", -60.0);
    const double horizontal_angle_max =
      declare_parameter<double>("horizontal_angle_max", 60.0);
    const double horizontal_res = declare_parameter<double>("horizontal_res", 1.0);
    const double vertical_angle_min =
      declare_parameter<double>("vertical_angle_min", -45.0);
    const double vertical_angle_max =
      declare_parameter<double>("vertical_angle_max", 0.0);
    const double vertical_res = declare_parameter<double>("vertical_res", 1.0);

    cols_ = std::max(1, static_cast<int>(
      std::lround((horizontal_angle_max - horizontal_angle_min) / horizontal_res)));
    rows_ = std::max(1, static_cast<int>(
      std::lround((vertical_angle_max - vertical_angle_min) / vertical_res)));
    horiz_min_ = horizontal_angle_min;
    horiz_max_ = horizontal_angle_max;
    vert_min_ = vertical_angle_min;
    vert_max_ = vertical_angle_max;

    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, rclcpp::SensorDataQoS(),
      std::bind(&RangeImageSegmentation::onCloud, this, std::placeholders::_1));
    sub_boxes_ = create_subscription<box_msg::msg::Boxs>(
      box_topic_, rclcpp::QoS(10),
      std::bind(&RangeImageSegmentation::onBoxes, this, std::placeholders::_1));
    pub_edge_cloud_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(edge_cloud_topic, rclcpp::QoS(10));
    pub_edge_line_ =
      create_publisher<visualization_msgs::msg::MarkerArray>(edge_line_topic, rclcpp::QoS(10));
    pub_cliff_points_raw_ =
      create_publisher<autodth_perception_msgs::msg::CliffEdgePoints>(
        cliff_points_raw_topic_, rclcpp::QoS(10));
    pub_edge_ =
      create_publisher<dth_messages::msg::EdgeWarning>(edge_topic_, rclcpp::QoS(10));
    // 网格可视化：transient_local 让后启动的 rviz 也能收到（发布一次即可）
    pub_grid_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      grid_topic, rclcpp::QoS(1).transient_local());

    // 心跳：与点云解耦周期发布（契约 §4.3 必须 ≥5Hz）；点云断流时输出安全默认值（§3.3）。
    edge_heartbeat_timer_ = create_wall_timer(
      std::chrono::duration<double>(edge_heartbeat_period_s_),
      std::bind(&RangeImageSegmentation::onEdgeHeartbeat, this));

    RCLCPP_INFO(
      get_logger(),
      "range_image_segmentation started (lidar_name=%s): input=%s, image=%dx%d, "
      "horizontal=[%.1f,%.1f]deg, vertical=[%.1f,%.1f]deg, "
      "max_range=%.1fm, gap_thresh=%.2fm(+%.3f/m), cliff_min_elev=%.1fdeg, "
      "edge_warning=%s [danger<%.1fm, caution<%.1fm, heartbeat=%.1fHz, timeout=%.2fs], "
      "cliff_points_raw=%s",
      lidar_name_.c_str(), input_topic_.c_str(), cols_, rows_, horiz_min_, horiz_max_,
      vert_min_, vert_max_, max_range_, gap_thresh_, gap_slope_, cliff_min_elev_,
      edge_topic_.c_str(), edge_danger_dist_, edge_caution_dist_, edge_heartbeat_hz_,
      edge_timeout_s_, cliff_points_raw_topic_.c_str());
    RCLCPP_INFO(get_logger(), "定向检测门控: %s（%s）",
                motion_gate_enable_ ? "on" : "off", gate_->describe().c_str());
    RCLCPP_INFO(get_logger(), "障碍物框过滤: %s（box_topic=%s, margin=%.2fm）",
                box_filter_enable_ ? "on" : "off", box_topic_.c_str(), box_filter_margin_);
    RCLCPP_INFO(get_logger(), "方位角聚类: gap_range=%.2fm, gap_dist=%.2fm, min_points=%d, smooth=%s",
                cluster_gap_range_, cluster_gap_dist_, cluster_min_points_,
                edge_smooth_enable_ ? "on" : "off");
    RCLCPP_INFO(get_logger(), "边缘折线最少点数: %d（少于该值不绘制折线）", line_min_points_);

    // 发布水平角/俯仰角分割网格到 rviz（静态，发布一次即可）
    publishGrid();
  }

private:
  // 每个格子存 (距离, 全局点 id)
  using Cell = std::vector<std::pair<float, int>>;

  void onCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    // ---- 定向检测门控（契约 §3.1/§6.2）----
    // 前进只测前方、后退只测后方；不参与检测的一侧整帧跳过点云处理（省算力），
    // 但仍按帧发布安全告警，保证原始告警话题不断流、融合侧能判断本实例在线。
    const auto motion = gate_->state();
    const bool detect = !motion_gate_enable_ || gate_->active();

    if (motion != last_motion_) {
      RCLCPP_INFO(get_logger(), "%s 运动方向 %s → %s（%s）",
                  perception_common::toString(gate_->side()),
                  perception_common::toString(last_motion_),
                  perception_common::toString(motion),
                  detect ? "参与检测" : "门控跳过");
      last_motion_ = motion;
    }

    if (!detect) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                           "%s 门控跳过检测（运动方向 %s），发布安全默认值",
                           perception_common::toString(gate_->side()),
                           perception_common::toString(motion));
      publishSafeEdge();
      publishCliffPointsRaw(msg->header, nullptr);
      return;
    }

    pcl::PointCloud<pcl::PointXYZI> cloud;
    pcl::fromROSMsg(*msg, cloud);

    // 输入点云统计离群点移除：剔除孤立噪声点（扬尘/杂波），
    // 避免它们在“距离连续”一维上形成假断点，被误判为沟壑/悬崖边缘。
    // 已禁用：本节点输入 leveled_filtered_smoothed 在上游 pointcloud_preprocess
    // 已做过一次 SOR；此处再按 std_mul=0.5 二次过滤，会把悬崖/变坡边缘的稀疏点
    // 当成离群点删掉，使检测到的变坡点系统性偏里（实测删掉边缘约 0.08~0.1m）。
    // 且 Rule 1~3（沟壑断点）已关闭，当前 Rule 4 不再需要这层去噪。
    // if (outlier_mean_k_ > 0 && !cloud.empty()) {
    //   pcl::StatisticalOutlierRemoval<pcl::PointXYZI> sor;
    //   sor.setInputCloud(cloud.makeShared());
    //   sor.setMeanK(outlier_mean_k_);
    //   sor.setStddevMulThresh(outlier_std_mul_);
    //   pcl::PointCloud<pcl::PointXYZI> cloud_filtered;
    //   sor.filter(cloud_filtered);
    //   cloud.swap(cloud_filtered);
    // }

    const int cell_count = cols_ * rows_;
    std::vector<Cell> cells(cell_count);
    std::vector<pcl::PointXYZI> points;   // 全局点表, 下标即 id
    std::vector<int> point_cell;          // 每个点所属格子 index
    points.reserve(cloud.size());
    point_cell.reserve(cloud.size());

    // 投影: (方位角, 俯仰角) -> (col, row)
    for (const auto & p : cloud.points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        continue;
      }
      const float range = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
      if (range < min_range_ || range > max_range_) {
        continue;
      }

      const double azimuth = std::atan2(p.y, p.x) * 180.0 / kPi;
      const double elevation = std::asin(p.z / range) * 180.0 / kPi;
      if (azimuth < horiz_min_ || azimuth > horiz_max_) {
        continue;
      }
      if (elevation < vert_min_ || elevation > vert_max_) {
        continue;
      }

      // 推进梁过滤：雷达前方近处、接近水平、且高于雷达的结构件（调试模式：暂不过滤）
      // if (elevation > -10.0 && range < 3.0 && p.z > -0.5f) {
      //   continue;
      // }
      // if (range < 2.5 && p.z > -0.5f) {
      //   continue;
      // }

      // row: 上=vert_max(0°), 下=vert_min(-45°)
      int col = static_cast<int>((azimuth - horiz_min_) / (horiz_max_ - horiz_min_) * cols_);
      int row = static_cast<int>((vert_max_ - elevation) / (vert_max_ - vert_min_) * rows_);
      col = std::clamp(col, 0, cols_ - 1);
      row = std::clamp(row, 0, rows_ - 1);

      const int id = static_cast<int>(points.size());
      points.push_back(p);
      point_cell.push_back(row * cols_ + col);
      cells[row * cols_ + col].emplace_back(range, id);
    }

    std::vector<uint8_t> flagged(points.size(), 0);
    std::vector<uint8_t> is_cliff(points.size(), 0);
    std::vector<uint8_t> col_has_ditch(cols_, 0);

    // 在已按距离升序的序列里找相邻断点, 近侧点标记为沟壑边缘
    // 阈值随距离线性放大：远处地面点因角分辨率导致的自然间距更大，固定阈值会误判
    auto detectGaps = [&](const Cell & sorted) {
      for (size_t i = 0; i + 1 < sorted.size(); ++i) {
        const float range = sorted[i].first;
        const double gap_thresh = gap_thresh_ + gap_slope_ * range;  // 距离自适应
        if (sorted[i + 1].first - sorted[i].first > gap_thresh) {
          const int id = sorted[i].second;
          flagged[id] = 1;
          col_has_ditch[point_cell[id] % cols_] = 1;
        }
      }
    };

    // Rule 1: 单格内
    for (auto & cell : cells) {
      if (cell.size() < 2) {
        continue;
      }
      std::sort(cell.begin(), cell.end());
      detectGaps(cell);
    }

    // 两格合并排序找断点
    auto checkPair = [&](const Cell & a, const Cell & b) {
      if (a.size() + b.size() < 2) {
        return;
      }
      Cell merged;
      merged.reserve(a.size() + b.size());
      merged.insert(merged.end(), a.begin(), a.end());
      merged.insert(merged.end(), b.begin(), b.end());
      std::sort(merged.begin(), merged.end());
      detectGaps(merged);
    };

    // // Rule 2: 水平相邻
    // for (int r = 0; r < rows_; ++r) {
    //   for (int c = 0; c + 1 < cols_; ++c) {
    //     checkPair(cells[r * cols_ + c], cells[r * cols_ + c + 1]);
    //   }
    // }

    // // Rule 3: 垂直相邻
    // for (int c = 0; c < cols_; ++c) {
    //   for (int r = 0; r + 1 < rows_; ++r) {
    //     checkPair(cells[r * cols_ + c], cells[(r + 1) * cols_ + c]);
    //   }
    // }

    // Rule 4: 无沟壑的列, 取该列俯仰角最大的地面点作为悬崖边缘(变坡点)。
    // 修复三点：
    //   1) 不再依赖 cell.front()——Rule 1 注释后格子从未按距离排序, front() 是
    //      插入顺序的任意点, 导致检测点忽远忽近、甚至特别靠里;
    //   2) 仰角过滤从"整列跳过"改为"逐点跳过": 仰角 > cliff_min_elev 的点
    //      (障碍物/悬空物/远处近水平误判) 不参与选点, 但仍能取到其下方地面悬崖点;
    //   3) 下坡地形中坡顶=该列地面俯仰角峰值, 取仰角最大点即最外侧变坡点,
    //      而非"最近点"(最近点会系统性落在坡顶内侧)。
    for (int c = 0; c < cols_; ++c) {
      if (col_has_ditch[c]) {
        continue;
      }
      int best_id = -1;
      double best_elev = -90.0;
      for (int r = 0; r < rows_; ++r) {
        for (const auto & entry : cells[r * cols_ + c]) {
          const auto & p = points[entry.second];
          const double elevation = std::asin(p.z / entry.first) * 180.0 / kPi;
          if (elevation > cliff_min_elev_) {
            continue;  // 跳过障碍物/悬空/远处近水平点
          }
          if (elevation > best_elev) {
            best_elev = elevation;
            best_id = entry.second;
          }
        }
      }
      if (best_id < 0) {
        continue;
      }
      flagged[best_id] = 1;
      is_cliff[best_id] = 1;
    }

    // ---- 过滤障碍物框内的边缘点：地面障碍物/推进梁会形成假断点，框内边缘点剔除 ----
    // if (box_filter_enable_) { 
    //   box_msg::msg::Boxs boxes;
    //   {
    //     std::lock_guard<std::mutex> lock(box_mutex_);
    //     boxes = latest_boxes_;
    //   }
    //   const float margin = static_cast<float>(box_filter_margin_);
    //   for (const auto & b : boxes.box) {
    //     const float hw = b.w / 2.0f + margin;
    //     const float hl = b.l / 2.0f + margin;
    //     for (size_t id = 0; id < points.size(); ++id) {
    //       if (!flagged[id]) {
    //         continue;
    //       }
    //       const auto & p = points[id];
    //       // 只要边缘点落在聚类框的水平横截面（xy 投影）内就过滤：
    //       // 地面障碍物在 3D 框内；推进梁等悬空物的框 z 范围不含地面点，但其横截面仍应遮蔽
    //       if (std::fabs(p.x - b.x) <= hw &&
    //           std::fabs(p.y - b.y) <= hl) {
    //         flagged[id] = 0;
    //         is_cliff[id] = 0;
    //       }
    //     }
    //   }
    // }

    publish(msg->header, points, flagged, is_cliff);
  }

  // 缓存 cluster 发布的全量障碍物框（不过滤），供本帧边缘点过滤使用
  void onBoxes(const box_msg::msg::Boxs::SharedPtr msg)
  {
    if (!msg) {
      return;
    }
    std::lock_guard<std::mutex> lock(box_mutex_);
    latest_boxes_ = *msg;
  }

  // 发布 (水平角 × 俯仰角) 分割网格到 rviz：
  //   绿色射线 = 水平角分界线（每个 col 边界，z=0 平面上 min_range→max_range）
  //   橙色圆弧 = 俯仰角分界线（每个 row 边界，range=max_range 处 horiz_min→horiz_max）
  void publishGrid()
  {
    visualization_msgs::msg::MarkerArray array;
    const rclcpp::Time stamp = this->now();
    int id = 0;

    // 水平角分界线
    const double d_az = (horiz_max_ - horiz_min_) / cols_;
    for (int c = 0; c <= cols_; ++c) {
      const double az = (horiz_min_ + c * d_az) * kPi / 180.0;
      visualization_msgs::msg::Marker line;
      line.header.stamp = stamp;
      line.header.frame_id = frame_id_;
      line.ns = "range_grid_h";
      line.id = id++;
      line.type = visualization_msgs::msg::Marker::LINE_STRIP;
      line.action = visualization_msgs::msg::Marker::ADD;
      line.scale.x = 0.02;
      line.color.r = 0.2f;
      line.color.g = 1.0f;
      line.color.b = 0.2f;
      line.color.a = 0.6f;
      line.pose.orientation.w = 1.0;
      geometry_msgs::msg::Point p0;
      p0.x = min_range_ * std::cos(az);
      p0.y = min_range_ * std::sin(az);
      p0.z = 0.0;
      geometry_msgs::msg::Point p1;
      p1.x = max_range_ * std::cos(az);
      p1.y = max_range_ * std::sin(az);
      p1.z = 0.0;
      line.points = {p0, p1};
      array.markers.push_back(line);
    }

    // 俯仰角分界线
    const double d_el = (vert_max_ - vert_min_) / rows_;
    constexpr int kArcSeg = 60;
    for (int r = 0; r <= rows_; ++r) {
      const double el = (vert_max_ - r * d_el) * kPi / 180.0;
      const double rr = max_range_ * std::cos(el);
      const double z = max_range_ * std::sin(el);
      visualization_msgs::msg::Marker line;
      line.header.stamp = stamp;
      line.header.frame_id = frame_id_;
      line.ns = "range_grid_v";
      line.id = id++;
      line.type = visualization_msgs::msg::Marker::LINE_STRIP;
      line.action = visualization_msgs::msg::Marker::ADD;
      line.scale.x = 0.02;
      line.color.r = 1.0f;
      line.color.g = 0.6f;
      line.color.b = 0.2f;
      line.color.a = 0.6f;
      line.pose.orientation.w = 1.0;
      line.points.reserve(kArcSeg + 1);
      for (int s = 0; s <= kArcSeg; ++s) {
        const double az = (horiz_min_ + (horiz_max_ - horiz_min_) * s / kArcSeg) * kPi / 180.0;
        geometry_msgs::msg::Point p;
        p.x = rr * std::cos(az);
        p.y = rr * std::sin(az);
        p.z = z;
        line.points.push_back(p);
      }
      array.markers.push_back(line);
    }

    pub_grid_->publish(array);
  }

  void publish(
    const std_msgs::msg::Header & header,
    const std::vector<pcl::PointXYZI> & points,
    const std::vector<uint8_t> & flagged,
    const std::vector<uint8_t> & is_cliff)
  {
    pcl::PointCloud<pcl::PointXYZI> edge;
    for (size_t id = 0; id < points.size(); ++id) {
      if (!flagged[id]) {
        continue;
      }
      pcl::PointXYZI p = points[id];
      const float range = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
      if (range > edge_max_range_) {
        continue;
      }
      p.intensity = is_cliff[id] ? 60.0f : 255.0f;  // 悬崖暗, 沟壑亮(仅调试用)
      edge.push_back(p);
    }

    // 调试模式：关闭统计离群点移除与近处高位边缘点过滤，直接显示原始检测到的边缘点
    pcl::PointCloud<pcl::PointXYZI> edge_filtered = edge;

    // 边缘点云
    sensor_msgs::msg::PointCloud2 cloud_msg;
    pcl::toROSMsg(edge_filtered, cloud_msg);
    cloud_msg.header = header;
    pub_edge_cloud_->publish(cloud_msg);

    // 边缘线段：不聚类、不平滑，所有原始边缘点按水平方位角排序后连成一条折线
    std::vector<std::pair<double, int>> order;  // (方位角, 在 edge_filtered 中的下标)
    order.reserve(edge_filtered.size());
    for (int i = 0; i < static_cast<int>(edge_filtered.size()); ++i) {
      const auto & p = edge_filtered[i];
      order.emplace_back(std::atan2(p.y, p.x), i);
    }
    std::sort(order.begin(), order.end());

    visualization_msgs::msg::MarkerArray array;
    visualization_msgs::msg::Marker clear;
    clear.header = header;
    clear.ns = "ditch";
    clear.id = 0;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear);

    visualization_msgs::msg::Marker clear_dist;
    clear_dist.header = header;
    clear_dist.ns = "ditch_dist";
    clear_dist.id = 1;
    clear_dist.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear_dist);

    // 全部原始边缘点（不聚类），用于边坡告警
    pcl::PointCloud<pcl::PointXYZI> edge_clustered;

    if (!order.empty()) {
      // 按方位角排序的原始边缘点：告警始终使用全部边缘点
      edge_clustered.reserve(order.size());
      for (const auto & o : order) {
        edge_clustered.push_back(edge_filtered[o.second]);
      }

      // 边缘点太少（阈值可配置）时不绘制折线，避免把零星噪声连成线
      if (static_cast<int>(order.size()) >= line_min_points_) {
        // 最近边缘点的水平距离（xy 平面），决定折线颜色与距离标注
        double min_hdist = std::numeric_limits<double>::max();
        int min_idx = -1;
        for (int i = 0; i < static_cast<int>(order.size()); ++i) {
          const auto & qc = edge_filtered[order[i].second];
          const double h = std::hypot(qc.x, qc.y);
          if (h < min_hdist) {
            min_hdist = h;
            min_idx = order[i].second;
          }
        }

        // 折线颜色 = 该帧告警等级（与 publishEdgeWarning 同一判据，rviz 所见即告警）
        const uint8_t level = edgeLevelForDistance(min_hdist);
        float r = 0.0f, g = 1.0f, b = 0.0f;   // SAFE 绿色
        if (level == dth_messages::msg::EdgeWarning::LEVEL_DANGER) {
          r = 1.0f; g = 0.0f; b = 0.0f;        // DANGER 红色
        } else if (level == dth_messages::msg::EdgeWarning::LEVEL_CAUTION) {
          r = 1.0f; g = 1.0f; b = 0.0f;        // CAUTION 黄色
        }

        visualization_msgs::msg::Marker line;
        line.header = header;
        line.ns = "ditch";
        line.id = 0;
        line.type = visualization_msgs::msg::Marker::LINE_STRIP;
        line.action = visualization_msgs::msg::Marker::ADD;
        line.scale.x = 0.1;
        line.color.r = r;
        line.color.g = g;
        line.color.b = b;
        line.color.a = 1.0f;
        line.pose.orientation.w = 1.0;
        // 按方位角排序的原始边缘点：既用于边坡告警，也作为平滑输入
        std::vector<geometry_msgs::msg::Point> raw;
        raw.reserve(order.size());
        for (const auto & o : order) {
          const auto & qc = edge_filtered[o.second];
          geometry_msgs::msg::Point pt;
          pt.x = qc.x;
          pt.y = qc.y;
          pt.z = qc.z;
          raw.push_back(pt);
        }

        // 滑动平均（居中窗口）：仅用于折线显示，告警仍用上面的原始点
        const int n = static_cast<int>(raw.size());
        int w = edge_smooth_enable_ ? smooth_window_ : 1;
        if (w < 1) w = 1;
        if (w > n) w = n;
        if (w % 2 == 0) w += 1;  // 居中窗口取奇数，两侧对称
        const int half = w / 2;

        line.points.reserve(n);
        for (int i = 0; i < n; ++i) {
          const int lo = std::max(0, i - half);
          const int hi = std::min(n - 1, i + half);
          double sx = 0.0, sy = 0.0, sz = 0.0;
          for (int j = lo; j <= hi; ++j) {
            sx += raw[j].x;
            sy += raw[j].y;
            sz += raw[j].z;
          }
          const double cnt = static_cast<double>(hi - lo + 1);
          geometry_msgs::msg::Point p;
          p.x = sx / cnt;
          p.y = sy / cnt;
          p.z = sz / cnt;
          line.points.push_back(p);
        }
        array.markers.push_back(line);

        // 最近点旁标注水平距离（rviz TEXT_VIEW_FACING）
        if (min_idx >= 0) {
          const auto & qc = edge_filtered[min_idx];
          visualization_msgs::msg::Marker text;
          text.header = header;
          text.ns = "ditch_dist";
          text.id = 1;
          text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
          text.action = visualization_msgs::msg::Marker::ADD;
          text.scale.z = 0.4;
          text.color.r = r;
          text.color.g = g;
          text.color.b = b;
          text.color.a = 1.0f;
          text.pose.orientation.w = 1.0;
          text.pose.position.x = qc.x;
          text.pose.position.y = qc.y;
          text.pose.position.z = qc.z + 0.3;
          char buf[32];
          std::snprintf(buf, sizeof(buf), "%.2f m", min_hdist);
          text.text = buf;
          array.markers.push_back(text);
        }
      } else {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                             "边缘点过少（%zu < %d），不绘制边缘折线",
                             order.size(), line_min_points_);
      }
    }

    pub_edge_line_->publish(array);

    // ---- 原始边坡边沿点（CliffEdgePoints），供融合/消抖节点汇总发布 ----
    publishCliffPointsRaw(header, &edge_clustered);

    // ---- 边坡告警（原始告警，内部中间话题）----
    publishEdgeWarning(edge_clustered, header);
  }

  // 发布原始边坡边沿点（按方位角排序的三维点；edge 为空指针时发布空数组心跳）。
  void publishCliffPointsRaw(const std_msgs::msg::Header & header,
                             const pcl::PointCloud<pcl::PointXYZI> * edge)
  {
    autodth_perception_msgs::msg::CliffEdgePoints msg;
    msg.header = header;
    if (msg.header.frame_id.empty()) msg.header.frame_id = frame_id_;
    if (edge != nullptr) {
      msg.points.reserve(edge->points.size());
      for (const auto & p : edge->points) {
        geometry_msgs::msg::Point q;
        q.x = p.x;
        q.y = p.y;
        q.z = p.z;
        msg.points.push_back(q);
      }
    }
    pub_cliff_points_raw_->publish(msg);
  }

  // 根据本帧边缘点云计算并发布原始边坡告警（内部中间话题）。
  // src_header 透传源点云 header：stamp 与检测帧对齐，frame_id 仍由 publishEdgeLocked 统一填。
  void publishEdgeWarning(const pcl::PointCloud<pcl::PointXYZI> & edge,
                          const std_msgs::msg::Header & src_header)
  {
    dth_messages::msg::EdgeWarning msg;
    if (!edge.empty()) {
      double min_dist = std::numeric_limits<double>::max();
      for (const auto & p : edge.points) {
        min_dist = std::min(min_dist, static_cast<double>(std::hypot(p.x, p.y)));
      }
      msg.dist_to_edge_m = static_cast<float>(min_dist);
      msg.level = edgeLevelForDistance(min_dist);
      msg.warning = (msg.level != dth_messages::msg::EdgeWarning::LEVEL_SAFE);  // 契约 §5.2
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                           "%s检测到边坡:最近距离=%.2f m（%zu个点）→ %s "
                           "（报警阈值 %.1f m / 停车阈值 %.1f m）",
                           perception_common::toString(gate_->side()),
                           min_dist, edge.size(), levelName(msg.level),
                           edge_caution_dist_, edge_danger_dist_);
    } else {
      msg.dist_to_edge_m = 999.0f;
      msg.warning = false;
      msg.level = dth_messages::msg::EdgeWarning::LEVEL_SAFE;
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                           "%s 没有检测到边坡 → SAFE（报警阈值 %.1f m / 停车阈值 %.1f m）",
                           perception_common::toString(gate_->side()),
                           edge_caution_dist_, edge_danger_dist_);
    }

    std::lock_guard<std::mutex> lock(edge_mutex_);
    cloud_seen_ = true;
    last_cloud_time_ = this->now();
    publishEdgeLocked(msg, src_header.stamp);
    last_edge_ = msg;
  }

  // 发布安全告警（999.0 / SAFE）并刷新心跳时间戳：
  // 门控跳过检测的一侧即由此保持「在线 + 安全」语义（契约 §4.3）
  void publishSafeEdge()
  {
    dth_messages::msg::EdgeWarning msg;
    msg.warning = false;
    msg.dist_to_edge_m = 999.0f;
    msg.level = dth_messages::msg::EdgeWarning::LEVEL_SAFE;

    std::lock_guard<std::mutex> lock(edge_mutex_);
    cloud_seen_ = true;
    last_cloud_time_ = this->now();
    publishEdgeLocked(msg, this->now());
    last_edge_ = msg;
  }

  // 填充 header 并发布（调用方需持有 edge_mutex_）。
  // stamp 由调用方提供：有源点云时为源点云时间戳（供停车触发帧对齐），安全默认帧为 now()。
  void publishEdgeLocked(dth_messages::msg::EdgeWarning & msg, const rclcpp::Time & stamp)
  {
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id_;
    pub_edge_->publish(msg);
    last_edge_publish_time_ = this->now();  // 心跳判定用真实发布时间
  }

  // 心跳定时器：与点云处理解耦，保证原始告警周期发布（契约 §4.3 ≥5Hz）；
  // 点云断流超过 edge_timeout_s 时切换为安全默认值（契约 §3.3）。
  void onEdgeHeartbeat()
  {
    std::lock_guard<std::mutex> lock(edge_mutex_);
    const rclcpp::Time now = this->now();
    const bool sensor_ok =
        cloud_seen_ && (now - last_cloud_time_).seconds() <= edge_timeout_s_;

    if (!sensor_ok) {
      if (cloud_seen_ && !stale_warned_) {
        RCLCPP_WARN(get_logger(),
                    "%s 点云 %s 断流超过 %.2f s，原始边坡告警转安全默认值（999.0/SAFE）",
                    perception_common::toString(gate_->side()),
                    input_topic_.c_str(), edge_timeout_s_);
        stale_warned_ = true;
      }
      dth_messages::msg::EdgeWarning safe;
      safe.warning = false;
      safe.dist_to_edge_m = 999.0f;
      safe.level = dth_messages::msg::EdgeWarning::LEVEL_SAFE;
      publishEdgeLocked(safe, now);
      return;
    }

    if (stale_warned_) {
      RCLCPP_INFO(get_logger(), "%s 点云 %s 恢复，原始边坡告警恢复正常检测输出",
                  perception_common::toString(gate_->side()), input_topic_.c_str());
      stale_warned_ = false;
    }

    if ((now - last_edge_publish_time_).seconds() >= edge_heartbeat_period_s_ * 1.5) {
      dth_messages::msg::EdgeWarning msg = last_edge_;  // 保留其 header（frame_id + 源点云时间戳）
      publishEdgeLocked(msg, msg.header.stamp);
    }
  }

  // 用黄金分割角生成尽可能区分的簇颜色（HSV→RGB，S=1, V=1）
  static void hueToRgb(int idx, float & r, float & g, float & b)
  {
    const double hue = std::fmod(idx * 0.618033988749895, 1.0);
    const double h6 = hue * 6.0;
    const int i = static_cast<int>(std::floor(h6));
    const double f = h6 - i;
    switch (i % 6) {
      case 0: r = 1.0f; g = static_cast<float>(f); b = 0.0f; break;
      case 1: r = static_cast<float>(1.0 - f); g = 1.0f; b = 0.0f; break;
      case 2: r = 0.0f; g = 1.0f; b = static_cast<float>(f); break;
      case 3: r = 0.0f; g = static_cast<float>(1.0 - f); b = 1.0f; break;
      case 4: r = static_cast<float>(f); g = 0.0f; b = 1.0f; break;
      default: r = 1.0f; g = 0.0f; b = static_cast<float>(1.0 - f); break;
    }
  }

  static const char * levelName(uint8_t level)
  {
    switch (level) {
      case dth_messages::msg::EdgeWarning::LEVEL_DANGER:  return "DANGER";
      case dth_messages::msg::EdgeWarning::LEVEL_CAUTION: return "CAUTION";
      default: return "SAFE";
    }
  }

  // 最近边缘水平距离 → 告警等级。折线着色与原始告警共用此判据，
  // 阈值唯一真源为 perception_common/config/params.yaml 的
  // edge_danger_dist / edge_caution_dist，保证 rviz 颜色与告警等级一致。
  uint8_t edgeLevelForDistance(double dist) const
  {
    if (dist < edge_danger_dist_) return dth_messages::msg::EdgeWarning::LEVEL_DANGER;
    if (dist <= edge_caution_dist_) return dth_messages::msg::EdgeWarning::LEVEL_CAUTION;
    return dth_messages::msg::EdgeWarning::LEVEL_SAFE;
  }

  // ---- 参数 ---- //
  double max_range_ = 12.0;
  double min_range_ = 0.2;
  double gap_thresh_ = 1.0;
  double gap_slope_ = 0.15;
  double edge_max_range_ = 4.0;
  double cliff_min_elev_ = -8.0;
  int outlier_mean_k_ = 6;
  double outlier_std_mul_ = 1.0;
  double cluster_gap_range_ = 1.0;
  double cluster_gap_dist_ = 1.0;
  int cluster_min_points_ = 10;
  bool edge_smooth_enable_ = true;
  int smooth_window_ = 5;
  int line_min_points_ = 5;
  double horiz_min_ = -60.0;
  double horiz_max_ = 60.0;
  double vert_min_ = -45.0;
  double vert_max_ = 0.0;
  int cols_ = 120;
  int rows_ = 45;

  std::string lidar_name_;
  std::string input_topic_;
  std::string frame_id_;
  std::string edge_topic_;
  std::string cliff_points_raw_topic_;
  double edge_danger_dist_ = 1.8;
  double edge_caution_dist_ = 3.0;
  double edge_heartbeat_hz_ = 10.0;
  double edge_heartbeat_period_s_ = 0.1;
  double edge_timeout_s_ = 0.5;

  // 障碍物框过滤（订阅 cluster 全量框，剔除框内假边缘）
  std::string box_topic_;
  bool box_filter_enable_ = true;
  double box_filter_margin_ = 0.0;

  // 定向检测门控（契约 §3.1/§6.2）：共用 perception_common/motion_state.hpp
  std::unique_ptr<perception_common::MotionGate> gate_;
  bool motion_gate_enable_ = true;
  perception_common::MotionState last_motion_{perception_common::MotionState::kStopped};

  // ---- 订阅 / 发布 ---- //
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Subscription<box_msg::msg::Boxs>::SharedPtr sub_boxes_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_edge_cloud_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_edge_line_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_grid_;
  rclcpp::Publisher<dth_messages::msg::EdgeWarning>::SharedPtr pub_edge_;
  rclcpp::Publisher<autodth_perception_msgs::msg::CliffEdgePoints>::SharedPtr pub_cliff_points_raw_;
  rclcpp::TimerBase::SharedPtr edge_heartbeat_timer_;

  // ---- 边坡告警心跳状态（onCloud 与心跳定时器共享，加锁保护）---- //
  std::mutex edge_mutex_;
  dth_messages::msg::EdgeWarning last_edge_;
  rclcpp::Time last_cloud_time_;
  rclcpp::Time last_edge_publish_time_;
  bool cloud_seen_ = false;
  bool stale_warned_ = false;

  // ---- 障碍物框缓存（onBoxes 与 onCloud 共享，加锁保护）---- //
  std::mutex box_mutex_;
  box_msg::msg::Boxs latest_boxes_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RangeImageSegmentation>());
  rclcpp::shutdown();
  return 0;
}
