/**
 * @file warning_fusion_node.cpp
 * @brief 感知侧检测信息发布节点（/perception/* 新契约话题的唯一发布者）
 *
 * 发布（每路按 heartbeat_hz 周期发布，无目标时发空消息作为心跳）:
 *   /perception/object_recognition/detection/front/objects  autoware_perception_msgs/DetectedObjects
 *   /perception/object_recognition/detection/rear/objects   autoware_perception_msgs/DetectedObjects
 *   /perception/cliff_edge/front/points                    autodth_perception_msgs/CliffEdgePoints
 *   /perception/cliff_edge/rear/points                     autodth_perception_msgs/CliffEdgePoints
 *   /perception/stop_command                                dth_messages/StopCommand
 *     消抖后的障碍物中任一目标最近距离 ≤ obstacle_danger_dist 时 stop=true
 *
 * 不再发布旧的 /perception/edge_warning、/perception/obstacle_warning。
 *
 * 订阅（检测节点私有原始输出）:
 *   障碍物: /<side>/elevation_obstacle/boxs                            box_msg/Boxs
 *           /elevation_obstacle_detection_<side>/obstacle_warning_raw  dth_messages/ObstacleWarning
 *           （只用于把 obstacle_type 映射到 ObjectClassification.label）
 *   边坡:   /range_image_segmentation_<side>/cliff_edge_points_raw     autodth_perception_msgs/CliffEdgePoints
 *
 * 消抖（前/后各自独立）:
 *   障碍物（目标级 IoU 匹配）:
 *     连续两帧的所有包围盒做 BEV IoU 匹配（贪心一对一，IoU ≥ iou_match_threshold 且
 *     中心点三维距离 ≤ center_match_max_dist 才视为同一目标）；
 *     新目标需连续匹配 debounce_frames 帧才输出，连续 miss release_debounce_frames 帧才删除；
 *     断流超时按无目标处理。
 *   边坡（帧级存在性）:
 *     连续 debounce_frames 个「新的非空检测帧」才置为有效，连续 release_debounce_frames 个
 *     无有效检测周期才清空；解除窗口内保持上一帧非空检测内容。
 */

#include <rclcpp/rclcpp.hpp>
#include <autoware_perception_msgs/msg/detected_objects.hpp>
#include <autoware_perception_msgs/msg/detected_object.hpp>
#include <autoware_perception_msgs/msg/detected_object_kinematics.hpp>
#include <autoware_perception_msgs/msg/object_classification.hpp>
#include <autoware_perception_msgs/msg/shape.hpp>
#include <autodth_perception_msgs/msg/cliff_edge_points.hpp>
#include <box_msg/msg/boxs.hpp>
#include <box_msg/msg/box.hpp>
#include <dth_messages/msg/obstacle_warning.hpp>
#include <dth_messages/msg/stop_command.hpp>
#include <std_msgs/msg/header.hpp>
#include <perception_common/box_iou.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <string>
#include <vector>

class DetectionFusion : public rclcpp::Node
{
public:
  using DetectedObjects = autoware_perception_msgs::msg::DetectedObjects;
  using DetectedObject = autoware_perception_msgs::msg::DetectedObject;
  using DetectedObjectKinematics = autoware_perception_msgs::msg::DetectedObjectKinematics;
  using ObjectClassification = autoware_perception_msgs::msg::ObjectClassification;
  using Shape = autoware_perception_msgs::msg::Shape;
  using CliffEdgePoints = autodth_perception_msgs::msg::CliffEdgePoints;
  using Box = box_msg::msg::Box;
  using Boxs = box_msg::msg::Boxs;
  using ObstacleWarning = dth_messages::msg::ObstacleWarning;
  using StopCommand = dth_messages::msg::StopCommand;

  DetectionFusion() : Node("warning_fusion")
  {
    // ---- 输出话题 ----
    front_objects_topic_ = declare_parameter<std::string>(
      "front_objects_topic", "/perception/object_recognition/detection/front/objects");
    rear_objects_topic_ = declare_parameter<std::string>(
      "rear_objects_topic", "/perception/object_recognition/detection/rear/objects");
    front_cliff_topic_ = declare_parameter<std::string>(
      "front_cliff_topic", "/perception/cliff_edge/front/points");
    rear_cliff_topic_ = declare_parameter<std::string>(
      "rear_cliff_topic", "/perception/cliff_edge/rear/points");
    stop_command_topic_ = declare_parameter<std::string>(
      "stop_command_topic", "/perception/stop_command");

    // ---- 输入话题（检测节点私有输出）----
    front_boxs_topic_ = declare_parameter<std::string>(
      "front_boxs_topic", "/front/elevation_obstacle/boxs");
    rear_boxs_topic_ = declare_parameter<std::string>(
      "rear_boxs_topic", "/rear/elevation_obstacle/boxs");
    front_obstacle_topic_ = declare_parameter<std::string>(
      "front_obstacle_topic",
      "/elevation_obstacle_detection_front/obstacle_warning_raw");
    rear_obstacle_topic_ = declare_parameter<std::string>(
      "rear_obstacle_topic",
      "/elevation_obstacle_detection_rear/obstacle_warning_raw");
    front_cliff_raw_topic_ = declare_parameter<std::string>(
      "front_cliff_raw_topic",
      "/range_image_segmentation_front/cliff_edge_points_raw");
    rear_cliff_raw_topic_ = declare_parameter<std::string>(
      "rear_cliff_raw_topic",
      "/range_image_segmentation_rear/cliff_edge_points_raw");

    frame_id_ = declare_parameter<std::string>("frame_id", "base_link");
    // 输出话题的坐标帧：源检测（range_image_segmentation / elevation_obstacle_detection）用
    // front_rslidar / rear_rslidar，与 front_lidar_link / rear_lidar_link 是同一物理坐标系，
    // 契约对外统一用后者。
    front_objects_frame_id_ = declare_parameter<std::string>(
      "front_objects_frame_id", "front_lidar_link");
    rear_objects_frame_id_ = declare_parameter<std::string>(
      "rear_objects_frame_id", "rear_lidar_link");
    front_cliff_frame_id_ = declare_parameter<std::string>(
      "front_cliff_frame_id", "front_lidar_link");
    rear_cliff_frame_id_ = declare_parameter<std::string>(
      "rear_cliff_frame_id", "rear_lidar_link");
    heartbeat_hz_ = declare_parameter<double>("heartbeat_hz", 10.0);
    source_timeout_s_ = declare_parameter<double>("source_timeout_s", 0.5);
    debounce_frames_ = declare_parameter<int>("debounce_frames", 2);
    release_debounce_frames_ = declare_parameter<int>("release_debounce_frames", 2);
    iou_match_threshold_ = declare_parameter<double>("iou_match_threshold", 0.3);
    center_match_max_dist_ = declare_parameter<double>("center_match_max_dist", 0.5);
    stop_on_danger_ = declare_parameter<bool>("stop_on_danger", true);
    obstacle_warn_dist_ = declare_parameter<double>("obstacle_warn_dist", 3.0);
    obstacle_danger_dist_ = declare_parameter<double>("obstacle_danger_dist", 2.6);
    edge_caution_dist_ = declare_parameter<double>("edge_caution_dist", 3.0);
    edge_danger_dist_ = declare_parameter<double>("edge_danger_dist", 2.8);
    stop_description_max_obstacles_ = declare_parameter<int>("stop_description_max_obstacles", 3);
    if (!(obstacle_warn_dist_ > 0.0)) obstacle_warn_dist_ = 3.0;
    if (!(obstacle_danger_dist_ > 0.0)) obstacle_danger_dist_ = 2.6;
    if (!(edge_caution_dist_ > 0.0)) edge_caution_dist_ = 3.0;
    if (!(edge_danger_dist_ > 0.0)) edge_danger_dist_ = 2.8;
    if (stop_description_max_obstacles_ < 0) stop_description_max_obstacles_ = 0;

    if (!(heartbeat_hz_ > 0.0)) heartbeat_hz_ = 10.0;
    if (debounce_frames_ < 1) debounce_frames_ = 1;
    if (release_debounce_frames_ < 1) release_debounce_frames_ = 1;
    iou_match_threshold_ = std::clamp(iou_match_threshold_, 0.0, 1.0);
    if (center_match_max_dist_ < 0.0) center_match_max_dist_ = 0.0;

    pub_front_objects_ = create_publisher<DetectedObjects>(front_objects_topic_, 10);
    pub_rear_objects_ = create_publisher<DetectedObjects>(rear_objects_topic_, 10);
    pub_front_cliff_ = create_publisher<CliffEdgePoints>(front_cliff_topic_, 10);
    pub_rear_cliff_ = create_publisher<CliffEdgePoints>(rear_cliff_topic_, 10);
    pub_stop_ = create_publisher<StopCommand>(stop_command_topic_, 10);

    sub_front_boxs_ = create_subscription<Boxs>(
      front_boxs_topic_, rclcpp::QoS(10),
      [this](Boxs::SharedPtr msg) { onSource(msg, front_boxs_.src); });
    sub_rear_boxs_ = create_subscription<Boxs>(
      rear_boxs_topic_, rclcpp::QoS(10),
      [this](Boxs::SharedPtr msg) { onSource(msg, rear_boxs_.src); });

    sub_front_obstacle_ = create_subscription<ObstacleWarning>(
      front_obstacle_topic_, rclcpp::QoS(10),
      [this](ObstacleWarning::SharedPtr msg) { onSource(msg, front_obstacle_); });
    sub_rear_obstacle_ = create_subscription<ObstacleWarning>(
      rear_obstacle_topic_, rclcpp::QoS(10),
      [this](ObstacleWarning::SharedPtr msg) { onSource(msg, rear_obstacle_); });

    sub_front_cliff_raw_ = create_subscription<CliffEdgePoints>(
      front_cliff_raw_topic_, rclcpp::QoS(10),
      [this](CliffEdgePoints::SharedPtr msg) { onSource(msg, front_cliff_.src); });
    sub_rear_cliff_raw_ = create_subscription<CliffEdgePoints>(
      rear_cliff_raw_topic_, rclcpp::QoS(10),
      [this](CliffEdgePoints::SharedPtr msg) { onSource(msg, rear_cliff_.src); });

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / heartbeat_hz_),
      std::bind(&DetectionFusion::publishCycle, this));

    RCLCPP_INFO(get_logger(),
                "检测信息发布启动: 障碍[前 %s ← %s, 后 %s ← %s] "
                "边坡[前 %s ← %s, 后 %s ← %s]，%.1fHz，source_timeout=%.2fs，"
                "障碍消抖[IoU≥%.2f, 中心位移≤%.2fm, 连续匹配 %d 帧确认, 连续 miss %d 帧删除] "
                "边坡消抖[触发 %d 帧/解除 %d 周期]，停车输出 %s(阈值 %.2fm, stop_on_danger=%s)",
                front_objects_topic_.c_str(), front_boxs_topic_.c_str(),
                rear_objects_topic_.c_str(), rear_boxs_topic_.c_str(),
                front_cliff_topic_.c_str(), front_cliff_raw_topic_.c_str(),
                rear_cliff_topic_.c_str(), rear_cliff_raw_topic_.c_str(),
                heartbeat_hz_, source_timeout_s_, iou_match_threshold_,
                center_match_max_dist_, debounce_frames_, release_debounce_frames_,
                debounce_frames_, release_debounce_frames_, stop_command_topic_.c_str(),
                obstacle_danger_dist_, stop_on_danger_ ? "true" : "false");
  }

private:
  /// 一路原始检测来源的最新消息
  template <typename T>
  struct Source
  {
    T msg;
    rclcpp::Time stamp;
    uint64_t seq{0};       // 收到的新帧序号（消抖触发按新帧计数）
    bool seen{false};
    bool stale_warned{false};
  };

  /// 双向消抖计数器：
  ///   触发方向按「新帧」计数（同一帧被复用进多个发布周期时不重复计数），
  ///   解除方向按「连续无有效检测周期」计数。
  struct Debounce
  {
    int hit_frames{0};
    uint64_t last_seq{0};
    int miss_cycles{0};
    bool active{false};
  };

  /// 单侧单类检测通道（边坡）：原始来源 + 消抖器 + 最近一帧非空检测内容
  template <typename T>
  struct Channel
  {
    Source<T> src;
    Debounce db;
    T last_nonempty;
    bool has_last_nonempty{false};
  };

  /// 单个障碍物轨迹（目标级 IoU 消抖）
  struct ObstacleTrack
  {
    Box box;
    std_msgs::msg::Header header;
    int hit_frames{0};    // 连续匹配到当前帧的次数
    int miss_frames{0};   // 连续未匹配到的帧数
    uint64_t id{0};
    bool confirmed{false};
  };

  /// 障碍物通道：原始 Boxs + 轨迹列表
  struct ObstacleChannel
  {
    Source<Boxs> src;
    std::vector<ObstacleTrack> tracks;
    uint64_t last_processed_seq{0};
    uint64_t next_id{1};
    std_msgs::msg::Header last_header;
    bool has_last_header{false};
  };

  /// 单侧消抖后（已确认）障碍物的最近距离信息，用于停车指令判断
  struct SideDanger
  {
    bool has{false};
    float dist{std::numeric_limits<float>::max()};
    float near_x{0.0f};
    float near_y{0.0f};
    uint8_t reason{StopCommand::REASON_NONE};
  };

  /// 单侧消抖后边坡的最近距离与危险状态
  struct SideEdgeInfo
  {
    bool has{false};
    float min_dist{std::numeric_limits<float>::max()};
    bool danger{false};
  };

  template <typename T>
  void onSource(const std::shared_ptr<T> &msg, Source<T> &src)
  {
    src.msg = *msg;
    src.stamp = this->now();
    src.seen = true;
    ++src.seq;
  }

  /// 原始来源是否新鲜（超时各只提示一次）
  template <typename T>
  bool isFresh(Source<T> &src, const char *name)
  {
    const bool stale = !src.seen || (this->now() - src.stamp).seconds() > source_timeout_s_;
    if (stale && !src.stale_warned)
    {
      RCLCPP_WARN(get_logger(), "原始检测 %s 断流超时(>%.2fs)，按无检测处理",
                  name, source_timeout_s_);
      src.stale_warned = true;
    }
    else if (!stale && src.stale_warned)
    {
      RCLCPP_INFO(get_logger(), "原始检测 %s 恢复", name);
      src.stale_warned = false;
    }
    return !stale;
  }

  /// 双向消抖：present=true 时按新帧累计触发计数，false 时按周期累计解除计数
  bool tick(Debounce &db, bool present, uint64_t seq)
  {
    if (present)
    {
      db.miss_cycles = 0;
      if (seq != db.last_seq)
      {
        db.last_seq = seq;
        db.hit_frames = std::min(db.hit_frames + 1, debounce_frames_);
      }
      if (db.hit_frames >= debounce_frames_) db.active = true;
    }
    else
    {
      db.hit_frames = 0;
      db.last_seq = 0;
      db.miss_cycles = std::min(db.miss_cycles + 1, release_debounce_frames_);
      if (db.miss_cycles >= release_debounce_frames_) db.active = false;
    }
    return db.active;
  }

  /// 用当前帧所有包围盒更新障碍物轨迹：
  ///   1) 轨迹与当前帧包围盒两两算 BEV IoU，按 IoU 降序贪心一对一匹配；
  ///   2) IoU ≥ iou_match_threshold_ 视为同一个障碍物，hit_frames+1，否则 miss_frames+1；
  ///   3) 未匹配的当前框新建轨迹（hit_frames=1）；
  ///   4) 连续 miss ≥ release_debounce_frames_ 的轨迹删除。
  void updateObstacleTracks(ObstacleChannel &ch, const Boxs &msg)
  {
    const auto &cur = msg.box;

    struct Pair
    {
      double iou;
      size_t track_idx;
      size_t box_idx;
    };
    std::vector<Pair> pairs;
    for (size_t ti = 0; ti < ch.tracks.size(); ++ti)
    {
      const auto &tb = ch.tracks[ti].box;
      for (size_t bi = 0; bi < cur.size(); ++bi)
      {
        const auto &cb = cur[bi];
        const double iou = perception_common::orientedBoxIoU(
          tb.x, tb.y, tb.w, tb.l, tb.rt,
          cb.x, cb.y, cb.w, cb.l, cb.rt);
        if (iou < iou_match_threshold_) continue;
        // 中心点位移过滤：即使 IoU 达标，中心变化太大也不认为是同一目标
        const double dx = cb.x - tb.x;
        const double dy = cb.y - tb.y;
        const double dz = cb.z - tb.z;
        const double center_dist = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (center_match_max_dist_ > 0.0 && center_dist > center_match_max_dist_) continue;
        pairs.push_back(Pair{iou, ti, bi});
      }
    }
    std::sort(pairs.begin(), pairs.end(), [](const Pair &a, const Pair &b) {
      if (a.iou != b.iou) return a.iou > b.iou;
      if (a.track_idx != b.track_idx) return a.track_idx < b.track_idx;
      return a.box_idx < b.box_idx;
    });

    std::vector<int> track_match(ch.tracks.size(), -1);
    std::vector<bool> box_used(cur.size(), false);
    for (const auto &p : pairs)
    {
      if (track_match[p.track_idx] >= 0 || box_used[p.box_idx]) continue;
      track_match[p.track_idx] = static_cast<int>(p.box_idx);
      box_used[p.box_idx] = true;
    }

    for (size_t ti = 0; ti < ch.tracks.size(); ++ti)
    {
      auto &tr = ch.tracks[ti];
      if (track_match[ti] >= 0)
      {
        tr.box = cur[track_match[ti]];
        tr.header = msg.header;
        tr.hit_frames = std::min(tr.hit_frames + 1, debounce_frames_);
        tr.miss_frames = 0;
        tr.confirmed = (tr.hit_frames >= debounce_frames_);
      }
      else
      {
        tr.miss_frames = std::min(tr.miss_frames + 1, release_debounce_frames_);
      }
    }

    // 当前帧未匹配的框：新建轨迹（需要后续连续匹配才确认）
    for (size_t bi = 0; bi < cur.size(); ++bi)
    {
      if (box_used[bi]) continue;
      ObstacleTrack tr;
      tr.box = cur[bi];
      tr.header = msg.header;
      tr.hit_frames = 1;
      tr.miss_frames = 0;
      tr.id = ch.next_id++;
      tr.confirmed = (debounce_frames_ <= 1);
      ch.tracks.push_back(tr);
    }

    ch.tracks.erase(
      std::remove_if(ch.tracks.begin(), ch.tracks.end(),
                     [this](const ObstacleTrack &t) {
                       return t.miss_frames >= release_debounce_frames_;
                     }),
      ch.tracks.end());
  }

  /// DTH obstacle_type → Autoware ObjectClassification.label
  static uint8_t mapLabel(uint8_t dth_type)
  {
    switch (dth_type)
    {
      case ObstacleWarning::TYPE_PERSON:  return ObjectClassification::PEDESTRIAN;
      case ObstacleWarning::TYPE_VEHICLE: return ObjectClassification::CAR;
      default:                            return ObjectClassification::UNKNOWN;
    }
  }

  uint8_t currentObstacleLabel(const Source<ObstacleWarning> &src, const rclcpp::Time &now) const
  {
    if (!src.seen || (now - src.stamp).seconds() > source_timeout_s_)
      return ObjectClassification::UNKNOWN;
    return mapLabel(src.msg.obstacle_type);
  }

  /// 当前侧障碍物类别（DTH obstacle_type，1=人员/2=车辆/3=其他）
  uint8_t currentObstacleType(const Source<ObstacleWarning> &src, const rclcpp::Time &now) const
  {
    if (src.seen && (now - src.stamp).seconds() <= source_timeout_s_ &&
        src.msg.obstacle_type >= ObstacleWarning::TYPE_PERSON &&
        src.msg.obstacle_type <= ObstacleWarning::TYPE_OTHER)
      return src.msg.obstacle_type;
    return ObstacleWarning::TYPE_OTHER;
  }

  static uint8_t reasonFromObstacleType(uint8_t type)
  {
    switch (type)
    {
      case ObstacleWarning::TYPE_PERSON:  return StopCommand::REASON_OBSTACLE_PERSON;
      case ObstacleWarning::TYPE_VEHICLE: return StopCommand::REASON_OBSTACLE_VEHICLE;
      default:                            return StopCommand::REASON_OBSTACLE_OTHER;
    }
  }

  /// 旋转矩形包围盒到雷达原点的最近水平距离（雷达在框内时为 0）
  static float boxNearestDistance(const Box &b, float &nx, float &ny)
  {
    const float hx = b.w * 0.5f;
    const float hy = b.l * 0.5f;
    const float cosr = std::cos(b.rt);
    const float sinr = std::sin(b.rt);
    const float cu = std::clamp(-(b.x * cosr + b.y * sinr), -hx, hx);
    const float cv = std::clamp(b.x * sinr - b.y * cosr, -hy, hy);
    nx = b.x + cu * cosr - cv * sinr;
    ny = b.y + cu * sinr + cv * cosr;
    return std::hypot(nx, ny);
  }

  /// 检查单侧消抖后障碍物是否达到停车阈值（取最近者）
  SideDanger inspectSideDanger(const ObstacleChannel &ch,
                               const Source<ObstacleWarning> &warn_src,
                               const rclcpp::Time &now) const
  {
    SideDanger out;
    float best = std::numeric_limits<float>::max();
    for (const auto &tr : ch.tracks)
    {
      if (!tr.confirmed) continue;
      float nx = 0.0f, ny = 0.0f;
      const float dist = boxNearestDistance(tr.box, nx, ny);
      if (dist <= static_cast<float>(obstacle_danger_dist_) && dist < best)
      {
        best = dist;
        out.has = true;
        out.dist = dist;
        out.near_x = nx;
        out.near_y = ny;
      }
    }
    if (out.has)
      out.reason = reasonFromObstacleType(currentObstacleType(warn_src, now));
    return out;
  }

  static std::string formatMeters(float dist)
  {
    const double v = static_cast<double>(dist);
    char buf[32];
    if (std::fabs(v - std::round(v)) < 0.05)
      std::snprintf(buf, sizeof(buf), "%.0f米", v);
    else
      std::snprintf(buf, sizeof(buf), "%.1f米", v);
    return std::string(buf);
  }

  /// 车辆系方位（只保留用户要求的 6 档）
  static const char *bearingName(bool is_front, float x, float y)
  {
    const double ang = std::atan2(static_cast<double>(y), static_cast<double>(x)) * 180.0 / M_PI;
    if (is_front)
    {
      if (ang >= 22.5 && ang < 157.5) return "左前";
      if (ang >= -157.5 && ang < -22.5) return "右前";
      return "前";
    }
    if (ang >= 22.5 && ang < 157.5) return "右后";
    if (ang >= -157.5 && ang < -22.5) return "左后";
    return "后";
  }

  /// 拼接一条 description 行：级别-方位触发源距离X米(报警阈值A,停车阈值B)
  static std::string describeLine(const char *level, const char *bearing,
                                  const char *source, float dist,
                                  float warn_dist, float danger_dist)
  {
    return std::string(level) + "-" + bearing + source + "距离" + formatMeters(dist) +
           "(报警阈值" + formatMeters(warn_dist) + ",停车阈值" + formatMeters(danger_dist) + ")";
  }

  /// 障碍物 description 行（消抖后已确认目标，按严重程度排序、每侧数量限幅）
  void collectObstacleDescLines(bool is_front, const ObstacleChannel &ch,
                                std::vector<std::string> &lines) const
  {
    struct Item
    {
      float nx{0.0f};
      float ny{0.0f};
      float dist{0.0f};
      int rank{1};
    };
    std::vector<Item> items;
    for (const auto &tr : ch.tracks)
    {
      if (!tr.confirmed) continue;
      Item item;
      item.dist = boxNearestDistance(tr.box, item.nx, item.ny);
      if (item.dist > static_cast<float>(obstacle_warn_dist_)) continue;
      item.rank = (item.dist <= static_cast<float>(obstacle_danger_dist_)) ? 0 : 1;
      items.push_back(item);
    }
    std::stable_sort(items.begin(), items.end(), [](const Item &a, const Item &b) {
      if (a.rank != b.rank) return a.rank < b.rank;
      return a.dist < b.dist;
    });
    const size_t n = std::min(
      items.size(), static_cast<size_t>(stop_description_max_obstacles_));
    for (size_t i = 0; i < n; ++i)
    {
      const char *level = (items[i].rank == 0) ? "停车" : "警告";
      lines.push_back(describeLine(level,
                                   bearingName(is_front, items[i].nx, items[i].ny),
                                   "障碍物", items[i].dist,
                                   static_cast<float>(obstacle_warn_dist_),
                                   static_cast<float>(obstacle_danger_dist_)));
    }
  }

  /// 检查单侧消抖后边坡的最近距离与是否达到 DANGER 阈值
  SideEdgeInfo inspectEdgeSide(const Channel<CliffEdgePoints> &ch) const
  {
    SideEdgeInfo out;
    if (!ch.db.active || !ch.has_last_nonempty || ch.last_nonempty.points.empty()) return out;
    for (const auto &p : ch.last_nonempty.points)
    {
      const float d = static_cast<float>(std::hypot(p.x, p.y));
      if (d < out.min_dist) out.min_dist = d;
    }
    out.has = true;
    out.danger = (out.min_dist < static_cast<float>(edge_danger_dist_));
    return out;
  }

  /// 边坡 description 行（取消抖后边坡点最近距离，达到报警阈值才列入）
  void collectEdgeDescLines(bool is_front, const Channel<CliffEdgePoints> &ch,
                            std::vector<std::string> &lines) const
  {
    const SideEdgeInfo info = inspectEdgeSide(ch);
    if (!info.has || info.min_dist > static_cast<float>(edge_caution_dist_)) return;
    const char *level = info.danger ? "停车" : "警告";
    lines.push_back(describeLine(level, is_front ? "前" : "后", "边坡", info.min_dist,
                                 static_cast<float>(edge_caution_dist_),
                                 static_cast<float>(edge_danger_dist_)));
  }

  /// 置信度 [0,1]：危险阈值处 0.5，越近越高（0m → 1.0）
  static float confidenceOf(float dist, double danger_dist)
  {
    const float ratio = 1.0f - dist / static_cast<float>(danger_dist);
    return ratio < 0.5f ? 0.5f : (ratio > 1.0f ? 1.0f : ratio);
  }

  /// box_msg/Box → autoware DetectedObject
  ///   Box 语义: w=主轴跨度、l=次轴跨度、h=z 跨度、rt=绕 z 的 yaw（u=主轴方向）
  ///   DetectedObject shape: dimensions.x=朝向轴长度(w)、y=次轴(l)、z=高(h)
  static DetectedObject toDetectedObject(const Box &b, uint8_t label)
  {
    DetectedObject obj;
    obj.existence_probability = (b.score > 0.0f) ? std::clamp(b.score, 0.0f, 1.0f) : 1.0f;

    ObjectClassification cls;
    cls.label = label;
    cls.probability = 1.0f;
    obj.classification.push_back(cls);

    auto &pose = obj.kinematics.pose_with_covariance.pose;
    pose.position.x = b.x;
    pose.position.y = b.y;
    pose.position.z = b.z;
    const double half_yaw = 0.5 * static_cast<double>(b.rt);
    pose.orientation.x = 0.0;
    pose.orientation.y = 0.0;
    pose.orientation.z = std::sin(half_yaw);
    pose.orientation.w = std::cos(half_yaw);
    // PCA 主轴朝向符号不确定，与 DetectedObjectKinematics::SIGN_UNKNOWN 语义一致
    obj.kinematics.orientation_availability = DetectedObjectKinematics::SIGN_UNKNOWN;
    obj.kinematics.has_position_covariance = false;
    obj.kinematics.has_twist = false;
    obj.kinematics.has_twist_covariance = false;

    obj.shape.type = Shape::BOUNDING_BOX;
    obj.shape.dimensions.x = b.w;
    obj.shape.dimensions.y = b.l;
    obj.shape.dimensions.z = b.h;
    return obj;
  }

  void publishObstacle(ObstacleChannel &ch, const Source<ObstacleWarning> &warn_src,
                       const rclcpp::Publisher<DetectedObjects>::SharedPtr &pub,
                       const char *name, const std::string &objects_frame_id,
                       const rclcpp::Time &now, size_t &count_out)
  {
    const bool fresh = isFresh(ch.src, name);
    if (fresh)
    {
      ch.last_header = ch.src.msg.header;
      ch.has_last_header = true;
      if (ch.src.seq != ch.last_processed_seq)
      {
        ch.last_processed_seq = ch.src.seq;
        updateObstacleTracks(ch, ch.src.msg);
      }
    }
    else
    {
      // 断流超时：清空轨迹，输出空消息
      ch.tracks.clear();
      ch.last_processed_seq = 0;
    }

    DetectedObjects out;
    count_out = 0;
    std::vector<const ObstacleTrack *> confirmed;
    confirmed.reserve(ch.tracks.size());
    for (const auto &tr : ch.tracks)
    {
      if (tr.confirmed) confirmed.push_back(&tr);
    }

    if (!confirmed.empty() && ch.has_last_header)
    {
      out.header = ch.last_header;
      if (out.header.stamp.sec == 0 && out.header.stamp.nanosec == 0)
        out.header.stamp = now;
      const uint8_t label = currentObstacleLabel(warn_src, now);
      out.objects.reserve(confirmed.size());
      for (const auto *tr : confirmed)
        out.objects.push_back(toDetectedObject(tr->box, label));
      count_out = out.objects.size();
    }
    else
    {
      out.header.stamp = now;
    }
    // 契约帧名统一覆盖（front_lidar_link / rear_lidar_link），空心跳消息也用同一帧
    out.header.frame_id = objects_frame_id.empty() ? frame_id_ : objects_frame_id;
    pub->publish(out);
  }

  void publishCliff(Channel<CliffEdgePoints> &ch,
                    const rclcpp::Publisher<CliffEdgePoints>::SharedPtr &pub,
                    const char *name, const std::string &cliff_frame_id,
                    const rclcpp::Time &now, size_t &count_out)
  {
    const bool fresh = isFresh(ch.src, name);
    const bool present = fresh && !ch.src.msg.points.empty();
    if (present && ch.src.seq != ch.db.last_seq)
    {
      ch.last_nonempty = ch.src.msg;
      ch.has_last_nonempty = true;
    }
    else if (present && !ch.has_last_nonempty)
    {
      ch.last_nonempty = ch.src.msg;
      ch.has_last_nonempty = true;
    }
    const bool active = tick(ch.db, present, ch.src.seq);

    CliffEdgePoints out;
    count_out = 0;
    if (active && ch.has_last_nonempty)
    {
      out.header = ch.last_nonempty.header;
      if (out.header.stamp.sec == 0 && out.header.stamp.nanosec == 0)
        out.header.stamp = now;
      out.points = ch.last_nonempty.points;
      count_out = out.points.size();
    }
    else
    {
      out.header.stamp = now;
    }
    // 契约帧名统一覆盖（front_lidar_link / rear_lidar_link），空心跳消息也用同一帧
    out.header.frame_id = cliff_frame_id.empty() ? frame_id_ : cliff_frame_id;
    pub->publish(out);
  }

  /// 周期发布：每路独立消抖后按新的标准消息格式输出（同时充当心跳）
  void publishCycle()
  {
    const rclcpp::Time now = this->now();

    size_t front_obstacles = 0, rear_obstacles = 0;
    size_t front_cliff_pts = 0, rear_cliff_pts = 0;

    publishObstacle(front_boxs_, front_obstacle_, pub_front_objects_, "前/障碍",
                    front_objects_frame_id_, now, front_obstacles);
    publishObstacle(rear_boxs_, rear_obstacle_, pub_rear_objects_, "后/障碍",
                    rear_objects_frame_id_, now, rear_obstacles);
    publishCliff(front_cliff_, pub_front_cliff_, "前/边坡", front_cliff_frame_id_,
                 now, front_cliff_pts);
    publishCliff(rear_cliff_, pub_rear_cliff_, "后/边坡", rear_cliff_frame_id_,
                 now, rear_cliff_pts);

    // ---------- 消抖后的障碍物/边坡 → 停车指令 ----------
    const SideDanger front_danger = inspectSideDanger(front_boxs_, front_obstacle_, now);
    const SideDanger rear_danger = inspectSideDanger(rear_boxs_, rear_obstacle_, now);
    const SideEdgeInfo front_edge = inspectEdgeSide(front_cliff_);
    const SideEdgeInfo rear_edge = inspectEdgeSide(rear_cliff_);
    const bool front_edge_danger = front_edge.has && front_edge.danger;
    const bool rear_edge_danger = rear_edge.has && rear_edge.danger;
    const bool danger = front_danger.has || rear_danger.has || front_edge_danger || rear_edge_danger;

    StopCommand stop_msg;
    stop_msg.header.stamp = now;
    stop_msg.header.frame_id = frame_id_;
    stop_msg.stop = stop_on_danger_ && danger;
    stop_msg.reason = StopCommand::REASON_NONE;
    stop_msg.confidence = 0.0f;

    std::vector<std::string> desc_lines;
    collectObstacleDescLines(true, front_boxs_, desc_lines);
    collectObstacleDescLines(false, rear_boxs_, desc_lines);
    collectEdgeDescLines(true, front_cliff_, desc_lines);
    collectEdgeDescLines(false, rear_cliff_, desc_lines);

    if (stop_msg.stop)
    {
      if (front_danger.has)
      {
        stop_msg.reason = front_danger.reason;
        stop_msg.confidence = confidenceOf(front_danger.dist, obstacle_danger_dist_);
      }
      if (rear_danger.has &&
          (stop_msg.reason == StopCommand::REASON_NONE || rear_danger.reason < stop_msg.reason))
      {
        stop_msg.reason = rear_danger.reason;
        stop_msg.confidence = confidenceOf(rear_danger.dist, obstacle_danger_dist_);
      }
      if (front_edge_danger || rear_edge_danger)
      {
        float edge_dist = front_edge_danger ? front_edge.min_dist : rear_edge.min_dist;
        if (rear_edge_danger) edge_dist = std::min(edge_dist, rear_edge.min_dist);
        // 边坡 DANGER 优先级低于障碍物类别（reason 4 > 1/2/3）
        if (stop_msg.reason == StopCommand::REASON_NONE ||
            StopCommand::REASON_EDGE_DANGER < stop_msg.reason)
        {
          stop_msg.reason = StopCommand::REASON_EDGE_DANGER;
          stop_msg.confidence = confidenceOf(edge_dist, edge_danger_dist_);
        }
      }
    }
    std::string desc_text;
    for (size_t i = 0; i < desc_lines.size(); ++i)
    {
      if (i) desc_text += " ";
      desc_text += desc_lines[i];
    }
    stop_msg.description = desc_text.empty() ? "正常" : desc_text;
    pub_stop_->publish(stop_msg);

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                         "检测输出: 障碍[前 %zu 个, 后 %zu 个] "
                         "边坡[前 %zu 点, 后 %zu 点] 停车=%s",
                         front_obstacles, rear_obstacles, front_cliff_pts, rear_cliff_pts,
                         stop_msg.stop ? "ON" : "off");
  }

  // ---- 订阅 / 发布 ----
  rclcpp::Publisher<DetectedObjects>::SharedPtr pub_front_objects_, pub_rear_objects_;
  rclcpp::Publisher<CliffEdgePoints>::SharedPtr pub_front_cliff_, pub_rear_cliff_;
  rclcpp::Publisher<StopCommand>::SharedPtr pub_stop_;
  rclcpp::Subscription<Boxs>::SharedPtr sub_front_boxs_, sub_rear_boxs_;
  rclcpp::Subscription<ObstacleWarning>::SharedPtr sub_front_obstacle_, sub_rear_obstacle_;
  rclcpp::Subscription<CliffEdgePoints>::SharedPtr sub_front_cliff_raw_, sub_rear_cliff_raw_;
  rclcpp::TimerBase::SharedPtr timer_;

  // ---- 检测通道 ----
  ObstacleChannel front_boxs_, rear_boxs_;
  Channel<CliffEdgePoints> front_cliff_, rear_cliff_;
  Source<ObstacleWarning> front_obstacle_, rear_obstacle_;

  // ---- 参数 ----
  std::string front_objects_topic_, rear_objects_topic_;
  std::string front_cliff_topic_, rear_cliff_topic_;
  std::string stop_command_topic_;
  std::string front_boxs_topic_, rear_boxs_topic_;
  std::string front_obstacle_topic_, rear_obstacle_topic_;
  std::string front_cliff_raw_topic_, rear_cliff_raw_topic_;
  std::string frame_id_;
  std::string front_objects_frame_id_, rear_objects_frame_id_;
  std::string front_cliff_frame_id_, rear_cliff_frame_id_;
  double heartbeat_hz_{10.0}, source_timeout_s_{0.5};
  int debounce_frames_{2}, release_debounce_frames_{2};
  double iou_match_threshold_{0.3};
  double center_match_max_dist_{0.5};  // 匹配时允许的两帧包围盒中心点最大位移（m，0=关闭）
  bool stop_on_danger_{true};          // false = 只发布检测信息，不置 stop
  double obstacle_warn_dist_{3.0};     // 障碍物报警阈值（description 分档/列入用，m）
  double obstacle_danger_dist_{2.6};   // 消抖后障碍物最近距离 ≤ 该值 → stop=true（m）
  double edge_caution_dist_{3.0};      // 边坡 CAUTION 阈值（description 用，m）
  double edge_danger_dist_{2.8};       // 边坡 DANGER 阈值（description 用，m）
  int stop_description_max_obstacles_{3};  // description 每侧最多障碍物条数（0=不列障碍物）
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DetectionFusion>());
  rclcpp::shutdown();
  return 0;
}
