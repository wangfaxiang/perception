/**
 * @file warning_fusion_node.cpp
 * @brief 感知侧检测信息发布节点（/perception/* 新契约话题的唯一发布者）
 *
 * 发布（每路按 heartbeat_hz 周期发布，无目标时发空消息作为心跳）:
 *   /perception/object_recognition/detection/front/objects  autoware_perception_msgs/DetectedObjects
 *   /perception/object_recognition/detection/rear/objects   autoware_perception_msgs/DetectedObjects
 *   /perception/cliff_edge/front/points                    autodth_perception_msgs/CliffEdgePoints
 *   /perception/cliff_edge/rear/points                     autodth_perception_msgs/CliffEdgePoints
 *
 * 不再发布停车信号 /perception/stop_command，也不再发布旧的
 * /perception/edge_warning、/perception/obstacle_warning；停车决策交给下游。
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
#include <std_msgs/msg/header.hpp>
#include <perception_common/box_iou.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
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
    heartbeat_hz_ = declare_parameter<double>("heartbeat_hz", 10.0);
    source_timeout_s_ = declare_parameter<double>("source_timeout_s", 0.5);
    debounce_frames_ = declare_parameter<int>("debounce_frames", 2);
    release_debounce_frames_ = declare_parameter<int>("release_debounce_frames", 2);
    iou_match_threshold_ = declare_parameter<double>("iou_match_threshold", 0.3);
    center_match_max_dist_ = declare_parameter<double>("center_match_max_dist", 0.5);

    if (!(heartbeat_hz_ > 0.0)) heartbeat_hz_ = 10.0;
    if (debounce_frames_ < 1) debounce_frames_ = 1;
    if (release_debounce_frames_ < 1) release_debounce_frames_ = 1;
    iou_match_threshold_ = std::clamp(iou_match_threshold_, 0.0, 1.0);
    if (center_match_max_dist_ < 0.0) center_match_max_dist_ = 0.0;

    pub_front_objects_ = create_publisher<DetectedObjects>(front_objects_topic_, 10);
    pub_rear_objects_ = create_publisher<DetectedObjects>(rear_objects_topic_, 10);
    pub_front_cliff_ = create_publisher<CliffEdgePoints>(front_cliff_topic_, 10);
    pub_rear_cliff_ = create_publisher<CliffEdgePoints>(rear_cliff_topic_, 10);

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
                "边坡消抖[触发 %d 帧/解除 %d 周期]",
                front_objects_topic_.c_str(), front_boxs_topic_.c_str(),
                rear_objects_topic_.c_str(), rear_boxs_topic_.c_str(),
                front_cliff_topic_.c_str(), front_cliff_raw_topic_.c_str(),
                rear_cliff_topic_.c_str(), rear_cliff_raw_topic_.c_str(),
                heartbeat_hz_, source_timeout_s_, iou_match_threshold_,
                center_match_max_dist_, debounce_frames_, release_debounce_frames_,
                debounce_frames_, release_debounce_frames_);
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
                       const char *name, const rclcpp::Time &now, size_t &count_out)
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
      if (out.header.frame_id.empty()) out.header.frame_id = frame_id_;
      const uint8_t label = currentObstacleLabel(warn_src, now);
      out.objects.reserve(confirmed.size());
      for (const auto *tr : confirmed)
        out.objects.push_back(toDetectedObject(tr->box, label));
      count_out = out.objects.size();
    }
    else
    {
      out.header.stamp = now;
      out.header.frame_id = frame_id_;
    }
    pub->publish(out);
  }

  void publishCliff(Channel<CliffEdgePoints> &ch,
                    const rclcpp::Publisher<CliffEdgePoints>::SharedPtr &pub,
                    const char *name, const rclcpp::Time &now, size_t &count_out)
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
      if (out.header.frame_id.empty()) out.header.frame_id = frame_id_;
      out.points = ch.last_nonempty.points;
      count_out = out.points.size();
    }
    else
    {
      out.header.stamp = now;
      out.header.frame_id = frame_id_;
    }
    pub->publish(out);
  }

  /// 周期发布：每路独立消抖后按新的标准消息格式输出（同时充当心跳）
  void publishCycle()
  {
    const rclcpp::Time now = this->now();

    size_t front_obstacles = 0, rear_obstacles = 0;
    size_t front_cliff_pts = 0, rear_cliff_pts = 0;

    publishObstacle(front_boxs_, front_obstacle_, pub_front_objects_, "前/障碍",
                    now, front_obstacles);
    publishObstacle(rear_boxs_, rear_obstacle_, pub_rear_objects_, "后/障碍",
                    now, rear_obstacles);
    publishCliff(front_cliff_, pub_front_cliff_, "前/边坡", now, front_cliff_pts);
    publishCliff(rear_cliff_, pub_rear_cliff_, "后/边坡", now, rear_cliff_pts);

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                         "检测输出: 障碍[前 %zu 个, 后 %zu 个] "
                         "边坡[前 %zu 点, 后 %zu 点]",
                         front_obstacles, rear_obstacles, front_cliff_pts, rear_cliff_pts);
  }

  // ---- 订阅 / 发布 ----
  rclcpp::Publisher<DetectedObjects>::SharedPtr pub_front_objects_, pub_rear_objects_;
  rclcpp::Publisher<CliffEdgePoints>::SharedPtr pub_front_cliff_, pub_rear_cliff_;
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
  std::string front_boxs_topic_, rear_boxs_topic_;
  std::string front_obstacle_topic_, rear_obstacle_topic_;
  std::string front_cliff_raw_topic_, rear_cliff_raw_topic_;
  std::string frame_id_;
  double heartbeat_hz_{10.0}, source_timeout_s_{0.5};
  int debounce_frames_{2}, release_debounce_frames_{2};
  double iou_match_threshold_{0.3};
  double center_match_max_dist_{0.5};  // 匹配时允许的两帧包围盒中心点最大位移（m，0=关闭）
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DetectionFusion>());
  rclcpp::shutdown();
  return 0;
}
