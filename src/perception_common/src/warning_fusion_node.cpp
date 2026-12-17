/**
 * @file warning_fusion_node.cpp
 * @brief 感知侧共用「报警融合节点」——契约三路话题的唯一发布者
 *        （AutoDTH 契约 §4 发布接口 / §5 字段语义 / §7 急停行为）
 *
 * 发布（契约 §4.1 冻结话题名与类型，默认 QoS KEEP_LAST(10)，≥5Hz 心跳，建议 10Hz）:
 *   /perception/edge_warning      dth_messages/msg/EdgeWarning     边坡预警（Web 面板显示/留档）
 *   /perception/obstacle_warning  dth_messages/msg/ObstacleWarning 障碍物预警（Web 面板显示/留档）
 *   /perception/stop_command      dth_messages/msg/StopCommand     急停指令（系统侧锁存）
 *
 * 订阅（两类检测节点各自发布的「单雷达原始告警」，均挂节点私有名空间，契约 §9）:
 *   边坡: /pothole_detection_{front,rear}/edge_warning_raw      EdgeWarning
 *   障碍: /cluster_{front,rear}/obstacle_warning_raw            ObstacleWarning
 *
 * 为什么两类检测共用本节点:
 *   ① 契约话题只能有一个发布者，三路输出必须出自同一处，才能保证「边坡 DANGER」与
 *      「障碍物 PERSON/VEHICLE/OTHER」在同一个周期内合成一条不矛盾的 stop 决策；
 *   ② 定向检测门控（perception_common::MotionGate）在两个检测节点内各自完成——前进只测前、
 *      后退只测后、停车/原地旋转双向均测——被门控的一侧原始告警恒为安全默认值，
 *      因此本节点只做「取哪一路」的聚合，不再需要方向判断（运动方向仅用于日志标注）。
 *
 * 融合规则:
 *   边坡（§5.2）: 取等级更高的一路，同级取 dist 更近者；warning = (level ≠ LEVEL_SAFE)。
 *   障碍（§3.1/§5.3）: 类别优先（人员 > 车辆 > 其他），同级取 dist_m 最近者；
 *                      威胁 = detected=true 且 dist_m ≤ obstacle_warn_dist；
 *                      无威胁时输出安全默认值（detected=false / type=0 / dist=999.0）。
 *   急停（§3.3/§5.1）: 两类候选各自独立消抖后合并，reason 取数值最小者
 *                      （= 优先级最高：人员 1 > 车辆 2 > 其他 3 > 边坡 4），
 *                      confidence 与胜出候选同源；description 列出所有达警目标：
 *                      边坡前后各最多一条（触发必显），障碍物按严重程度每侧最多 N 条
 *                      （N = stop_description_max_obstacles，数据来自检测实例的 boxs 话题）。
 *
 * 安全默认值与心跳（§4.3）: 启动即进入安全态（stop=false / warning=false / detected=false /
 * 距离 999.0 / 置信度 0.0），周期发布；某路原始告警断流超时按安全默认值参与融合，
 * 全部断流即输出安全默认值；风险须连续 stop_release_debounce_frames 个周期消失后才恢复
 * stop=false（触发消抖 stop_debounce_frames 帧 / 解除消抖 stop_release_debounce_frames 周期，
 * §7.3 操作员复位的前置条件）。
 */

#include <rclcpp/rclcpp.hpp>
#include <dth_messages/msg/edge_warning.hpp>
#include <dth_messages/msg/obstacle_warning.hpp>
#include <dth_messages/msg/stop_command.hpp>
#include <box_msg/msg/boxs.hpp>

#include <perception_common/motion_state.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <vector>

class WarningFusion : public rclcpp::Node
{
public:
  using EdgeWarning = dth_messages::msg::EdgeWarning;
  using ObstacleWarning = dth_messages::msg::ObstacleWarning;
  using StopCommand = dth_messages::msg::StopCommand;
  using Boxs = box_msg::msg::Boxs;

  WarningFusion() : Node("warning_fusion")
  {
    // ---- 契约话题（§4.1，冻结项：不得增删改名）----
    this->declare_parameter<std::string>("edge_warning_topic", "/perception/edge_warning");
    this->declare_parameter<std::string>("obstacle_warning_topic", "/perception/obstacle_warning");
    this->declare_parameter<std::string>("stop_command_topic", "/perception/stop_command");

    // ---- 两类检测实例的原始告警来源（检测节点私有名空间）----
    this->declare_parameter<std::string>("front_edge_topic",
                                         "/pothole_detection_front/edge_warning_raw");
    this->declare_parameter<std::string>("rear_edge_topic",
                                         "/pothole_detection_rear/edge_warning_raw");
    this->declare_parameter<std::string>("front_obstacle_topic",
                                         "/cluster_front/obstacle_warning_raw");
    this->declare_parameter<std::string>("rear_obstacle_topic",
                                         "/cluster_rear/obstacle_warning_raw");

    // 无目标帧（边坡为标量；无障碍物时坐标为 0）使用的 frame_id
    this->declare_parameter<std::string>("frame_id", "base_link");

    this->declare_parameter("heartbeat_hz", 10.0);      // 契约 §4.3 必须 ≥5Hz，建议 10Hz
    this->declare_parameter("source_timeout_s", 0.5);   // 单路原始告警断流超时（秒）

    // ---- 急停联动（§3.3/§5.1/§7）----
    this->declare_parameter("stop_on_danger", true);          // false = 只告警不联动急停
    this->declare_parameter("stop_debounce_frames", 2);       // 触发：连续 N 帧原始告警才置 stop
    this->declare_parameter("stop_release_debounce_frames", 20);  // 解除：连续 N 个无危险周期才解除 stop
    // 急停/报警阈值（唯一真源 = config/params.yaml 的 /** 共享段，与检测实例同源）:
    this->declare_parameter("edge_danger_dist", rclcpp::ParameterType::PARAMETER_DOUBLE);
    this->declare_parameter("edge_caution_dist", rclcpp::ParameterType::PARAMETER_DOUBLE);
    this->declare_parameter("obstacle_danger_dist", rclcpp::ParameterType::PARAMETER_DOUBLE);
    // 障碍物报警阈值：检测实例原始告警的 detected 只表示「检测到目标」并带实际距离，
    // 距离 ≤ obstacle_warn_dist 才作为威胁进入 /perception/obstacle_warning（报警收口在本节点）
    this->declare_parameter("obstacle_warn_dist", rclcpp::ParameterType::PARAMETER_DOUBLE);

    // ---- description 多目标展示（仅影响 /perception/stop_command 文案，不影响报警/急停判定）----
    // 障碍物逐目标数据来自检测实例的 boxs 话题（全部包围盒）；空 = 回退为原始告警单目标
    this->declare_parameter<std::string>("front_boxs_topic", "");
    this->declare_parameter<std::string>("rear_boxs_topic", "");
    // 每侧最多展示的障碍物条数（前后各自排序后取前 N；边坡前后各 1 条且触发必显，不受此限）
    this->declare_parameter("stop_description_max_obstacles", 3);
    // 边坡急停滞回量（米）：进入阈值 edge_danger_dist，解除阈值 edge_danger_dist + 该值，
    // 抑制雷达点云在阈值附近抖动造成的 stop 反复开关（0 = 关闭滞回）
    this->declare_parameter("edge_stop_hysteresis_m", 0.2);
    // 障碍物急停滞回量（米）：进入阈值 obstacle_danger_dist，解除阈值 obstacle_danger_dist + 该值，
    // 抑制雷达点云在阈值附近抖动造成的 stop 反复开关（0 = 关闭滞回）
    this->declare_parameter("obstacle_stop_hysteresis_m", 0.5);

    // ---- 调试辅助（on-vehicle 调试）：停车事件日志 + 触发帧原始点云落盘 ----
    this->declare_parameter<std::string>("front_raw_cloud_topic", "/front/rslidar_points");
    this->declare_parameter<std::string>("rear_raw_cloud_topic", "/rear/rslidar_points");
    this->declare_parameter<std::string>("pcd_save_dir", "");   // 空 = $HOME/perception_stop_pcds
    this->declare_parameter<std::string>("stop_log_file", "");  // 空 = <pcd_save_dir>/stop_events.log
    this->declare_parameter<int>("raw_cloud_buffer_frames", 10);  // 原始点云环形缓冲帧数（≥1）
    this->declare_parameter<int>("stop_log_max_lines", 10);  // 日志最多保留行数（≤0 = 不限制）

    this->get_parameter("edge_warning_topic", edge_topic_);
    this->get_parameter("obstacle_warning_topic", obstacle_topic_);
    this->get_parameter("stop_command_topic", stop_topic_);
    this->get_parameter("front_edge_topic", front_edge_topic_);
    this->get_parameter("rear_edge_topic", rear_edge_topic_);
    this->get_parameter("front_obstacle_topic", front_obstacle_topic_);
    this->get_parameter("rear_obstacle_topic", rear_obstacle_topic_);
    this->get_parameter("frame_id", frame_id_);
    this->get_parameter("heartbeat_hz", heartbeat_hz_);
    this->get_parameter("source_timeout_s", source_timeout_s_);
    this->get_parameter("stop_on_danger", stop_on_danger_);
    this->get_parameter("stop_debounce_frames", stop_debounce_frames_);
    this->get_parameter("stop_release_debounce_frames", stop_release_debounce_frames_);
    this->get_parameter("edge_danger_dist", edge_danger_dist_);
    this->get_parameter("edge_caution_dist", edge_caution_dist_);
    this->get_parameter("obstacle_danger_dist", obstacle_danger_dist_);
    this->get_parameter("obstacle_warn_dist", obstacle_warn_dist_);
    this->get_parameter("front_boxs_topic", front_boxs_topic_);
    this->get_parameter("rear_boxs_topic", rear_boxs_topic_);
    this->get_parameter("stop_description_max_obstacles", stop_desc_max_obstacles_);
    if (stop_desc_max_obstacles_ < 0) stop_desc_max_obstacles_ = 0;
    this->get_parameter("edge_stop_hysteresis_m", edge_stop_hysteresis_m_);
    this->get_parameter("obstacle_stop_hysteresis_m", obstacle_stop_hysteresis_m_);
    this->get_parameter("front_raw_cloud_topic", front_raw_topic_);
    this->get_parameter("rear_raw_cloud_topic", rear_raw_topic_);
    this->get_parameter("pcd_save_dir", pcd_save_dir_);
    this->get_parameter("stop_log_file", stop_log_file_);
    this->get_parameter("raw_cloud_buffer_frames", raw_buffer_frames_);
    if (raw_buffer_frames_ < 1) raw_buffer_frames_ = 1;
    this->get_parameter("stop_log_max_lines", stop_log_max_lines_);
    resolveDebugPaths();

    if (!(heartbeat_hz_ > 0.0)) heartbeat_hz_ = 10.0;
    if (stop_debounce_frames_ < 1) stop_debounce_frames_ = 1;  // 1 = 触发不消抖，收到即置位
    if (stop_release_debounce_frames_ < 1) stop_release_debounce_frames_ = 1;  // 1 = 解除不消抖，立即解除
    if (!(edge_danger_dist_ > 0.0) || !(edge_caution_dist_ > 0.0) ||
        !(obstacle_danger_dist_ > 0.0) || !(obstacle_warn_dist_ > 0.0) ||
        edge_stop_hysteresis_m_ < 0.0 || obstacle_stop_hysteresis_m_ < 0.0)
    {
      RCLCPP_FATAL(this->get_logger(),
                   "阈值非法（edge_danger_dist=%.1f, edge_caution_dist=%.1f, "
                   "obstacle_danger_dist=%.1f, obstacle_warn_dist=%.1f, "
                   "edge_hysteresis=%.1f, obstacle_hysteresis=%.1f）："
                   "须由 config/params.yaml 的 /** 共享段提供且 > 0（hysteresis ≥ 0）",
                   edge_danger_dist_, edge_caution_dist_, obstacle_danger_dist_,
                   obstacle_warn_dist_, edge_stop_hysteresis_m_, obstacle_stop_hysteresis_m_);
      throw std::runtime_error("invalid danger thresholds");
    }

    front_edge_.name = "前";
    rear_edge_.name = "后";
    front_obstacle_.name = "前";
    rear_obstacle_.name = "后";

    // 运动方向镜像：仅用于日志标注（前进/后退/原地旋转/停车/无信号）。
    // 门控已在检测实例内完成（lidar_name 传空 = 本节点不做门控）
    gate_ = std::make_unique<perception_common::MotionGate>(*this, "");

    pub_edge_ = this->create_publisher<EdgeWarning>(edge_topic_, 10);            // §4.2 默认 QoS
    pub_obstacle_ = this->create_publisher<ObstacleWarning>(obstacle_topic_, 10);
    pub_stop_ = this->create_publisher<StopCommand>(stop_topic_, 10);

    sub_front_edge_ = this->create_subscription<EdgeWarning>(
        front_edge_topic_, rclcpp::QoS(10),
        [this](EdgeWarning::SharedPtr msg) { onSource(msg, front_edge_); });
    sub_rear_edge_ = this->create_subscription<EdgeWarning>(
        rear_edge_topic_, rclcpp::QoS(10),
        [this](EdgeWarning::SharedPtr msg) { onSource(msg, rear_edge_); });
    sub_front_obstacle_ = this->create_subscription<ObstacleWarning>(
        front_obstacle_topic_, rclcpp::QoS(10),
        [this](ObstacleWarning::SharedPtr msg) { onSource(msg, front_obstacle_); });
    sub_rear_obstacle_ = this->create_subscription<ObstacleWarning>(
        rear_obstacle_topic_, rclcpp::QoS(10),
        [this](ObstacleWarning::SharedPtr msg) { onSource(msg, rear_obstacle_); });

    // description 多目标展示：订阅检测实例发布的全部包围盒（按严重程度排序后限量展示）。
    // 未配置（空话题名）时保持单目标回退，不影响报警/急停主链路。
    if (!front_boxs_topic_.empty())
      sub_front_boxs_ = this->create_subscription<Boxs>(
          front_boxs_topic_, rclcpp::QoS(10),
          [this](Boxs::SharedPtr msg) { onSource(msg, front_boxs_); });
    if (!rear_boxs_topic_.empty())
      sub_rear_boxs_ = this->create_subscription<Boxs>(
          rear_boxs_topic_, rclcpp::QoS(10),
          [this](Boxs::SharedPtr msg) { onSource(msg, rear_boxs_); });

    // 调试辅助：订阅前后雷达原始点云，按 header.stamp 环形缓冲最近若干帧，
    // 停车触发时用「触发告警携带的源点云时间戳」精确取同一帧落盘。
    // 镭神驱动发布为可靠 QoS(10)，用 rclcpp::QoS(10) 兼容可靠/尽力两种发布方。
    sub_front_raw_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        front_raw_topic_, rclcpp::QoS(10),
        [this](sensor_msgs::msg::PointCloud2::SharedPtr msg) { pushRaw(front_raw_buf_, msg); });
    sub_rear_raw_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        rear_raw_topic_, rclcpp::QoS(10),
        [this](sensor_msgs::msg::PointCloud2::SharedPtr msg) { pushRaw(rear_raw_buf_, msg); });

    timer_ = this->create_wall_timer(
        std::chrono::duration<double>(1.0 / heartbeat_hz_),
        std::bind(&WarningFusion::publishCycle, this));

    RCLCPP_INFO(this->get_logger(),
                "告警融合启动: 边坡[%s + %s] 障碍[%s + %s] → %s / %s / %s，%.1fHz，"
                "source_timeout=%.2fs，motion_cmd=%s",
                front_edge_topic_.c_str(), rear_edge_topic_.c_str(),
                front_obstacle_topic_.c_str(), rear_obstacle_topic_.c_str(),
                edge_topic_.c_str(), obstacle_topic_.c_str(), stop_topic_.c_str(),
                heartbeat_hz_, source_timeout_s_, gate_->cmdTopic().c_str());
    RCLCPP_INFO(this->get_logger(),
                "急停联动: 边坡 DANGER(≤%.1fm, 滞回+%.1fm) / 障碍物报警≤%.1fm、急停≤%.1fm(滞回+%.1fm) → %s "
                "(stop_on_danger=%s, 触发消抖=%d帧≈%.0fms, 解除消抖=%d帧≈%.0fms)",
                edge_danger_dist_, edge_stop_hysteresis_m_,
                obstacle_warn_dist_, obstacle_danger_dist_,
                obstacle_stop_hysteresis_m_, stop_topic_.c_str(),
                stop_on_danger_ ? "true" : "false",
                stop_debounce_frames_, 1000.0 * stop_debounce_frames_ / heartbeat_hz_,
                stop_release_debounce_frames_, 1000.0 * stop_release_debounce_frames_ / heartbeat_hz_);
    RCLCPP_INFO(this->get_logger(),
                "description 多目标: 障碍物 boxs[前 %s / 后 %s]，每侧最多 %d 条；"
                "边坡前后各最多 1 条（触发必显）；boxs 未配置/断流 → 原始告警单目标回退",
                front_boxs_topic_.empty() ? "未配置" : front_boxs_topic_.c_str(),
                rear_boxs_topic_.empty() ? "未配置" : rear_boxs_topic_.c_str(),
                stop_desc_max_obstacles_);
    RCLCPP_INFO(this->get_logger(),
                "调试辅助: 停车事件日志=%s；触发帧原始点云目录=%s（障碍物/边坡各只保留最新一帧），"
                "原始点云订阅[前 %s + 后 %s]",
                stop_log_file_.c_str(), pcd_save_dir_.c_str(),
                front_raw_topic_.c_str(), rear_raw_topic_.c_str());
  }

private:
  /// 原始点云环形缓冲帧（按 header.stamp 索引，供触发帧精确对齐）
  struct RawFrame
  {
    sensor_msgs::msg::PointCloud2::SharedPtr cloud;
    rclcpp::Time stamp;
  };

  /// 一路来源（前 / 后）的最新原始告警
  template <typename T>
  struct Source
  {
    const char *name{""};  // 日志用
    T msg;                 // 最近一帧
    rclcpp::Time stamp;    // 到达时刻（节点时钟）
    uint64_t seq{0};       // 收到的新帧序号（消抖按「新帧」计数，见 tick()）
    bool seen{false};      // 是否收到过
    bool stale_warned{false};
  };

  /// 双向消抖计数器：
  /// 触发方向按「新帧」计数（本节点会复用最近一帧最长 source_timeout_s，若按采样周期计数，
  /// 检测侧的单帧毛刺会被当成 N 个周期，消抖形同虚设），门限 = stop_debounce_frames_；
  /// 解除方向按「连续无危险周期」计数（断流/无目标每周期都判为无危险），门限 = stop_release_debounce_frames_。
  struct Debounce
  {
    int frames{0};          // 触发方向已累计的新帧数（≥ stop_debounce_frames_ 即置位）
    uint64_t last_key{0};   // 已计数的那一帧（侧别 + 帧序号，0 = 无）
    int clear_frames{0};    // 解除方向已累计的连续无危险周期数
    bool active{false};     // 消抖后的危险状态（reason 判断的真源）
  };

  template <typename T>
  void onSource(const std::shared_ptr<T> &msg, Source<T> &src)
  {
    src.msg = *msg;
    src.stamp = this->now();
    src.seen = true;
    ++src.seq;
  }

  /// 原始告警可用性：断流/未收到 → 安全默认值（断流与恢复各只提示一次）
  EdgeWarning usableEdge(Source<EdgeWarning> &src, bool &stale)
  {
    stale = isStale(src);
    if (!stale) return src.msg;

    EdgeWarning safe;
    safe.warning = false;
    safe.dist_to_edge_m = 999.0f;  // 无数据哨兵值（契约 §9）
    safe.level = EdgeWarning::LEVEL_SAFE;
    return safe;
  }

  ObstacleWarning usableObstacle(Source<ObstacleWarning> &src, bool &stale)
  {
    stale = isStale(src);
    if (!stale) return src.msg;
    return safeObstacle();
  }

  template <typename T>
  bool isStale(Source<T> &src)
  {
    const bool stale = !src.seen || (this->now() - src.stamp).seconds() > source_timeout_s_;
    if (stale && !src.stale_warned)
    {
      RCLCPP_WARN(this->get_logger(), "原始告警 %s 断流超时(>%.2fs)，按安全默认值参与融合",
                  src.name, source_timeout_s_);
      src.stale_warned = true;
    }
    else if (!stale && src.stale_warned)
    {
      RCLCPP_INFO(this->get_logger(), "原始告警 %s 恢复", src.name);
      src.stale_warned = false;
    }
    return stale;
  }

  /// 无障碍物时的安全默认值（契约 §4.3/§5.3：type=0、坐标 0.0、距离哨兵 999.0）
  static ObstacleWarning safeObstacle()
  {
    ObstacleWarning msg;
    msg.detected = false;
    msg.obstacle_type = 0;
    msg.obstacle_x = 0.0f;
    msg.obstacle_y = 0.0f;
    msg.dist_m = 999.0f;
    return msg;
  }

  /// 报警意义上的威胁：detected=true、类别合法，且最近距离 ≤ obstacle_warn_dist。
  /// 检测实例对「任意检测到的目标」都 detected=true 并给实际距离，
  /// 报警门限（obstacle_warn_dist）统一收口到本节点，急停门限（obstacle_danger_dist）另判。
  bool isThreatInRange(const ObstacleWarning &msg) const
  {
    return isThreat(msg) && msg.dist_m <= static_cast<float>(obstacle_warn_dist_);
  }

  /// 障碍物两路取优：类别优先（人员 > 车辆 > 其他），同级取 dist_m 更近者（契约 §3.1/§5.3）
  bool betterObstacle(const ObstacleWarning &a, const ObstacleWarning &b) const
  {
    const bool a_threat = isThreatInRange(a);
    const bool b_threat = isThreatInRange(b);
    if (a_threat != b_threat) return a_threat;
    if (!a_threat) return true;  // 两侧均无威胁，输出等价
    if (a.obstacle_type != b.obstacle_type) return a.obstacle_type < b.obstacle_type;
    return a.dist_m <= b.dist_m;
  }

  /// 合法威胁帧：detected=true 时必须带 type ∈ {1,2,3}（契约 §5.3 禁止 true+0 组合）
  static bool isThreat(const ObstacleWarning &msg)
  {
    return msg.detected && msg.obstacle_type >= ObstacleWarning::TYPE_PERSON &&
           msg.obstacle_type <= ObstacleWarning::TYPE_OTHER;
  }

  /// 双向消抖：触发按「新帧」计数（门限 stop_debounce_frames_），
  /// 解除按「连续无危险周期」计数（门限 stop_release_debounce_frames_）。
  /// 一旦置位（db.active=true），危险须连续 stop_release_debounce_frames_ 个周期消失才解除，
  /// 期间单帧/单周期的抖动不会让 stop 反复开关。
  void tick(Debounce &db, bool danger, uint64_t key)
  {
    if (danger)
    {
      db.clear_frames = 0;
      if (key != db.last_key)
      {
        db.last_key = key;
        db.frames = std::min(db.frames + 1, stop_debounce_frames_);
      }
      if (db.frames >= stop_debounce_frames_)
        db.active = true;   // 连续 N 帧新告警 → 置位
    }
    else
    {
      db.frames = 0;
      db.last_key = 0;
      db.clear_frames = std::min(db.clear_frames + 1, stop_release_debounce_frames_);
      if (db.clear_frames >= stop_release_debounce_frames_)
        db.active = false;  // 连续 N 个无危险周期 → 解除
    }
  }

  /// 周期融合发布（同时充当契约 §4.3 的心跳）
  void publishCycle()
  {
    const rclcpp::Time now = this->now();

    // ---------- ① 边坡：取等级更高的一路，同级取距离更近者 ----------
    bool front_edge_stale = false, rear_edge_stale = false;
    const EdgeWarning front_edge = usableEdge(front_edge_, front_edge_stale);
    const EdgeWarning rear_edge = usableEdge(rear_edge_, rear_edge_stale);
    const bool front_edge_wins =
        front_edge.level > rear_edge.level ||
        (front_edge.level == rear_edge.level &&
         front_edge.dist_to_edge_m <= rear_edge.dist_to_edge_m);

    EdgeWarning edge_out = front_edge_wins ? front_edge : rear_edge;
    edge_out.header.stamp = now;  // 契约 §4.3: 每帧填节点时钟 now()（尊重 use_sim_time）
    edge_out.header.frame_id = frame_id_;
    edge_out.warning = (edge_out.level != EdgeWarning::LEVEL_SAFE);  // §5.2 固定映射
    pub_edge_->publish(edge_out);

    // ---------- ② 障碍物：类别优先，同级取最近 ----------
    bool front_obstacle_stale = false, rear_obstacle_stale = false;
    const ObstacleWarning front_obstacle = usableObstacle(front_obstacle_, front_obstacle_stale);
    const ObstacleWarning rear_obstacle = usableObstacle(rear_obstacle_, rear_obstacle_stale);
    const bool front_obstacle_wins = betterObstacle(front_obstacle, rear_obstacle);

    ObstacleWarning obstacle_out = front_obstacle_wins ? front_obstacle : rear_obstacle;
    const bool obstacle_threat = isThreatInRange(obstacle_out);
    if (!obstacle_threat)
    {
      obstacle_out = safeObstacle();  // 契约 §4.3: 无威胁 → 安全默认值
      obstacle_out.header.frame_id = frame_id_;
    }
    // 有威胁时保留胜出侧的 frame_id：位置即该雷达坐标系下的坐标（检测实例按雷达系输出），
    // 面板/留档如需车体系坐标可自行按 frame_id 做 TF 变换。
    obstacle_out.header.stamp = now;
    pub_obstacle_->publish(obstacle_out);

    // ---------- ③ 急停：两类候选各自消抖后合并 ----------
    // 边坡急停滞回：进入阈值 edge_danger_dist，解除阈值 edge_danger_dist + 滞回量。
    // 一旦进入危险区即锁存报停，边界退到「危险区 + 滞回带」之外（> danger + hysteresis）才解除，
    // 避免雷达点云在阈值附近抖动造成 stop 反复开关。
    const bool edge_danger = (edge_out.level == EdgeWarning::LEVEL_DANGER);
    const bool edge_in_danger =
        edge_danger && edge_out.dist_to_edge_m <= static_cast<float>(edge_danger_dist_);
    const bool edge_in_hold =
        edge_out.dist_to_edge_m <=
        static_cast<float>(edge_danger_dist_ + edge_stop_hysteresis_m_);
    if (edge_in_danger)
      edge_stop_latched_ = true;   // 进入危险区 → 锁存
    else if (!edge_in_hold)
      edge_stop_latched_ = false;  // 退出危险区 + 滞回带 → 解除

    const uint64_t edge_key =
        (front_edge_wins ? front_edge_.seq : rear_edge_.seq) * 2u + (front_edge_wins ? 0u : 1u);
    tick(debounce_edge_, edge_stop_latched_, edge_key);

    // 障碍物急停滞回：进入阈值 obstacle_danger_dist，解除阈值 obstacle_danger_dist + 滞回量。
    // 一旦进入危险区即锁存报停，目标退到「危险区 + 滞回带」之外（> danger + hysteresis）才解除，
    // 避免雷达点云在阈值附近抖动造成 stop 反复开关。
    const bool obstacle_in_danger =
        obstacle_threat && obstacle_out.dist_m <= static_cast<float>(obstacle_danger_dist_);
    const bool obstacle_in_hold =
        obstacle_threat &&
        obstacle_out.dist_m <= static_cast<float>(obstacle_danger_dist_ + obstacle_stop_hysteresis_m_);
    if (obstacle_in_danger)
      obstacle_stop_latched_ = true;   // 进入危险区 → 锁存
    else if (!obstacle_in_hold)
      obstacle_stop_latched_ = false;  // 退出危险区 + 滞回带 → 解除

    const bool obstacle_danger = obstacle_stop_latched_;
    const uint64_t obstacle_key = (front_obstacle_wins ? front_obstacle_.seq
                                                       : rear_obstacle_.seq) *
                                      2u +
                                  (front_obstacle_wins ? 0u : 1u);
    tick(debounce_obstacle_, obstacle_danger, obstacle_key);

    const bool edge_ready = debounce_edge_.active;
    const bool obstacle_ready = debounce_obstacle_.active;

    // 最终停车电平：任一来源停车即停车，二者都解除才解除（契约 §7 锁存语义）。
    // reason 取数值最小者 = 优先级最高（人员 1 > 车辆 2 > 其他 3 > 边坡 4）：
    // 契约未规定两类同时成立时的取舍，此处按 §5.1 枚举数值顺序（与 §3.1 类别优先一致）取最严者。
    uint8_t reason = StopCommand::REASON_NONE;
    if (edge_ready) reason = StopCommand::REASON_EDGE_DANGER;
    if (obstacle_ready && (reason == StopCommand::REASON_NONE || obstacle_out.obstacle_type < reason))
      reason = obstacle_out.obstacle_type;

    const bool edge_stop = stop_on_danger_ && edge_ready;
    const bool obstacle_stop = stop_on_danger_ && obstacle_ready;
    const bool stop = edge_stop || obstacle_stop;

    // description 契约语义（运维可读）：所有达到告警/停车阈值的目标都单行列出（空格分隔）；
    //   边坡：前/后各最多一条，触发即必须显示（不受障碍物条数参数限制）；
    //   障碍物：优先用检测实例 boxs 话题的全部包围盒，按严重程度（停车 > 警告，同级距离近优先）
    //           排序，每侧最多 stop_description_max_obstacles 条；boxs 未配置/断流回退单目标。
    // 级别由各目标的【实时距离】直接判定（不跟随 stop 消抖/滞回电平）：
    //   障碍物 dist ≤ obstacle_danger_dist → 停车；≤ obstacle_warn_dist → 警告；
    //   边坡 level = DANGER → 停车；CAUTION → 警告。
    std::vector<std::string> desc_lines;

    // 单个障碍物的展示条目（坐标用于方位，dist 为旋转矩形包围盒到雷达的最近距离）
    struct DescObstacle
    {
      float near_x{0.0f};
      float near_y{0.0f};
      float dist{0.0f};
      int level_rank{0};  // 0 = 停车（更严重），1 = 警告
    };

    // 旋转矩形包围盒到雷达原点的最近点（与 cluster 的包围盒最近距离算法一致，雷达在框内时距离 0）
    const auto box_nearest = [](const box_msg::msg::Box & b, float & nx, float & ny) {
      const float hx = b.w * 0.5f;
      const float hy = b.l * 0.5f;
      const float cosr = std::cos(b.rt);
      const float sinr = std::sin(b.rt);
      // 原点在框坐标系（u=主轴, v=次轴）下 clamp 到框内，得到框上最近点
      const float cu = std::clamp(-(b.x * cosr + b.y * sinr), -hx, hx);
      const float cv = std::clamp(b.x * sinr - b.y * cosr, -hy, hy);
      nx = b.x + cu * cosr - cv * sinr;
      ny = b.y + cu * sinr + cv * cosr;
      return std::hypot(nx, ny);
    };

    const auto push_obstacles = [&](bool is_front, Source<box_msg::msg::Boxs> & src,
                                    const ObstacleWarning & fallback) {
      const bool boxs_configured =
          is_front ? !front_boxs_topic_.empty() : !rear_boxs_topic_.empty();
      const bool boxs_fresh = boxs_configured && src.seen &&
                              (this->now() - src.stamp).seconds() <= source_timeout_s_;
      if (boxs_fresh)
      {
        std::vector<DescObstacle> items;
        items.reserve(src.msg.box.size());
        for (const auto & b : src.msg.box)
        {
          DescObstacle item;
          item.dist = box_nearest(b, item.near_x, item.near_y);
          if (item.dist > static_cast<float>(obstacle_warn_dist_)) continue;
          item.level_rank = item.dist <= static_cast<float>(obstacle_danger_dist_) ? 0 : 1;
          items.push_back(item);
        }
        std::stable_sort(items.begin(), items.end(),
                         [](const DescObstacle & a, const DescObstacle & b) {
                           if (a.level_rank != b.level_rank) return a.level_rank < b.level_rank;
                           return a.dist < b.dist;
                         });
        const size_t n = std::min(items.size(), static_cast<size_t>(stop_desc_max_obstacles_));
        for (size_t i = 0; i < n; ++i)
        {
          const char *level = items[i].level_rank == 0 ? "停车" : "警告";
          desc_lines.push_back(describeLine(level,
                                            bearingName(is_front, items[i].near_x, items[i].near_y),
                                            "障碍物", items[i].dist,
                                            static_cast<float>(obstacle_warn_dist_),
                                            static_cast<float>(obstacle_danger_dist_)));
        }
        return;
      }
      // boxs 不可用（未配置 / 断流）：回退为原始告警的单目标
      if (!isThreatInRange(fallback)) return;
      const char *level =
          fallback.dist_m <= static_cast<float>(obstacle_danger_dist_) ? "停车" : "警告";
      desc_lines.push_back(describeLine(level,
                                        bearingName(is_front, fallback.obstacle_x, fallback.obstacle_y),
                                        "障碍物", fallback.dist_m,
                                        static_cast<float>(obstacle_warn_dist_),
                                        static_cast<float>(obstacle_danger_dist_)));
    };
    push_obstacles(true, front_boxs_, front_obstacle);
    push_obstacles(false, rear_boxs_, rear_obstacle);

    const auto push_edge = [&](bool is_front, const EdgeWarning & e) {
      if (e.level == EdgeWarning::LEVEL_SAFE) return;
      const char *level = (e.level == EdgeWarning::LEVEL_DANGER) ? "停车" : "警告";
      desc_lines.push_back(describeLine(level, is_front ? "前" : "后",
                                        "边坡", e.dist_to_edge_m,
                                        static_cast<float>(edge_caution_dist_),
                                        static_cast<float>(edge_danger_dist_)));
    };
    push_edge(true, front_edge);
    push_edge(false, rear_edge);

    StopCommand stop_msg;
    stop_msg.header.stamp = now;  // 契约 §4.3: 每帧填节点时钟 now()
    stop_msg.header.frame_id = frame_id_;
    if (stop)
    {
      stop_msg.stop = true;
      stop_msg.reason = reason;
      if (reason == StopCommand::REASON_EDGE_DANGER)
        stop_msg.confidence = confidenceOf(edge_out.dist_to_edge_m, edge_danger_dist_);
      else
        stop_msg.confidence = confidenceOf(obstacle_out.dist_m, obstacle_danger_dist_);
    }
    else
    {
      stop_msg.stop = false;
      stop_msg.reason = StopCommand::REASON_NONE;  // §5.1: stop=false 时必须为 REASON_NONE
      stop_msg.confidence = 0.0f;                  // §5.1: stop=false 时必须填 0.0
    }
    std::string desc_text;
    for (size_t i = 0; i < desc_lines.size(); ++i)
    {
      if (i) desc_text += " ";  // 单行输出：用空格分隔，不用换行符，避免下游按行解析/展示异常
      desc_text += desc_lines[i];
    }
    stop_msg.description = desc_text.empty() ? "正常" : desc_text;
    pub_stop_->publish(stop_msg);

    // ---- 日志 / 落盘：按来源各自独立记录触发/解除边沿（on-vehicle 调试）----
    // ① 任一来源进入停车 → 记该来源「触发」并落盘该来源对应点云；即使另一来源已在停车
    //    （总 stop 早已为 true），也照记，不错过第二个来源的触发。
    // ② 任一来源退出停车 → 记该来源「解除」；总 stop 是否仍为 true 由另一来源决定，
    //    故总解除不再单独写一行（两个来源的解除各自有独立一行）。
    // ③ 最终 stop 电平已由 stop = edge_stop || obstacle_stop 表达（任一停车即停车，二者都解除才解除）。

    // 边坡来源
    if (edge_stop != last_edge_stop_)
    {
      if (edge_stop)
      {
        const std::string side = front_edge_wins ? "front" : "rear";
        const rclcpp::Time src_stamp =
            rclcpp::Time((front_edge_wins ? front_edge : rear_edge).header.stamp);
        const float conf = confidenceOf(edge_out.dist_to_edge_m, edge_danger_dist_);
        const std::string desc = std::string(front_edge_wins ? "前方 " : "后方 ") +
                                 formatDist(edge_out.dist_to_edge_m) + " 边坡";
        std::string match_note;
        const std::string pcd_path = saveTriggerPcd(side, src_stamp, true, match_note);

        RCLCPP_WARN(this->get_logger(),
                    "边坡急停触发: %s 置信度 %.2f —— 系统侧锁存，需操作员复位",
                    desc.c_str(), conf);
        char line[640];
        std::snprintf(line, sizeof(line),
                      "边坡停车报警触发: desc=%s 置信度=%.2f 触发侧=%s 源点云stamp=%.3f 取帧=%s%s%s",
                      desc.c_str(), conf, side.c_str(), src_stamp.seconds(),
                      match_note.c_str(), pcd_path.empty() ? "" : " 点云=", pcd_path.c_str());
        logStopEvent(line);
      }
      else
      {
        RCLCPP_INFO(this->get_logger(), "边坡急停解除: stop=false");
        logStopEvent("边坡停车报警解除");
      }
      last_edge_stop_ = edge_stop;
    }

    // 障碍物来源
    if (obstacle_stop != last_obstacle_stop_)
    {
      if (obstacle_stop)
      {
        const std::string side = front_obstacle_wins ? "front" : "rear";
        const rclcpp::Time src_stamp =
            rclcpp::Time((front_obstacle_wins ? front_obstacle : rear_obstacle).header.stamp);
        const float conf = confidenceOf(obstacle_out.dist_m, obstacle_danger_dist_);
        std::string match_note;
        const std::string pcd_path = saveTriggerPcd(side, src_stamp, false, match_note);

        RCLCPP_WARN(this->get_logger(),
                    "障碍物急停触发: reason=%s (%s, 置信度 %.2f) —— 系统侧锁存，需操作员复位",
                    reasonName(obstacle_out.obstacle_type), obstacle_out.description.c_str(), conf);
        char line[640];
        std::snprintf(line, sizeof(line),
                      "障碍物停车报警触发: reason=%s desc=%s 置信度=%.2f 触发侧=%s 源点云stamp=%.3f 取帧=%s%s%s",
                      reasonName(obstacle_out.obstacle_type), obstacle_out.description.c_str(),
                      conf, side.c_str(), src_stamp.seconds(), match_note.c_str(),
                      pcd_path.empty() ? "" : " 点云=", pcd_path.c_str());
        logStopEvent(line);
      }
      else
      {
        RCLCPP_INFO(this->get_logger(), "障碍物急停解除: stop=false");
        logStopEvent("障碍物停车报警解除");
      }
      last_obstacle_stop_ = obstacle_stop;
    }

    char buf[320];
    std::snprintf(buf, sizeof(buf),
                  "融合: 运动=%s 边坡[前 %s %.1fm%s 后 %s %.1fm%s → %s %.1fm 取%s] "
                  "障碍[前 %s %.1fm%s 后 %s %.1fm%s → %s %.1fm 取%s] 急停=%s(%s)",
                  gate_->shortName(),
                  levelName(front_edge.level), front_edge.dist_to_edge_m,
                  front_edge_stale ? "/断流" : "",
                  levelName(rear_edge.level), rear_edge.dist_to_edge_m,
                  rear_edge_stale ? "/断流" : "",
                  levelName(edge_out.level), edge_out.dist_to_edge_m,
                  front_edge_wins ? "前" : "后",
                  threatName(front_obstacle), front_obstacle.dist_m,
                  front_obstacle_stale ? "/断流" : "",
                  threatName(rear_obstacle), rear_obstacle.dist_m,
                  rear_obstacle_stale ? "/断流" : "",
                  threatName(obstacle_out), obstacle_out.dist_m,
                  front_obstacle_wins ? "前" : "后",
                  stop ? "ON" : "off", reasonName(reason));
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "%s", buf);
  }

  /// 解析调试辅助的落盘目录与日志文件路径；目录不存在则创建（已存在返回 EEXIST，忽略）。
  void resolveDebugPaths()
  {
    if (pcd_save_dir_.empty())
    {
      const char *home = std::getenv("HOME");
      pcd_save_dir_ = (home && *home) ? std::string(home) + "/perception_stop_pcds"
                                      : "/tmp/perception_stop_pcds";
    }
    if (stop_log_file_.empty())
      stop_log_file_ = pcd_save_dir_ + "/stop_events.log";
    ::mkdir(pcd_save_dir_.c_str(), 0755);
  }

  /// 原始点云入环形缓冲（按 header.stamp 索引，最多保留 raw_buffer_frames_ 帧）。
  void pushRaw(std::deque<RawFrame> & buf, const sensor_msgs::msg::PointCloud2::SharedPtr & msg)
  {
    buf.push_back(RawFrame{msg, rclcpp::Time(msg->header.stamp)});
    while (buf.size() > static_cast<size_t>(raw_buffer_frames_)) {
      buf.pop_front();
    }
  }

  /// 在环形缓冲里取与目标时间戳一致的帧：优先精确匹配，回退为时间最接近的一帧。
  /// matched_dt 回填实际选中帧与目标的时间差（秒，负=早于目标，正=晚于目标）；
  /// 精确匹配时为 0.0，缓冲为空时不动。
  static sensor_msgs::msg::PointCloud2::SharedPtr pickRawFrame(
      const std::deque<RawFrame> & buf, const rclcpp::Time & target, double * matched_dt)
  {
    // 1) 精确匹配：源点云时间戳沿链路透传，正常情况下应能找到同一帧
    for (auto it = buf.rbegin(); it != buf.rend(); ++it) {
      if (it->stamp == target) {
        if (matched_dt) *matched_dt = 0.0;
        return it->cloud;
      }
    }
    // 2) 回退：时间最接近的一帧（时间戳链路异常或该帧已被移出缓冲时兜底）
    const RawFrame * best = nullptr;
    double best_dt = std::numeric_limits<double>::max();
    for (const auto & f : buf) {
      const double dt = (f.stamp - target).seconds();
      if (std::fabs(dt) < std::fabs(best_dt)) {
        best_dt = dt;
        best = &f;
      }
    }
    if (matched_dt) *matched_dt = best ? best_dt : 0.0;
    return best ? best->cloud : nullptr;
  }

  /// 把触发帧原始点云写成 PCD（障碍物/边坡各只保留一个最新文件，覆盖写）。
  /// 按触发告警透传的源点云时间戳在环形缓冲里取同一帧；
  /// match_note 回填取帧结果（精确匹配 / 最近帧兜底 / 未找到 / 写盘失败）；
  /// 成功返回绝对路径；该侧无缓冲点云或写失败时返回空串。
  std::string saveTriggerPcd(const std::string & side, const rclcpp::Time & src_stamp,
                             bool is_slope, std::string & match_note)
  {
    const auto & buf = (side == "front") ? front_raw_buf_ : rear_raw_buf_;
    double dt = 0.0;
    const auto raw = pickRawFrame(buf, src_stamp, &dt);
    if (!raw)
    {
      match_note = "未找到(缓冲为空)";
      RCLCPP_WARN(this->get_logger(),
                  "停车触发但 %s 侧原始点云缓冲为空，跳过 PCD 落盘", side.c_str());
      return "";
    }
    if (dt == 0.0)
    {
      match_note = "精确匹配";
    }
    else
    {
      // 兜底时把实际选中的那一帧时间戳与时间差一并写入日志，便于核对“接近”程度
      char nb[128];
      std::snprintf(nb, sizeof(nb), "最近帧兜底(Δ=%+.0fms, stamp=%.3f)",
                    dt * 1000.0, rclcpp::Time(raw->header.stamp).seconds());
      match_note = nb;
    }
    const std::string name = is_slope ? "slope_stop_latest.pcd" : "obstacle_stop_latest.pcd";
    const std::string path = pcd_save_dir_ + "/" + name;
    try
    {
      pcl::PCLPointCloud2 cloud;
      pcl_conversions::toPCL(*raw, cloud);
      pcl::PCDWriter writer;
      if (writer.writeBinary(path, cloud) != 0)
      {
        match_note += "，但PCD写入失败";
        RCLCPP_ERROR(this->get_logger(), "PCD 写入失败: %s", path.c_str());
        return "";
      }
    }
    catch (const std::exception & e)
    {
      match_note += "，但PCD写入异常";
      RCLCPP_ERROR(this->get_logger(), "PCD 写入异常: %s (%s)", path.c_str(), e.what());
      return "";
    }
    return path;
  }

  /// 追加一行到停车事件日志（自动带本地时间戳），并只保留最近 stop_log_max_lines_ 行。
  /// stop_log_max_lines_ ≤ 0 表示不限制（纯追加）。
  void logStopEvent(const std::string &line)
  {
    std::vector<std::string> keep_lines;
    if (stop_log_max_lines_ > 0)
    {
      std::ifstream in(stop_log_file_);
      std::string s;
      while (std::getline(in, s))
      {
        if (!s.empty()) keep_lines.push_back(s);
      }
      in.close();
      const size_t keep = stop_log_max_lines_ > 1 ? static_cast<size_t>(stop_log_max_lines_ - 1) : 0;
      if (keep_lines.size() > keep)
      {
        keep_lines.erase(
            keep_lines.begin(),
            keep_lines.begin() + static_cast<std::ptrdiff_t>(keep_lines.size() - keep));
      }
    }

    std::ofstream f(stop_log_file_,
                    stop_log_max_lines_ > 0 ? (std::ios::out | std::ios::trunc) : std::ios::app);
    if (!f.is_open())
    {
      RCLCPP_ERROR(this->get_logger(), "无法打开停车事件日志: %s", stop_log_file_.c_str());
      return;
    }
    for (const auto & old : keep_lines) f << old << "\n";
    f << localTimestamp() << " " << line << "\n";
  }

  /// 本地时间戳字符串 [YYYY-MM-DD HH:MM:SS.mmm]
  static std::string localTimestamp()
  {
    using namespace std::chrono;
    const auto now = system_clock::now();
    const auto t = system_clock::to_time_t(now);
    const auto ms = duration_cast<milliseconds>(now.time_since_epoch()).count() % 1000;
    std::tm tm{};
    localtime_r(&t, &tm);
    char buf[80];
    std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm);
    char out[96];
    std::snprintf(out, sizeof(out), "[%s.%03d]", buf, static_cast<int>(ms));
    return std::string(out);
  }

  /// 置信度 [0,1]（契约 §5.1）：由距离线性换算——危险阈值处 0.5，越近越高（0m → 1.0）。
  /// 档位本身已由检测实例按各自阈值给出，故这里不再另设置信度门槛。
  static float confidenceOf(float dist, double danger_dist)
  {
    const float ratio = 1.0f - dist / static_cast<float>(danger_dist);
    return ratio < 0.5f ? 0.5f : (ratio > 1.0f ? 1.0f : ratio);
  }

  static std::string formatDist(float dist)
  {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.1fm", static_cast<double>(dist));
    return std::string(buf);
  }

  /// description 用距离文案：整数米不带小数（1米 / 3米），否则保留 1 位小数（1.2米）。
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

  /// 车辆系方位（只保留用户要求的 6 档）：
  ///   前雷达坐标 +x=车前方、+y=车左方 → 左前 / 前 / 右前；
  ///   后雷达坐标 +x=车后方、+y=车右方（雷达自身左 = 车体右）→ 左后 / 后 / 右后。
  static const char *bearingName(bool is_front, float x, float y)
  {
    const double ang = std::atan2(static_cast<double>(y), static_cast<double>(x)) * 180.0 / M_PI;
    if (is_front)
    {
      if (ang >= 22.5 && ang < 157.5) return "左前";
      if (ang >= -157.5 && ang < -22.5) return "右前";
      return "前";
    }
    // 后雷达：雷达系「左前」= 车体「右后」，雷达系「右前」= 车体「左后」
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

  static const char *levelName(uint8_t level)
  {
    switch (level)
    {
      case EdgeWarning::LEVEL_DANGER:  return "DANGER";
      case EdgeWarning::LEVEL_CAUTION: return "CAUTION";
      default:                         return "SAFE";
    }
  }

  /// 障碍物一路的日志名（无威胁 / 类别 + 距离）
  static const char *typeName(uint8_t type)
  {
    switch (type)
    {
      case ObstacleWarning::TYPE_PERSON:  return "人员";
      case ObstacleWarning::TYPE_VEHICLE: return "车辆";
      case ObstacleWarning::TYPE_OTHER:   return "障碍物";
      default:                            return "无";
    }
  }

  static const char *threatName(const ObstacleWarning &msg)
  {
    return isThreat(msg) ? typeName(msg.obstacle_type) : "无";
  }

  /// 障碍物一路的日志名（含距离）：无威胁 → "无"，有威胁 → "类别 X.Xm"
  static std::string threatDistName(const ObstacleWarning &msg)
  {
    if (!isThreat(msg)) return "无";
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%s %.1fm", typeName(msg.obstacle_type),
                  static_cast<double>(msg.dist_m));
    return std::string(buf);
  }

  static const char *reasonName(uint8_t reason)
  {
    switch (reason)
    {
      case StopCommand::REASON_OBSTACLE_PERSON:  return "人员";
      case StopCommand::REASON_OBSTACLE_VEHICLE: return "车辆";
      case StopCommand::REASON_OBSTACLE_OTHER:   return "其他障碍物";
      case StopCommand::REASON_EDGE_DANGER:      return "边坡 DANGER";
      default:                                   return "无";
    }
  }

  rclcpp::Publisher<EdgeWarning>::SharedPtr pub_edge_;
  rclcpp::Publisher<ObstacleWarning>::SharedPtr pub_obstacle_;
  rclcpp::Publisher<StopCommand>::SharedPtr pub_stop_;
  rclcpp::Subscription<EdgeWarning>::SharedPtr sub_front_edge_, sub_rear_edge_;
  rclcpp::Subscription<ObstacleWarning>::SharedPtr sub_front_obstacle_, sub_rear_obstacle_;
  rclcpp::Subscription<Boxs>::SharedPtr sub_front_boxs_, sub_rear_boxs_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_front_raw_, sub_rear_raw_;
  std::deque<RawFrame> front_raw_buf_, rear_raw_buf_;
  int raw_buffer_frames_{10};
  int stop_log_max_lines_{10};

  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<perception_common::MotionGate> gate_;  // 仅用于日志标注运动方向

  Source<EdgeWarning> front_edge_, rear_edge_;
  Source<ObstacleWarning> front_obstacle_, rear_obstacle_;
  Source<Boxs> front_boxs_, rear_boxs_;  // description 多目标展示用（全部包围盒）
  Debounce debounce_edge_, debounce_obstacle_;

  std::string edge_topic_, obstacle_topic_, stop_topic_;
  std::string front_edge_topic_, rear_edge_topic_;
  std::string front_obstacle_topic_, rear_obstacle_topic_;
  std::string front_boxs_topic_, rear_boxs_topic_;
  int stop_desc_max_obstacles_{3};  // 每侧最多展示的障碍物条数（0 = 不展示障碍物行）
  std::string front_raw_topic_, rear_raw_topic_;
  std::string pcd_save_dir_, stop_log_file_;
  std::string frame_id_;
  double heartbeat_hz_{10.0}, source_timeout_s_{0.5};
  bool stop_on_danger_{true};
  int stop_debounce_frames_{2};        // 触发消抖：连续 N 帧新告警才置位
  int stop_release_debounce_frames_{2};  // 解除消抖：连续 N 个无危险周期才解除
  double edge_danger_dist_{0.0};      // 边坡 DANGER 阈值（米，停车阈值/confidence 换算）
  double edge_caution_dist_{0.0};     // 边坡 CAUTION 阈值（米，报警阈值，仅 description 展示）
  double obstacle_warn_dist_{0.0};    // 障碍物报警阈值（米）：原始告警 detected 只表示「检测到目标」
  double obstacle_danger_dist_{0.0};  // 障碍物急停阈值（米）
  double edge_stop_hysteresis_m_{0.2};     // 边坡急停滞回量（米），0 = 关闭滞回
  bool edge_stop_latched_{false};          // 边坡急停滞回锁存（进入危险区置位）
  double obstacle_stop_hysteresis_m_{0.5}; // 障碍物急停滞回量（米），0 = 关闭滞回
  bool obstacle_stop_latched_{false};      // 障碍物急停滞回锁存（进入危险区置位）
  bool last_edge_stop_{false};             // 上一周期边坡停车电平（按源独立记录触发/解除边沿）
  bool last_obstacle_stop_{false};         // 上一周期障碍物停车电平（按源独立记录触发/解除边沿）
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WarningFusion>());
  rclcpp::shutdown();
  return 0;
}
