/**
 * @file lidar_status_monitor_node.cpp
 * @brief 雷达数据流监测节点：订阅雷达心跳话题，周期发布数据流是否存活（std_msgs/Bool），
 *        跟踪雷达是否有数据 / 是否断流（网线断开、电源故障等）。
 *
 * 输入  ：驱动心跳话题（默认 lidar_heartbeat，std_msgs/Header，挂节点 namespace 下）
 * 输出  ：std_msgs/msg/Bool（默认话题 stream_alive）
 *         bringup 中配置为绝对话题：
 *           前雷达 /sensing/lidar/front/stream_alive
 *           后雷达 /sensing/lidar/rear/stream_alive
 *         true = 数据流正常；false = 断流或尚未收到过任何数据
 *
 * 判据  ：自上次收到心跳起，超过 timeout_s 秒未再收到 -> 断流（false）；
 *         重新收到数据 -> 正常（true）；从未收到过任何数据 -> false。
 *         状态沿（正常 -> 断流视为故障，断流 -> 正常视为恢复）会在日志中打印。
 */

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/bool.hpp>

#include <chrono>
#include <memory>
#include <string>

class LidarStatusMonitorNode : public rclcpp::Node
{
public:
  using Heartbeat = std_msgs::msg::Header;
  using StreamAlive = std_msgs::msg::Bool;

  // 内部状态机（仅用于日志沿检测），对外统一发布 Bool：true=OK，false=其它
  enum State : uint8_t
  {
    STATE_UNKNOWN = 0,
    STATE_OK = 1,
    STATE_TIMEOUT = 2
  };

  explicit LidarStatusMonitorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("lidar_status_monitor_node", options),
    has_data_(false),
    last_state_(STATE_UNKNOWN)
  {
    this->declare_parameter<std::string>("lidar_name", "lidar");
    this->declare_parameter<std::string>("input_topic", "lidar_heartbeat");
    this->declare_parameter<std::string>("status_topic", "stream_alive");
    this->declare_parameter<double>("timeout_s", 1.0);
    this->declare_parameter<double>("publish_hz", 10.0);

    this->get_parameter("lidar_name", lidar_name_);
    this->get_parameter("input_topic", input_topic_);
    this->get_parameter("status_topic", status_topic_);
    this->get_parameter("timeout_s", timeout_s_);
    this->get_parameter("publish_hz", publish_hz_);

    // 只订阅驱动每帧发布的 16 B 心跳（Header），不再接收 4.6 MB 的整帧点云：
    // 「数据流是否存活」的判断语义不变，省掉每帧点云的接收与反序列化开销。
    sub_ = this->create_subscription<Heartbeat>(
      input_topic_, rclcpp::SensorDataQoS(),
      [this](const Heartbeat::SharedPtr msg) { this->onHeartbeat(msg); });

    pub_ = this->create_publisher<StreamAlive>(status_topic_, 10);

    const double period_s = 1.0 / publish_hz_;
    timer_ = this->create_wall_timer(
      std::chrono::duration<double>(period_s),
      [this]() { this->publishStatus(); });

    RCLCPP_INFO(this->get_logger(),
      "[%s] monitoring '%s' -> '%s' (timeout=%.2fs, publish=%.1fHz)",
      lidar_name_.c_str(), input_topic_.c_str(), status_topic_.c_str(),
      timeout_s_, publish_hz_);
  }

private:
  void onHeartbeat(const Heartbeat::SharedPtr /*msg*/)
  {
    last_receive_time_ = this->now();
    if (!has_data_) {
      has_data_ = true;
      RCLCPP_INFO(this->get_logger(), "[%s] first point cloud received", lidar_name_.c_str());
    }
  }

  void publishStatus()
  {
    uint8_t state = STATE_UNKNOWN;
    double age_s = -1.0;

    if (has_data_) {
      age_s = (this->now() - last_receive_time_).seconds();
      state = (age_s > timeout_s_) ? STATE_TIMEOUT : STATE_OK;
    }

    if (state != last_state_) {
      if (state == STATE_TIMEOUT) {
        RCLCPP_WARN(this->get_logger(),
          "[%s] STREAM TIMEOUT (no data for %.2fs)", lidar_name_.c_str(), age_s);
      } else if (state == STATE_OK) {
        RCLCPP_INFO(this->get_logger(), "[%s] stream recovered", lidar_name_.c_str());
      }
      last_state_ = state;
    }

    // true = 数据流正常；false = 断流（或尚未收到过任何数据）
    StreamAlive alive;
    alive.data = (state == STATE_OK);
    pub_->publish(alive);
  }

  std::string lidar_name_;
  std::string input_topic_;
  std::string status_topic_;
  double timeout_s_{1.0};
  double publish_hz_{10.0};

  bool has_data_{false};
  uint8_t last_state_{STATE_UNKNOWN};
  rclcpp::Time last_receive_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<Heartbeat>::SharedPtr sub_;
  rclcpp::Publisher<StreamAlive>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarStatusMonitorNode>());
  rclcpp::shutdown();
  return 0;
}
