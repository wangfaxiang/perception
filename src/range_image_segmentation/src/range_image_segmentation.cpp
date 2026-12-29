/**
 * @file range_image_segmentation.cpp
 * @brief 边坡(悬崖)边缘检测 + 坡下点判定
 *
 * 将调平点云按 (水平角, 俯仰角) 投影成 cols×rows 网格图像：
 *   Rule 1: 单格内相邻两点距离差 > gap_thresh + gap_slope*range → 近侧点标记(沟壑边缘)；
 *           每列只保留 1 个沟壑点（该列最近的那个），有沟壑的列不再做 Rule 1
 *   Rule 4: 该列无沟壑时, 取该列俯仰角最大的地面点 → 边坡点(变坡点)（每列最多 1 个）
 *   坡下点判定（只分地面点/坡下点两类，见 GroundModel::isBelow）：
 *     以虚拟平面为基准的「柱面抛物面」：u - uv = k·(w-wv)²
 *     （顶点=雷达正下方地面点，沿横向拉伸，开口朝雷达 x 正方向）
 *     下半部 w_lo(u) = wv - sqrt((u-uv)/k)；点 w < w_lo(u) - tol → 坡下点
 *
 * 输入 : <lidar>/leveled_filtered_smoothed 点云 PointXYZI
 * 输出 : /<lidar_name>/ditch_cloud   (PointCloud2, intensity 60=边坡点 / 255=沟壑点)
 *        /<lidar_name>/ditch_raw     (PointCloud2, 原始边界调试：Rule1+Rule4 直接结果)
 *        /<lidar_name>/ditch_line     (MarkerArray, LINE_STRIP)
 *        /<lidar_name>/range_image    (Image, mono8, 灰度=距离)
 *        /<lidar_name>/ground_wedge_outside (PointCloud2, 坡下点, intensity 255)
 *        /<lidar_name>/virtual_ground (MarkerArray, 虚拟平地 + 柱面抛物面)
 *        ~/edge_warning_raw、~/cliff_edge_points_raw（由 warning_fusion 融合后对外发布）
 */

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <dth_messages/msg/edge_warning.hpp>
#include <autodth_perception_msgs/msg/cliff_edge_points.hpp>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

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
    // 整列都是坡下点 / 全部变坡点都在坡下时，合成「虚拟地面上、水平 1.5m」的边坡点（< 停车阈值 2.8m）
    edge_below_ring_radius_ = declare_parameter<double>("edge_below_ring_radius", 2.5);
    // 坡下边缘点后处理总开关：true=启用（坡下边坡点→沿列改取坡上点 / 整列坡下→合成虚拟地面上
    // edge_below_ring_radius 的边坡点 / 全部坡下→补一整圈），false=禁用（保留原始边坡点，不做任何替换）
    edge_below_handling_enable_ = declare_parameter<bool>("edge_below_handling_enable", true);
    cliff_min_elev_ = declare_parameter<double>("cliff_min_elev", -8.0);

    // 边缘折线滑动平均（居中窗口，自动取奇数；<=1 或 edge_smooth_enable=false 时不平滑）
    edge_smooth_enable_ = declare_parameter<bool>("edge_smooth_enable", true);
    smooth_window_ = declare_parameter<int>("smooth_window", 5);

    // 边缘折线颜色直接跟随告警等级（DANGER 红 / CAUTION 黄 / SAFE 绿），
    // 判据与原始告警共用 edge_danger_dist / edge_caution_dist，不再单独设显示阈值。
    // 边缘折线最少点数：少于该值时只发布边缘点云与告警，不绘制折线
    line_min_points_ = declare_parameter<int>("line_min_points", 5);

    // 原始边界调试输出：Rule1(沟壑) + Rule4(边坡) 算完立即输出，不做坡下后处理 / 不做
    // edge_max_range 裁剪 / 不平滑，并每帧打印点数（边坡、沟壑分开），用于核查算法本身。
    raw_edge_enable_ = declare_parameter<bool>("raw_edge_enable", true);
    raw_edge_topic_ = declare_parameter<std::string>("raw_edge_topic", prefix + "/ditch_raw");

    // 距离图像（灰度 = 距离）：把点云按 (方位角, 俯仰角) 投影成 cols×rows 的 mono8 图像，
    // 每格取该格内最近点的距离：近=亮(255)、远=暗(1)、无点=0（rviz 加 Image 显示即可看）。
    // 行 0 = 俯仰角上限(最上方)，列 0 = 方位角下限。
    range_image_enable_ = declare_parameter<bool>("range_image_enable", true);
    range_image_topic_ =
      declare_parameter<std::string>("range_image_topic", prefix + "/range_image");

    // 虚拟平地（纯 rviz 辅助显示，不参与检测）：按「雷达安装高度 + 安装角度」
    // 在雷达坐标系内画一张想象中的平地，叠在点云上看地面点是否贴合。
    //   height    : 雷达原点到地面的垂距(m)
    //   pitch/roll: 地面在雷达坐标系里的残余倾角(度)，与 lidar_leveling 同约定
    //               （R = Ry(pitch) * Rx(roll) 可把地面调到水平）
    virtual_plane_enable_ = declare_parameter<bool>("virtual_plane_enable", false);
    virtual_plane_topic_ =
      declare_parameter<std::string>("virtual_plane_topic", prefix + "/virtual_ground");
    virtual_plane_height_ = declare_parameter<double>("virtual_plane_height", 2.5);
    virtual_plane_pitch_deg_ = declare_parameter<double>("virtual_plane_pitch_deg", 0.0);
    virtual_plane_roll_deg_ = declare_parameter<double>("virtual_plane_roll_deg", 0.0);
    virtual_plane_half_x_ = declare_parameter<double>("virtual_plane_half_x", 15.0);
    virtual_plane_half_y_ = declare_parameter<double>("virtual_plane_half_y", 15.0);
    virtual_plane_alpha_ = declare_parameter<double>("virtual_plane_alpha", 0.25);
    virtual_plane_color_r_ = declare_parameter<double>("virtual_plane_color_r", 0.2);
    virtual_plane_color_g_ = declare_parameter<double>("virtual_plane_color_g", 0.6);
    virtual_plane_color_b_ = declare_parameter<double>("virtual_plane_color_b", 1.0);

    // 坡下点判定（判据见 GroundModel）：「柱面抛物面」以下 → 坡下点
    //   局部系：u = 沿平面内 x（base.u）距雷达垂足的距离，w = 高于虚拟平面的高度
    //   抛物面：u - u_vtx = k·(w - w_vtx)²（k>0 → 开口朝 +u）；顶点默认 (0,0) → 虚拟平面上雷达正下方地面点
    //   下半部（w ≤ w_vtx）：w_lo(u) = w_vtx - sqrt((u - u_vtx)/k)
    //   判据：点 w < w_lo(u) - tol → 坡下点；否则地面点
    //   （u ≤ u_vtx 即顶点后方：水平视场 120° 内不会出现，按地面点处理）
    below_points_enable_ = declare_parameter<bool>("below_points_enable", true);
    quadric_k_ = declare_parameter<double>("quadric_k", 20.0);              // 开口系数 u=k·w²（越大开口越小、允许深度越浅）
    quadric_vertex_w_ = declare_parameter<double>("quadric_vertex_w", 0.0); // 顶点高度（相对虚拟平面 m）
    quadric_vertex_u_ = declare_parameter<double>("quadric_vertex_u", 0.0); // 顶点沿 u 偏移（距雷达垂足 m）
    quadric_tolerance_ = declare_parameter<double>("quadric_tolerance", 0.0);  // 额外容差(m)：低于下半部曲面超过该值才判坡下
    quadric_alpha_ = declare_parameter<double>("quadric_alpha", 0.25);      // rviz 网格透明度
    // 坡下点云话题（名字沿用旧名，避免改 rviz 配置）
    below_points_topic_ = declare_parameter<std::string>(
      "below_points_topic", prefix + "/ground_wedge_outside");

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
    // 距离图像（灰度=距离，mono8）：每帧随点云发布
    pub_range_image_ = create_publisher<sensor_msgs::msg::Image>(
      range_image_topic_, rclcpp::QoS(10));
    // 虚拟平地：同样 transient_local，并额外 1Hz 重发（rviz 后加显示也能看到）；
    // 参数在回调里现取，可用 ros2 param set 在线微调高度/角度/透明度（1s 内生效）。
    pub_virtual_plane_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      virtual_plane_topic_, rclcpp::QoS(1).transient_local());
    virtual_plane_timer_ = create_wall_timer(
      std::chrono::seconds(1),
      std::bind(&RangeImageSegmentation::publishVirtualPlane, this));
    // 坡下点云：reliable QoS，rviz 默认可收到
    pub_below_points_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      below_points_topic_, rclcpp::QoS(10));
    // 原始边界（Rule1+Rule4 直接结果，调试用）
    pub_raw_edge_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      raw_edge_topic_, rclcpp::QoS(10));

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
    RCLCPP_INFO(get_logger(), "边缘折线最少点数: %d（少于该值不绘制折线）", line_min_points_);
    RCLCPP_INFO(get_logger(), "坡下边缘点处理: %s（改取坡上点/整圈补点 半径=%.2fm；需 below_points_enable 也开）",
                edge_below_handling_enable_ ? "on" : "off", edge_below_ring_radius_);
    RCLCPP_INFO(get_logger(), "原始边界调试输出（Rule1+Rule4 后直接发，不后处理/不裁剪/不平滑）: %s（topic=%s，每帧打印点数）",
                raw_edge_enable_ ? "on" : "off", raw_edge_topic_.c_str());
    RCLCPP_INFO(get_logger(), "距离图像: %s（topic=%s, %d×%d mono8, 灰度=距离 近亮远暗, 无点=0）",
                range_image_enable_ ? "on" : "off", range_image_topic_.c_str(), cols_, rows_);
    RCLCPP_INFO(get_logger(), "虚拟平地: %s（height=%.2fm, pitch=%.2f°, roll=%.2f°, "
                "half=%.1f×%.1fm, alpha=%.2f）",
                virtual_plane_enable_ ? "on" : "off", virtual_plane_height_,
                virtual_plane_pitch_deg_, virtual_plane_roll_deg_,
                virtual_plane_half_x_, virtual_plane_half_y_, virtual_plane_alpha_);
    RCLCPP_INFO(get_logger(),
                "坡下点判定: %s（topic=%s，坡下点 intensity 255；只分地面点/坡下点两类）",
                below_points_enable_ ? "on" : "off", below_points_topic_.c_str());
    RCLCPP_INFO(get_logger(),
                "坡下点判据: 柱面抛物面下半部以下 → 坡下点：u - uv = k·(w - wv)²，k=%.2f, uv=%.2f m, wv=%+.2f m, "
                "容差 %.2f m（u 沿平面内 x / 以雷达垂足为 0；w=高于虚拟平面的高度；wv=0 → 顶点=虚拟平面上雷达正下方地面点）"
                "；w_lo(u)=wv-sqrt((u-uv)/k)，点 w<w_lo-tol → 坡下点",
                quadric_k_, quadric_vertex_u_, quadric_vertex_w_, quadric_tolerance_);

    // 清理旧版本遗留的 virtual_wedge（三张倾斜平面）Marker：rviz 里可能还显示着上一版发的
    {
      visualization_msgs::msg::MarkerArray stale;
      std_msgs::msg::Header h;
      h.stamp = this->now();
      h.frame_id = frame_id_;
      stale.markers.push_back(makeDeleteAllMarker(h, "virtual_wedge"));
      pub_virtual_plane_->publish(stale);
    }
    // 发布水平角/俯仰角分割网格到 rviz（静态，发布一次即可）
    publishGrid();
    // 立即发一次虚拟平地（+柱面抛物面）（之后由 1Hz 定时器续发）
    publishVirtualPlane();
  }

private:
  // 每个格子存 (距离, 全局点 id)
  using Cell = std::vector<std::pair<float, int>>;

  // ---- 平面几何工具：pitch/roll 与 lidar_leveling 同约定（R = Ry(pitch)*Rx(roll) 可把地面调平）----
  struct PlaneBasis
  {
    double nx, ny, nz;   // 法向（指向"上"，单位向量）：n = R^T e_z = (-sin p, cos p sin r, cos p cos r)
    double ux, uy, uz;   // 面内基（调平后 x 向）        ：u = R^T e_x = (cos p, sin p sin r, sin p cos r)
    double vx, vy, vz;   // 面内基（调平后 y 向）        ：v = R^T e_y = (0, cos r, -sin r)
  };

  static PlaneBasis planeBasis(double pitch_deg, double roll_deg)
  {
    const double sp = std::sin(pitch_deg * kPi / 180.0);
    const double cp = std::cos(pitch_deg * kPi / 180.0);
    const double sr = std::sin(roll_deg * kPi / 180.0);
    const double cr = std::cos(roll_deg * kPi / 180.0);
    return PlaneBasis{-sp, cp * sr, cp * cr,
                      cp, sp * sr, sp * cr,
                      0.0, cr, -sr};
  }

  static geometry_msgs::msg::Point makePoint(double x, double y, double z)
  {
    geometry_msgs::msg::Point p;
    p.x = x;
    p.y = y;
    p.z = z;
    return p;
  }

  // 清除某个命名空间下全部 Marker 的 Marker
  static visualization_msgs::msg::Marker makeDeleteAllMarker(
    const std_msgs::msg::Header & header, const std::string & ns)
  {
    visualization_msgs::msg::Marker m;
    m.header = header;
    m.ns = ns;
    m.action = visualization_msgs::msg::Marker::DELETEALL;
    return m;
  }

  // 生成一张以 c 为中心、沿 u/v 展开 half_x/half_y 的矩形平面
  // （TRIANGLE_LIST，正反两面各一遍，避免 rviz 背面剔除时从另一侧看不到）
  static visualization_msgs::msg::Marker makeQuadMarker(
    const std_msgs::msg::Header & header, const std::string & ns, int id,
    const geometry_msgs::msg::Point & c,
    const geometry_msgs::msg::Point & u, const geometry_msgs::msg::Point & v,
    double half_x, double half_y,
    float r, float g, float b, float a)
  {
    auto corner = [&](double su, double sv) {
      geometry_msgs::msg::Point q;
      q.x = c.x + su * half_x * u.x + sv * half_y * v.x;
      q.y = c.y + su * half_x * u.y + sv * half_y * v.y;
      q.z = c.z + su * half_x * u.z + sv * half_y * v.z;
      return q;
    };
    const geometry_msgs::msg::Point p00 = corner(-1.0, -1.0);
    const geometry_msgs::msg::Point p10 = corner(+1.0, -1.0);
    const geometry_msgs::msg::Point p11 = corner(+1.0, +1.0);
    const geometry_msgs::msg::Point p01 = corner(-1.0, +1.0);

    visualization_msgs::msg::Marker m;
    m.header = header;
    m.ns = ns;
    m.id = id;
    m.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.scale.x = m.scale.y = m.scale.z = 1.0;
    m.color.r = r;
    m.color.g = g;
    m.color.b = b;
    m.color.a = a;
    m.points = {p00, p10, p11, p00, p11, p01,
                p00, p11, p10, p00, p01, p11};
    return m;
  }

  // 坡下点判定几何（参数每帧现取，可用 ros2 param set 在线微调）：
  //   虚拟平面：n·p = -vp_height（n = planeBasis(pitch, roll)，与 lidar_leveling 同约定）
  //   判据（只分地面点 / 坡下点两类）：柱面抛物面（沿横向 v 拉伸，开口朝 +u 即雷达 x 正方向）
  //     u - q_uv = k·(w - q_wv)²；局部原点 q0 = 虚拟平面上雷达垂足；
  //     u = 沿 base.u（雷达 x）距 q0 的距离，w = 高于虚拟平面的高度
  //     下半部 w_lo(u) = q_wv - sqrt((u - q_uv)/k)；点 w < w_lo(u) - q_tol → 坡下点
  struct GroundModel
  {
    bool enable = false;                       // 坡下点判定总开关
    double vp_height = 0.0;                    // 虚拟平面方程：n·p = -vp_height
    double pitch_deg = 0.0, roll_deg = 0.0;    // 虚拟平面倾角（仅日志用）
    PlaneBasis base{};                         // 虚拟平面基：n 指向上，u 纵向(x)，v 横向(y)
    double q_k = 20.0;                         // 开口系数（u = k·w²）
    double q_wv = 0.0;                         // 顶点高度（相对虚拟平面，m）
    double q_uv = 0.0;                         // 顶点沿 u 偏移（距雷达垂足，m）
    double q_tol = 0.0;                        // 额外容差(m)
    double quadric_alpha = 0.25;               // rviz 网格透明度
    double q0x = 0.0, q0y = 0.0, q0z = 0.0;    // 局部原点：虚拟平面上雷达垂足

    // 点 p 在虚拟平面局部系内的坐标：u = 沿 base.u（雷达 x 方向）距 q0 的距离，w = 高于虚拟平面的高度
    void localUW(double x, double y, double z, double & u, double & w) const
    {
      const double dx = x - q0x, dy = y - q0y, dz = z - q0z;
      u = base.ux * dx + base.uy * dy + base.uz * dz;
      w = base.nx * x + base.ny * y + base.nz * z + vp_height;
    }

    // 坡下点判定：true = 坡下点，false = 地面点
    bool isBelow(double x, double y, double z) const
    {
      double u = 0.0, w = 0.0;
      localUW(x, y, z, u, w);
      const double du = u - q_uv;
      if (du <= 0.0) {
        return false;   // 顶点后方（水平视场 120° 内不会出现）→ 按地面点
      }
      const double depth = q_k > 0.0 ? std::sqrt(du / q_k) : 0.0;   // 下半部相对顶点往下的深度
      return w < (q_wv - depth - q_tol);   // 在下半部曲面以下 → 坡下点
    }
  };

  // 每帧现取参数（支持 ros2 param set 在线微调）
  GroundModel loadGroundModel()
  {
    GroundModel g;
    double pitch_deg = virtual_plane_pitch_deg_, roll_deg = virtual_plane_roll_deg_;
    g.enable = below_points_enable_;
    this->get_parameter("below_points_enable", g.enable);
    this->get_parameter("virtual_plane_pitch_deg", pitch_deg);
    this->get_parameter("virtual_plane_roll_deg", roll_deg);
    this->get_parameter("virtual_plane_height", g.vp_height);
    this->get_parameter("quadric_k", g.q_k);
    this->get_parameter("quadric_vertex_w", g.q_wv);
    this->get_parameter("quadric_vertex_u", g.q_uv);
    this->get_parameter("quadric_tolerance", g.q_tol);
    this->get_parameter("quadric_alpha", g.quadric_alpha);
    g.pitch_deg = pitch_deg;
    g.roll_deg = roll_deg;
    g.base = planeBasis(pitch_deg, roll_deg);
    // 局部原点 q0：虚拟平面上雷达垂足 -vp_height·n
    g.q0x = -g.vp_height * g.base.nx;
    g.q0y = -g.vp_height * g.base.ny;
    g.q0z = -g.vp_height * g.base.nz;
    return g;
  }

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

    // 距离上下限每帧现取（declare_parameter 只在启动时取一次，支持 ros2 param set 在线微调）
    this->get_parameter("max_range", max_range_);
    this->get_parameter("min_range", min_range_);

    // ---- 坡下点云（只分地面点 / 坡下点）→ rviz 可视化 ----
    publishBelowPoints(msg->header, cloud);

    const int cell_count = cols_ * rows_;
    std::vector<Cell> cells(cell_count);
    std::vector<pcl::PointXYZI> points;   // 全局点表, 下标即 id
    std::vector<int> point_cell;          // 每个点所属格子 index
    points.reserve(cloud.size());
    point_cell.reserve(cloud.size());
    // 距离图像每个格子的最近距离（0 = 无点；真实距离必然 > min_range_ > 0）
    std::vector<float> cell_range;
    if (range_image_enable_) {
      cell_range.assign(cell_count, 0.0f);
    }

    // 投影: (方位角, 俯仰角) -> (col, row)
    for (const auto & p : cloud.points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        continue;
      }
      const float range = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
      if (range < min_range_ || range > max_range_) {
        continue;   // 距离上下限过滤（min_range / max_range）
      }

      const double azimuth = std::atan2(p.y, p.x) * 180.0 / kPi;
      const double elevation = std::asin(p.z / range) * 180.0 / kPi;
      if (azimuth < horiz_min_ || azimuth > horiz_max_) {
        // continue;   // 水平角越界
      }
      if (elevation < vert_min_ || elevation > vert_max_) {
        // continue;   // 俯仰角越界
      }

      // row: 上=vert_max, 下=vert_min
      int col = static_cast<int>((azimuth - horiz_min_) / (horiz_max_ - horiz_min_) * cols_);
      int row = static_cast<int>((vert_max_ - elevation) / (vert_max_ - vert_min_) * rows_);
      col = std::clamp(col, 0, cols_ - 1);
      row = std::clamp(row, 0, rows_ - 1);

      const int id = static_cast<int>(points.size());
      points.push_back(p);
      point_cell.push_back(row * cols_ + col);
      cells[row * cols_ + col].emplace_back(range, id);
      if (range_image_enable_) {
        float & cur = cell_range[row * cols_ + col];
        if (cur == 0.0f || range < cur) {
          cur = range;   // 同格多点取最近（距离图像取最新/最近表面）
        }
      }
    }

    // 距离图像（灰度=距离）→ 图像话题
    if (range_image_enable_) {
      publishRangeImage(msg->header, cell_range);
    }

    std::vector<uint8_t> flagged(points.size(), 0);
    std::vector<uint8_t> is_cliff(points.size(), 0);
    std::vector<uint8_t> col_has_ditch(cols_, 0);

    // 【临时·调试】不做「每列最多 1 个沟壑点」的过滤：Rule1 的所有断点近侧点全部输出
    // （原逻辑保留在下方注释里，恢复时打开即可）
    // 每列最多保留 1 个沟壑点：先在每列里挑出最近的沟壑候选（距离最小、风险最大），
    // 再统一打标记（同一列有沟壑点就不再参与 Rule4 选边坡点）
    // std::vector<int> ditch_id(cols_, -1);
    // std::vector<float> ditch_range(cols_, std::numeric_limits<float>::max());

    // 在已按距离升序的序列里找相邻断点, 近侧点标记为沟壑点
    // 阈值随距离线性放大：远处地面点因角分辨率导致的自然间距更大，固定阈值会误判
    auto detectGaps = [&](const Cell & sorted) {
      for (size_t i = 0; i + 1 < sorted.size(); ++i) {
        const float range = sorted[i].first;
        const double gap_thresh = gap_thresh_ + gap_slope_ * range;  // 距离自适应
        if (sorted[i + 1].first - sorted[i].first > gap_thresh) {
          const int id = sorted[i].second;
          flagged[id] = 1;
          col_has_ditch[point_cell[id] % cols_] = 1;
          // 调试：不做每列 1 个的限制
          // const int c = point_cell[id] % cols_;
          // if (range < ditch_range[c]) {   // 每列只留最近的一个
          //   ditch_range[c] = range;
          //   ditch_id[c] = id;
          // }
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
    // 调试：不做每列 1 个的限制
    // 每列落定唯一的沟壑点
    // for (int c = 0; c < cols_; ++c) {
    //   if (ditch_id[c] < 0) {
    //     continue;
    //   }
    //   flagged[ditch_id[c]] = 1;
    //   col_has_ditch[c] = 1;
    // }

    // Rule 4: 无沟壑的列, 取该列俯仰角最大的地面点作为边坡点(变坡点)。
    //   仰角过滤逐点做：仰角 > cliff_min_elev 的点(障碍物/悬空物/远处近水平误判)不参与选点；
    //   下坡地形中坡顶=该列地面俯仰角峰值, 取仰角最大点即最外侧变坡点。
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
            // continue;  // 跳过障碍物/悬空/远处近水平点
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

    // ---- 原始边界调试输出：Rule1(沟壑)+Rule4(边坡) 的直接结果（未做任何后处理/裁剪）----
    if (raw_edge_enable_) {
      publishRawEdge(msg->header, points, flagged, is_cliff);
    }

    // ---- 坡下边坡点后处理（沿列改取坡上点 / 合成虚拟地面圈）----
    const GroundModel gm = loadGroundModel();
    bool below_handling_enable = edge_below_handling_enable_;
    this->get_parameter("edge_below_handling_enable", below_handling_enable);
    if (gm.enable && below_handling_enable) {
      handleBelowCliffPoints(gm, cells, points, flagged, is_cliff, point_cell);
    }

    publish(msg->header, points, flagged, is_cliff);
  }

  // ---- 坡下边坡点后处理 ----
  // 下坡/缓坡地形时，坡面点的俯仰角可能高于坡顶（坡顶越远俯仰角越低），
  // Rule 4 的「俯仰角最大点」会选到坡面（坡下点）上，距离系统性偏大；对落在坡下的边坡点：
  //   ① 沿同一方位列由远及近找第一个坡上候选点（仰角 <= cliff_min_elev 且非坡下）替换；
  //   ② 该列整列都是坡下点（找不到候选）→ 丢弃原坡下点，该列边坡点固定为「虚拟地面上、
  //      水平距离 edge_below_ring_radius」的合成点（默认 2.5m < 停车阈值 2.8m → DANGER/停车）；
  //   ③ 所有变坡点全落在坡下（该侧没有坡上边坡点）→ 补齐一整圈（全部方位列）合成点。
  // edge_below_ring_radius <= 0 时退回旧行为（保留原坡下点）。
  void handleBelowCliffPoints(const GroundModel & gm,
                              const std::vector<Cell> & cells,
                              std::vector<pcl::PointXYZI> & points,
                              std::vector<uint8_t> & flagged,
                              std::vector<uint8_t> & is_cliff,
                              const std::vector<int> & point_cell)
  {
    double ring_radius = edge_below_ring_radius_;
    this->get_parameter("edge_below_ring_radius", ring_radius);
    // 虚拟地面（合成边坡点要落在它上面）：平面过 -height*n，即 n·p = -height
    double vp_height = virtual_plane_height_, vp_pitch = virtual_plane_pitch_deg_,
           vp_roll = virtual_plane_roll_deg_;
    this->get_parameter("virtual_plane_height", vp_height);
    this->get_parameter("virtual_plane_pitch_deg", vp_pitch);
    this->get_parameter("virtual_plane_roll_deg", vp_roll);
    const PlaneBasis vp = planeBasis(vp_pitch, vp_roll);
    // 第 c 个方位列、水平距离 ring_radius、落在虚拟地面上的合成边坡点
    auto makeRingPoint = [&](int c, float intensity) {
      const double az = (horiz_min_ +
        (c + 0.5) * (horiz_max_ - horiz_min_) / cols_) * kPi / 180.0;
      const double x = ring_radius * std::cos(az);
      const double y = ring_radius * std::sin(az);
      const double z = (-vp_height - vp.nx * x - vp.ny * y) / vp.nz;  // 落到虚拟地面上
      pcl::PointXYZI q;
      q.x = static_cast<float>(x);
      q.y = static_cast<float>(y);
      q.z = static_cast<float>(z);
      q.intensity = intensity;
      return q;
    };

    int replaced = 0, ring_cols = 0, keep_below = 0, ring_all = 0;
    size_t flagged_total = 0, flagged_above = 0;   // flagged_total：全部变坡点；flagged_above：其中「非坡下」的
    std::vector<uint8_t> col_ring_done(cols_, 0);  // 每个方位列最多合成 1 个边坡点
    std::vector<pcl::PointXYZI> ring_pts;
    for (size_t id = 0; id < points.size(); ++id) {
      if (!flagged[id]) {
        continue;
      }
      ++flagged_total;
      const auto & p = points[id];
      if (!gm.isBelow(p.x, p.y, p.z)) {
        ++flagged_above;   // 还有坡上的变坡点
        continue;
      }
      const int c = point_cell[id] % cols_;
      int best_id = -1;
      double best_range = -1.0;
      for (int r = 0; r < rows_; ++r) {
        for (const auto & entry : cells[r * cols_ + c]) {
          if (entry.first <= best_range) {
            continue;  // 只要比已找到的更远的候选（由远及近取第一个）
          }
          const auto & q = points[entry.second];
          const double elevation = std::asin(q.z / entry.first) * 180.0 / kPi;
          if (elevation > cliff_min_elev_) {
            // continue;  // 与 Rule 4 同一候选集
          }
          if (gm.isBelow(q.x, q.y, q.z)) {
            continue;  // 只要坡上点（非坡下点）
          }
          best_range = entry.first;
          best_id = entry.second;
        }
      }
      if (best_id >= 0) {
        const uint8_t keep_cliff = is_cliff[id];
        flagged[id] = 0;
        is_cliff[id] = 0;
        flagged[best_id] = 1;
        is_cliff[best_id] = keep_cliff;
        ++flagged_above;   // 已改成坡上点，不再算「全落在坡下」
        ++replaced;
      } else if (ring_radius > 0.0) {
        // 该列整列都是坡下点 → 丢弃原坡下点，该列边坡点固定为虚拟地面上的合成点
        flagged[id] = 0;
        is_cliff[id] = 0;
        if (!col_ring_done[c]) {
          col_ring_done[c] = 1;
          ring_pts.push_back(makeRingPoint(c, p.intensity));
          ++ring_cols;
        }
      } else {
        ++keep_below;
      }
    }
    // 所有变坡点全落在坡下（该侧没有坡上边坡点）→ 补成一整圈（全部方位列）
    if (ring_radius > 0.0 && flagged_total > 0 && flagged_above == 0) {
      for (int c = 0; c < cols_; ++c) {
        if (col_ring_done[c]) {
          continue;
        }
        col_ring_done[c] = 1;
        ring_pts.push_back(makeRingPoint(c, 60.0f));
        ++ring_all;
      }
    }
    // 合成点追加到本帧点表（publish() 按 flagged 输出边缘点云 / 告警距离）
    for (const auto & q : ring_pts) {
      points.push_back(q);
      flagged.push_back(1);
      is_cliff.push_back(1);
    }
    if (replaced > 0 || ring_cols > 0 || keep_below > 0) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
        "边坡点在坡下：%d 个点沿方位改取坡上点（由远及近第一个非坡下点），"
        "%d 个方位整列坡下→该列边坡点固定为 %.2fm 虚拟地面点，"
        "整圈补点 %d 个（全部变坡点都在坡下时），%d 个点保留原坡下点",
        replaced, ring_cols, ring_radius, ring_all, keep_below);
    }
  }

  // 原始边界（Rule1 沟壑 + Rule4 边坡 的直接结果）：不做坡下后处理、不做 edge_max_range 裁剪、
  // 不平滑，直接输出到 raw_edge_topic_，并打印本帧点数（边坡 60 / 沟壑 255）。调试用。
  void publishRawEdge(const std_msgs::msg::Header & header,
                      const std::vector<pcl::PointXYZI> & points,
                      const std::vector<uint8_t> & flagged,
                      const std::vector<uint8_t> & is_cliff)
  {
    pcl::PointCloud<pcl::PointXYZI> raw;
    size_t n_cliff = 0, n_ditch = 0;
    double min_hdist = std::numeric_limits<double>::max();
    for (size_t id = 0; id < points.size(); ++id) {
      if (!flagged[id]) {
        continue;
      }
      pcl::PointXYZI p = points[id];
      if (is_cliff[id]) {
        p.intensity = 60.0f;
        ++n_cliff;
      } else {
        p.intensity = 255.0f;
        ++n_ditch;
      }
      min_hdist = std::min(min_hdist, static_cast<double>(std::hypot(p.x, p.y)));
      raw.push_back(p);
    }
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(raw, msg);
    msg.header = header;
    pub_raw_edge_->publish(msg);

    if (raw.empty()) {
      // RCLCPP_INFO(get_logger(), "原始边界[%s]: 0 点", lidar_name_.c_str());
    } else {
      // RCLCPP_INFO(get_logger(), "原始边界[%s]: 共 %zu 点（边坡 %zu / 沟壑 %zu），最近水平距离 %.2f m",
      //             lidar_name_.c_str(), raw.size(), n_cliff, n_ditch, min_hdist);
    }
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

  // 距离图像（灰度 = 距离）：按 (方位角, 俯仰角) 投影到 cols_×rows_ 网格，每格取最近点的距离。
  // 灰度映射：min_range_ → 255（亮，近）、max_range_ → 1（暗，远）、无点 → 0。
  // 行 0 = 俯仰角上限 vert_max_（最上方），列 0 = 方位角下限 horiz_min_。
  void publishRangeImage(const std_msgs::msg::Header & header,
                         const std::vector<float> & cell_range)
  {
    if (!pub_range_image_ ||
        cell_range.size() != static_cast<size_t>(cols_) * static_cast<size_t>(rows_)) {
      return;
    }
    sensor_msgs::msg::Image img;
    img.header = header;
    img.encoding = "mono8";
    img.height = static_cast<uint32_t>(rows_);
    img.width = static_cast<uint32_t>(cols_);
    img.is_bigendian = 0;
    img.step = static_cast<uint32_t>(cols_);
    img.data.assign(static_cast<size_t>(cols_) * static_cast<size_t>(rows_), 0);
    const double span = std::max(1e-3, max_range_ - min_range_);
    for (size_t i = 0; i < cell_range.size(); ++i) {
      const float r = cell_range[i];
      if (r <= 0.0f) {
        continue;   // 无点 → 0（黑）
      }
      const double t = std::clamp((static_cast<double>(r) - min_range_) / span, 0.0, 1.0);
      img.data[i] = static_cast<uint8_t>(std::lround(255.0 - 254.0 * t));  // 近亮远暗，有效值 1..255
    }
    pub_range_image_->publish(img);
  }

  // 发布虚拟平地 / 柱面抛物面到 rviz（统一发到 virtual_plane_topic_）：
  //   ns=virtual_ground ：虚拟平地（安装高度+倾角，过垂足 -height*n）+ 边框线
  //   ns=virtual_quadric：坡下点判据的柱面抛物面网格（u - uv = k·(w-wv)²，沿横向拉伸，开口 +x）
  //                       id0 = 下半部（判据边界）/ id1 = 上半部（仅显示）
  // 每次现取参数：支持 ros2 param set 在线微调（1 Hz 生效）。
  void publishVirtualPlane()
  {
    if (!pub_virtual_plane_) {
      return;
    }
    bool enable = virtual_plane_enable_;
    double height = virtual_plane_height_, pitch_deg = virtual_plane_pitch_deg_,
           roll_deg = virtual_plane_roll_deg_;
    double half_x = virtual_plane_half_x_, half_y = virtual_plane_half_y_;
    double alpha = virtual_plane_alpha_;
    double col_r = virtual_plane_color_r_, col_g = virtual_plane_color_g_,
           col_b = virtual_plane_color_b_;
    this->get_parameter("virtual_plane_enable", enable);
    this->get_parameter("virtual_plane_height", height);
    this->get_parameter("virtual_plane_pitch_deg", pitch_deg);
    this->get_parameter("virtual_plane_roll_deg", roll_deg);
    this->get_parameter("virtual_plane_half_x", half_x);
    this->get_parameter("virtual_plane_half_y", half_y);
    this->get_parameter("virtual_plane_alpha", alpha);
    this->get_parameter("virtual_plane_color_r", col_r);
    this->get_parameter("virtual_plane_color_g", col_g);
    this->get_parameter("virtual_plane_color_b", col_b);
    const GroundModel wg = loadGroundModel();   // 坡下点判据参数（柱面抛物面），每帧现取
    const bool below_enable = wg.enable;

    visualization_msgs::msg::MarkerArray array;
    std_msgs::msg::Header header;
    header.stamp = this->now();
    header.frame_id = frame_id_;

    if (!enable && !below_enable) {
      // 全关：清一次后不再发
      if (virtual_plane_published_ || quadric_published_) {
        array.markers.push_back(makeDeleteAllMarker(header, "virtual_ground"));
        array.markers.push_back(makeDeleteAllMarker(header, "virtual_quadric"));
        pub_virtual_plane_->publish(array);
        virtual_plane_published_ = false;
        quadric_published_ = false;
      }
      return;
    }

    if (enable) {
      const PlaneBasis b = planeBasis(pitch_deg, roll_deg);
      // 垂足（平面上离雷达原点最近的点）：-height * n
      const geometry_msgs::msg::Point c =
        makePoint(-height * b.nx, -height * b.ny, -height * b.nz);
      const geometry_msgs::msg::Point u = makePoint(b.ux, b.uy, b.uz);
      const geometry_msgs::msg::Point v = makePoint(b.vx, b.vy, b.vz);
      array.markers.push_back(makeQuadMarker(
        header, "virtual_ground", 0, c, u, v, half_x, half_y,
        static_cast<float>(col_r), static_cast<float>(col_g),
        static_cast<float>(col_b), static_cast<float>(alpha)));

      // 边框线（便于看清平面边界与倾斜方向）
      auto corner = [&](double su, double sv) {
        geometry_msgs::msg::Point q;
        q.x = c.x + su * half_x * u.x + sv * half_y * v.x;
        q.y = c.y + su * half_x * u.y + sv * half_y * v.y;
        q.z = c.z + su * half_x * u.z + sv * half_y * v.z;
        return q;
      };
      visualization_msgs::msg::Marker border;
      border.header = header;
      border.ns = "virtual_ground";
      border.id = 1;
      border.type = visualization_msgs::msg::Marker::LINE_STRIP;
      border.action = visualization_msgs::msg::Marker::ADD;
      border.pose.orientation.w = 1.0;
      border.scale.x = 0.05;
      border.color.r = static_cast<float>(col_r);
      border.color.g = static_cast<float>(col_g);
      border.color.b = static_cast<float>(col_b);
      border.color.a = 1.0f;
      border.points = {corner(-1.0, -1.0), corner(+1.0, -1.0),
                       corner(+1.0, +1.0), corner(-1.0, +1.0), corner(-1.0, -1.0)};
      array.markers.push_back(border);
    } else if (virtual_plane_published_) {
      array.markers.push_back(makeDeleteAllMarker(header, "virtual_ground"));
    }

    if (below_enable) {
      // 坡下点判据的柱面抛物面（ns=virtual_quadric）：u - q_uv = k·(w - q_wv)²，沿横向 v 拉伸，开口朝 +x
      //   id0 = 下半部（w ≤ wv，判据边界：其下 = 坡下点）；id1 = 上半部（对称，仅显示）
      //   网格：du（沿 u，0..half_x）× v（±half_y），w = wv ± sqrt(du/k)
      const float cr = static_cast<float>(col_r), cg = static_cast<float>(col_g),
                  cb = static_cast<float>(col_b);
      const float ca = static_cast<float>(wg.quadric_alpha);
      constexpr int kNu = 30, kNv = 24;   // u / v 方向网格段数
      auto addSheet = [&](int id, double sign) {
        std::vector<geometry_msgs::msg::Point> pts((kNu + 1) * (kNv + 1));
        for (int i = 0; i <= kNu; ++i) {
          const double du = half_x * i / kNu;   // 距顶点沿 u 的距离
          const double depth = wg.q_k > 0.0 ? std::sqrt(du / wg.q_k) : 0.0;
          const double ww = wg.q_wv + sign * depth;
          const double uu = wg.q_uv + du;
          for (int j = 0; j <= kNv; ++j) {
            const double vv = -half_y + 2.0 * half_y * j / kNv;
            auto & p = pts[i * (kNv + 1) + j];
            p.x = wg.q0x + uu * wg.base.ux + vv * wg.base.vx + ww * wg.base.nx;
            p.y = wg.q0y + uu * wg.base.uy + vv * wg.base.vy + ww * wg.base.ny;
            p.z = wg.q0z + uu * wg.base.uz + vv * wg.base.vz + ww * wg.base.nz;
          }
        }
        auto at = [&](int i, int j) -> const geometry_msgs::msg::Point & {
          return pts[i * (kNv + 1) + j];
        };
        visualization_msgs::msg::Marker mesh;
        mesh.header = header;
        mesh.ns = "virtual_quadric";
        mesh.id = id;
        mesh.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
        mesh.action = visualization_msgs::msg::Marker::ADD;
        mesh.pose.orientation.w = 1.0;
        mesh.scale.x = mesh.scale.y = mesh.scale.z = 1.0;
        mesh.color.r = cr;
        mesh.color.g = cg;
        mesh.color.b = cb;
        mesh.color.a = ca;
        mesh.points.reserve(static_cast<size_t>(kNu) * kNv * 12);
        for (int i = 0; i < kNu; ++i) {
          for (int j = 0; j < kNv; ++j) {
            mesh.points.push_back(at(i, j));
            mesh.points.push_back(at(i + 1, j));
            mesh.points.push_back(at(i + 1, j + 1));
            mesh.points.push_back(at(i, j));
            mesh.points.push_back(at(i + 1, j + 1));
            mesh.points.push_back(at(i, j + 1));
            // 反向的三角形（双面显示，避免背面剔除）
            mesh.points.push_back(at(i, j));
            mesh.points.push_back(at(i + 1, j + 1));
            mesh.points.push_back(at(i + 1, j));
            mesh.points.push_back(at(i, j));
            mesh.points.push_back(at(i, j + 1));
            mesh.points.push_back(at(i + 1, j + 1));
          }
        }
        array.markers.push_back(mesh);
      };
      addSheet(0, -1.0);   // 下半部：判据边界（曲面以下 = 坡下点）
      addSheet(1, +1.0);   // 上半部：对称面，仅显示
    } else if (quadric_published_) {
      array.markers.push_back(makeDeleteAllMarker(header, "virtual_quadric"));
    }

    pub_virtual_plane_->publish(array);
    virtual_plane_published_ = enable;
    quadric_published_ = below_enable;
  }

  // 坡下点云 → 点云话题（供 rviz 看坡下点）：
  //   只区分两类：地面点（不发布） / 坡下点（intensity = 255），判据见 GroundModel::isBelow()。
  void publishBelowPoints(const std_msgs::msg::Header & header,
                          const pcl::PointCloud<pcl::PointXYZI> & cloud)
  {
    if (!pub_below_points_) {
      return;
    }
    const GroundModel gm = loadGroundModel();
    if (!gm.enable) {
      return;
    }

    pcl::PointCloud<pcl::PointXYZI> out;
    out.reserve(cloud.size() / 4);
    for (const auto & p : cloud.points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        continue;
      }
      const float range = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
      if (range < min_range_ || range > max_range_) {
        continue;   // 同样受 max_range / min_range 限制
      }
      if (!gm.isBelow(p.x, p.y, p.z)) {
        continue;   // 地面点
      }
      pcl::PointXYZI q = p;
      q.intensity = 255.0f;   // 坡下点
      out.push_back(q);
    }

    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(out, msg);
    msg.header = header;
    pub_below_points_->publish(msg);

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
      "坡下点[柱面抛物面 k=%.2f, uv=%.2f, wv=%+.2f, tol=%.2f]"
      "（虚拟平面 pitch %+.1f° / roll %+.1f° / h=%.2fm）："
      "坡下 %zu/%zu 点（intensity 255）",
      gm.q_k, gm.q_uv, gm.q_wv, gm.q_tol,
      gm.pitch_deg, gm.roll_deg, gm.vp_height,
      out.size(), cloud.size());
  }

  void publish(
    const std_msgs::msg::Header & header,
    const std::vector<pcl::PointXYZI> & points,
    const std::vector<uint8_t> & flagged,
    const std::vector<uint8_t> & is_cliff)
  {
    // 边缘点云（flagged 且距离 <= edge_max_range_）
    pcl::PointCloud<pcl::PointXYZI> edge;
    for (size_t id = 0; id < points.size(); ++id) {
      if (!flagged[id]) {
        continue;
      }
      pcl::PointXYZI p = points[id];
      // 【临时·调试】不做 edge_max_range 裁剪（全部输出）
      // const float range = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
      // if (range > edge_max_range_) {
      //   continue;
      // }
      p.intensity = is_cliff[id] ? 60.0f : 255.0f;   // 边坡点 60 / 沟壑点 255（仅调试用）
      edge.push_back(p);
    }
    sensor_msgs::msg::PointCloud2 cloud_msg;
    pcl::toROSMsg(edge, cloud_msg);
    cloud_msg.header = header;
    pub_edge_cloud_->publish(cloud_msg);

    // 按水平方位角排序（折线沿方位角连续）
    std::vector<std::pair<double, int>> order;  // (方位角, edge 下标)
    order.reserve(edge.size());
    for (int i = 0; i < static_cast<int>(edge.size()); ++i) {
      order.emplace_back(std::atan2(edge[i].y, edge[i].x), i);
    }
    std::sort(order.begin(), order.end());

    visualization_msgs::msg::MarkerArray array;
    array.markers.push_back(makeDeleteAllMarker(header, "ditch"));
    array.markers.push_back(makeDeleteAllMarker(header, "ditch_dist"));

    // 按方位角排序后的全部边缘点（用于边坡告警 + 折线显示）
    pcl::PointCloud<pcl::PointXYZI> edge_sorted;

    if (!order.empty()) {
      edge_sorted.reserve(order.size());
      for (const auto & o : order) {
        edge_sorted.push_back(edge[o.second]);
      }

      // 边缘点太少（阈值可配置）时不绘制折线，避免把零星噪声连成线
      if (static_cast<int>(order.size()) >= line_min_points_) {
        // 最近边缘点的水平距离（xy 平面），决定折线颜色与距离标注
        double min_hdist = std::numeric_limits<double>::max();
        int min_idx = order.front().second;
        for (const auto & o : order) {
          const auto & qc = edge[o.second];
          const double h = std::hypot(qc.x, qc.y);
          if (h < min_hdist) {
            min_hdist = h;
            min_idx = o.second;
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
        // 按方位角排序的原始边缘点（作为平滑输入；告警仍用未平滑的 edge_sorted）
        std::vector<geometry_msgs::msg::Point> raw;
        raw.reserve(order.size());
        for (const auto & o : order) {
          const auto & qc = edge[o.second];
          raw.push_back(makePoint(qc.x, qc.y, qc.z));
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
        {
          const auto & qc = edge[min_idx];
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
    publishCliffPointsRaw(header, &edge_sorted);

    // ---- 边坡告警（原始告警，内部中间话题）----
    publishEdgeWarning(edge_sorted, header);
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

  // 安全告警默认值（999.0 / SAFE）：门控跳过 / 点云断流 / 无边坡时统一使用
  static dth_messages::msg::EdgeWarning makeSafeWarning()
  {
    dth_messages::msg::EdgeWarning msg;
    msg.warning = false;
    msg.dist_to_edge_m = 999.0f;
    msg.level = dth_messages::msg::EdgeWarning::LEVEL_SAFE;
    return msg;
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
      msg = makeSafeWarning();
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
    dth_messages::msg::EdgeWarning msg = makeSafeWarning();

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
      dth_messages::msg::EdgeWarning safe = makeSafeWarning();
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
  double edge_below_ring_radius_ = 2.5;   // 整列/全部坡下 → 合成虚拟地面上该半径（水平距离）的边坡点
  bool edge_below_handling_enable_ = true;  // 坡下边缘点后处理总开关（false=保留原始边坡点）
  double cliff_min_elev_ = -8.0;
  bool edge_smooth_enable_ = true;
  int smooth_window_ = 5;
  int line_min_points_ = 5;
  // 原始边界调试输出（Rule1+Rule4 直接结果，不后处理/不裁剪/不平滑）
  bool raw_edge_enable_ = true;
  std::string raw_edge_topic_;
  // 距离图像（灰度=距离，mono8，cols_×rows_）：近亮远暗，无点=0
  bool range_image_enable_ = true;
  std::string range_image_topic_;
  // 虚拟平地（安装高度 + 残余倾角 → 半透明地面平面，纯显示）
  std::string virtual_plane_topic_;
  bool virtual_plane_enable_ = false;
  double virtual_plane_height_ = 2.5;
  double virtual_plane_pitch_deg_ = 0.0;
  double virtual_plane_roll_deg_ = 0.0;
  double virtual_plane_half_x_ = 15.0;
  double virtual_plane_half_y_ = 15.0;
  double virtual_plane_alpha_ = 0.25;
  double virtual_plane_color_r_ = 0.2;
  double virtual_plane_color_g_ = 0.6;
  double virtual_plane_color_b_ = 1.0;
  // 坡下点判定（柱面抛物面，见 GroundModel）：
  std::string below_points_topic_;
  bool below_points_enable_ = true;
  double quadric_k_ = 20.0;              // 开口系数 u = k·w²（越大允许深度越浅）
  double quadric_vertex_w_ = 0.0;        // 顶点高度（相对虚拟平面 m，0=虚拟平面上雷达正下方地面点）
  double quadric_vertex_u_ = 0.0;        // 顶点沿 u 偏移（距雷达垂足 m）
  double quadric_tolerance_ = 0.0;       // 额外容差(m)
  double quadric_alpha_ = 0.25;          // rviz 网格透明度
  bool quadric_published_ = false;       // 柱面抛物面 Marker 是否已发布（关闭时清旧 Marker）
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

  // 定向检测门控（契约 §3.1/§6.2）：共用 perception_common/motion_state.hpp
  std::unique_ptr<perception_common::MotionGate> gate_;
  bool motion_gate_enable_ = true;
  perception_common::MotionState last_motion_{perception_common::MotionState::kStopped};

  // ---- 订阅 / 发布 ---- //
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_edge_cloud_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_edge_line_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_grid_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_range_image_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_virtual_plane_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_below_points_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_raw_edge_;
  rclcpp::TimerBase::SharedPtr virtual_plane_timer_;
  bool virtual_plane_published_ = false;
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
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RangeImageSegmentation>());
  rclcpp::shutdown();
  return 0;
}
