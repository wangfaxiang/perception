/**
 * @file pointcloud_preprocess_node.cpp
 * @brief 调平点云预处理：全量扬尘过滤 → 体素降采样 → 离群点过滤 → 高度平滑
 *
 * 把 ground_segmentation/ransac_ground_filter 中的「扬尘过滤 + 降采样 + 高度平滑」
 * 独立成预处理节点，作为 elevation_obstacle_detection 的上游输入。
 *
 * 流程（全量处理，不做地面/非地面分割）:
 *   1) 订阅调平后点云 /<lidar>/rslidar_points_leveled
 *   2) 全量扬尘过滤：单帧球坐标网格密度法（参考 ransac 的 applyDustFilter），
 *      网格内点数 < dust_filter_min_density 判为扬尘，整格剔除；
 *      可选叠加强度过滤：强度 < intensity_threshold 的点判为扬尘/弱反射噪声剔除
 *   3) 体素降采样（leaf_size 可配置，体素质心 + 强度均值）
 *   4) 统计离群点过滤（StatisticalOutlierRemoval，剔除孤立噪点/扬尘残留）
 *   5) 双边滤波高度平滑：水平 k 近邻 + 高度差/空间双高斯加权，保边平滑
 *      （平滑地面、保留石头等凸起的高度与边缘）
 *   发布三个中间产物话题：
 *     /<lidar>/leveled_dust_filtered    除尘后点云
 *     /<lidar>/leveled_downsampled      降采样后点云
 *     /<lidar>/leveled_filtered_smoothed 高度平滑后点云（elevation_obstacle_detection 输入）
 *
 * 性能设计:
 *   - 扬尘计数/体素累加用开放寻址的扁平哈希表，generation 标记跨帧复用（免清零、免节点分配）
 *   - 扬尘判定与体素质心累加合并在同一遍扫描中，取消除尘云 gather 拷贝与 PCL VoxelGrid 往返
 *   - PCL 只处理降采样后的小点云（SOR/平滑），全分辨率的 14 万点不再进 PCL
 *   - 中间/调试话题只在有订阅者时发布（0 订阅时跳过拷贝、序列化与格式转换）
 *   - 无降采样时回退到整帧路径：除尘关闭则零拷贝直通，is_dense=true 时跳过 removeNaN
 *   - 平滑阶段的 kdtree 与工作缓冲跨帧复用，避免每帧数 MB 分配造成的缺页开销
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/segmentation/sac_segmentation.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <omp.h>

#ifdef PCP_HAVE_CUDA
#include "pointcloud_preprocess/gpu_preprocess.hpp"
#endif

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace
{
constexpr double kDeg2Rad = M_PI / 180.0;

// ---- 球坐标 / 体素 bin 编码（三轴各 21 位，负值经掩码按补码保存）----
constexpr std::int64_t kAxisMask = 0x1FFFFF;
constexpr int kAxisBits = 21;
constexpr std::int64_t kInvalidKey = -1;  // 无效点（非有限值）
constexpr std::int64_t kEmptyKey = -2;    // 扁平哈希表的空槽标记

inline std::int64_t encodeBins(std::int64_t ia, std::int64_t ie, std::int64_t ir)
{
  return ((ia & kAxisMask) << (2 * kAxisBits)) |
         ((ie & kAxisMask) << kAxisBits) |
         (ir & kAxisMask);
}

inline std::uint64_t hashKey(std::int64_t key)
{
  std::uint64_t h = static_cast<std::uint64_t>(key);
  h ^= h >> 33;
  h *= 0xff51afd7ed558ccdULL;
  h ^= h >> 33;
  return h;
}

// 扁平开放寻址计数表（key -> count），用 generation 标记跨帧复用，无需每帧清零。
class FlatCounter
{
public:
  void ensureCapacity(std::size_t expected)
  {
    std::size_t need = 16;
    while (need < expected * 2) need <<= 1;
    if (entries_.size() < need) entries_.resize(need);
  }

  void resetFrame()
  {
    ++gen_;
    if (gen_ == 0) {  // 回绕：整体失效，重新开始
      for (auto & e : entries_) {
        e.key = kEmptyKey;
        e.gen = 0;
        e.count = 0;
      }
      gen_ = 1;
    }
  }

  void add(std::int64_t key)
  {
    const std::size_t mask = entries_.size() - 1;
    std::size_t idx = static_cast<std::size_t>(hashKey(key)) & mask;
    for (std::size_t probes = 0; probes <= entries_.size(); ++probes) {
      Entry & e = entries_[idx];
      if (e.gen == gen_) {
        if (e.key == key) {
          ++e.count;
          return;
        }
      } else {
        e.gen = gen_;
        e.key = key;
        e.count = 1;
        return;
      }
      idx = (idx + 1) & mask;
    }
  }

  std::uint32_t find(std::int64_t key) const
  {
    const std::size_t mask = entries_.size() - 1;
    std::size_t idx = static_cast<std::size_t>(hashKey(key)) & mask;
    for (std::size_t probes = 0; probes <= entries_.size(); ++probes) {
      const Entry & e = entries_[idx];
      if (e.gen != gen_) return 0;
      if (e.key == key) return e.count;
      idx = (idx + 1) & mask;
    }
    return 0;
  }

private:
  struct Entry
  {
    std::int64_t key{kEmptyKey};
    std::uint32_t count{0};
    std::uint32_t gen{0};
  };
  std::vector<Entry> entries_;
  std::uint32_t gen_{1};
};

// 体素累加表（世界坐标体素 key -> 质心累加），同样用 generation 跨帧复用。
class VoxelAccumulator
{
public:
  struct Cell
  {
    std::int64_t key{kEmptyKey};
    float sx{0.0f}, sy{0.0f}, sz{0.0f}, si{0.0f};
    std::uint32_t n{0};
    std::uint32_t gen{0};
  };

  void ensureCapacity(std::size_t expected)
  {
    std::size_t need = 1024;
    while (need < expected) need <<= 1;
    if (entries_.size() < need) entries_.resize(need);
  }

  void resetFrame()
  {
    ++gen_;
    if (gen_ == 0) {
      for (auto & e : entries_) {
        e.key = kEmptyKey;
        e.gen = 0;
        e.n = 0;
      }
      gen_ = 1;
    }
    used_.clear();
  }

  void add(std::int64_t key, float x, float y, float z, float intensity)
  {
    const std::size_t mask = entries_.size() - 1;
    std::size_t idx = static_cast<std::size_t>(hashKey(key)) & mask;
    for (std::size_t probes = 0; probes <= entries_.size(); ++probes) {
      Cell & c = entries_[idx];
      if (c.gen == gen_) {
        if (c.key == key) {
          c.sx += x;
          c.sy += y;
          c.sz += z;
          c.si += intensity;
          ++c.n;
          return;
        }
      } else {
        c.gen = gen_;
        c.key = key;
        c.sx = x;
        c.sy = y;
        c.sz = z;
        c.si = intensity;
        c.n = 1;
        used_.push_back(idx);
        return;
      }
      idx = (idx + 1) & mask;
    }
  }

  const std::vector<std::size_t> & used() const {return used_;}
  const Cell & cell(std::size_t idx) const {return entries_[idx];}
  std::size_t size() const {return used_.size();}

private:
  std::vector<Cell> entries_;
  std::vector<std::size_t> used_;
  std::uint32_t gen_{1};
};

// 按索引逐字节填充点云子集，完整保留输入字段（调试/无降采样回退路径用）。
void fillCloudFromIndices(
  const sensor_msgs::msg::PointCloud2 & src, const std::vector<std::size_t> & indices,
  sensor_msgs::msg::PointCloud2 & output)
{
  output.header = src.header;
  output.height = 1;
  output.width = static_cast<std::uint32_t>(indices.size());
  output.fields = src.fields;
  output.is_bigendian = src.is_bigendian;
  output.point_step = src.point_step;
  output.row_step = output.point_step * output.width;
  output.is_dense = src.is_dense;
  output.data.resize(output.row_step);
  if (!indices.empty()) {
    const std::uint8_t * src_data = src.data.data();
    std::uint8_t * dst_data = output.data.data();
    for (std::size_t k = 0; k < indices.size(); ++k) {
      std::memcpy(
        dst_data + k * output.point_step,
        src_data + indices[k] * output.point_step,
        output.point_step);
    }
  }
}
}  // namespace

class PointCloudPreprocess : public rclcpp::Node
{
public:
  PointCloudPreprocess()
  : Node("pointcloud_preprocess")
  {
    // 雷达标识（front / rear），用于推导默认话题名
    const std::string lidar_name = declare_parameter<std::string>("lidar_name", "");
    const std::string prefix = lidar_name.empty() ? "" : ("/" + lidar_name);

    input_topic_ = declare_parameter<std::string>(
      "input_topic", prefix + "/rslidar_points_leveled");
    output_topic_ = declare_parameter<std::string>(
      "output_topic", prefix + "/leveled_filtered_smoothed");
    dust_filtered_topic_ = declare_parameter<std::string>(
      "dust_filtered_topic", prefix + "/leveled_dust_filtered");
    downsampled_topic_ = declare_parameter<std::string>(
      "downsampled_topic", prefix + "/leveled_downsampled");
    // 被强度+连通性过滤剔除的点云（调试用，默认 /<lidar>/leveled_intensity_filtered_out）
    intensity_filtered_out_topic_ = declare_parameter<std::string>(
      "intensity_filtered_out_topic", prefix + "/leveled_intensity_filtered_out");
    // 输出 frame_id：为空则沿用输入点云的 frame_id
    frame_id_ = declare_parameter<std::string>("frame_id", "");

    // ---- 扬尘过滤（单帧网格密度法，全量）----
    enable_dust_filter_ = declare_parameter<bool>("enable_dust_filter", true);
    dust_horiz_angle_res_deg_ =
      declare_parameter<double>("dust_filter_horiz_angle_resolution", 1.0);
    dust_vert_angle_res_deg_ =
      declare_parameter<double>("dust_filter_vert_angle_resolution", 1.0);
    dust_range_res_ = declare_parameter<double>("dust_filter_range_resolution", 0.1);
    dust_range_growth_ = declare_parameter<double>("dust_filter_range_growth", 0.02);
    dust_min_density_ = declare_parameter<int>("dust_filter_min_density", 20);
    if (dust_min_density_ < 1) dust_min_density_ = 1;
    if (dust_range_res_ <= 0.0) dust_range_res_ = 0.1;
    if (dust_range_growth_ < 0.0) dust_range_growth_ = 0.0;
    // 时序累积：共 dust_filter_history_frames_ + 1 帧（当前 + 历史）参与密度统计
    dust_filter_history_frames_ =
      declare_parameter<int>("dust_filter_history_frames", 1);
    if (dust_filter_history_frames_ < 0) dust_filter_history_frames_ = 0;

    // ---- 强度过滤（低强度点判为扬尘/弱反射噪声剔除，位于密度过滤之前）----
    enable_intensity_filter_ =
      declare_parameter<bool>("enable_intensity_filter", false);
    intensity_threshold_ = declare_parameter<double>("intensity_threshold", 0.0);
    // 低强度点连通半径：半径内存在其他低强度点则连通成团，整团（含邻域边缘）剔除
    intensity_connect_radius_ =
      declare_parameter<double>("intensity_connect_radius", 0.10);
    // 成团最小点数：连通分量 >= 该值才执行邻域膨胀；孤立低强度点仅删自身
    intensity_min_cluster_size_ =
      declare_parameter<int>("intensity_min_cluster_size", 2);
    if (intensity_connect_radius_ <= 0.0) intensity_connect_radius_ = 0.10;
    if (intensity_min_cluster_size_ < 2) intensity_min_cluster_size_ = 2;
    // 保护区域：这些角度范围内的点不做强度过滤（防误删掠射回波弱的地面/边缘）
    intensity_protect_azimuth_deg_ =
      declare_parameter<double>("intensity_protect_azimuth_deg", 60.0);
    intensity_protect_elevation_deg_ =
      declare_parameter<double>("intensity_protect_elevation_deg", -24.0);

    // ---- 地面平面分割 + range image 聚类除尘（LEGO-LOAM 式，更彻底）----
    // 开启后替代上面的密度法除尘与强度过滤：先 RANSAC 拟合地面平面区分非地面，
    // 再把非地面点投影成 range image 做角度判据聚类，删除点数不足的小簇（扬尘）。
    enable_ground_cluster_filter_ =
      declare_parameter<bool>("enable_ground_cluster_filter", false);
    non_ground_topic_ = declare_parameter<std::string>(
      "non_ground_topic", prefix + "/leveled_non_ground");
    removed_cluster_topic_ = declare_parameter<std::string>(
      "removed_cluster_topic", prefix + "/leveled_removed_clusters");
    // 拼接后点云：地面点 + 去灰尘后的非地面点（保留原始字段，含 intensity）
    clean_cloud_topic_ = declare_parameter<std::string>(
      "clean_cloud_topic", prefix + "/leveled_clean_cloud");
    // 平面拟合：只取该距离(m)以内的点 + 狠降采样（仅为计算地面效率，后续仍用全量点云）
    ground_fit_max_range_ = declare_parameter<double>("ground_fit_max_range", 8.0);
    ground_fit_leaf_size_ = declare_parameter<double>("ground_fit_leaf_size", 0.2);
    ground_fit_distance_threshold_ =
      declare_parameter<double>("ground_fit_distance_threshold", 0.05);
    ground_fit_normal_eps_deg_ =
      declare_parameter<double>("ground_fit_normal_eps_deg", 30.0);
    // 地面厚度：|点到平面距离| <= 该值判为地面点，否则为非地面点
    ground_plane_thickness_ =
      declare_parameter<double>("ground_plane_thickness", 0.10);
    // range image 分辨率与角度范围
    seg_vertical_scans_ = declare_parameter<int>("seg_vertical_scans", 128);
    seg_horizontal_scans_ = declare_parameter<int>("seg_horizontal_scans", 1800);
    seg_vertical_angle_bottom_deg_ =
      declare_parameter<double>("seg_vertical_angle_bottom_deg", -25.0);
    seg_vertical_angle_top_deg_ =
      declare_parameter<double>("seg_vertical_angle_top_deg", 25.0);
    seg_horizontal_fov_deg_ =
      declare_parameter<double>("seg_horizontal_fov_deg", 120.0);
    // 聚类角度判据（度，越小分割越细）与小簇点数阈值
    seg_theta_deg_ = declare_parameter<double>("seg_theta_deg", 10.0);
    seg_min_points_ = declare_parameter<int>("seg_min_points", 30);
    if (seg_vertical_scans_ < 2) seg_vertical_scans_ = 2;
    if (seg_horizontal_scans_ < 2) seg_horizontal_scans_ = 2;
    if (seg_min_points_ < 1) seg_min_points_ = 1;
    if (ground_fit_leaf_size_ <= 0.0) ground_fit_leaf_size_ = 0.2;
    if (ground_fit_max_range_ <= 0.0) ground_fit_max_range_ = 8.0;

    // ---- 降采样 ----
    enable_downsample_ = declare_parameter<bool>("enable_downsample", true);
    downsample_leaf_size_ = declare_parameter<double>("downsample_leaf_size", 0.05);

    // ---- 统计离群点过滤 ----
    enable_outlier_filter_ = declare_parameter<bool>("enable_outlier_filter", true);
    outlier_mean_k_ = declare_parameter<int>("outlier_mean_k", 20);
    outlier_std_mul_ = declare_parameter<double>("outlier_std_mul", 1.0);
    if (outlier_mean_k_ < 1) outlier_mean_k_ = 1;

    // ---- 高度平滑（双边滤波：水平 k 近邻 + 空间/高度差双高斯加权）----
    enable_smooth_ = declare_parameter<bool>("enable_smooth", true);
    smooth_k_neighbors_ = declare_parameter<int>("smooth_k_neighbors", 16);
    if (smooth_k_neighbors_ < 1) smooth_k_neighbors_ = 1;
    smooth_spatial_sigma_ = declare_parameter<double>("smooth_spatial_sigma", 0.0);
    smooth_height_sigma_ = declare_parameter<double>("smooth_height_sigma", 0.08);

    // ---- 可选：按阶段耗时统计（默认关闭，仅调试用；每 profile_log_every 帧打印一次均值）----
    profile_timing_ = declare_parameter<bool>("profile_timing", false);
    profile_log_every_ = declare_parameter<int>("profile_log_every", 50);
    if (profile_log_every_ < 1) profile_log_every_ = 1;

    // ---- 并行/GPU 加速 ----
    use_gpu_ = declare_parameter<bool>("use_gpu", true);
    // 线程数默认 4：实测在已经跑 rviz/回放/多节点的机器上，16 线程会因抢占导致
    // OpenMP barrier 拖尾（反而比单线程慢）；4 线程最优。设 0 用 OpenMP 默认值。
    omp_threads_ = declare_parameter<int>("omp_threads", 4);
    if (omp_threads_ > 0) omp_set_num_threads(omp_threads_);
#ifdef PCP_HAVE_CUDA
    if (use_gpu_) {
      gpu_.reset(new pcp_gpu::GpuPreprocess());
      gpu_ready_ = gpu_->init();
      if (gpu_ready_) {
        RCLCPP_INFO(this->get_logger(), "GPU preprocess enabled (CUDA: intensity+dust+voxel)");
      } else {
        RCLCPP_WARN(
          this->get_logger(), "GPU preprocess init failed (%s), fallback to CPU",
          gpu_->lastError());
      }
    }
#else
    if (use_gpu_) {
      RCLCPP_INFO(this->get_logger(), "GPU preprocess unavailable (built without CUDA), using CPU");
    }
#endif

    // 点云为高频传感器数据：统一用 SensorDataQoS（best effort, depth 5）。
    // 下游（lidar_leveling/range_image/elevation）均以 SensorDataQoS 订阅；
    // 同时避免 RELIABLE 在大消息上的心跳/重传与写历史水位开销。
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, rclcpp::SensorDataQoS(),
      std::bind(&PointCloudPreprocess::onCloud, this, std::placeholders::_1));
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      output_topic_, rclcpp::SensorDataQoS());
    pub_dust_filtered_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      dust_filtered_topic_, rclcpp::SensorDataQoS());
    pub_downsampled_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      downsampled_topic_, rclcpp::SensorDataQoS());
    pub_intensity_filtered_out_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      intensity_filtered_out_topic_, rclcpp::SensorDataQoS());
    // 地面聚类除尘的两个可视化话题用 reliable QoS：rviz2 默认 reliable 订阅，
    // 用 best_effort 会在 rviz 里因 QoS 不兼容看不到点云。
    pub_non_ground_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      non_ground_topic_, rclcpp::QoS(10));
    pub_removed_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      removed_cluster_topic_, rclcpp::QoS(10));
    // 拼接点云（地面 + 去灰尘非地面）也用 reliable，方便 rviz/下游订阅
    pub_clean_cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      clean_cloud_topic_, rclcpp::QoS(10));

    RCLCPP_INFO(this->get_logger(),
                "Point cloud preprocessing started (lidar=%s): %s -> dust_filtered=%s -> "
                "downsampled=%s -> smoothed=%s, "
                "dust_filter=%s [%.1f°/%.1f°/%.2fm+%.2f, min_density=%d, history=%d], "
                "intensity_filter=%s [thr=%.1f, r=%.2fm, min_cluster=%d, "
                "protect_az>=%.0f°, protect_el<=%.0f°], "
                "downsample=%s [leaf=%.2fm], outlier=%s [k=%d, std=%.1f], "
                "smooth=%s [k=%d, sigma_s=%.2fm, sigma_z=%.2fm], frame=%s",
                lidar_name.empty() ? "single" : lidar_name.c_str(),
                input_topic_.c_str(), dust_filtered_topic_.c_str(),
                downsampled_topic_.c_str(), output_topic_.c_str(),
                enable_dust_filter_ ? "on" : "off",
                dust_horiz_angle_res_deg_, dust_vert_angle_res_deg_,
                dust_range_res_, dust_range_growth_, dust_min_density_,
                dust_filter_history_frames_,
                enable_intensity_filter_ ? "on" : "off", intensity_threshold_,
                intensity_connect_radius_, intensity_min_cluster_size_,
                intensity_protect_azimuth_deg_, intensity_protect_elevation_deg_,
                enable_downsample_ ? "on" : "off", downsample_leaf_size_,
                enable_outlier_filter_ ? "on" : "off", outlier_mean_k_, outlier_std_mul_,
                enable_smooth_ ? "on" : "off", smooth_k_neighbors_,
                smooth_spatial_sigma_, smooth_height_sigma_,
                frame_id_.empty() ? "<keep input>" : frame_id_.c_str());
    if (enable_ground_cluster_filter_) {
      RCLCPP_INFO(this->get_logger(),
                  "ground-cluster dust filter enabled: non_ground=%s, removed=%s, "
                  "clean_cloud=%s, "
                  "fit[range<=%.1fm, leaf=%.2fm, thr=%.2fm, eps=%.0fdeg, thickness=%.2fm], "
                  "range_img[%dx%d, v=%.0f..%.0fdeg, h_fov=%.0fdeg], "
                  "seg[theta=%.1fdeg, min_points=%d]",
                  non_ground_topic_.c_str(), removed_cluster_topic_.c_str(),
                  clean_cloud_topic_.c_str(),
                  ground_fit_max_range_, ground_fit_leaf_size_,
                  ground_fit_distance_threshold_, ground_fit_normal_eps_deg_,
                  ground_plane_thickness_, seg_vertical_scans_, seg_horizontal_scans_,
                  seg_vertical_angle_bottom_deg_, seg_vertical_angle_top_deg_,
                  seg_horizontal_fov_deg_, seg_theta_deg_, seg_min_points_);
    }
  }

private:
  void onCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    using clock = std::chrono::steady_clock;
    clock::time_point tp = profile_timing_ ? clock::now() : clock::time_point{};
    auto mark = [&](int idx) {
        if (!profile_timing_) return;
        const clock::time_point now = clock::now();
        prof_ms_[idx] += std::chrono::duration<double, std::milli>(now - tp).count();
        tp = now;
      };
    // 中间/调试话题只有存在订阅者时才维护：0 订阅时不做拷贝、序列化与格式转换。
    const bool debug_dust = pub_dust_filtered_->get_subscription_count() > 0;
    const bool debug_downsampled = pub_downsampled_->get_subscription_count() > 0;
    const bool output_needed = pub_->get_subscription_count() > 0;
    const bool use_voxel = enable_downsample_ && downsample_leaf_size_ > 0.0;

    // ---- 地面平面分割 + range image 聚类除尘（LEGO-LOAM 式，更彻底）----
    // 开启后替代密度法除尘与强度过滤：RANSAC 拟合地面 → 区分非地面 → range image
    // 投影 → 角度判据聚类 → 小簇删除。结果（地面 + 非地面大簇）作为后续管线输入。
    intensity_applied_ = false;
    const bool use_ground_cluster = enable_ground_cluster_filter_;
    sensor_msgs::msg::PointCloud2 * src = msg.get();
    if (use_ground_cluster) {
      if (applyGroundClusterFilter(*msg)) {
        // 拼接保留点云 = 地面点 + 去灰尘后的非地面点（保留原始字段，含 intensity）
        fillCloudFromIndices(*msg, dust_keep_idx_, cluster_filtered_buf_);
        if (!frame_id_.empty()) cluster_filtered_buf_.header.frame_id = frame_id_;
        publishGroundClusterOutputs(*msg);
        src = &cluster_filtered_buf_;
      }
      // 拟合失败（近距点数不足）：src 保持原始点云，整帧不删除
    }
    const bool do_intensity = enable_intensity_filter_ && !use_ground_cluster;
    const bool do_dust = enable_dust_filter_ && !use_ground_cluster;

    // ---- GPU 快速路径：强度过滤 + 扬尘过滤 + 体素降采样（CUDA）----
    // 前提：CUDA 可用、开启降采样与扬尘过滤、非 ground_cluster 管线、
    // 无时序历史（history==0）、调试话题未订阅（CPU 路径才有索引）。
    bool gpu_done = false;
    if (gpu_ready_ && use_gpu_ && use_voxel && !use_ground_cluster && do_dust &&
      dust_filter_history_frames_ == 0 && !debug_dust)
    {
      gpu_done = runGpuPreprocess(*src, compact_msg_);
      if (gpu_done) {
        if (debug_downsampled) {
          pub_downsampled_->publish(compact_msg_);
        }
        cloud_ds_->clear();
        pcl::fromROSMsg(compact_msg_, *cloud_ds_);
      }
    } else if (gpu_ready_ && use_gpu_ && debug_dust && use_voxel &&
      !use_ground_cluster && do_dust)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "dust_filtered 调试话题被订阅，本次回退 CPU 路径（订阅取消后自动恢复 GPU）");
    }
    mark(0);  // 强度过滤（GPU 路径额外包含除尘与降采样）

    if (!gpu_done) {
      // 强度过滤在最前：先标出低强度点（含连通膨胀），密度过滤只在其结果上统计
      if (do_intensity) {
        applyIntensityFilter(*src);
        // 调试：发布被强度+连通性过滤剔除的点云（仅当有订阅者）
        if (pub_intensity_filtered_out_->get_subscription_count() > 0) {
          collectIntensityFilteredOut(*src);
          fillCloudFromIndices(*src, dust_keep_idx_, intensity_out_buf_);
          if (!frame_id_.empty()) intensity_out_buf_.header.frame_id = frame_id_;
          pub_intensity_filtered_out_->publish(intensity_out_buf_);
        }
      }
      mark(0);  // 强度过滤（CPU 路径）

      if (use_voxel) {
        // 快速路径：扬尘判定 + 体素质心累加，PCL 只接触降采样后的小点云
        if (do_dust) {
          countDustBins(*src);
          applyDustThenVoxel(*src, debug_dust);
          if (debug_dust) {
            fillCloudFromIndices(*src, dust_keep_idx_, dust_buf_);
            if (!frame_id_.empty()) dust_buf_.header.frame_id = frame_id_;
            pub_dust_filtered_->publish(dust_buf_);
          }
          updateDustHistory();
        } else {
          dust_history_.clear();
          voxelizeAll(*src);
          if (debug_dust) {
            if (!frame_id_.empty()) src->header.frame_id = frame_id_;
            pub_dust_filtered_->publish(*src);  // 关闭除尘：直通发布输入
          }
        }
        buildVoxelCloud(*src, compact_msg_);
        if (debug_downsampled) {
          pub_downsampled_->publish(compact_msg_);
        }
        cloud_ds_->clear();
        pcl::fromROSMsg(compact_msg_, *cloud_ds_);
      } else {
      // 回退路径：关闭降采样时保持整帧处理（除尘关闭则零拷贝直通）
      const sensor_msgs::msg::PointCloud2 * dust_filtered = src;
      if (do_dust) {
        countDustBins(*src);
        collectDustKept(*src);
        fillCloudFromIndices(*src, dust_keep_idx_, dust_buf_);
        if (!frame_id_.empty()) dust_buf_.header.frame_id = frame_id_;
        dust_filtered = &dust_buf_;
        updateDustHistory();
      } else {
        dust_history_.clear();
        if (!frame_id_.empty()) src->header.frame_id = frame_id_;
        // 强度过滤（无降采样、无除尘时单独生效）：低强度点判为扬尘剔除
        if (do_intensity) {
          collectIntensityKept(*src);
          fillCloudFromIndices(*src, dust_keep_idx_, intensity_buf_);
          if (!frame_id_.empty()) intensity_buf_.header.frame_id = frame_id_;
          dust_filtered = &intensity_buf_;
        }
      }
      if (debug_dust) {
        pub_dust_filtered_->publish(*dust_filtered);
      }
      cloud_ds_->clear();
      cloud_ds_->reserve(
        static_cast<std::size_t>(dust_filtered->width) * dust_filtered->height);
      pcl::fromROSMsg(*dust_filtered, *cloud_ds_);
      // 驱动点云 is_dense=true（无 NaN/Inf）：跳过整遍 removeNaN 扫描
      if (!dust_filtered->is_dense) {
        pcl::removeNaNFromPointCloud(*cloud_ds_, *cloud_ds_, nan_indices_);
      }
      if (debug_downsampled) {
        pcl::toROSMsg(*cloud_ds_, downsampled_msg_);
        downsampled_msg_.header.stamp = src->header.stamp;
        downsampled_msg_.header.frame_id =
          frame_id_.empty() ? src->header.frame_id : frame_id_;
        pub_downsampled_->publish(downsampled_msg_);
      }
    }
      mark(1);  // CPU 路径：除尘 + 体素化/fromROSMsg
    }

    // 4) 统计离群点过滤 + 5) 高度平滑（GPU 路径已在设备端算完）
    pcl::PointCloud<pcl::PointXYZI>::Ptr output;
    if (gpu_done) {
      output = cloud_gpu_result_;
      mark(2);
      mark(3);
    } else {
      // 4) 统计离群点过滤（剔除孤立噪点/扬尘残留）
      pcl::PointCloud<pcl::PointXYZI>::Ptr denoised = cloud_ds_;
      if (enable_outlier_filter_ &&
          cloud_ds_->size() > static_cast<std::size_t>(outlier_mean_k_))
      {
        statisticalOutlierRemovalOmp(cloud_ds_, cloud_denoised_);
        denoised = cloud_denoised_;
      }
      mark(2);  // 统计离群点过滤

      // 5) 高度平滑（水平邻域高度平均）
      output = denoised;
      if (enable_smooth_) {
        smoothHeightCloud(denoised, cloud_smooth_);
        output = cloud_smooth_;
      }
      mark(3);  // 高度平滑
    }

    // 发布最终点云（仅当有订阅者；订阅者上线后下一帧即恢复发布）
    if (output_needed) {
      pcl::toROSMsg(*output, output_msg_);
      output_msg_.header.stamp = src->header.stamp;
      output_msg_.header.frame_id =
        frame_id_.empty() ? src->header.frame_id : frame_id_;
      pub_->publish(output_msg_);
    }
    mark(4);  // 输出序列化 + 发布

    if (profile_timing_) {
      ++profile_frames_;
      if (profile_frames_ >= profile_log_every_) {
        const double n = static_cast<double>(profile_frames_);
        double total = 0.0;
        for (double v : prof_ms_) total += v;
        RCLCPP_INFO(
          this->get_logger(),
          "[profile] avg ms/frame (n=%d, in_pts=%u, ds_pts=%zu): "
          "intensity=%.2f dust+voxel=%.2f sor=%.2f smooth=%.2f output=%.2f | total=%.2f",
          profile_frames_,
          static_cast<unsigned>(msg->width * msg->height),
          cloud_ds_->size(),
          prof_ms_[0] / n, prof_ms_[1] / n, prof_ms_[2] / n, prof_ms_[3] / n,
          prof_ms_[4] / n, total / n);
        prof_ms_.fill(0.0);
        profile_frames_ = 0;
      }
    }
  }

  // 第一遍：计算每个点的球坐标 bin 并累计网格点数（扁平哈希，跨帧复用）
  void countDustBins(const sensor_msgs::msg::PointCloud2 & input)
  {
    const double horiz_angle_res = dust_horiz_angle_res_deg_ * kDeg2Rad;
    const double vert_angle_res = dust_vert_angle_res_deg_ * kDeg2Rad;
    const std::size_t num_points =
      static_cast<std::size_t>(input.width) * input.height;

    dust_point_keys_.assign(num_points, kInvalidKey);
    dust_bin_count_.ensureCapacity(num_points);
    dust_bin_count_.resetFrame();

    sensor_msgs::PointCloud2ConstIterator<float> it_x(input, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(input, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(input, "z");

    std::size_t i = 0;
    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z, ++i) {
      // 强度过滤已在前置 applyIntensityFilter 完成：拒绝点不参与密度统计
      if (intensity_applied_ &&
          i < dust_point_pass_.size() && !dust_point_pass_[i]) {
        continue;
      }
      const float x = *it_x, y = *it_y, z = *it_z;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;  // 非有限点不参与统计，保留原样
      }

      const double range = std::sqrt(x * x + y * y);
      const double azimuth = std::atan2(y, x);
      const double elevation = std::atan2(z, range);
      // 距离自适应：bin 宽随距离线性渐变（每 1m 增加 dust_range_growth_ m）
      const double eff_range_res = dust_range_res_ + dust_range_growth_ * range;

      const std::int64_t ia =
        static_cast<std::int64_t>(std::floor(azimuth / horiz_angle_res));
      const std::int64_t ie =
        static_cast<std::int64_t>(std::floor(elevation / vert_angle_res));
      const std::int64_t ir =
        static_cast<std::int64_t>(std::floor(range / eff_range_res));
      const std::int64_t key = encodeBins(ia, ie, ir);
      dust_point_keys_[i] = key;
      dust_bin_count_.add(key);
    }
  }

  // 网格密度判定 + 强度判定：两者都通过才保留
  bool dustKeep(std::int64_t key, std::size_t idx) const
  {
    // 强度过滤在前：被强度+连通性过滤剔除的点（其 key 保持 kInvalidKey）直接拒绝，
    // 必须先于 kInvalidKey 判断，否则会被误当作非有限点保留
    if (intensity_applied_ &&
        idx < dust_point_pass_.size() && !dust_point_pass_[idx]) {
      return false;  // 强度低于阈值：判为扬尘/弱反射噪声剔除
    }
    if (key == kInvalidKey) return true;  // 非有限点原样保留
    std::uint64_t total = dust_bin_count_.find(key);
    for (const auto & hist : dust_history_) {
      total += hist.find(key);
    }
    return total >= static_cast<std::uint64_t>(dust_min_density_);
  }

  // 强度过滤（第一遍，独立于密度过滤，位于密度过滤之前）：
  //   1) 强度 < intensity_threshold_ 的点标记为低强度种子点；
  //   2) 对低强度点按 intensity_connect_radius_ 半径做连通聚类（Union-Find）；
  //   3) 若低强度点所在连通分量大小 >= intensity_min_cluster_size_（成团灰尘），
  //      则把该点半径邻域内的所有点一并标记剔除（膨胀，清掉灰尘团边缘强度略高的点）；
  //      孤立低强度点仅剔除自身。
  // 结果写入 dust_point_pass_（1=保留，0=剔除），后续密度/降采样按此 mask 处理。
  void applyIntensityFilter(const sensor_msgs::msg::PointCloud2 & input)
  {
    const std::size_t num_points =
      static_cast<std::size_t>(input.width) * input.height;

    intensity_applied_ = true;  // 本帧已执行强度过滤，dust_point_pass_ 有效
    dust_point_pass_.assign(num_points, 1);  // 默认全部保留
    low_intensity_idx_.clear();
    low_x_.clear();
    low_y_.clear();
    low_z_.clear();

    const double cell = intensity_connect_radius_;
    const double inv_cell = 1.0 / cell;
    // 保护区域阈值（预计算）：两侧 |azimuth| >= protect_azimuth_deg、
    // 近处地面 elevation <= protect_elevation_deg 的点不做强度过滤
    const double protect_cos_az =
      std::cos(intensity_protect_azimuth_deg_ * kDeg2Rad);
    const double protect_cos_az2 = protect_cos_az * protect_cos_az;
    const double protect_tan_el =
      std::tan(intensity_protect_elevation_deg_ * kDeg2Rad);

    point_grid_.clear();
    if (point_grid_.bucket_count() < num_points) {
      point_grid_.reserve(num_points * 2);
    }

    sensor_msgs::PointCloud2ConstIterator<float> it_x(input, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(input, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(input, "z");
    sensor_msgs::PointCloud2ConstIterator<float> it_i(input, "intensity");

    std::size_t i = 0;
    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z, ++it_i, ++i) {
      const float x = *it_x, y = *it_y, z = *it_z, v = *it_i;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;  // 非有限点：保留原样，不入网格
      }
      // 保护区域：两侧（|azimuth| >= protect_azimuth_deg）与近处地面
      //（elevation <= protect_elevation_deg）不参与强度过滤，防误删掠射弱回波
      const double r2 =
        static_cast<double>(x) * x + static_cast<double>(y) * y;
      if (static_cast<double>(x) * x <= protect_cos_az2 * r2) {
        continue;  // 水平视场边缘两侧
      }
      if (static_cast<double>(z) <= protect_tan_el * std::sqrt(r2)) {
        continue;  // 最朝下的近处地面
      }
      const std::int64_t key = encodeBins(
        static_cast<std::int64_t>(std::floor(x * inv_cell)),
        static_cast<std::int64_t>(std::floor(y * inv_cell)),
        static_cast<std::int64_t>(std::floor(z * inv_cell)));
      point_grid_[key].push_back(static_cast<std::uint32_t>(i));
      if (std::isfinite(v) && v < static_cast<float>(intensity_threshold_)) {
        dust_point_pass_[i] = 0;
        low_intensity_idx_.push_back(static_cast<std::uint32_t>(i));
        low_x_.push_back(x);
        low_y_.push_back(y);
        low_z_.push_back(z);
      }
    }

    const std::size_t nlow = low_intensity_idx_.size();
    if (nlow == 0) return;

    // 低强度点自身网格（cell key -> 低强度点下标）
    low_grid_.clear();
    low_grid_.reserve(nlow * 2);
    for (std::size_t k = 0; k < nlow; ++k) {
      const std::int64_t key = encodeBins(
        static_cast<std::int64_t>(std::floor(low_x_[k] * inv_cell)),
        static_cast<std::int64_t>(std::floor(low_y_[k] * inv_cell)),
        static_cast<std::int64_t>(std::floor(low_z_[k] * inv_cell)));
      low_grid_[key].push_back(static_cast<std::uint32_t>(k));
    }

    // Union-Find 连通聚类（半径 = cell，搜索 27 邻域）
    uf_parent_.resize(nlow);
    for (std::size_t k = 0; k < nlow; ++k) {
      uf_parent_[k] = static_cast<std::int32_t>(k);
    }
    for (std::size_t k = 0; k < nlow; ++k) {
      const std::int64_t cx =
        static_cast<std::int64_t>(std::floor(low_x_[k] * inv_cell));
      const std::int64_t cy =
        static_cast<std::int64_t>(std::floor(low_y_[k] * inv_cell));
      const std::int64_t cz =
        static_cast<std::int64_t>(std::floor(low_z_[k] * inv_cell));
      for (std::int64_t dx = -1; dx <= 1; ++dx) {
        for (std::int64_t dy = -1; dy <= 1; ++dy) {
          for (std::int64_t dz = -1; dz <= 1; ++dz) {
            const auto it = low_grid_.find(encodeBins(cx + dx, cy + dy, cz + dz));
            if (it == low_grid_.end()) continue;
            for (const std::uint32_t j : it->second) {
              ufUnion(static_cast<std::int32_t>(k), static_cast<std::int32_t>(j));
            }
          }
        }
      }
    }

    // 统计每个连通分量大小
    uf_cluster_size_.assign(nlow, 0);
    for (std::size_t k = 0; k < nlow; ++k) {
      ++uf_cluster_size_[static_cast<std::size_t>(ufFind(static_cast<std::int32_t>(k)))];
    }

    // 膨胀：成团低强度点把其半径邻域内所有点一并标记剔除
    const std::uint32_t min_cluster =
      static_cast<std::uint32_t>(intensity_min_cluster_size_);
    for (std::size_t k = 0; k < nlow; ++k) {
      if (uf_cluster_size_[static_cast<std::size_t>(
            ufFind(static_cast<std::int32_t>(k)))] < min_cluster) {
        continue;  // 孤立低强度点：仅删自身，不膨胀
      }
      const std::int64_t cx =
        static_cast<std::int64_t>(std::floor(low_x_[k] * inv_cell));
      const std::int64_t cy =
        static_cast<std::int64_t>(std::floor(low_y_[k] * inv_cell));
      const std::int64_t cz =
        static_cast<std::int64_t>(std::floor(low_z_[k] * inv_cell));
      for (std::int64_t dx = -1; dx <= 1; ++dx) {
        for (std::int64_t dy = -1; dy <= 1; ++dy) {
          for (std::int64_t dz = -1; dz <= 1; ++dz) {
            const auto it = point_grid_.find(encodeBins(cx + dx, cy + dy, cz + dz));
            if (it == point_grid_.end()) continue;
            for (const std::uint32_t pi : it->second) {
              dust_point_pass_[pi] = 0;
            }
          }
        }
      }
    }
  }

  // Union-Find（路径压缩）
  std::int32_t ufFind(std::int32_t a)
  {
    while (uf_parent_[static_cast<std::size_t>(a)] != a) {
      uf_parent_[static_cast<std::size_t>(a)] =
        uf_parent_[static_cast<std::size_t>(uf_parent_[static_cast<std::size_t>(a)])];
      a = uf_parent_[static_cast<std::size_t>(a)];
    }
    return a;
  }

  void ufUnion(std::int32_t a, std::int32_t b)
  {
    a = ufFind(a);
    b = ufFind(b);
    if (a != b) uf_parent_[static_cast<std::size_t>(b)] = a;
  }

  // 第二遍（无降采样）：只收集通过除尘的点索引
  void collectDustKept(const sensor_msgs::msg::PointCloud2 & input)
  {
    const std::size_t num_points =
      static_cast<std::size_t>(input.width) * input.height;
    dust_keep_idx_.clear();
    dust_keep_idx_.reserve(num_points);
    for (std::size_t j = 0; j < num_points; ++j) {
      if (dustKeep(dust_point_keys_[j], j)) {
        dust_keep_idx_.push_back(j);
      }
    }
  }

  // 收集通过强度过滤（含连通膨胀）的点索引（无降采样、无除尘直通路径用）
  void collectIntensityKept(const sensor_msgs::msg::PointCloud2 & input)
  {
    const std::size_t num_points =
      static_cast<std::size_t>(input.width) * input.height;
    dust_keep_idx_.clear();
    dust_keep_idx_.reserve(num_points);
    for (std::size_t j = 0; j < num_points; ++j) {
      if (intensity_applied_ &&
          j < dust_point_pass_.size() && !dust_point_pass_[j]) {
        continue;
      }
      dust_keep_idx_.push_back(j);
    }
  }

  // 收集被强度+连通性过滤剔除的点索引（调试话题用）
  void collectIntensityFilteredOut(const sensor_msgs::msg::PointCloud2 & input)
  {
    const std::size_t num_points =
      static_cast<std::size_t>(input.width) * input.height;
    dust_keep_idx_.clear();
    dust_keep_idx_.reserve(num_points / 8);
    for (std::size_t j = 0; j < num_points; ++j) {
      if (intensity_applied_ &&
          j < dust_point_pass_.size() && !dust_point_pass_[j]) {
        dust_keep_idx_.push_back(j);  // 复用 dust_keep_idx_ 收集被剔除点
      }
    }
  }

  // 第二遍（降采样开）：扬尘判定 + 体素质心/强度累加（单遍）
  void applyDustThenVoxel(
    const sensor_msgs::msg::PointCloud2 & input, bool collect_kept)
  {
    const std::size_t num_points =
      static_cast<std::size_t>(input.width) * input.height;
    voxel_table_.ensureCapacity(num_points);
    voxel_table_.resetFrame();
    dust_keep_idx_.clear();
    if (collect_kept) dust_keep_idx_.reserve(num_points);

    sensor_msgs::PointCloud2ConstIterator<float> it_x(input, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(input, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(input, "z");
    sensor_msgs::PointCloud2ConstIterator<float> it_i(input, "intensity");

    const double inv_leaf = 1.0 / downsample_leaf_size_;
    std::size_t i = 0;
    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z, ++it_i, ++i) {
      if (!dustKeep(dust_point_keys_[i], i)) {
        continue;
      }
      if (collect_kept) {
        dust_keep_idx_.push_back(i);
      }
      const float x = *it_x, y = *it_y, z = *it_z;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      const std::int64_t ix = static_cast<std::int64_t>(std::floor(x * inv_leaf));
      const std::int64_t iy = static_cast<std::int64_t>(std::floor(y * inv_leaf));
      const std::int64_t iz = static_cast<std::int64_t>(std::floor(z * inv_leaf));
      voxel_table_.add(encodeBins(ix, iy, iz), x, y, z, *it_i);
    }
  }

  // 关闭除尘时的一遍体素化
  void voxelizeAll(const sensor_msgs::msg::PointCloud2 & input)
  {
    const std::size_t num_points =
      static_cast<std::size_t>(input.width) * input.height;
    voxel_table_.ensureCapacity(num_points);
    voxel_table_.resetFrame();

    sensor_msgs::PointCloud2ConstIterator<float> it_x(input, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(input, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(input, "z");
    sensor_msgs::PointCloud2ConstIterator<float> it_i(input, "intensity");

    const double inv_leaf = 1.0 / downsample_leaf_size_;
    std::size_t i = 0;
    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z, ++it_i, ++i) {
      // 强度过滤（含连通膨胀）结果已在前置 applyIntensityFilter 算好
      if (intensity_applied_ &&
          i < dust_point_pass_.size() && !dust_point_pass_[i]) {
        continue;
      }
      const float x = *it_x, y = *it_y, z = *it_z;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      const std::int64_t ix = static_cast<std::int64_t>(std::floor(x * inv_leaf));
      const std::int64_t iy = static_cast<std::int64_t>(std::floor(y * inv_leaf));
      const std::int64_t iz = static_cast<std::int64_t>(std::floor(z * inv_leaf));
      voxel_table_.add(encodeBins(ix, iy, iz), x, y, z, *it_i);
    }
  }

  // 把体素累加结果写成紧凑点云（x/y/z/intensity，16 B/点）
  void buildVoxelCloud(
    const sensor_msgs::msg::PointCloud2 & input, sensor_msgs::msg::PointCloud2 & out)
  {
    out.header.stamp = input.header.stamp;
    out.header.frame_id = frame_id_.empty() ? input.header.frame_id : frame_id_;
    out.height = 1;
    out.is_bigendian = false;
    out.is_dense = true;
    out.point_step = 4 * static_cast<std::uint32_t>(sizeof(float));
    out.fields.resize(4);
    static const char * const names[4] = {"x", "y", "z", "intensity"};
    for (std::size_t k = 0; k < 4; ++k) {
      out.fields[k].name = names[k];
      out.fields[k].offset = static_cast<std::uint32_t>(k * sizeof(float));
      out.fields[k].datatype = sensor_msgs::msg::PointField::FLOAT32;
      out.fields[k].count = 1;
    }
    out.width = static_cast<std::uint32_t>(voxel_table_.size());
    out.row_step = out.point_step * out.width;
    out.data.resize(out.row_step);
    std::uint8_t * dst = out.data.data();
    for (std::size_t idx : voxel_table_.used()) {
      const auto & c = voxel_table_.cell(idx);
      const float inv = 1.0f / static_cast<float>(c.n);
      const float values[4] = {c.sx * inv, c.sy * inv, c.sz * inv, c.si * inv};
      std::memcpy(dst, values, sizeof(values));
      dst += sizeof(values);
    }
  }

  void updateDustHistory()
  {
    if (dust_filter_history_frames_ > 0) {
      dust_history_.push_back(dust_bin_count_);
      while (static_cast<int>(dust_history_.size()) > dust_filter_history_frames_) {
        dust_history_.pop_front();
      }
    }
  }

  // =========================================================================
  // 地面平面分割 + range image 聚类除尘（LEGO-LOAM 式，更彻底）
  // =========================================================================

  // 平面拟合：只取 ground_fit_max_range_ 以内的点，狠降采样后 RANSAC 拟合地面平面。
  // 返回 false 表示近距点数不足、无法可靠拟合（调用方保留整帧不删除）。
  bool fitGroundPlane(
    const sensor_msgs::msg::PointCloud2 & input, Eigen::Vector4f & plane)
  {
    const double max_range = ground_fit_max_range_;
    const double max_range2 = max_range * max_range;

    ground_fit_cloud_->clear();
    ground_fit_cloud_->points.reserve(
      static_cast<std::size_t>(input.width) * input.height / 4);

    sensor_msgs::PointCloud2ConstIterator<float> it_x(input, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(input, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(input, "z");
    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
      const float x = *it_x, y = *it_y, z = *it_z;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      const double r2 =
        static_cast<double>(x) * x + static_cast<double>(y) * y;
      if (r2 > max_range2) continue;  // 只取近距离点（地面主导，拟合更稳）
      pcl::PointXYZI p;
      p.x = x; p.y = y; p.z = z;
      p.intensity = 0.0f;
      ground_fit_cloud_->points.push_back(p);
    }

    if (ground_fit_cloud_->points.size() < 100) {
      return false;
    }
    ground_fit_cloud_->width = ground_fit_cloud_->points.size();
    ground_fit_cloud_->height = 1;
    ground_fit_cloud_->is_dense = true;

    // 狠降采样（仅为计算地面效率，后续区分/投影仍用全量点云）
    pcl::PointCloud<pcl::PointXYZI>::Ptr fit = ground_fit_cloud_;
    if (ground_fit_leaf_size_ > 0.0) {
      pcl::VoxelGrid<pcl::PointXYZI> vg;
      vg.setInputCloud(ground_fit_cloud_);
      vg.setLeafSize(
        static_cast<float>(ground_fit_leaf_size_),
        static_cast<float>(ground_fit_leaf_size_),
        static_cast<float>(ground_fit_leaf_size_));
      vg.filter(*ground_fit_ds_);
      fit = ground_fit_ds_;
    }

    if (fit->points.size() < 50) {
      return false;
    }

    // RANSAC 平面拟合，约束法向量接近 z 轴（调平后地面近似水平）
    pcl::SACSegmentation<pcl::PointXYZI> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(ground_fit_distance_threshold_);
    seg.setMaxIterations(100);
    seg.setAxis(Eigen::Vector3f(0.0f, 0.0f, 1.0f));
    seg.setEpsAngle(static_cast<float>(ground_fit_normal_eps_deg_ * kDeg2Rad));
    seg.setInputCloud(fit);
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    pcl::ModelCoefficients::Ptr coeffs(new pcl::ModelCoefficients);
    seg.segment(*inliers, *coeffs);

    if (coeffs->values.size() < 4) {
      return false;
    }
    plane = Eigen::Vector4f(
      static_cast<float>(coeffs->values[0]),
      static_cast<float>(coeffs->values[1]),
      static_cast<float>(coeffs->values[2]),
      static_cast<float>(coeffs->values[3]));
    return true;
  }

  // 主流程：区分地面/非地面 → 非地面投影 range image → 角度判据聚类 → 小簇删除。
  // 结果写入 dust_keep_idx_（保留点全局索引）与 removed_cloud_（红色小簇点云）。
  // 返回 false 表示拟合失败（保留整帧）。
  bool applyGroundClusterFilter(const sensor_msgs::msg::PointCloud2 & input)
  {
    Eigen::Vector4f plane;
    if (!fitGroundPlane(input, plane)) {
      return false;
    }

    const int v = seg_vertical_scans_;
    const int h = seg_horizontal_scans_;
    const std::size_t img_size = static_cast<std::size_t>(v) * h;
    const std::size_t num_points =
      static_cast<std::size_t>(input.width) * input.height;

    const float a = plane[0], b = plane[1], c = plane[2], d = plane[3];
    const float inv_norm = 1.0f / std::sqrt(a * a + b * b + c * c);
    const float thickness = static_cast<float>(ground_plane_thickness_);
    // 非地面区分/投影/聚类同样只取该水平距离以内的点（与平面拟合共用同一距离上限）；
    // 距离以外的点不参与地面判定与聚类，原样保留。
    const float max_range2 = static_cast<float>(
      ground_fit_max_range_ * ground_fit_max_range_);

    const float ang_bottom =
      static_cast<float>(seg_vertical_angle_bottom_deg_ * kDeg2Rad);
    const float ang_top =
      static_cast<float>(seg_vertical_angle_top_deg_ * kDeg2Rad);
    const float ang_res_y = (ang_top - ang_bottom) / static_cast<float>(v - 1);
    const float fov = static_cast<float>(seg_horizontal_fov_deg_ * kDeg2Rad);
    const float ang_res_x = fov / static_cast<float>(h);
    const float half_fov = 0.5f * fov;

    range_mat_.assign(img_size, std::numeric_limits<float>::max());
    rep_idx_.assign(img_size, -1);
    ground_or_not_.assign(num_points, 0);
    ng_idx_.clear();
    ng_x_.clear();
    ng_y_.clear();
    ng_z_.clear();
    ng_pixel_.clear();
    ng_idx_.reserve(num_points / 4);

    sensor_msgs::PointCloud2ConstIterator<float> it_x(input, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(input, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(input, "z");

    std::size_t i = 0;
    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z, ++i) {
      const float x = *it_x, y = *it_y, z = *it_z;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;  // 非有限点：保留（不参与地面判定/聚类）
      }
      // 只处理 8m（ground_fit_max_range_）以内的点，远处点原样保留
      const float r2 = x * x + y * y;
      if (r2 > max_range2) {
        continue;
      }
      // 到地面平面的有符号距离，|dist| <= 厚度判为地面
      const float dist = (a * x + b * y + c * z + d) * inv_norm;
      if (std::fabs(dist) <= thickness) {
        continue;  // 地面点：保留，不参与聚类
      }

      // 非地面点：记录 + 投影到 range image（每像素保留最近点）
      ground_or_not_[i] = 1;
      ng_idx_.push_back(i);
      ng_x_.push_back(x);
      ng_y_.push_back(y);
      ng_z_.push_back(z);

      const float range = std::sqrt(x * x + y * y + z * z);
      std::int32_t pix = -1;
      if (range >= 0.1f) {
        const float ratio = std::max(-1.0f, std::min(1.0f, z / range));
        const float va = std::asin(ratio);
        const int row = static_cast<int>(
          std::lround((va - ang_bottom) / ang_res_y));
        if (row >= 0 && row < v) {
          const float ha = std::atan2(y, x);
          const int col = static_cast<int>(
            std::lround((ha + half_fov) / ang_res_x));
          if (col >= 0 && col < h) {
            pix = row * h + col;
            if (range < range_mat_[pix]) {
              range_mat_[pix] = range;
              rep_idx_[pix] = static_cast<std::int32_t>(i);
            }
          }
        }
      }
      ng_pixel_.push_back(pix);
    }

    // 聚类：BFS 4 邻域 + 距离夹角判据（label_mat_ 0=无点/未处理，>0=保留，<0=删除）
    labelRangeImage();

    // 收集：保留 = 地面/无效点 + 非地面大簇点（含越界/被遮挡点）；删除 = 小簇像素最近点
    dust_keep_idx_.clear();
    dust_keep_idx_.reserve(num_points);
    for (std::size_t k = 0; k < num_points; ++k) {
      if (!ground_or_not_[k]) {
        dust_keep_idx_.push_back(k);  // 地面点/非有限点保留
      }
    }

    removed_cloud_->clear();
    removed_cloud_->points.reserve(ng_idx_.size() / 8);
    for (std::size_t k = 0; k < ng_idx_.size(); ++k) {
      const std::int32_t pix = ng_pixel_[k];
      bool removed = false;
      if (pix >= 0 && rep_idx_[pix] == static_cast<std::int32_t>(ng_idx_[k])) {
        // 该点是其投影像素的最近点：由聚类结果决定去留
        if (label_mat_[pix] < 0) {
          removed = true;  // 小簇删除
        }
      }
      if (removed) {
        pcl::PointXYZRGB p;
        p.x = ng_x_[k];
        p.y = ng_y_[k];
        p.z = ng_z_[k];
        p.r = 255;
        p.g = 0;
        p.b = 0;
        removed_cloud_->points.push_back(p);
      } else {
        dust_keep_idx_.push_back(ng_idx_[k]);  // 大簇/越界/被遮挡点保留
      }
    }
    removed_cloud_->width = removed_cloud_->points.size();
    removed_cloud_->height = 1;
    removed_cloud_->is_dense = true;

    return true;
  }

  // range image 角度判据聚类：4 邻域 BFS，相邻像素切向角 tan 判据（LEGO-LOAM 同款）。
  // 小簇（点数 < seg_min_points_）标记为 -1（删除），其余 >0（保留）。
  void labelRangeImage()
  {
    const int v = seg_vertical_scans_;
    const int h = seg_horizontal_scans_;
    const std::size_t img_size = static_cast<std::size_t>(v) * h;
    label_mat_.assign(img_size, 0);

    const float tan_theta =
      std::tan(static_cast<float>(seg_theta_deg_ * kDeg2Rad));
    const float ang_res_y = static_cast<float>(
      (seg_vertical_angle_top_deg_ - seg_vertical_angle_bottom_deg_) *
      kDeg2Rad) / static_cast<float>(v - 1);
    const float ang_res_x =
      static_cast<float>(seg_horizontal_fov_deg_ * kDeg2Rad) /
      static_cast<float>(h);
    const int min_points = seg_min_points_;

    const int dr[4] = {-1, 1, 0, 0};  // 上/下/左/右
    const int dc[4] = {0, 0, -1, 1};
    const float alpha_step[4] = {ang_res_y, ang_res_y, ang_res_x, ang_res_x};

    seg_queue_.clear();
    seg_queue_.reserve(img_size);

    for (int row = 0; row < v; ++row) {
      for (int col = 0; col < h; ++col) {
        const std::int32_t start = row * h + col;
        if (label_mat_[start] != 0) continue;
        if (rep_idx_[start] < 0) continue;  // 无有效点

        // BFS
        seg_queue_.clear();
        seg_queue_.push_back(start);
        label_mat_[start] = 1;  // 当前簇临时标记
        for (std::size_t qh = 0; qh < seg_queue_.size(); ++qh) {
          const std::int32_t cur = seg_queue_[qh];
          const int r0 = cur / h;
          const int c0 = cur % h;
          const float d_cur = range_mat_[cur];
          for (int k = 0; k < 4; ++k) {
            const int r1 = r0 + dr[k];
            const int c1 = c0 + dc[k];
            if (r1 < 0 || r1 >= v || c1 < 0 || c1 >= h) {
              continue;  // 视场边缘不环绕
            }
            const std::int32_t nidx = r1 * h + c1;
            if (label_mat_[nidx] != 0) continue;
            if (rep_idx_[nidx] < 0) continue;

            const float d1 = std::max(d_cur, range_mat_[nidx]);
            const float d2 = std::min(d_cur, range_mat_[nidx]);
            const float alpha = alpha_step[k];
            const float denom = d1 - d2 * std::cos(alpha);
            if (denom <= 0.0f) continue;
            const float tang = d2 * std::sin(alpha) / denom;
            if (tang > tan_theta) {
              label_mat_[nidx] = 1;
              seg_queue_.push_back(nidx);
            }
          }
        }

        if (static_cast<int>(seg_queue_.size()) < min_points) {
          // 小簇：整簇标记为删除
          for (const std::int32_t q : seg_queue_) {
            label_mat_[q] = -1;
          }
        }
        // 否则保持 >0（保留簇）
      }
    }
  }

  // 发布非地面点云（保留原始字段）与被删除小簇点云（红色，rviz 对比用），
  // 以及拼接后的点云（地面 + 去灰尘非地面，调用前 cluster_filtered_buf_ 已填好）
  void publishGroundClusterOutputs(const sensor_msgs::msg::PointCloud2 & input)
  {
    if (pub_non_ground_->get_subscription_count() > 0 && !ng_idx_.empty()) {
      fillCloudFromIndices(input, ng_idx_, non_ground_buf_);
      if (!frame_id_.empty()) non_ground_buf_.header.frame_id = frame_id_;
      pub_non_ground_->publish(non_ground_buf_);
    }
    if (pub_removed_->get_subscription_count() > 0 &&
        !removed_cloud_->points.empty()) {
      pcl::toROSMsg(*removed_cloud_, removed_msg_);
      removed_msg_.header.stamp = input.header.stamp;
      removed_msg_.header.frame_id =
        frame_id_.empty() ? input.header.frame_id : frame_id_;
      pub_removed_->publish(removed_msg_);
    }
    if (pub_clean_cloud_->get_subscription_count() > 0 &&
        !cluster_filtered_buf_.data.empty()) {
      pub_clean_cloud_->publish(cluster_filtered_buf_);
    }
  }

  // 统计离群点过滤：与 pcl::StatisticalOutlierRemoval 同算法（到 k 近邻的平均距离，
  // 超过 mean + std_mul*stddev 的点剔除），但用 OpenMP 并行 kNN 查询。
  // （pcl::KdTreeFLANN::nearestKSearch 为 const，内部局部缓冲，可并发调用。）
  void statisticalOutlierRemovalOmp(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr & input,
    pcl::PointCloud<pcl::PointXYZI>::Ptr & output)
  {
    output->clear();
    const int n = static_cast<int>(input->size());
    const int k = outlier_mean_k_;
    if (n <= k + 1) {
      *output = *input;
      return;
    }

    sor_kdtree_.setInputCloud(input);
    sor_distances_.assign(static_cast<std::size_t>(n), 0.0f);
    int valid = 0;

    #pragma omp parallel
    {
      std::vector<int> nn_idx(static_cast<std::size_t>(k) + 1);
      std::vector<float> nn_d(static_cast<std::size_t>(k) + 1);
      int local_valid = 0;
      #pragma omp for schedule(static)
      for (int i = 0; i < n; ++i) {
        const auto & p = (*input)[static_cast<std::size_t>(i)];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
          sor_distances_[static_cast<std::size_t>(i)] = 0.0f;
          continue;
        }
        const int found = sor_kdtree_.nearestKSearch(p, k + 1, nn_idx, nn_d);
        if (found <= 0) {
          sor_distances_[static_cast<std::size_t>(i)] = 0.0f;
          continue;
        }
        double dist_sum = 0.0;
        int cnt = 0;
        for (int j = 0; j < found && cnt < k; ++j) {
          if (nn_idx[static_cast<std::size_t>(j)] == i) continue;  // 跳过查询点自身
          dist_sum += std::sqrt(static_cast<double>(nn_d[static_cast<std::size_t>(j)]));
          ++cnt;
        }
        if (cnt == 0) {
          sor_distances_[static_cast<std::size_t>(i)] = 0.0f;
          continue;
        }
        // 与 PCL 一致：固定除以 mean_k
        sor_distances_[static_cast<std::size_t>(i)] =
          static_cast<float>(dist_sum / static_cast<double>(k));
        ++local_valid;
      }
      #pragma omp atomic
      valid += local_valid;
    }

    if (valid < 2) {
      *output = *input;
      return;
    }

    double sum = 0.0, sq_sum = 0.0;
    for (int i = 0; i < n; ++i) {
      const double d = static_cast<double>(sor_distances_[static_cast<std::size_t>(i)]);
      sum += d;
      sq_sum += d * d;
    }
    const double mean = sum / static_cast<double>(valid);
    const double variance =
      (sq_sum - sum * sum / static_cast<double>(valid)) /
      (static_cast<double>(valid) - 1.0);
    const double stddev = std::sqrt(std::max(0.0, variance));
    const double threshold = mean + outlier_std_mul_ * stddev;

    output->points.resize(static_cast<std::size_t>(n));
    int out_n = 0;
    for (int i = 0; i < n; ++i) {
      if (static_cast<double>(sor_distances_[static_cast<std::size_t>(i)]) > threshold) {
        continue;
      }
      (*output)[static_cast<std::size_t>(out_n++)] = (*input)[static_cast<std::size_t>(i)];
    }
    output->points.resize(static_cast<std::size_t>(out_n));
    output->width = static_cast<std::uint32_t>(out_n);
    output->height = 1;
    output->is_dense = input->is_dense;
  }

  // GPU 预处理：强度过滤 + 扬尘过滤 + 体素降采样，输出紧凑体素点云（x,y,z,intensity）
  bool runGpuPreprocess(
    const sensor_msgs::msg::PointCloud2 & input,
    sensor_msgs::msg::PointCloud2 & compact_out)
  {
#ifdef PCP_HAVE_CUDA
    if (!gpu_ || !gpu_ready_) return false;

    int ox = -1, oy = -1, oz = -1, oi = -1;
    for (const auto & f : input.fields) {
      if (f.datatype != sensor_msgs::msg::PointField::FLOAT32) continue;
      if (f.name == "x") ox = static_cast<int>(f.offset);
      else if (f.name == "y") oy = static_cast<int>(f.offset);
      else if (f.name == "z") oz = static_cast<int>(f.offset);
      else if (f.name == "intensity") oi = static_cast<int>(f.offset);
    }
    if (ox < 0 || oy < 0 || oz < 0) return false;

    const int n = static_cast<int>(input.width) * static_cast<int>(input.height);
    if (n <= 0 || input.data.empty()) return false;

    pcp_gpu::IntensityParams ip;
    ip.threshold = intensity_threshold_;
    ip.connect_radius = intensity_connect_radius_;
    ip.min_cluster_size = intensity_min_cluster_size_;
    const double cos_az = std::cos(intensity_protect_azimuth_deg_ * kDeg2Rad);
    ip.protect_cos_az2 = cos_az * cos_az;
    ip.protect_tan_el = std::tan(intensity_protect_elevation_deg_ * kDeg2Rad);

    pcp_gpu::DustParams dp;
    dp.horiz_angle_res_deg = dust_horiz_angle_res_deg_;
    dp.vert_angle_res_deg = dust_vert_angle_res_deg_;
    dp.range_res = dust_range_res_;
    dp.range_growth = dust_range_growth_;
    dp.min_density = dust_min_density_;

    pcp_gpu::PostParams post;
    post.do_sor = enable_outlier_filter_;
    post.sor_k = outlier_mean_k_;
    post.sor_std_mul = outlier_std_mul_;
    post.do_smooth = enable_smooth_;
    post.smooth_k = smooth_k_neighbors_;
    post.sigma_s = smooth_spatial_sigma_;
    post.sigma_z = smooth_height_sigma_;

    const bool want_removed = pub_intensity_filtered_out_->get_subscription_count() > 0;

    if (!gpu_->process(
        input.data.data(), n, static_cast<int>(input.point_step),
        ox, oy, oz, oi,
        enable_intensity_filter_, ip,
        true, dp,
        downsample_leaf_size_,
        post,
        gpu_voxels_,
        gpu_final_,
        want_removed ? &gpu_removed_raw_ : nullptr,
        want_removed ? &gpu_removed_count_ : nullptr))
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "GPU preprocess failed (%s), fallback to CPU", gpu_->lastError());
      return false;
    }

    // GPU 最终点云（SOR + 平滑后）→ PCL 点云
    cloud_gpu_result_->clear();
    cloud_gpu_result_->points.resize(gpu_final_.size());
    for (std::size_t k = 0; k < gpu_final_.size(); ++k) {
      pcl::PointXYZI p;
      p.x = gpu_final_[k].x;
      p.y = gpu_final_[k].y;
      p.z = gpu_final_[k].z;
      p.intensity = gpu_final_[k].intensity;
      (*cloud_gpu_result_)[k] = p;
    }
    cloud_gpu_result_->width = static_cast<std::uint32_t>(gpu_final_.size());
    cloud_gpu_result_->height = 1;
    cloud_gpu_result_->is_dense = true;

    // 调试话题：强度过滤剔除点云（保留原字段布局，仅当有订阅者）
    if (want_removed) {
      sensor_msgs::msg::PointCloud2 & out = intensity_out_buf_;
      out.header = input.header;
      if (!frame_id_.empty()) out.header.frame_id = frame_id_;
      out.height = 1;
      out.width = gpu_removed_count_;
      out.fields = input.fields;
      out.is_bigendian = input.is_bigendian;
      out.point_step = input.point_step;
      out.row_step = out.point_step * out.width;
      out.is_dense = input.is_dense;
      out.data.swap(gpu_removed_raw_);
      pub_intensity_filtered_out_->publish(out);
      out.data.swap(gpu_removed_raw_);  // 换回以复用缓冲
    }

    compact_out.header.stamp = input.header.stamp;
    compact_out.header.frame_id = frame_id_.empty() ? input.header.frame_id : frame_id_;
    compact_out.height = 1;
    compact_out.is_bigendian = false;
    compact_out.is_dense = true;
    compact_out.point_step = 4 * static_cast<std::uint32_t>(sizeof(float));
    compact_out.fields.resize(4);
    static const char * const names[4] = {"x", "y", "z", "intensity"};
    for (std::size_t k = 0; k < 4; ++k) {
      compact_out.fields[k].name = names[k];
      compact_out.fields[k].offset = static_cast<std::uint32_t>(k * sizeof(float));
      compact_out.fields[k].datatype = sensor_msgs::msg::PointField::FLOAT32;
      compact_out.fields[k].count = 1;
    }
    compact_out.width = static_cast<std::uint32_t>(gpu_voxels_.size());
    compact_out.row_step = compact_out.point_step * compact_out.width;
    compact_out.data.resize(compact_out.row_step);
    if (!gpu_voxels_.empty()) {
      std::memcpy(
        compact_out.data.data(), gpu_voxels_.data(),
        gpu_voxels_.size() * sizeof(pcp_gpu::VoxelPoint));
    }
    return true;
#else
    (void)input;
    (void)compact_out;
    return false;
#endif
  }

  void smoothHeightCloud(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr & input,
    pcl::PointCloud<pcl::PointXYZI>::Ptr & output)
  {
    output->clear();
    if (input->empty()) return;

    // 双边滤波高度平滑：把 z 置 0 构建 2D kdtree 找 k 个水平最近邻，
    // 对高度 z 做「空间距离 × 高度差」双高斯加权平均（保边：地面被平滑，
    // 石头等凸起因高度差大而几乎不参与平均，高度与边缘得以保留）。
    //   w_j = exp(-d_xy² / (2 σ_s²)) * exp(-(z_j - z_i)² / (2 σ_r²))
    // σ_s / σ_r <= 0 时对应核退化为 1（σ_r=0 → 普通 kNN 均值，保持旧行为）。
    smooth_xy_->clear();
    smooth_xy_->resize(input->size());
    for (std::size_t i = 0; i < input->size(); ++i) {
      (*smooth_xy_)[i] = (*input)[i];
      (*smooth_xy_)[i].z = 0.0f;
    }

    smooth_kdtree_.setInputCloud(smooth_xy_);

    const int k = std::max(1, smooth_k_neighbors_);
    // 预计算指数系数：inv2 = -1 / (2 σ²)；σ <= 0 时置 0 表示该核不参与（权重恒为 1）
    const double inv2_sigma_s2 =
      smooth_spatial_sigma_ > 0.0
        ? -0.5 / (smooth_spatial_sigma_ * smooth_spatial_sigma_)
        : 0.0;
    const double inv2_sigma_z2 =
      smooth_height_sigma_ > 0.0
        ? -0.5 / (smooth_height_sigma_ * smooth_height_sigma_)
        : 0.0;

    const std::size_t n = input->size();
    output->resize(n);

    // 逐点 kNN 查询与加权完全独立：OpenMP 并行（查询线程安全，各用私有缓冲）
    #pragma omp parallel
    {
      std::vector<int> neighbors(static_cast<std::size_t>(k), -1);
      std::vector<float> dists(static_cast<std::size_t>(k), 0.0f);
      #pragma omp for schedule(static)
      for (std::size_t i = 0; i < n; ++i) {
        const auto & p = (*input)[i];
        double z_num = static_cast<double>(p.z);  // 自身权重 1
        double w_sum = 1.0;
        const int found = smooth_kdtree_.nearestKSearch(
          (*smooth_xy_)[i], k, neighbors, dists);
        for (int j = 0; j < found; ++j) {
          const int ni = neighbors[static_cast<std::size_t>(j)];
          if (ni == static_cast<int>(i)) continue;
          const double dz =
            static_cast<double>((*input)[static_cast<std::size_t>(ni)].z) -
            static_cast<double>(p.z);
          double w = 1.0;
          if (inv2_sigma_z2 != 0.0) {
            w *= std::exp(inv2_sigma_z2 * dz * dz);
          }
          if (inv2_sigma_s2 != 0.0) {
            // nearestKSearch 返回平方距离（水平方向，因输入 z 已置 0）
            const double d2 = static_cast<double>(dists[static_cast<std::size_t>(j)]);
            w *= std::exp(inv2_sigma_s2 * d2);
          }
          z_num += w * static_cast<double>((*input)[static_cast<std::size_t>(ni)].z);
          w_sum += w;
        }
        (*output)[i] = p;  // 保留 intensity 等字段
        (*output)[i].z = static_cast<float>(z_num / w_sum);
      }
    }
    output->width = output->size();
    output->height = 1;
    output->is_dense = true;
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_dust_filtered_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_downsampled_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_intensity_filtered_out_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_non_ground_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_removed_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_clean_cloud_;

  std::string input_topic_, output_topic_, frame_id_;
  std::string dust_filtered_topic_, downsampled_topic_;
  std::string intensity_filtered_out_topic_;
  std::string non_ground_topic_, removed_cluster_topic_, clean_cloud_topic_;

  bool enable_dust_filter_;
  double dust_horiz_angle_res_deg_, dust_vert_angle_res_deg_;
  double dust_range_res_, dust_range_growth_;
  int dust_min_density_;
  int dust_filter_history_frames_;

  bool enable_intensity_filter_;
  double intensity_threshold_;
  double intensity_connect_radius_;
  int intensity_min_cluster_size_;
  double intensity_protect_azimuth_deg_;
  double intensity_protect_elevation_deg_;

  // ---- 地面平面分割 + range image 聚类除尘参数 ----
  bool enable_ground_cluster_filter_;
  double ground_fit_max_range_;
  double ground_fit_leaf_size_;
  double ground_fit_distance_threshold_;
  double ground_fit_normal_eps_deg_;
  double ground_plane_thickness_;
  int seg_vertical_scans_;
  int seg_horizontal_scans_;
  double seg_vertical_angle_bottom_deg_;
  double seg_vertical_angle_top_deg_;
  double seg_horizontal_fov_deg_;
  double seg_theta_deg_;
  int seg_min_points_;
  bool intensity_applied_{false};  // 本帧是否已执行强度过滤（dust_point_pass_ 有效）

  bool enable_downsample_;
  double downsample_leaf_size_;

  bool enable_outlier_filter_;
  int outlier_mean_k_;
  double outlier_std_mul_;

  bool enable_smooth_;
  int smooth_k_neighbors_;
  double smooth_spatial_sigma_;
  double smooth_height_sigma_;

  // ---- 并行/GPU 加速 ----
  bool use_gpu_{true};
  int omp_threads_{0};
  bool gpu_ready_{false};
#ifdef PCP_HAVE_CUDA
  std::unique_ptr<pcp_gpu::GpuPreprocess> gpu_;
  std::vector<pcp_gpu::VoxelPoint> gpu_voxels_;
  std::vector<pcp_gpu::VoxelPoint> gpu_final_;
  std::vector<std::uint8_t> gpu_removed_raw_;
  std::uint32_t gpu_removed_count_{0};
#endif
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_gpu_result_{
    new pcl::PointCloud<pcl::PointXYZI>};
  pcl::KdTreeFLANN<pcl::PointXYZI> sor_kdtree_;
  std::vector<float> sor_distances_;

  // ---- 可选阶段计时 ----
  bool profile_timing_{false};
  int profile_log_every_{50};
  int profile_frames_{0};
  std::array<double, 5> prof_ms_{0.0, 0.0, 0.0, 0.0, 0.0};

  // ---- 跨帧复用的工作缓冲（避免每帧数 MB 分配 -> 缺页/清零的系统态开销）----
  // 注意：本工程 PCL 的 PointCloud::Ptr = boost::shared_ptr，不能用 std::make_shared
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_ds_{
    new pcl::PointCloud<pcl::PointXYZI>};
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_denoised_{
    new pcl::PointCloud<pcl::PointXYZI>};
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_smooth_{
    new pcl::PointCloud<pcl::PointXYZI>};
  pcl::PointCloud<pcl::PointXYZI>::Ptr smooth_xy_{
    new pcl::PointCloud<pcl::PointXYZI>};
  pcl::KdTreeFLANN<pcl::PointXYZI> smooth_kdtree_;
  std::vector<int> smooth_neighbors_;
  std::vector<float> smooth_dists_;
  std::vector<int> nan_indices_;

  sensor_msgs::msg::PointCloud2 dust_buf_;
  sensor_msgs::msg::PointCloud2 intensity_buf_;
  sensor_msgs::msg::PointCloud2 intensity_out_buf_;
  sensor_msgs::msg::PointCloud2 downsampled_msg_;
  sensor_msgs::msg::PointCloud2 output_msg_;
  sensor_msgs::msg::PointCloud2 compact_msg_;

  FlatCounter dust_bin_count_;
  VoxelAccumulator voxel_table_;
  std::vector<std::int64_t> dust_point_keys_;
  std::vector<std::uint8_t> dust_point_pass_;
  std::vector<std::size_t> dust_keep_idx_;
  std::deque<FlatCounter> dust_history_;

  // ---- 强度连通膨胀过滤的工作缓冲（跨帧复用，避免每帧分配）----
  std::unordered_map<std::int64_t, std::vector<std::uint32_t>> point_grid_;
  std::unordered_map<std::int64_t, std::vector<std::uint32_t>> low_grid_;
  std::vector<std::uint32_t> low_intensity_idx_;
  std::vector<float> low_x_, low_y_, low_z_;
  std::vector<std::int32_t> uf_parent_;
  std::vector<std::uint32_t> uf_cluster_size_;

  // ---- 地面平面分割 + range image 聚类除尘的工作缓冲（跨帧复用）----
  pcl::PointCloud<pcl::PointXYZI>::Ptr ground_fit_cloud_{
    new pcl::PointCloud<pcl::PointXYZI>};
  pcl::PointCloud<pcl::PointXYZI>::Ptr ground_fit_ds_{
    new pcl::PointCloud<pcl::PointXYZI>};
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr removed_cloud_{
    new pcl::PointCloud<pcl::PointXYZRGB>};
  // range image：range_mat_ 像素值=最近点 range；rep_idx_ 像素对应全局点索引(-1 空)
  std::vector<float> range_mat_;
  std::vector<std::int32_t> rep_idx_;
  std::vector<std::int32_t> label_mat_;  // 0=无点/未处理，>0=保留簇，<0=删除簇
  std::vector<std::int32_t> seg_queue_;  // BFS 队列（像素索引）
  // 逐点标记：ground_or_not_ 1=非地面；ng_* 非地面点列表（索引/坐标/投影像素）
  std::vector<std::uint8_t> ground_or_not_;
  std::vector<std::size_t> ng_idx_;
  std::vector<float> ng_x_, ng_y_, ng_z_;
  std::vector<std::int32_t> ng_pixel_;
  sensor_msgs::msg::PointCloud2 cluster_filtered_buf_;
  sensor_msgs::msg::PointCloud2 non_ground_buf_;
  sensor_msgs::msg::PointCloud2 removed_msg_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PointCloudPreprocess>());
  rclcpp::shutdown();
  return 0;
}
