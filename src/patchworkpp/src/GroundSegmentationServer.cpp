#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Core>

// Patchwork++-ROS
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "GroundSegmentationServer.hpp"
#include "Utils.hpp"

namespace patchworkpp_ros {

using utils::EigenMatToColoredPointCloud2;
using utils::EigenMatToPointCloud2;
using utils::GetTimestamps;
using utils::PointCloud2ToEigen;

namespace {
std::vector<int> ToIntVector(const std::vector<int64_t> &in) {
  return std::vector<int>(in.begin(), in.end());
}
std::vector<int64_t> ToInt64Vector(const std::vector<int> &in) {
  return std::vector<int64_t>(in.begin(), in.end());
}
uint8_t ClampToByte(const int64_t v) {
  return static_cast<uint8_t>(std::clamp<int64_t>(v, 0, 255));
}

// ---------------------------------------------------------------------------
// Voxel-grid downsample of the incoming cloud, applied before the ground segmentation.
// One point per occupied voxel of edge `leaf` [m]: voxel = floor(p / leaf); the output
// point is the mean of the points inside the voxel (x, y, z and, if present, intensity).
// ---------------------------------------------------------------------------
Eigen::MatrixXf VoxelDownsample(const Eigen::MatrixXf &in, const double leaf) {
  if (leaf <= 0.0 || in.rows() == 0) return in;
  const int ncols  = static_cast<int>(in.cols());
  const double inv = 1.0 / leaf;
  constexpr int64_t kBias = 1 << 20;  // keeps the 21-bit voxel index fields non-negative
  Eigen::MatrixXf out = Eigen::MatrixXf::Zero(in.rows(), ncols);
  std::vector<int> counts;
  counts.reserve(static_cast<size_t>(in.rows()));
  std::unordered_map<int64_t, int> voxel_row;
  voxel_row.reserve(static_cast<size_t>(in.rows()));
  int n = 0;
  for (Eigen::Index i = 0; i < in.rows(); ++i) {
    const double x = in(i, 0), y = in(i, 1), z = in(i, 2);
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
    const int64_t ix = static_cast<int64_t>(std::floor(x * inv)) + kBias;
    const int64_t iy = static_cast<int64_t>(std::floor(y * inv)) + kBias;
    const int64_t iz = static_cast<int64_t>(std::floor(z * inv)) + kBias;
    const int64_t key = (ix << 42) | (iy << 21) | iz;
    auto it = voxel_row.find(key);
    if (it == voxel_row.end()) {
      voxel_row.emplace(key, n);
      out.row(n) = in.row(i);
      counts.push_back(1);
      ++n;
    } else {
      const int r = it->second;
      out.row(r) += in.row(i);
      ++counts[static_cast<size_t>(r)];
    }
  }
  out.conservativeResize(n, ncols);
  for (int r = 0; r < n; ++r) {
    out.row(r) /= static_cast<float>(counts[static_cast<size_t>(r)]);
  }
  return out;
}

// ---------------------------------------------------------------------------
// Rejected whole patches: one style per PatchRejectReason (index == enum value).
// The same RGB is used for the rejected-patch point cloud (RGB8) and for the labels.
// `label` must stay ASCII: rviz2 (galactic) draws marker text byte by byte and does
// not decode UTF-8.
// ---------------------------------------------------------------------------
struct RejectReasonStyle {
  const char *label;
  uint8_t r, g, b;
};

constexpr RejectReasonStyle kRejectReasonStyles[] = {
    {"FewPts", 178, 178, 178},    // 0 FewPoints  : < num_min_pts points (grey)
    {"NoPlane", 255, 0, 255},     // 1 NoPlane    : no point within th_dist (magenta)
    {"RVPF-Vert", 0, 255, 255},   // 2 Rvpf       : vertical plane removed by R-VPF (cyan)
    {"NotUpright", 255, 128, 0},  // 3 NotUpright : |normal.z| too small (orange)
    {"Heading", 0, 128, 255},     // 4 Heading    : plane not below the sensor (blue)
    {"OverThr", 255, 0, 51},      // 5 Thresholds : elevation/flatness exceeded, TGR rejected (red)
};
constexpr int kNumRejectReasons =
    static_cast<int>(sizeof(kRejectReasonStyles) / sizeof(kRejectReasonStyles[0]));
constexpr RejectReasonStyle kRejectReasonFallback{"Unknown", 255, 255, 255};

const RejectReasonStyle &RejectStyleOf(const int reason) {
  if (reason >= 0 && reason < kNumRejectReasons) return kRejectReasonStyles[reason];
  return kRejectReasonFallback;
}
}  // namespace

// ---------------------------------------------------------------------------
// Parameter loaders
// ---------------------------------------------------------------------------

patchwork::Params GroundSegmentationServer::loadPlusplusParamsFromROS() {
  patchwork::Params params;

  params.sensor_height = declare_parameter<double>("sensor_height", params.sensor_height);
  params.num_iter      = declare_parameter<int>("num_iter", params.num_iter);
  params.num_lpr       = declare_parameter<int>("num_lpr", params.num_lpr);
  params.num_min_pts   = declare_parameter<int>("num_min_pts", params.num_min_pts);
  params.th_seeds      = declare_parameter<double>("th_seeds", params.th_seeds);

  params.th_dist    = declare_parameter<double>("th_dist", params.th_dist);
  params.th_seeds_v = declare_parameter<double>("th_seeds_v", params.th_seeds_v);
  params.th_dist_v  = declare_parameter<double>("th_dist_v", params.th_dist_v);

  params.max_range       = declare_parameter<double>("max_range", params.max_range);
  params.min_range       = declare_parameter<double>("min_range", params.min_range);
  params.uprightness_thr = declare_parameter<double>("uprightness_thr", params.uprightness_thr);
  params.adaptive_seed_selection_margin = declare_parameter<double>(
      "adaptive_seed_selection_margin", params.adaptive_seed_selection_margin);

  // Concentric Zone Model layout
  params.num_zones = declare_parameter<int>("num_zones", params.num_zones);
  if (params.num_zones != 4) {
    RCLCPP_WARN(get_logger(),
                "num_zones=%d is not supported by Patchwork++ (the CZM code is hard-coded for 4 "
                "zones); falling back to num_zones=4",
                params.num_zones);
    params.num_zones = 4;
  }
  const std::vector<int> default_rings = params.num_rings_each_zone;
  const std::vector<int> default_sectors = params.num_sectors_each_zone;
  params.num_rings_each_zone = ToIntVector(declare_parameter<std::vector<int64_t>>(
      "num_rings_each_zone", ToInt64Vector(default_rings)));
  params.num_sectors_each_zone = ToIntVector(declare_parameter<std::vector<int64_t>>(
      "num_sectors_each_zone", ToInt64Vector(default_sectors)));
  if (params.num_rings_each_zone.size() < 4 || params.num_sectors_each_zone.size() < 4) {
    RCLCPP_WARN(get_logger(),
                "num_rings_each_zone / num_sectors_each_zone need 4 entries (one per zone); "
                "falling back to the defaults");
    params.num_rings_each_zone   = default_rings;
    params.num_sectors_each_zone = default_sectors;
  }

  // Ground Likelihood Estimation (GLE) adaptive thresholds.
  // NOTE: num_rings_of_interest must stay <= 4 — upstream stores the
  // per-ring statistics in fixed-size `update_elevation_[4]` arrays.
  params.num_rings_of_interest = declare_parameter<int>("num_rings_of_interest", params.num_rings_of_interest);
  if (params.num_rings_of_interest > 4) {
    RCLCPP_WARN(get_logger(),
                "num_rings_of_interest=%d > 4 is not supported (fixed-size upstream buffers); "
                "clamping to 4",
                params.num_rings_of_interest);
    params.num_rings_of_interest = 4;
  }
  params.elevation_thr = declare_parameter<std::vector<double>>("elevation_thr", params.elevation_thr);
  params.flatness_thr  = declare_parameter<std::vector<double>>("flatness_thr", params.flatness_thr);
  if (params.elevation_thr.size() < 4) {
    params.elevation_thr.resize(std::max<size_t>(4, params.elevation_thr.size()), 0.0);
  }
  if (params.flatness_thr.size() < 4) {
    params.flatness_thr.resize(std::max<size_t>(4, params.flatness_thr.size()), 0.0);
  }

  params.max_flatness_storage  = declare_parameter<int>("max_flatness_storage", params.max_flatness_storage);
  params.max_elevation_storage = declare_parameter<int>("max_elevation_storage", params.max_elevation_storage);

  // RNR expects intensity normalised to [0, 1]; the LinGongMine rslidar clouds carry raw
  // 0..110 intensity values, so it is disabled by default.
  params.enable_RNR  = declare_parameter<bool>("enable_RNR", false);
  params.enable_RVPF = declare_parameter<bool>("enable_RVPF", params.enable_RVPF);
  params.enable_TGR  = declare_parameter<bool>("enable_TGR", params.enable_TGR);

  // Patches with < num_min_pts points are merged into a neighbour instead of being rejected
  params.enable_patch_merge =
      declare_parameter<bool>("enable_patch_merge", params.enable_patch_merge);
  params.patch_merge_max_aspect = declare_parameter<double>(
      "patch_merge_max_aspect", params.patch_merge_max_aspect);
  params.patch_merge_sliver_ratio = declare_parameter<double>(
      "patch_merge_sliver_ratio", params.patch_merge_sliver_ratio);

  // Horizontal FOV of the sensor in the frame of the incoming cloud (>= 360 = full circle).
  // The CZM sectors of every zone are spread over this FOV instead of the full circle.
  params.fov_deg = declare_parameter<double>("fov_deg", params.fov_deg);
  if (params.fov_deg > 0.0 && params.fov_deg < 360.0) {
    RCLCPP_INFO(get_logger(),
                "fov_deg=%.1f: CZM sectors of every zone cover [-%.1f, +%.1f] deg around the +X "
                "axis (sector width = fov_deg / num_sectors_each_zone)",
                params.fov_deg, 0.5 * params.fov_deg, 0.5 * params.fov_deg);
  }

  params.verbose = declare_parameter<bool>("verbose", params.verbose);

  return params;
}

patchwork::PatchworkParams GroundSegmentationServer::loadClassicParamsFromROS() {
  patchwork::PatchworkParams params;

  params.sensor_height = declare_parameter<double>("sensor_height", params.sensor_height);
  params.max_range     = declare_parameter<double>("max_range", params.max_range);
  params.min_range     = declare_parameter<double>("min_range", params.min_range);

  params.num_iter    = declare_parameter<int>("num_iter", params.num_iter);
  params.num_lpr     = declare_parameter<int>("num_lpr", params.num_lpr);
  params.num_min_pts = declare_parameter<int>("num_min_pts", params.num_min_pts);
  params.th_seeds    = declare_parameter<double>("th_seeds", params.th_seeds);
  params.th_dist     = declare_parameter<double>("th_dist", params.th_dist);

  params.uprightness_thr = declare_parameter<double>("uprightness_thr", params.uprightness_thr);

  params.adaptive_seed_selection_margin = declare_parameter<double>(
      "adaptive_seed_selection_margin", params.adaptive_seed_selection_margin);

  params.using_global_thr = declare_parameter<bool>("using_global_thr", params.using_global_thr);
  params.global_elevation_thr =
      declare_parameter<double>("global_elevation_thr", params.global_elevation_thr);

  params.ATAT_ON        = declare_parameter<bool>("ATAT_ON", params.ATAT_ON);
  params.max_h_for_ATAT = declare_parameter<double>("max_h_for_ATAT", params.max_h_for_ATAT);
  params.num_sectors_for_ATAT =
      declare_parameter<int>("num_sectors_for_ATAT", params.num_sectors_for_ATAT);
  params.noise_bound = declare_parameter<double>("noise_bound", params.noise_bound);

  params.verbose = declare_parameter<bool>("verbose", params.verbose);

  return params;
}

// ---------------------------------------------------------------------------
// Constructor
// ---------------------------------------------------------------------------

GroundSegmentationServer::GroundSegmentationServer(const rclcpp::NodeOptions &options)
    : rclcpp::Node("patchworkpp_node", options) {
  // Empty => keep the frame_id of the incoming cloud (e.g. `rear_rslidar`)
  base_frame_ = declare_parameter<std::string>("base_frame", base_frame_);

  const std::string algorithm = declare_parameter<std::string>("algorithm", "patchworkpp");

  const bool is_patchworkpp = algorithm != "patchwork";
  // Plane-refit iterations of Patchwork++ (0 when classic Patchwork is selected).
  // The per-stage seed topics are derived from it: num_iter rounds of R-VPF and
  // num_iter + 1 R-GPF stages (initial seeds + num_iter refined point sets).
  int num_iter_patchworkpp = 0;

  if (algorithm == "patchwork") {
    patchwork::PatchworkParams classic_params = loadClassicParamsFromROS();
    impl_ = std::make_unique<patchwork::PatchWork>(classic_params);
    RCLCPP_INFO(get_logger(), "Algorithm: patchwork (classic)");
  } else {
    patchwork::Params plusplus_params = loadPlusplusParamsFromROS();
    num_iter_patchworkpp              = plusplus_params.num_iter;
    impl_                             = std::make_unique<patchwork::PatchWorkpp>(plusplus_params);
    RCLCPP_INFO(get_logger(), "Algorithm: patchworkpp (default)");
  }

  // Visualisation / logging parameters
  publish_input_cloud_ = declare_parameter<bool>("publish_input_cloud", publish_input_cloud_);
  enable_voxel_downsample_ =
      declare_parameter<bool>("enable_voxel_downsample", enable_voxel_downsample_);
  voxel_leaf_size_ = declare_parameter<double>("voxel_leaf_size", voxel_leaf_size_);
  if (voxel_leaf_size_ < 0.0) {
    RCLCPP_WARN(get_logger(), "voxel_leaf_size=%.3f < 0; using 0.05 m", voxel_leaf_size_);
    voxel_leaf_size_ = 0.05;
  }
  log_every_n_frames_  = declare_parameter<int>("log_every_n_frames", log_every_n_frames_);

  const auto ground_color_cfg =
      declare_parameter<std::vector<int64_t>>("ground_color", std::vector<int64_t>{0, 255, 0});
  const auto nonground_color_cfg =
      declare_parameter<std::vector<int64_t>>("nonground_color", std::vector<int64_t>{255, 0, 0});
  if (ground_color_cfg.size() == 3) {
    for (size_t i = 0; i < 3; ++i) ground_color_[i] = ClampToByte(ground_color_cfg[i]);
  } else {
    RCLCPP_WARN(get_logger(), "ground_color needs exactly 3 values [r, g, b]; using green");
  }
  if (nonground_color_cfg.size() == 3) {
    for (size_t i = 0; i < 3; ++i) nonground_color_[i] = ClampToByte(nonground_color_cfg[i]);
  } else {
    RCLCPP_WARN(get_logger(), "nonground_color needs exactly 3 values [r, g, b]; using red");
  }
  const auto noise_color_cfg =
      declare_parameter<std::vector<int64_t>>("noise_color", std::vector<int64_t>{255, 255, 0});
  if (noise_color_cfg.size() == 3) {
    for (size_t i = 0; i < 3; ++i) noise_color_[i] = ClampToByte(noise_color_cfg[i]);
  } else {
    RCLCPP_WARN(get_logger(), "noise_color needs exactly 3 values [r, g, b]; using yellow");
  }
  const auto czm_grid_color_cfg = declare_parameter<std::vector<int64_t>>(
      "czm_grid_color", std::vector<int64_t>{255, 255, 255});
  if (czm_grid_color_cfg.size() == 3) {
    for (size_t i = 0; i < 3; ++i) czm_grid_color_[i] = ClampToByte(czm_grid_color_cfg[i]);
  } else {
    RCLCPP_WARN(get_logger(), "czm_grid_color needs exactly 3 values [r, g, b]; using white");
  }
  czm_grid_line_width_ =
      declare_parameter<double>("czm_grid_line_width", czm_grid_line_width_);
  // The CZM is defined in the z=0 plane of the lidar frame, i.e. at sensor height above the
  // ground; default the drawn grid to the ground plane (-sensor_height).
  czm_grid_z_ =
      declare_parameter<double>("czm_grid_z", -get_parameter("sensor_height").as_double());
  publish_czm_grid_ = declare_parameter<bool>("publish_czm_grid", publish_czm_grid_);
  czm_grid_label_enable_ =
      declare_parameter<bool>("czm_grid_label_enable", czm_grid_label_enable_);
  czm_grid_label_text_height_ = declare_parameter<double>("czm_grid_label_text_height",
                                                          czm_grid_label_text_height_);
  czm_grid_elev_enable_ =
      declare_parameter<bool>("czm_grid_elev_enable", czm_grid_elev_enable_);
  const auto czm_grid_elev_color_cfg = declare_parameter<std::vector<int64_t>>(
      "czm_grid_elev_color", std::vector<int64_t>{255, 255, 0});
  if (czm_grid_elev_color_cfg.size() == 3) {
    for (size_t i = 0; i < 3; ++i) {
      czm_grid_elev_color_[i] = ClampToByte(czm_grid_elev_color_cfg[i]);
    }
  } else {
    RCLCPP_WARN(get_logger(),
                "czm_grid_elev_color needs exactly 3 values [r, g, b]; using yellow");
  }
  czm_grid_elev_text_height_ =
      declare_parameter<double>("czm_grid_elev_text_height", czm_grid_elev_text_height_);
  czm_grid_flat_enable_ =
      declare_parameter<bool>("czm_grid_flat_enable", czm_grid_flat_enable_);
  const auto czm_grid_flat_color_cfg = declare_parameter<std::vector<int64_t>>(
      "czm_grid_flat_color", std::vector<int64_t>{0, 255, 255});
  if (czm_grid_flat_color_cfg.size() == 3) {
    for (size_t i = 0; i < 3; ++i) {
      czm_grid_flat_color_[i] = ClampToByte(czm_grid_flat_color_cfg[i]);
    }
  } else {
    RCLCPP_WARN(get_logger(),
                "czm_grid_flat_color needs exactly 3 values [r, g, b]; using cyan");
  }
  czm_grid_flat_text_height_ =
      declare_parameter<double>("czm_grid_flat_text_height", czm_grid_flat_text_height_);
  publish_rvpf_ = declare_parameter<bool>("publish_rvpf", publish_rvpf_);
  publish_rejected_patches_ =
      declare_parameter<bool>("publish_rejected_patches", publish_rejected_patches_);
  reject_text_height_ = declare_parameter<double>("reject_text_height", reject_text_height_);
  publish_patch_planes_ = declare_parameter<bool>("publish_patch_planes", publish_patch_planes_);
  patch_normal_length_ =
      declare_parameter<double>("patch_normal_length", patch_normal_length_);
  const auto patch_plane_color_cfg = declare_parameter<std::vector<int64_t>>(
      "patch_plane_color", std::vector<int64_t>{0, 200, 255, 60});
  if (patch_plane_color_cfg.size() == 4) {
    for (size_t i = 0; i < 4; ++i) patch_plane_color_[i] = ClampToByte(patch_plane_color_cfg[i]);
  } else {
    RCLCPP_WARN(get_logger(),
                "patch_plane_color needs exactly 4 values [r, g, b, a]; using transparent cyan");
  }
  const auto patch_normal_color_cfg = declare_parameter<std::vector<int64_t>>(
      "patch_normal_color", std::vector<int64_t>{255, 128, 0});
  if (patch_normal_color_cfg.size() == 3) {
    for (size_t i = 0; i < 3; ++i) patch_normal_color_[i] = ClampToByte(patch_normal_color_cfg[i]);
  } else {
    RCLCPP_WARN(get_logger(),
                "patch_normal_color needs exactly 3 values [r, g, b]; using orange");
  }
  publish_threshold_patches_ =
      declare_parameter<bool>("publish_threshold_patches", publish_threshold_patches_);
  const auto threshold_patch_colors_cfg = declare_parameter<std::vector<int64_t>>(
      "threshold_patch_colors",
      std::vector<int64_t>{255, 128, 0, 160, 0, 255, 255, 0, 51});
  if (threshold_patch_colors_cfg.size() == 9) {
    for (size_t i = 0; i < 9; ++i) {
      threshold_patch_colors_[i] = ClampToByte(threshold_patch_colors_cfg[i]);
    }
  } else {
    RCLCPP_WARN(get_logger(),
                "threshold_patch_colors needs exactly 9 values [3 groups x r,g,b]; using "
                "orange / violet / red");
  }
  const auto rvpf_color_cfg =
      declare_parameter<std::vector<int64_t>>("rvpf_color", std::vector<int64_t>{0, 255, 255});
  if (rvpf_color_cfg.size() == 3) {
    for (size_t i = 0; i < 3; ++i) rvpf_color_[i] = ClampToByte(rvpf_color_cfg[i]);
  } else {
    RCLCPP_WARN(get_logger(), "rvpf_color needs exactly 3 values [r, g, b]; using cyan");
  }
  publish_seeds_ = declare_parameter<bool>("publish_seeds", publish_seeds_);
  const auto seeds_v_color_cfg =
      declare_parameter<std::vector<int64_t>>("seeds_v_color", std::vector<int64_t>{255, 0, 255});
  if (seeds_v_color_cfg.size() == 3) {
    for (size_t i = 0; i < 3; ++i) seeds_v_color_[i] = ClampToByte(seeds_v_color_cfg[i]);
  } else {
    RCLCPP_WARN(get_logger(), "seeds_v_color needs exactly 3 values [r, g, b]; using magenta");
  }
  const auto seeds_step_seed_color_cfg =
      declare_parameter<std::vector<int64_t>>("seeds_step_seed_color", std::vector<int64_t>{0, 255, 0});
  const auto seeds_step_nonseed_color_cfg = declare_parameter<std::vector<int64_t>>(
      "seeds_step_nonseed_color", std::vector<int64_t>{255, 0, 0});
  if (seeds_step_seed_color_cfg.size() == 3) {
    for (size_t i = 0; i < 3; ++i) {
      seeds_step_seed_color_[i] = ClampToByte(seeds_step_seed_color_cfg[i]);
    }
  } else {
    RCLCPP_WARN(get_logger(),
                "seeds_step_seed_color needs exactly 3 values [r, g, b]; using green");
  }
  if (seeds_step_nonseed_color_cfg.size() == 3) {
    for (size_t i = 0; i < 3; ++i) {
      seeds_step_nonseed_color_[i] = ClampToByte(seeds_step_nonseed_color_cfg[i]);
    }
  } else {
    RCLCPP_WARN(get_logger(),
                "seeds_step_nonseed_color needs exactly 3 values [r, g, b]; using red");
  }

  // Subscribe to the (already levelled) LiDAR cloud of the rear sensor
  const std::string cloud_topic =
      declare_parameter<std::string>("cloud_topic", "/rear/rslidar_points_leveled");
  pointcloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic,
      rclcpp::SensorDataQoS(),
      std::bind(&GroundSegmentationServer::EstimateGround, this, std::placeholders::_1));

  const std::string input_cloud_topic =
      declare_parameter<std::string>("input_cloud_topic", "/patchworkpp/cloud");
  const std::string ground_topic =
      declare_parameter<std::string>("ground_topic", "/patchworkpp/ground");
  const std::string nonground_topic =
      declare_parameter<std::string>("nonground_topic", "/patchworkpp/nonground");
  const std::string noise_topic =
      declare_parameter<std::string>("noise_topic", "/patchworkpp/noise");
  const std::string czm_grid_topic =
      declare_parameter<std::string>("czm_grid_topic", "/patchworkpp/czm_grid");
  const std::string rvpf_topic =
      declare_parameter<std::string>("rvpf_topic", "/patchworkpp/rvpf");
  const std::string seeds_v_topic =
      declare_parameter<std::string>("seeds_v_topic", "/patchworkpp/seeds_v");
  const std::string rejected_patches_topic =
      declare_parameter<std::string>("rejected_patches_topic",
                                     "/patchworkpp/rejected_patches");
  const std::string rejected_labels_topic =
      declare_parameter<std::string>("rejected_labels_topic",
                                     "/patchworkpp/rejected_patch_labels");
  const std::string patch_planes_topic =
      declare_parameter<std::string>("patch_planes_topic", "/patchworkpp/patch_planes");
  const std::string threshold_patches_topic = declare_parameter<std::string>(
      "threshold_patches_topic", "/patchworkpp/threshold_patches");

  /*
   * RELIABLE + VOLATILE is compatible with both reliable subscribers
   * (e.g. pointcloud_preprocess_rear) and best-effort ones (RViz defaults).
   */
  rclcpp::QoS out_qos(rclcpp::KeepLast(5));
  out_qos.reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  out_qos.durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);

  if (publish_input_cloud_) {
    cloud_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(input_cloud_topic, out_qos);
  }
  ground_publisher_    = create_publisher<sensor_msgs::msg::PointCloud2>(ground_topic, out_qos);
  nonground_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(nonground_topic, out_qos);
  noise_publisher_     = create_publisher<sensor_msgs::msg::PointCloud2>(noise_topic, out_qos);
  if (publish_czm_grid_) {
    czm_grid_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        czm_grid_topic, rclcpp::QoS(rclcpp::KeepLast(5)));
  }
  if (publish_rvpf_) {
    rvpf_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(rvpf_topic, out_qos);
  }
  if (publish_seeds_) {
    seeds_v_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(seeds_v_topic, out_qos);
  }

  // -------------------------------------------------------------------------
  // Per-stage seed clouds (Patchwork++ only): one topic per processing step of a patch
  //   <seeds_step_prefix>_0_init             R-GPF initial seeds (th_seeds)
  //   <seeds_step_prefix>_<i>_refine<i>      R-GPF refinement iteration i (th_dist)
  //   <seeds_step_prefix>_<num_iter>_final   R-GPF final point set (`dst`, before the GLE)
  //   <seeds_v_step_prefix>_<i>              R-VPF seeds of iteration i (th_seeds_v)
  // Every topic carries the seeds AND the non-seeds of that step merged into one cloud:
  // seeds in `seeds_step_seed_color_` (green), all other input points in
  // `seeds_step_nonseed_color_` (red).
  // -------------------------------------------------------------------------
  publish_seeds_steps_ = declare_parameter<bool>("publish_seeds_steps", publish_seeds_steps_);
  const std::string seeds_step_prefix =
      declare_parameter<std::string>("seeds_step_topic_prefix", "/patchworkpp/seeds_step");
  const std::string seeds_v_step_prefix =
      declare_parameter<std::string>("seeds_v_step_topic_prefix", "/patchworkpp/seeds_v_step");
  if (publish_seeds_steps_ && is_patchworkpp) {
    const int n_rgpf_steps = num_iter_patchworkpp > 0 ? num_iter_patchworkpp + 1 : 1;
    seeds_step_publishers_.resize(static_cast<size_t>(n_rgpf_steps));
    for (int i = 0; i < n_rgpf_steps; ++i) {
      std::string suffix;
      if (i == 0) {
        suffix = "_init";  // R-GPF initial seeds (th_seeds)
      } else if (i == n_rgpf_steps - 1) {
        suffix = "_final";  // final point set `dst` handed to the GLE
      } else {
        suffix = "_refine" + std::to_string(i);
      }
      const std::string topic = seeds_step_prefix + "_" + std::to_string(i) + suffix;
      seeds_step_topics_.push_back(topic);
      seeds_step_publishers_[static_cast<size_t>(i)] =
          create_publisher<sensor_msgs::msg::PointCloud2>(topic, out_qos);
    }
    const int n_rvpf_steps = std::max(0, num_iter_patchworkpp);
    seeds_v_step_publishers_.resize(static_cast<size_t>(n_rvpf_steps));
    for (int i = 0; i < n_rvpf_steps; ++i) {
      const std::string topic = seeds_v_step_prefix + "_" + std::to_string(i);
      seeds_v_step_topics_.push_back(topic);
      seeds_v_step_publishers_[static_cast<size_t>(i)] =
          create_publisher<sensor_msgs::msg::PointCloud2>(topic, out_qos);
    }
  }
  if (publish_rejected_patches_) {
    rejected_patches_publisher_ =
        create_publisher<sensor_msgs::msg::PointCloud2>(rejected_patches_topic, out_qos);
    rejected_labels_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        rejected_labels_topic, rclcpp::QoS(rclcpp::KeepLast(5)));
  }
  // Per-patch fitted ground plane (transparent quad, sized like the patch) + normal arrow;
  // only Patchwork++ exposes the per-patch plane (`getPatchPlanes()`).
  if (publish_patch_planes_ && is_patchworkpp) {
    patch_planes_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        patch_planes_topic, rclcpp::QoS(rclcpp::KeepLast(5)));
  }
  if (publish_threshold_patches_ && is_patchworkpp) {
    threshold_patches_publisher_ =
        create_publisher<sensor_msgs::msg::PointCloud2>(threshold_patches_topic, out_qos);
  }

  RCLCPP_INFO(this->get_logger(),
              "Patchwork++ ROS 2 node initialized\n"
              "  subscribe   : %s (frame: %s)\n"
              "  ground      : %s (rgb %d,%d,%d)\n"
              "  nonground   : %s (rgb %d,%d,%d)\n"
              "  noise (RNR) : %s (rgb %d,%d,%d)\n"
              "  rvpf (vert) : %s (rgb %d,%d,%d)\n"
              "  seeds_v     : %s (rgb %d,%d,%d)\n"
              "  czm grid    : %s (rgb %d,%d,%d, line width %.3f m, z %.2f)\n"
              "  rejected    : %s (cloud) / %s (labels)\n"
              "  patch planes: %s (quad rgba %d,%d,%d,%d / normal rgb %d,%d,%d, len %.2f m)\n"
              "  thr patches : %s (elev %d,%d,%d / flat %d,%d,%d / both %d,%d,%d)\n"
              "  input cloud : %s",
              cloud_topic.c_str(),
              base_frame_.empty() ? "<keep incoming>" : base_frame_.c_str(),
              ground_topic.c_str(), ground_color_[0], ground_color_[1], ground_color_[2],
              nonground_topic.c_str(), nonground_color_[0], nonground_color_[1], nonground_color_[2],
              noise_topic.c_str(), noise_color_[0], noise_color_[1], noise_color_[2],
              publish_rvpf_ ? rvpf_topic.c_str() : "(disabled)", rvpf_color_[0], rvpf_color_[1],
              rvpf_color_[2],
              publish_seeds_ ? seeds_v_topic.c_str() : "(disabled)", seeds_v_color_[0],
              seeds_v_color_[1], seeds_v_color_[2],
              publish_czm_grid_ ? czm_grid_topic.c_str() : "(disabled)", czm_grid_color_[0],
              czm_grid_color_[1], czm_grid_color_[2], czm_grid_line_width_, czm_grid_z_,
              publish_rejected_patches_ ? rejected_patches_topic.c_str() : "(disabled)",
              publish_rejected_patches_ ? rejected_labels_topic.c_str() : "(disabled)",
              publish_patch_planes_ ? patch_planes_topic.c_str() : "(disabled)",
              patch_plane_color_[0], patch_plane_color_[1], patch_plane_color_[2],
              patch_plane_color_[3], patch_normal_color_[0], patch_normal_color_[1],
              patch_normal_color_[2], patch_normal_length_,
              publish_threshold_patches_ ? threshold_patches_topic.c_str() : "(disabled)",
              threshold_patch_colors_[0], threshold_patch_colors_[1], threshold_patch_colors_[2],
              threshold_patch_colors_[3], threshold_patch_colors_[4], threshold_patch_colors_[5],
              threshold_patch_colors_[6], threshold_patch_colors_[7], threshold_patch_colors_[8],
              publish_input_cloud_ ? input_cloud_topic.c_str() : "(disabled)");

  RCLCPP_INFO(get_logger(), "Voxel downsample of the incoming cloud: %s (leaf size %.3f m)",
              enable_voxel_downsample_ ? "enabled" : "disabled", voxel_leaf_size_);

  if (!seeds_step_topics_.empty() || !seeds_v_step_topics_.empty()) {
    const std::string seed_rgb = "(seeds rgb " + std::to_string(seeds_step_seed_color_[0]) + "," +
                                 std::to_string(seeds_step_seed_color_[1]) + "," +
                                 std::to_string(seeds_step_seed_color_[2]) + ", non-seeds rgb " +
                                 std::to_string(seeds_step_nonseed_color_[0]) + "," +
                                 std::to_string(seeds_step_nonseed_color_[1]) + "," +
                                 std::to_string(seeds_step_nonseed_color_[2]) + ") ";
    std::string step_list;
    for (size_t i = 0; i < seeds_step_topics_.size(); ++i) {
      step_list += "\n    R-GPF stage " + std::to_string(i) + " : " + seeds_step_topics_[i] + " " +
                   seed_rgb;
    }
    for (size_t i = 0; i < seeds_v_step_topics_.size(); ++i) {
      step_list += "\n    R-VPF iter  " + std::to_string(i) + " : " + seeds_v_step_topics_[i] + " " +
                   seed_rgb;
    }
    RCLCPP_INFO(get_logger(), "Per-stage seed clouds (seeds + non-seeds merged, by colour):%s",
                step_list.c_str());
  }
}

// ---------------------------------------------------------------------------
// Callbacks
// ---------------------------------------------------------------------------

void GroundSegmentationServer::EstimateGround(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
  const auto t_start = std::chrono::steady_clock::now();

  const Eigen::MatrixXf cloud_raw =
      patchworkpp_ros::utils::PointCloud2ToEigenMatWithIntensity(msg);
  // Voxel-grid downsample (default 0.05 m) before the ground segmentation
  const Eigen::MatrixXf cloud =
      enable_voxel_downsample_ ? VoxelDownsample(cloud_raw, voxel_leaf_size_) : cloud_raw;

  // Estimate ground
  std::visit([&](auto &impl) { impl->estimateGround(cloud); }, impl_);
  if (cloud_publisher_) {
    cloud_publisher_->publish(patchworkpp_ros::utils::EigenMatToPointCloud2(cloud, msg->header));
  }

  // Get ground and nonground
  Eigen::MatrixX3f ground    = std::visit([](auto &impl) { return impl->getGround(); }, impl_);
  Eigen::MatrixX3f nonground = std::visit([](auto &impl) { return impl->getNonground(); }, impl_);
  // Points rejected by Reflected Noise Removal (RNR) and by Region-wise Vertical Plane
  // Fitting (R-VPF), plus the per-patch R-VPF seeds; only Patchwork++ has them
  Eigen::MatrixX3f noise(0, 3);
  Eigen::MatrixX3f rvpf(0, 3);
  Eigen::MatrixX3f seeds_v(0, 3);
  std::visit(
      [&](auto &impl) {
        using ImplT = std::decay_t<decltype(impl)>;
        if constexpr (std::is_same_v<ImplT, std::unique_ptr<patchwork::PatchWorkpp>>) {
          noise   = impl->getReflectedNoise();
          rvpf    = impl->getRvpfRejected();
          seeds_v = impl->getRvpfSeeds();
        }
      },
      impl_);
  PublishClouds(ground, nonground, noise, rvpf, msg->header);

  // R-VPF seeds of every CZM patch (magenta). The former `seeds` topic (R-GPF initial
  // seeds) is gone: the same cloud is now published per stage as `seeds_step_0_init`.
  if (seeds_v_publisher_) {
    std_msgs::msg::Header seeds_header = msg->header;
    if (!base_frame_.empty()) seeds_header.frame_id = base_frame_;
    seeds_v_publisher_->publish(std::move(EigenMatToColoredPointCloud2(
        seeds_v, seeds_header, seeds_v_color_[0], seeds_v_color_[1], seeds_v_color_[2])));
  }

  // Per-stage seed / non-seed clouds (only Patchwork++ records them): one topic per step of
  // the per-patch pipeline — R-GPF initial seeds / refine iterations / final point set, plus
  // one topic per R-VPF iteration. Each topic holds the WHOLE frame cloud of that step:
  // the seeds of the step in `seeds_step_seed_color_` (green) and every other input point in
  // `seeds_step_nonseed_color_` (red), so seed vs. non-seed can be compared in one display.
  if (!seeds_step_publishers_.empty() || !seeds_v_step_publishers_.empty()) {
    std_msgs::msg::Header step_header = msg->header;
    if (!base_frame_.empty()) step_header.frame_id = base_frame_;
    std::visit(
        [&](auto &impl) {
          using ImplT = std::decay_t<decltype(impl)>;
          if constexpr (std::is_same_v<ImplT, std::unique_ptr<patchwork::PatchWorkpp>>) {
            const int n_steps = impl->getNumSeedSteps();
            for (int i = 0;
                 i < n_steps && i < static_cast<int>(seeds_step_publishers_.size());
                 ++i) {
              PublishSeedStageCloud(seeds_step_publishers_[static_cast<size_t>(i)], cloud,
                                    impl->getSeedStepIndices(i), step_header);
            }
            const int n_v_steps = impl->getNumRvpfSeedSteps();
            for (int i = 0;
                 i < n_v_steps && i < static_cast<int>(seeds_v_step_publishers_.size());
                 ++i) {
              PublishSeedStageCloud(seeds_v_step_publishers_[static_cast<size_t>(i)], cloud,
                                    impl->getRvpfSeedStepIndices(i), step_header);
            }
          }
        },
        impl_);
  }

  // Rejected whole patches: point cloud coloured by rejection reason + marker labels
  if (rejected_patches_publisher_ || rejected_labels_publisher_) {
    std::vector<patchwork::PatchWorkpp::RejectedPatch> rejected;
    std::visit(
        [&](auto &impl) {
          using ImplT = std::decay_t<decltype(impl)>;
          if constexpr (std::is_same_v<ImplT, std::unique_ptr<patchwork::PatchWorkpp>>) {
            rejected = impl->getRejectedPatches();
          }
        },
        impl_);
    PublishRejectedPatches(rejected, msg->header);
  }

  // Per-patch fitted ground plane (transparent quad, sized like the patch) + its normal
  // arrow (pointing up): the plane of the last R-GPF iteration of every patch.
  if (patch_planes_publisher_) {
    std::vector<patchwork::PatchWorkpp::PatchPlane> planes;
    std::visit(
        [&](auto &impl) {
          using ImplT = std::decay_t<decltype(impl)>;
          if constexpr (std::is_same_v<ImplT, std::unique_ptr<patchwork::PatchWorkpp>>) {
            planes = impl->getPatchPlanes();
          }
        },
        impl_);
    PublishPatchPlanes(planes, msg->header);
  }

  // Patches that exceeded the elevation and/or flatness threshold of their ring:
  // a point cloud coloured by which threshold they failed
  if (threshold_patches_publisher_) {
    std::vector<patchwork::PatchWorkpp::ThresholdPatch> thr_patches;
    std::visit(
        [&](auto &impl) {
          using ImplT = std::decay_t<decltype(impl)>;
          if constexpr (std::is_same_v<ImplT, std::unique_ptr<patchwork::PatchWorkpp>>) {
            thr_patches = impl->getThresholdPatches();
          }
        },
        impl_);
    PublishThresholdPatches(thr_patches, msg->header);
  }

  // CZM patch grid: the boundaries of the Concentric Zone Model cells (patches) as lines
  if (czm_grid_publisher_) {
    PublishCzmGrid(msg->header);
  }

  ++frame_count_;
  if (log_every_n_frames_ > 0 && frame_count_ % log_every_n_frames_ == 0) {
    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t_start)
                          .count();
    const double n_total = static_cast<double>(cloud.rows());
    // number of fragment patches (too few points / azimuth slivers) merged into a neighbour
    int merged = 0;
    if (auto *pp = std::get_if<std::unique_ptr<patchwork::PatchWorkpp>>(&impl_)) {
      if (*pp) merged = (*pp)->getNumMergedPatches();
    }
    RCLCPP_INFO(get_logger(),
                "ground %zu (%.1f%%), nonground %zu (%.1f%%), merged fragments %d, %.1f ms  "
                "[%ld pts in -> %ld after %.2f m voxel]",
                static_cast<size_t>(ground.rows()),
                n_total > 0 ? 100.0 * ground.rows() / n_total : 0.0,
                static_cast<size_t>(nonground.rows()),
                n_total > 0 ? 100.0 * nonground.rows() / n_total : 0.0,
                merged,
                ms,
                static_cast<long>(cloud_raw.rows()),
                static_cast<long>(cloud.rows()),
                voxel_leaf_size_);
  }
}

void GroundSegmentationServer::PublishRejectedPatches(
    const std::vector<patchwork::PatchWorkpp::RejectedPatch> &patches,
    const std_msgs::msg::Header &header_in) {
  std_msgs::msg::Header header = header_in;
  if (!base_frame_.empty()) header.frame_id = base_frame_;

  // Bucket of a reason (unknown / out-of-range values fall back to the last bucket)
  auto reason_index = [](const int reason) {
    return static_cast<size_t>(std::clamp(reason, 0, kNumRejectReasons - 1));
  };

  // ---- 1. point cloud: every point of every rejected patch, coloured by reason --------
  if (rejected_patches_publisher_) {
    std::vector<Eigen::Index> counts(static_cast<size_t>(kNumRejectReasons), 0);
    for (const auto &p : patches) {
      counts[reason_index(static_cast<int>(p.reason))] +=
          static_cast<Eigen::Index>(p.points.size());
    }
    std::vector<Eigen::MatrixX3f> by_reason(static_cast<size_t>(kNumRejectReasons));
    std::vector<Eigen::Index> cursor(static_cast<size_t>(kNumRejectReasons), 0);
    for (size_t i = 0; i < by_reason.size(); ++i) by_reason[i].resize(counts[i], 3);

    for (const auto &p : patches) {
      const size_t ri = reason_index(static_cast<int>(p.reason));
      for (const auto &pt : p.points) {
        by_reason[ri].row(cursor[ri]++) << pt.x, pt.y, pt.z;
      }
    }

    std::vector<utils::ColoredPointSet> groups;
    groups.reserve(by_reason.size());
    for (size_t i = 0; i < by_reason.size(); ++i) {
      if (counts[i] == 0) continue;  // skip empty reasons so the cloud stays compact
      utils::ColoredPointSet group;
      group.points = std::move(by_reason[i]);
      group.r      = kRejectReasonStyles[i].r;
      group.g      = kRejectReasonStyles[i].g;
      group.b      = kRejectReasonStyles[i].b;
      groups.push_back(std::move(group));
    }
    rejected_patches_publisher_->publish(
        std::move(utils::EigenMatsToColoredPointCloud2(groups, header)));
  }

  // ---- 2. label (+ dot) on the centroid of every rejected patch ----------------------
  if (rejected_labels_publisher_) {
    visualization_msgs::msg::MarkerArray array;

    // Clear the markers of the previous frame
    visualization_msgs::msg::Marker clear_marker;
    clear_marker.header = header;
    clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear_marker);

    int id = 0;
    for (const auto &p : patches) {
      // NOTE: rviz2 (galactic) renders marker text byte by byte (no UTF-8 decoding),
      // so the labels are ASCII-only (see kRejectReasonStyles).
      const RejectReasonStyle &style = RejectStyleOf(static_cast<int>(p.reason));
      const float r                  = static_cast<float>(style.r) / 255.0f;
      const float g                  = static_cast<float>(style.g) / 255.0f;
      const float b                  = static_cast<float>(style.b) / 255.0f;

      const std::string text =
          std::string(style.label) + "(" + std::to_string(p.n_points) + ")";

      // Text label
      visualization_msgs::msg::Marker text_marker;
      text_marker.header          = header;
      text_marker.ns              = "reject_reason";
      text_marker.id              = id++;
      text_marker.type            = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      text_marker.action          = visualization_msgs::msg::Marker::ADD;
      text_marker.pose.position.x = p.x;
      text_marker.pose.position.y = p.y;
      text_marker.pose.position.z = p.z + static_cast<float>(reject_text_height_);
      text_marker.pose.orientation.w = 1.0;
      text_marker.scale.z          = static_cast<float>(reject_text_height_);
      text_marker.color.r          = r;
      text_marker.color.g          = g;
      text_marker.color.b          = b;
      text_marker.color.a          = 1.0f;
      text_marker.text             = text;
      array.markers.push_back(text_marker);

      // Small dot on the patch centroid so the label is easy to relate to a cell
      visualization_msgs::msg::Marker dot;
      dot.header          = header;
      dot.ns              = "reject_reason_dot";
      dot.id              = id++;
      dot.type            = visualization_msgs::msg::Marker::SPHERE;
      dot.action          = visualization_msgs::msg::Marker::ADD;
      dot.pose.position.x = p.x;
      dot.pose.position.y = p.y;
      dot.pose.position.z = p.z;
      dot.pose.orientation.w = 1.0;
      dot.scale.x = dot.scale.y = dot.scale.z = static_cast<float>(reject_text_height_ * 0.35);
      dot.color.r = r;
      dot.color.g = g;
      dot.color.b = b;
      dot.color.a = 0.9f;
      array.markers.push_back(dot);
    }
    rejected_labels_publisher_->publish(array);
  }
}

void GroundSegmentationServer::PublishCzmGrid(const std_msgs::msg::Header &header_in) {
  if (!czm_grid_publisher_) return;

  patchwork::PatchWorkpp::CzmLayout layout;
  bool have_layout = false;
  std::visit(
      [&](auto &impl) {
        using ImplT = std::decay_t<decltype(impl)>;
        if constexpr (std::is_same_v<ImplT, std::unique_ptr<patchwork::PatchWorkpp>>) {
          if (impl) {
            layout      = impl->getCzmLayout();
            have_layout = true;
          }
        }
      },
      impl_);
  // the classic Patchwork variant has no CZM grid description here -> nothing to draw
  if (!have_layout) return;

  std_msgs::msg::Header header = header_in;
  if (!base_frame_.empty()) header.frame_id = base_frame_;

  visualization_msgs::msg::MarkerArray array;

  // Clear the markers of the previous frame (the grid geometry itself is static)
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.header = header;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  array.markers.push_back(clear_marker);

  visualization_msgs::msg::Marker grid;
  grid.header             = header;
  grid.ns                 = "czm_grid";
  grid.id                 = 0;
  grid.type               = visualization_msgs::msg::Marker::LINE_LIST;
  grid.action             = visualization_msgs::msg::Marker::ADD;
  grid.pose.orientation.w = 1.0;
  grid.scale.x            = static_cast<float>(czm_grid_line_width_);
  grid.color.r            = static_cast<float>(czm_grid_color_[0]) / 255.0f;
  grid.color.g            = static_cast<float>(czm_grid_color_[1]) / 255.0f;
  grid.color.b            = static_cast<float>(czm_grid_color_[2]) / 255.0f;
  grid.color.a            = 1.0f;
  grid.frame_locked       = true;

  const float z = static_cast<float>(czm_grid_z_);
  auto point_at = [&](const double r, const double theta) {
    geometry_msgs::msg::Point pt;
    pt.x = static_cast<float>(r * std::cos(theta));
    pt.y = static_cast<float>(r * std::sin(theta));
    pt.z = z;
    return pt;
  };

  const int n_zones             = static_cast<int>(layout.min_ranges.size());
  const bool full_circle        = layout.fov_rad >= 2.0 * M_PI - 1e-6;
  const double theta0           = layout.theta_offset;

  std::vector<double> radii;  // ring boundaries of every zone (one distance label each)
  for (int k = 0; k < n_zones; ++k) {
    const size_t zi    = static_cast<size_t>(k);
    if (zi >= layout.ring_sizes.size() || zi >= layout.sector_sizes.size() ||
        zi >= layout.num_rings.size() || zi >= layout.num_sectors.size()) {
      continue;
    }
    const double r_in  = layout.min_ranges[zi];
    const double dr    = layout.ring_sizes[zi];
    const double dth   = layout.sector_sizes[zi];
    const int n_rings  = layout.num_rings[zi];
    const int n_sec    = layout.num_sectors[zi];
    if (n_rings <= 0 || n_sec <= 0 || dr <= 0.0 || dth <= 0.0) continue;
    const double r_out = r_in + dr * n_rings;

    // radial edges: one from the inner to the outer radius of the zone per sector boundary
    for (int s = 0; s <= n_sec; ++s) {
      if (full_circle && s == n_sec) break;  // the last edge repeats the first one
      const double th = theta0 + s * dth;
      grid.points.push_back(point_at(r_in, th));
      grid.points.push_back(point_at(r_out, th));
    }

    // ring edges: arcs (one chord per sector) at every ring boundary of the zone
    for (int i = 0; i <= n_rings; ++i) {
      const double r = r_in + i * dr;
      radii.push_back(r);
      for (int s = 0; s < n_sec; ++s) {
        grid.points.push_back(point_at(r, theta0 + s * dth));
        grid.points.push_back(point_at(r, theta0 + (s + 1) * dth));
      }
    }
  }

  array.markers.push_back(grid);

  // Horizontal-distance labels: every ring boundary gets its distance from the sensor
  // centre (the arc radius), written on the +X axis (azimuth 0, always inside the FOV)
  if (czm_grid_label_enable_) {
    std::sort(radii.begin(), radii.end());
    radii.erase(
        std::unique(radii.begin(), radii.end(),
                    [](double a, double b) { return std::fabs(a - b) < 1e-3; }),
        radii.end());
    const float z_label = z + static_cast<float>(czm_grid_label_text_height_ * 0.5);
    int id              = 1;
    for (const double r : radii) {
      visualization_msgs::msg::Marker label;
      label.header           = header;
      label.ns               = "czm_grid";
      label.id               = id++;
      label.type             = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      label.action           = visualization_msgs::msg::Marker::ADD;
      label.pose.position.x  = static_cast<float>(r);
      label.pose.position.y  = 0.0f;
      label.pose.position.z  = z_label;
      label.pose.orientation.w = 1.0;
      label.scale.z          = static_cast<float>(czm_grid_label_text_height_);
      label.color            = grid.color;
      char buf[32];
      std::snprintf(buf, sizeof(buf), "%.1f m", r);
      label.text = buf;
      array.markers.push_back(label);
    }
  }

  // Per-patch GLE values of every patch that produced a ground candidate (i.e. the ones in
  // `getPatchPlanes()`):
  //   * ground_elevation = pc_mean_.z of the final seed set (`seeds_step_*_final`) -> p.cz [m]
  //   * ground_flatness  = smallest PCA eigenvalue of the same seed set -> p.flatness [m^2]
  // Two text labels per patch inside its CZM cell, split radially so they do not overlap:
  // elevation in the inner part (ns `czm_elevation`), flatness in the outer part
  // (ns `czm_flatness`); both placed at the elevation height p.cz.
  if (czm_grid_elev_enable_ || czm_grid_flat_enable_) {
    std::vector<patchwork::PatchWorkpp::PatchPlane> planes;
    std::visit(
        [&](auto &impl) {
          using ImplT = std::decay_t<decltype(impl)>;
          if constexpr (std::is_same_v<ImplT, std::unique_ptr<patchwork::PatchWorkpp>>) {
            if (impl) planes = impl->getPatchPlanes();
          }
        },
        impl_);

    auto add_text_label = [&](const std::string &ns, const int id, const double r,
                              const double th, const double zz, const uint8_t *rgb,
                              const double text_h, const char *text) {
      visualization_msgs::msg::Marker label;
      label.header             = header;
      label.ns                 = ns;
      label.id                 = id;
      label.type               = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      label.action             = visualization_msgs::msg::Marker::ADD;
      label.pose.position.x    = static_cast<float>(r * std::cos(th));
      label.pose.position.y    = static_cast<float>(r * std::sin(th));
      label.pose.position.z    = static_cast<float>(zz + text_h * 0.5);
      label.pose.orientation.w = 1.0;
      label.scale.z            = static_cast<float>(text_h);
      label.color.r            = static_cast<float>(rgb[0]) / 255.0f;
      label.color.g            = static_cast<float>(rgb[1]) / 255.0f;
      label.color.b            = static_cast<float>(rgb[2]) / 255.0f;
      label.color.a            = 1.0f;
      label.text               = text;
      array.markers.push_back(label);
    };

    int elev_id = 0;
    int flat_id = 0;
    for (const auto &p : planes) {
      const double r0  = static_cast<double>(p.r0);
      const double dr  = static_cast<double>(p.r1) - r0;
      const double thm = 0.5 * (static_cast<double>(p.th0) + p.th1);
      char buf[32];
      if (czm_grid_elev_enable_) {
        std::snprintf(buf, sizeof(buf), "%.2f", static_cast<double>(p.cz));
        add_text_label("czm_elevation", elev_id++, r0 + 0.25 * dr, thm, p.cz,
                       czm_grid_elev_color_, czm_grid_elev_text_height_, buf);
      }
      if (czm_grid_flat_enable_) {
        std::snprintf(buf, sizeof(buf), "%.4f", static_cast<double>(p.flatness));
        add_text_label("czm_flatness", flat_id++, r0 + 0.75 * dr, thm, p.cz,
                       czm_grid_flat_color_, czm_grid_flat_text_height_, buf);
      }
    }
  }

  czm_grid_publisher_->publish(array);
}


void GroundSegmentationServer::PublishPatchPlanes(
    const std::vector<patchwork::PatchWorkpp::PatchPlane> &planes,
    const std_msgs::msg::Header &header_in) {
  if (!patch_planes_publisher_) return;
  std_msgs::msg::Header header = header_in;
  if (!base_frame_.empty()) header.frame_id = base_frame_;

  visualization_msgs::msg::MarkerArray array;

  // Clear the markers of the previous frame
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.header = header;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  array.markers.push_back(clear_marker);

  const float pr = static_cast<float>(patch_plane_color_[0]) / 255.0f;
  const float pg = static_cast<float>(patch_plane_color_[1]) / 255.0f;
  const float pb = static_cast<float>(patch_plane_color_[2]) / 255.0f;
  const float pa = static_cast<float>(patch_plane_color_[3]) / 255.0f;
  const float nr = static_cast<float>(patch_normal_color_[0]) / 255.0f;
  const float ng = static_cast<float>(patch_normal_color_[1]) / 255.0f;
  const float nb = static_cast<float>(patch_normal_color_[2]) / 255.0f;
  // Lift the quads a little along the normal so they do not z-fight with the ground points
  constexpr float kLift = 0.02f;

  // ---- 1. the plane itself: one transparent quad per patch (2 triangles, both windings
  //         so it is visible from above and below), spanning exactly the polar cell of
  //         the patch and lying on the fitted plane --------------------------------------
  visualization_msgs::msg::Marker quads;
  quads.header                       = header;
  quads.ns                           = "patch_plane";
  quads.id                           = 0;
  quads.type                         = visualization_msgs::msg::Marker::TRIANGLE_LIST;
  quads.action                       = visualization_msgs::msg::Marker::ADD;
  quads.pose.orientation.w           = 1.0;
  quads.scale.x = quads.scale.y = quads.scale.z = 1.0;
  quads.color.r                      = pr;
  quads.color.g                      = pg;
  quads.color.b                      = pb;
  quads.color.a                      = pa;
  quads.points.reserve(planes.size() * 12);

  int arrow_id = 0;
  for (const auto &p : planes) {
    if (std::fabs(p.nz) < 1e-6f) continue;  // degenerate (vertical) plane -> cannot project

    // Corner of the polar cell (r, theta) projected onto the plane  n·x + d = 0, then
    // lifted along the normal
    auto corner = [&](const float r, const float th) {
      geometry_msgs::msg::Point pt;
      pt.x = r * std::cos(th) + kLift * p.nx;
      pt.y = r * std::sin(th) + kLift * p.ny;
      const float xy = p.nx * pt.x + p.ny * pt.y;
      pt.z = -(xy + p.d) / p.nz + kLift * p.nz;
      return pt;
    };
    const auto c0 = corner(p.r0, p.th0);
    const auto c1 = corner(p.r1, p.th0);
    const auto c2 = corner(p.r1, p.th1);
    const auto c3 = corner(p.r0, p.th1);
    // front (+ winding)
    quads.points.push_back(c0);
    quads.points.push_back(c1);
    quads.points.push_back(c2);
    quads.points.push_back(c0);
    quads.points.push_back(c2);
    quads.points.push_back(c3);
    // back (- winding)
    quads.points.push_back(c0);
    quads.points.push_back(c2);
    quads.points.push_back(c1);
    quads.points.push_back(c0);
    quads.points.push_back(c3);
    quads.points.push_back(c2);

    // ---- 2. normal arrow: the ARROW marker points along +X, so rotate +X onto the plane
    //         normal. The normal is kept with nz > 0 by estimate_plane(), hence the arrow
    //         points up. Anchored at the centroid of the final point set ---------------
    visualization_msgs::msg::Marker arrow;
    arrow.header            = header;
    arrow.ns                = "patch_normal";
    arrow.id                = arrow_id++;
    arrow.type              = visualization_msgs::msg::Marker::ARROW;
    arrow.action            = visualization_msgs::msg::Marker::ADD;
    arrow.pose.position.x   = p.cx;
    arrow.pose.position.y   = p.cy;
    arrow.pose.position.z   = p.cz;

    const Eigen::Vector3f n(p.nx, p.ny, p.nz);
    const Eigen::Vector3f unit = n.norm() > 0.0f ? n.normalized() : Eigen::Vector3f::UnitZ();
    const Eigen::Vector3f x    = Eigen::Vector3f::UnitX();
    const float dot            = x.dot(unit);
    const Eigen::Vector3f axis = x.cross(unit);
    if (axis.norm() < 1e-6f) {
      // Parallel / anti-parallel to +X: identity or a 180° turn around +Y
      arrow.pose.orientation.w = dot >= 0.0f ? 1.0f : 0.0f;
      arrow.pose.orientation.y = dot >= 0.0f ? 0.0f : 1.0f;
    } else {
      const Eigen::Vector3f a = axis.normalized();
      const float angle       = std::acos(std::clamp(dot, -1.0f, 1.0f));
      const float s           = std::sin(angle * 0.5f);
      arrow.pose.orientation.x   = a.x() * s;
      arrow.pose.orientation.y   = a.y() * s;
      arrow.pose.orientation.z   = a.z() * s;
      arrow.pose.orientation.w   = std::cos(angle * 0.5f);
    }

    const float len = static_cast<float>(patch_normal_length_);
    arrow.scale.x   = len;            // shaft length
    arrow.scale.y   = len * 0.05f;    // shaft diameter
    arrow.scale.z   = len * 0.12f;    // head diameter
    arrow.color.r   = nr;
    arrow.color.g   = ng;
    arrow.color.b   = nb;
    arrow.color.a   = 1.0f;
    array.markers.push_back(arrow);
  }

  if (!quads.points.empty()) array.markers.push_back(quads);
  patch_planes_publisher_->publish(array);
}

void GroundSegmentationServer::PublishThresholdPatches(
    const std::vector<patchwork::PatchWorkpp::ThresholdPatch> &patches,
    const std_msgs::msg::Header &header_in) {
  if (!threshold_patches_publisher_) return;
  std_msgs::msg::Header header = header_in;
  if (!base_frame_.empty()) header.frame_id = base_frame_;

  // Three colour groups (index == ThresholdFail): 0 Elevation, 1 Flatness, 2 Both
  constexpr size_t kNumGroups = 3;
  std::vector<Eigen::Index> counts(kNumGroups, 0);
  for (const auto &p : patches) {
    const size_t g = static_cast<size_t>(std::clamp(static_cast<int>(p.fail), 0, 2));
    counts[g] += static_cast<Eigen::Index>(p.points.size());
  }

  std::vector<utils::ColoredPointSet> groups(kNumGroups);
  std::vector<Eigen::Index> cursor(kNumGroups, 0);
  for (size_t g = 0; g < kNumGroups; ++g) {
    groups[g].points.resize(counts[g], 3);
    groups[g].r = threshold_patch_colors_[g * 3 + 0];
    groups[g].g = threshold_patch_colors_[g * 3 + 1];
    groups[g].b = threshold_patch_colors_[g * 3 + 2];
  }
  for (const auto &p : patches) {
    const size_t g = static_cast<size_t>(std::clamp(static_cast<int>(p.fail), 0, 2));
    for (const auto &pt : p.points) {
      groups[g].points.row(cursor[g]++) << pt.x, pt.y, pt.z;
    }
  }

  std::vector<utils::ColoredPointSet> out;
  out.reserve(kNumGroups);
  for (size_t g = 0; g < kNumGroups; ++g) {
    if (counts[g] == 0) continue;  // skip empty groups so the cloud stays compact
    out.push_back(std::move(groups[g]));
  }
  threshold_patches_publisher_->publish(
      std::move(utils::EigenMatsToColoredPointCloud2(out, header)));
}

void GroundSegmentationServer::PublishSeedStageCloud(
    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &publisher,
    const Eigen::MatrixXf &cloud_in,
    const Eigen::VectorXi &seed_indices,
    const std_msgs::msg::Header &header) {
  if (!publisher) return;

  // `cloud_in` is the raw input of this frame (Nx4 when it carries intensity), so only the
  // first three columns (x y z) are used below.

  const Eigen::Index n_in = cloud_in.rows();
  // Mark the input rows that are seeds of this stage (seed_indices are input-row ids,
  // i.e. PointXYZ::idx recorded by pc2czm).
  std::vector<uint8_t> is_seed(static_cast<size_t>(n_in), 0);
  Eigen::Index n_seed = 0;
  for (Eigen::Index k = 0; k < seed_indices.size(); ++k) {
    const int idx = seed_indices(k);
    if (idx < 0 || idx >= n_in) continue;  // not a point of this frame
    if (is_seed[static_cast<size_t>(idx)] != 0) continue;  // duplicate guard
    is_seed[static_cast<size_t>(idx)] = 1;
    ++n_seed;
  }

  Eigen::MatrixX3f seeds(n_seed, 3);
  Eigen::MatrixX3f non_seeds(n_in - n_seed, 3);
  Eigen::Index is = 0, in = 0;
  for (Eigen::Index i = 0; i < n_in; ++i) {
    if (is_seed[static_cast<size_t>(i)] != 0) {
      seeds.row(is++) = cloud_in.row(i).head<3>();
    } else {
      non_seeds.row(in++) = cloud_in.row(i).head<3>();
    }
  }

  publisher->publish(std::move(utils::EigenMatsToColoredPointCloud2(
      seeds, seeds_step_seed_color_[0], seeds_step_seed_color_[1], seeds_step_seed_color_[2],
      non_seeds, seeds_step_nonseed_color_[0], seeds_step_nonseed_color_[1],
      seeds_step_nonseed_color_[2], header)));
}

void GroundSegmentationServer::PublishClouds(const Eigen::MatrixX3f &est_ground,
                                             const Eigen::MatrixX3f &est_nonground,
                                             const Eigen::MatrixX3f &est_noise,
                                             const Eigen::MatrixX3f &est_rvpf,
                                             const std_msgs::msg::Header header_msg) {
  std_msgs::msg::Header header = header_msg;
  if (!base_frame_.empty()) header.frame_id = base_frame_;
  ground_publisher_->publish(std::move(EigenMatToColoredPointCloud2(
      est_ground, header, ground_color_[0], ground_color_[1], ground_color_[2])));
  nonground_publisher_->publish(std::move(EigenMatToColoredPointCloud2(
      est_nonground, header, nonground_color_[0], nonground_color_[1], nonground_color_[2])));
  noise_publisher_->publish(std::move(EigenMatToColoredPointCloud2(
      est_noise, header, noise_color_[0], noise_color_[1], noise_color_[2])));
  if (rvpf_publisher_) {
    rvpf_publisher_->publish(std::move(EigenMatToColoredPointCloud2(
        est_rvpf, header, rvpf_color_[0], rvpf_color_[1], rvpf_color_[2])));
  }
}
}  // namespace patchworkpp_ros

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(patchworkpp_ros::GroundSegmentationServer)
