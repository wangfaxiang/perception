// Patchwork++ and Patchwork classic
#include "patchwork/patchwork.h"
#include "patchwork/patchworkpp.h"

// Standard library
#include <string>
#include <variant>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace patchworkpp_ros {

class GroundSegmentationServer : public rclcpp::Node {
 public:
  /// GroundSegmentationServer constructor
  GroundSegmentationServer() = delete;
  explicit GroundSegmentationServer(const rclcpp::NodeOptions &options);

 private:
  /// Register new frame
  /// NOTE: the pointer is taken *by value* on purpose — rclcpp (galactic) derives the
  /// subscription's message type from the callback argument type, and a `const &`
  /// would make it deduce std::shared_ptr<const T> instead of T.
  void EstimateGround(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);

  /// Stream the point clouds for visualization
  void PublishClouds(const Eigen::MatrixX3f &est_ground,
                     const Eigen::MatrixX3f &est_nonground,
                     const Eigen::MatrixX3f &est_noise,
                     const Eigen::MatrixX3f &est_rvpf,
                     const std_msgs::msg::Header header_msg);

  /// Parameter loaders — only the selected algorithm's loader is called
  patchwork::Params loadPlusplusParamsFromROS();
  patchwork::PatchworkParams loadClassicParamsFromROS();

  /// Publish every fully-rejected CZM patch: a point cloud coloured by rejection reason
  /// plus an ASCII text label (+ dot) on the centroid of each rejected patch
  void PublishRejectedPatches(const std::vector<patchwork::PatchWorkpp::RejectedPatch> &patches,
                              const std_msgs::msg::Header &header_in);

  /// One processing stage of a patch as a single cloud: the seeds of that stage in
  /// `seeds_step_seed_color_` (green) and every other input point in
  /// `seeds_step_nonseed_color_` (red), so "seed vs. non-seed" of the same step can be
  /// compared in one topic. `seed_indices` are the input-row indices of the stage's seeds.
  void PublishSeedStageCloud(
      const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &publisher,
      const Eigen::MatrixXf &cloud_in, const Eigen::VectorXi &seed_indices,
      const std_msgs::msg::Header &header);

  /// Publish the ground plane fitted for every patch (last R-GPF iteration) as a
  /// transparent quad covering exactly the patch, plus an arrow of its normal (pointing up)
  void PublishPatchPlanes(const std::vector<patchwork::PatchWorkpp::PatchPlane> &planes,
                          const std_msgs::msg::Header &header_in);

  /// Publish the patches that exceeded the elevation and/or flatness threshold of their
  /// ring, coloured by which threshold they failed (Elevation / Flatness / Both)
  void PublishThresholdPatches(
      const std::vector<patchwork::PatchWorkpp::ThresholdPatch> &patches,
      const std_msgs::msg::Header &header_in);

  /// Publish the Concentric Zone Model (CZM) patch grid: the cell boundaries (ring arcs +
  /// sector edges) of every zone drawn as LINE_LIST markers, so the patch partitioning is
  /// visible in RViz without colouring the points
  void PublishCzmGrid(const std_msgs::msg::Header &header_in);

 private:
  /// Data subscribers.
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_sub_;

  /// Data publishers.
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr nonground_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr noise_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr rvpf_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr seeds_v_publisher_;
  /// Per-stage seed cloud publishers (Patchwork++ only), index = processing stage of a patch:
  ///   seeds_step_publishers_[0]                R-GPF initial seeds (th_seeds)
  ///   seeds_step_publishers_[1..num_iter-1]    R-GPF refinement iterations (th_dist)
  ///   seeds_step_publishers_[num_iter]         R-GPF final point set (`dst`, before the GLE)
  ///   seeds_v_step_publishers_[i]              R-VPF seeds of iteration i (th_seeds_v)
  /// Each topic carries the whole input cloud of the frame: seeds green, non-seeds red.
  std::vector<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr> seeds_step_publishers_;
  std::vector<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr> seeds_v_step_publishers_;
  /// Topic names of the per-stage seed clouds (printed in the startup log)
  std::vector<std::string> seeds_step_topics_;
  std::vector<std::string> seeds_v_step_topics_;
  /// CZM patch grid: cell boundaries of the concentric zone model (LINE_LIST markers)
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr czm_grid_publisher_;
  /// Rejected whole patches: points coloured by rejection reason (RGB8)
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr rejected_patches_publisher_;
  /// Rejected whole patches: ASCII text label + dot marker per rejected patch
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr rejected_labels_publisher_;
  /// Per-patch fitted ground plane (transparent quad) + normal arrow
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr patch_planes_publisher_;
  /// Patches exceeding the elevation / flatness threshold (RGB8, one colour per failure type)
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr threshold_patches_publisher_;

  /// Algorithm implementation (patchworkpp or patchwork classic)
  using ImplVariant =
      std::variant<std::unique_ptr<patchwork::PatchWorkpp>, std::unique_ptr<patchwork::PatchWork>>;
  ImplVariant impl_;

  /// Frame id written into the published clouds. Empty => keep the frame_id of
  /// the incoming cloud (recommended when the driver already publishes a
  /// meaningful frame such as `rear_rslidar`).
  std::string base_frame_{""};

  /// RGB colour of the published ground / non-ground clouds
  uint8_t ground_color_[3]{0, 255, 0};
  uint8_t nonground_color_[3]{255, 0, 0};
  /// RGB colour of the RNR-removed (reflected noise) cloud
  uint8_t noise_color_[3]{255, 255, 0};
  /// RGB colour of the R-VPF-removed (vertical plane) cloud
  uint8_t rvpf_color_[3]{0, 255, 255};
  /// RGB colour of the per-patch R-VPF seed cloud (`seeds_v`)
  uint8_t seeds_v_color_[3]{255, 0, 255};
  /// RGB colours of the per-stage seed clouds: seeds (green) / non-seeds (red)
  uint8_t seeds_step_seed_color_[3]{0, 255, 0};
  uint8_t seeds_step_nonseed_color_[3]{255, 0, 0};
  /// RGB colour of the CZM patch grid lines
  uint8_t czm_grid_color_[3]{255, 255, 255};
  /// Line width [m] of the CZM patch grid lines
  double czm_grid_line_width_{0.05};
  /// z of the CZM grid (in the lidar frame); default = -sensor_height, i.e. ground plane
  double czm_grid_z_{0.0};
  /// Publish the CZM patch grid (cell boundaries as lines)
  bool publish_czm_grid_{true};
  /// Publish a horizontal-distance label on every CZM ring boundary
  bool czm_grid_label_enable_{true};
  /// Text height [m] of the CZM ring distance labels
  double czm_grid_label_text_height_{0.6};
  /// Publish every patch's ground elevation (GLE's ground_elevation = z of the R-GPF plane
  /// centroid, i.e. the `seeds_step_*_final` seed set) as a text label at its CZM cell centre
  bool czm_grid_elev_enable_{true};
  /// RGB colour of the per-patch elevation labels
  uint8_t czm_grid_elev_color_[3]{255, 255, 0};
  /// Text height [m] of the per-patch elevation labels
  double czm_grid_elev_text_height_{0.35};
  /// Publish every patch's ground flatness (smallest PCA eigenvalue of the final seed set,
  /// m^2) as a text label at its CZM cell centre
  bool czm_grid_flat_enable_{true};
  /// RGB colour of the per-patch flatness labels
  uint8_t czm_grid_flat_color_[3]{0, 255, 255};
  /// Text height [m] of the per-patch flatness labels
  double czm_grid_flat_text_height_{0.35};
  /// Publish the R-VPF-removed cloud
  bool publish_rvpf_{true};
  /// Publish the per-patch R-VPF seed cloud (`seeds_v`)
  bool publish_seeds_{true};
  /// Publish one cloud per seed stage (R-GPF: init / refine... / final, R-VPF: one per iteration)
  bool publish_seeds_steps_{true};
  /// Publish the rejected whole patches (coloured point cloud + marker labels)
  bool publish_rejected_patches_{true};
  /// Text height (m) of the rejected-patch labels in RViz
  double reject_text_height_{0.3};
  /// Publish the per-patch fitted ground plane (transparent quad) + normal arrow
  bool publish_patch_planes_{true};
  /// RGBA of the patch-plane quads (alpha = transparency)
  uint8_t patch_plane_color_[4]{0, 200, 255, 60};
  /// RGB of the plane-normal arrows
  uint8_t patch_normal_color_[3]{255, 128, 0};
  /// Length (m) of the plane-normal arrows
  double patch_normal_length_{1.0};
  /// Publish the patches exceeding the elevation / flatness threshold
  bool publish_threshold_patches_{true};
  /// RGB colours of the three threshold-failure groups: [Elevation, Flatness, Both] x rgb
  uint8_t threshold_patch_colors_[9]{255, 128, 0,    // Elevation: too high, but flat
                                     160, 0, 255,    // Flatness : low enough, but rough
                                     255, 0, 51};    // Both     : handed to the TGR

  /// Publish a copy of the input cloud (useful for RViz comparison, costs bandwidth)
  bool publish_input_cloud_{true};

  /// Voxel-grid downsample of the incoming cloud, applied before the ground segmentation
  bool enable_voxel_downsample_{true};
  /// Voxel leaf size [m] of that downsample
  double voxel_leaf_size_{0.05};


  /// Log a one-line summary every N processed frames (0 disables the log)
  int log_every_n_frames_{30};
  int frame_count_{0};
};

}  // namespace patchworkpp_ros
