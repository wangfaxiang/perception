#ifndef PATCHWORKPP_H
#define PATCHWORKPP_H

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#include <time.h>

#include <iostream>
#include <numeric>
#include <vector>

#include <Eigen/Dense>

#include "patchwork/types.h"  // PointXYZ, PCAFeature, PatchStatus

using namespace std;

#define MAX_POINTS 5000

namespace patchwork {

struct RevertCandidate {
  int concentric_idx;
  int sector_idx;
  double ground_flatness;
  double line_variable;
  Eigen::VectorXf pc_mean;
  vector<PointXYZ> regionwise_ground;

  RevertCandidate(int _c_idx,
                  int _s_idx,
                  double _flatness,
                  double _line_var,
                  Eigen::VectorXf _pc_mean,
                  vector<PointXYZ> _ground)
      : concentric_idx(_c_idx),
        sector_idx(_s_idx),
        ground_flatness(_flatness),
        line_variable(_line_var),
        pc_mean(_pc_mean),
        regionwise_ground(_ground) {}
};

struct Params {
  bool verbose;
  bool enable_RNR;
  bool enable_RVPF;
  bool enable_TGR;

  // Patch merge (see PatchWorkpp::merge_small_patches): a CZM patch with fewer than
  // `num_min_pts` points is merged into one of its 4 neighbours instead of being
  // rejected outright. Among the neighbours that keep the merged patch reasonably
  // square (aspect <= patch_merge_max_aspect) the one with the fewest points wins.
  bool enable_patch_merge;
  double patch_merge_max_aspect;
  // A patch whose points cover less than `patch_merge_sliver_ratio` of the sector width in
  // azimuth is a "sliver" (a patch cut by the sensor FOV boundary / the occupied azimuth
  // boundary). It is merged tangentially into the fuller of its two tangential neighbours
  // (sector-1 / sector+1) so the boundary is not chopped into thin fragments.
  double patch_merge_sliver_ratio;

  // Horizontal field of view of the sensor, expressed in the frame of the input cloud
  // [deg]. The sectors of every zone cover [-fov_deg/2, +fov_deg/2] (centered on the +X
  // axis) instead of the full circle, so that no sectors are wasted outside the sensor
  // FOV and the sector boundaries line up with the visible azimuth range.
  // fov_deg >= 360 (default) keeps the original full-circle CZM.
  double fov_deg;

  int num_iter;
  int num_lpr;
  int num_min_pts;
  int num_zones;
  int num_rings_of_interest;

  double RNR_ver_angle_thr;
  double RNR_intensity_thr;

  double sensor_height;
  double th_seeds;
  double th_dist;
  double th_seeds_v;
  double th_dist_v;
  double max_range;
  double min_range;
  double uprightness_thr;
  double adaptive_seed_selection_margin;
  double intensity_thr;

  vector<int> num_sectors_each_zone;
  vector<int> num_rings_each_zone;

  int max_flatness_storage;
  int max_elevation_storage;

  vector<double> elevation_thr;
  vector<double> flatness_thr;

  Params() {
    verbose     = false;
    enable_RNR  = true;
    enable_RVPF = true;
    enable_TGR  = true;

    enable_patch_merge        = true;
    patch_merge_max_aspect    = 2.0;  // merged patch may be at most 2:1 (not long/thin)
    patch_merge_sliver_ratio  = 0.45; // merge patches covering < 45% of their sector width
    fov_deg                   = 360.0;  // horizontal FOV of the sensor [deg] (360 = full circle)

    num_iter    = 3;   // Number of iterations for ground plane estimation using PCA.
    num_lpr     = 20;  // Maximum number of points to be selected as lowest points representative.
    num_min_pts = 10;  // Minimum number of points to be estimated as ground plane in each patch.
    num_zones   = 4;   // Setting of Concentric Zone Model(CZM)
    num_rings_of_interest = 4;  // Number of rings to be checked with elevation and flatness values.

    RNR_ver_angle_thr = -15.0;  // Noise points vertical angle threshold. Downward rays of LiDAR are
                                // more likely to generate severe noise points.
    RNR_intensity_thr = 0.2;    // Noise points intensity threshold. The reflected points have
                                // relatively small intensity than others.

    sensor_height = 1.723;
    th_seeds      = 0.125;    // threshold for lowest point representatives using in initial seeds
                              // selection of ground points.
    th_dist    = 0.125;       // threshold for thickenss of ground.
    th_seeds_v = 0.25;        // threshold for lowest point representatives using in initial seeds
                              // selection of vertical structural points.
    th_dist_v       = 0.1;    // threshold for thickenss of vertical structure.
    max_range       = 80.0;   // max_range of ground estimation area
    min_range       = 2.7;    // min_range of ground estimation area
    uprightness_thr = 0.707;  // threshold of uprightness using in Ground Likelihood
                              // Estimation(GLE). Please refer paper for more information about GLE.
    adaptive_seed_selection_margin = -1.2;  // parameter using in initial seeds selection

    num_sectors_each_zone = {16, 32, 54, 32};  // Setting of Concentric Zone Model(CZM)
    num_rings_each_zone   = {2, 4, 4, 4};      // Setting of Concentric Zone Model(CZM)

    max_flatness_storage  = 1000;  // The maximum number of flatness storage
    max_elevation_storage = 1000;  // The maximum number of elevation storage
    elevation_thr = {0, 0, 0, 0};  // threshold of elevation for each ring using in GLE. Those
                                   // values are updated adaptively.
    flatness_thr = {0, 0, 0, 0};   // threshold of flatness for each ring using in GLE. Those values
                                   // are updated adaptively.
  }
};

class PatchWorkpp {
 public:
  typedef std::vector<vector<PointXYZ>> Ring;
  typedef std::vector<Ring> Zone;

  PatchWorkpp(patchwork::Params _params) : params_(_params) {
    double min_range_z2_ = (7 * params_.min_range + params_.max_range) / 8.0;
    double min_range_z3_ = (3 * params_.min_range + params_.max_range) / 4.0;
    double min_range_z4_ = (params_.min_range + params_.max_range) / 2.0;
    min_ranges_          = {params_.min_range, min_range_z2_, min_range_z3_, min_range_z4_};

    ring_sizes_   = {(min_range_z2_ - params_.min_range) / params_.num_rings_each_zone.at(0),
                     (min_range_z3_ - min_range_z2_) / params_.num_rings_each_zone.at(1),
                     (min_range_z4_ - min_range_z3_) / params_.num_rings_each_zone.at(2),
                     (params_.max_range - min_range_z4_) / params_.num_rings_each_zone.at(3)};
    // Azimuth layout of the sectors. A partial horizontal FOV covers [-fov/2, +fov/2]
    // (centered on +X) instead of the full circle; every sector then spans fov / n_sectors.
    const double fov_rad   = params_.fov_deg * M_PI / 180.0;
    const bool partial_fov = (fov_rad > 0.0) && (fov_rad < 2.0 * M_PI - 1e-6);
    fov_rad_               = partial_fov ? fov_rad : 2.0 * M_PI;
    theta_offset_          = partial_fov ? -0.5 * fov_rad : 0.0;  // azimuth of sector 0
    sector_sizes_          = {fov_rad_ / params_.num_sectors_each_zone.at(0),
                              fov_rad_ / params_.num_sectors_each_zone.at(1),
                              fov_rad_ / params_.num_sectors_each_zone.at(2),
                              fov_rad_ / params_.num_sectors_each_zone.at(3)};

    if (params_.verbose) {
      std::cout << "[PatchWorkpp] CZM azimuth layout: fov=" << params_.fov_deg
                << " deg, sector width [deg] =" << (sector_sizes_[0] * 180.0 / M_PI) << ","
                << (sector_sizes_[1] * 180.0 / M_PI) << "," << (sector_sizes_[2] * 180.0 / M_PI)
                << "," << (sector_sizes_[3] * 180.0 / M_PI) << std::endl;
    }

    for (int k = 0; k < params_.num_zones; k++) {
      Ring empty_ring;
      empty_ring.resize(params_.num_sectors_each_zone[k]);

      Zone z;
      for (int i = 0; i < params_.num_rings_each_zone[k]; i++) {
        z.push_back(empty_ring);
      }

      ConcentricZoneModel_.push_back(z);
    }

    std::cout << "PatchWorkpp::PatchWorkpp() - INITIALIZATION COMPLETE" << std::endl;
  }

  void estimateGround(Eigen::MatrixXf cloud_in);

  double getHeight() { return params_.sensor_height; }
  double getTimeTaken() { return time_taken_; }

  Eigen::MatrixX3f getGround() { return toEigenCloud(cloud_ground_); }
  Eigen::MatrixX3f getNonground() { return toEigenCloud(cloud_nonground_); }
  /// Points removed by Reflected Noise Removal (RNR). Empty if enable_RNR is
  /// false or no point satisfies the RNR predicate.
  Eigen::MatrixX3f getReflectedNoise() { return toEigenCloud(cloud_noise_); }
  /// Points removed by Region-wise Vertical Plane Fitting (R-VPF). Empty if enable_RVPF
  /// is false, the fitted seed plane is upright, or the zone is not the nearest one (zone 0).
  Eigen::MatrixX3f getRvpfRejected() { return toEigenCloud(cloud_rvpf_); }
  /// Initial seeds of the Region-wise Ground Plane Fitting (R-GPF) collected over all CZM
  /// patches of the current frame (lowest layer of each patch, threshold th_seeds).
  /// Same as getSeedStep(0).
  Eigen::MatrixX3f getInitialSeeds() { return getSeedStep(0); }
  /// Seeds selected during R-VPF over all CZM patches of the current frame (threshold th_seeds_v).
  /// Concatenation of getRvpfSeedStep(0..getNumRvpfSeedSteps()-1).
  Eigen::MatrixX3f getRvpfSeeds() { return toEigenCloud(cloud_seeds_v_); }

  /// Number of per-patch R-GPF seed stages of the last frame (num_iter + 1, or 1 when
  /// num_iter == 0). Every patch contributes to every stage:
  ///   stage 0                : initial seeds, z < LPR + th_seeds
  ///   stage 1 .. num_iter-1  : points within th_dist of the plane fitted in that iteration
  ///                            (the seeds are re-extracted, the plane is re-fitted)
  ///   stage num_iter         : final point set (`dst`) = ground candidate handed to the GLE
  int getNumSeedSteps() const { return static_cast<int>(cloud_seed_steps_.size()); }
  /// Point cloud of one R-GPF seed stage; empty matrix when `step` is out of range.
  Eigen::MatrixX3f getSeedStep(int step) {
    if (step < 0 || static_cast<size_t>(step) >= cloud_seed_steps_.size()) {
      return Eigen::MatrixX3f(0, 3);
    }
    return toEigenCloud(cloud_seed_steps_[static_cast<size_t>(step)]);
  }
  /// Number of per-patch R-VPF seed stages of the last frame (= num_iter). R-VPF breaks out
  /// of its loop as soon as the fitted plane is not a vertical plane, so only vertical
  /// patches of zone 0 reach the later iterations (the later stages may be empty).
  int getNumRvpfSeedSteps() const { return static_cast<int>(cloud_seed_v_steps_.size()); }
  /// Point cloud of one R-VPF seed stage; empty matrix when `step` is out of range.
  Eigen::MatrixX3f getRvpfSeedStep(int step) {
    if (step < 0 || static_cast<size_t>(step) >= cloud_seed_v_steps_.size()) {
      return Eigen::MatrixX3f(0, 3);
    }
    return toEigenCloud(cloud_seed_v_steps_[static_cast<size_t>(step)]);
  }
  /// Input-row indices (`PointXYZ::idx`) of the seeds of one R-GPF stage; empty vector
  /// when `step` is out of range. Lets the caller colour the whole input cloud by
  /// "is a seed of this stage".
  Eigen::VectorXi getSeedStepIndices(int step) {
    if (step < 0 || static_cast<size_t>(step) >= cloud_seed_steps_.size()) {
      return Eigen::VectorXi(0);
    }
    return toIndices(cloud_seed_steps_[static_cast<size_t>(step)]);
  }
  /// Input-row indices of the seeds of one R-VPF stage; empty vector when out of range.
  Eigen::VectorXi getRvpfSeedStepIndices(int step) {
    if (step < 0 || static_cast<size_t>(step) >= cloud_seed_v_steps_.size()) {
      return Eigen::VectorXi(0);
    }
    return toIndices(cloud_seed_v_steps_[static_cast<size_t>(step)]);
  }
  /// Reason why a CZM patch ended up with no ground point at all (visualisation aid)
  enum class PatchRejectReason : int {
    FewPoints  = 0,  // cell.size() < num_min_pts
    NoPlane    = 1,  // R-GPF: no point within th_dist of the fitted plane
    Rvpf       = 2,  // every point was removed by R-VPF (vertical plane)
    NotUpright = 3,  // GLE: normal.z <= uprightness_thr (patch plane too tilted)
    Heading    = 4,  // GLE: heading >= 0 (plane not below the sensor)
    Thresholds = 5,  // GLE: elevation/flatness thresholds not met and TGR did not revert
  };

  /// One fully-rejected CZM patch: cell indices, centroid, reason and its points
  struct RejectedPatch {
    int zone;
    int ring;
    int sector;
    float x, y, z;  // centroid of the patch points
    int n_points;
    PatchRejectReason reason;
    /// Points of the rejected patch (the whole CZM cell, or the R-GPF ground candidate
    /// for Thresholds) so the caller can publish the patch cloud coloured by reason
    std::vector<PointXYZ> points;
  };

  /// All patches that ended up with zero ground points in the current frame
  const std::vector<RejectedPatch> &getRejectedPatches() const { return rejected_patches_; }

  /// Number of "too few points" patches that were merged into a neighbour in the
  /// last frame (0 if enable_patch_merge is false)
  int getNumMergedPatches() const { return num_merged_patches_; }

  /// Fitted ground plane of one CZM patch after the last R-GPF iteration
  /// (`estimate_plane(dst)`), for visualisation: the plane (normal + offset), the centroid of
  /// the final point set and the polar extent of the patch (so a quad covering exactly the
  /// patch can be drawn on the plane).
  struct PatchPlane {
    int zone;
    int ring;
    int sector;
    float cx, cy, cz;  // centroid of the final point set (`pc_mean_`)
    float nx, ny, nz;  // unit normal of the fitted plane (nz > 0 => points up)
    float d;           // plane offset: n · p + d = 0
    float r0, r1;      // radial extent of the patch [m]
    float th0, th1;    // angular extent of the patch [rad]
    float flatness;    // ground_flatness = smallest eigenvalue of the PCA of the final
                       // point set (`singular_values_.minCoeff()`) [m^2]
    int n_points;      // size of the final point set (`dst`)
  };
  /// Fitted plane of every patch that produced a ground candidate in the last frame
  const std::vector<PatchPlane> &getPatchPlanes() const { return patch_planes_; }

  /// Which of the two GLE thresholds (elevation / flatness) a patch exceeded
  enum class ThresholdFail : int {
    Elevation = 0,  // ground_elevation >= elevation_thr[ring], flatness OK (too high, but flat)
    Flatness  = 1,  // ground_flatness  >= flatness_thr[ring],  elevation OK (low enough, but rough)
    Both      = 2,  // both exceeded -> handed to the TGR (candidate)
  };

  /// One patch that exceeded the elevation and/or flatness threshold of its ring
  /// (visualisation aid; only patches that passed uprightness, near-zone and heading checks
  /// reach this test).
  struct ThresholdPatch {
    int zone;
    int ring;
    int sector;
    int global_ring;        // `concentric_idx` (index into elevation_thr / flatness_thr)
    float elevation;        // ground_elevation = pc_mean_.z [m]
    float flatness;         // ground_flatness = smallest eigenvalue [m^2]
    float elevation_thr;    // threshold used for this ring [m]
    float flatness_thr;     // threshold used for this ring [m^2]
    int n_points;
    ThresholdFail fail;
    std::vector<PointXYZ> points;  // the whole CZM cell of the patch
  };

  /// Patches that exceeded the elevation / flatness threshold in the last frame
  const std::vector<ThresholdPatch> &getThresholdPatches() const { return threshold_patches_; }

  /// Per-point checkerboard parity of the Concentric Zone Model (CZM) cell the point
  /// was assigned to: 0 / 1 = (global ring index + sector index) % 2, -1 = the point
  /// is outside [min_range, max_range] (or was removed by RNR).
  Eigen::VectorXi getCzmCellParity() { return czm_parity_; }
  /// Per-point concentric zone index (0..num_zones-1) of the CZM cell the point was
  /// assigned to: -1 = the point is outside [min_range, max_range] (or RNR-removed).
  Eigen::VectorXi getCzmZone() { return czm_zone_; }

  /// Geometry of the Concentric Zone Model (CZM) patch grid. Zone k has `num_rings[k]`
  /// rings of radial width `ring_sizes[k]` starting at `min_ranges[k]`, and
  /// `num_sectors[k]` sectors of angular width `sector_sizes[k]` starting at
  /// `theta_offset` (the sectors of every zone span `fov_rad`, see fov_deg).
  struct CzmLayout {
    std::vector<double> min_ranges;    // inner radius of every zone [m]
    std::vector<double> ring_sizes;    // radial extent of one ring of every zone [m]
    std::vector<double> sector_sizes;  // angular extent of one sector of every zone [rad]
    std::vector<int> num_rings;
    std::vector<int> num_sectors;
    double fov_rad      = 2.0 * M_PI;  // azimuth range covered by the sectors
    double theta_offset = 0.0;         // azimuth of the lower boundary of sector 0 [rad]
  };
  /// CZM grid geometry of the current configuration (for the patch-grid visualisation)
  CzmLayout getCzmLayout() const {
    CzmLayout layout;
    layout.min_ranges   = min_ranges_;
    layout.ring_sizes   = ring_sizes_;
    layout.sector_sizes = sector_sizes_;
    layout.num_rings    = params_.num_rings_each_zone;
    layout.num_sectors  = params_.num_sectors_each_zone;
    layout.fov_rad      = fov_rad_;
    layout.theta_offset = theta_offset_;
    return layout;
  }
  Eigen::VectorXi getGroundIndices() { return toIndices(cloud_ground_); }
  Eigen::VectorXi getNongroundIndices() { return toIndices(cloud_nonground_); }

  Eigen::MatrixX3f getCenters() { return toEigenCloud(centers_); }
  Eigen::MatrixX3f getNormals() { return toEigenCloud(normals_); }

 private:
  // Every private member variable is written with the undescore("_") in its end.

  patchwork::Params params_;

  time_t timer_;
  long time_taken_;

  std::vector<double> update_flatness_[4];
  std::vector<double> update_elevation_[4];

  double d_;

  Eigen::Vector3f normal_;
  Eigen::Vector3f singular_values_;
  Eigen::Matrix3f cov_;
  Eigen::Vector3f pc_mean_;

  vector<double> min_ranges_;
  vector<double> sector_sizes_;
  vector<double> ring_sizes_;

  /// Azimuth range covered by the sectors of every zone: 2*pi (full circle) or fov_deg
  double fov_rad_ = 2.0 * M_PI;
  /// Azimuth of the lower boundary of sector 0: -fov/2 for a partial FOV, 0 otherwise
  double theta_offset_ = 0.0;

  /// True when the sectors cover a partial horizontal FOV instead of the full circle
  bool isPartialFov() const { return fov_rad_ < 2.0 * M_PI - 1e-6; }
  /// Index of the CZM sector containing the azimuth `theta` (xy2theta: [0, 2*pi)).
  /// For a partial FOV the azimuth is first mapped to [-fov/2, +fov/2) and clamped, so
  /// points slightly outside the configured FOV end up in the outermost sector.
  int sectorIndex(double theta, double sector_size, int n_sectors) const;

  vector<Zone> ConcentricZoneModel_;

  vector<PointXYZ> ground_pc_, non_ground_pc_;
  vector<PointXYZ> regionwise_ground_, regionwise_nonground_;
  /// Points rejected by Reflected Noise Removal (RNR) in the current frame
  vector<PointXYZ> cloud_noise_;
  /// Points rejected by Region-wise Vertical Plane Fitting (R-VPF) in the current frame
  vector<PointXYZ> cloud_rvpf_;
  /// Seeds of all CZM patches in the current frame, one entry per processing stage
  /// (see getNumSeedSteps() / getNumRvpfSeedSteps()):
  ///   cloud_seed_steps_[0]              = R-GPF initial seeds (th_seeds)
  ///   cloud_seed_steps_[1..num_iter-1]  = R-GPF refinement iterations
  ///   cloud_seed_steps_[num_iter]       = R-GPF final point set (dst)
  ///   cloud_seed_v_steps_[i]            = R-VPF seeds of iteration i (th_seeds_v)
  vector<vector<PointXYZ>> cloud_seed_steps_;
  vector<vector<PointXYZ>> cloud_seed_v_steps_;
  /// All R-VPF seeds of the current frame, concatenated over all iterations
  vector<PointXYZ> cloud_seeds_v_;
  /// Fully rejected CZM patches (zero ground points) with their reason
  std::vector<RejectedPatch> rejected_patches_;
  /// Fitted ground plane of every patch (last R-GPF iteration) of the current frame
  std::vector<PatchPlane> patch_planes_;
  /// Patches exceeding the elevation / flatness threshold of the current frame
  std::vector<ThresholdPatch> threshold_patches_;

  /// Merge CZM patches holding fewer than num_min_pts points into one of their four
  /// neighbours (ring-1 / ring+1 / sector-1 / sector+1) so the points can still take
  /// part in the plane fit of a bigger patch.
  void merge_small_patches();
  /// Azimuth extent [rad] covered by the points of one patch (used to detect slivers)
  static double patchAzimuthSpan(const std::vector<PointXYZ> &cell);
  /// Number of patches merged into a neighbour in the last frame
  int num_merged_patches_ = 0;

  /// Record a fully rejected patch (centroid + reason) for visualisation
  void recordRejectedPatch(int zone_idx,
                           int ring_idx,
                           int sector_idx,
                           const std::vector<PointXYZ> &cell,
                           PatchRejectReason reason);
  /// Record the plane fitted by the last R-GPF iteration of a patch (uses the members
  /// `normal_`, `d_`, `pc_mean_` left by `estimate_plane(dst)`)
  void recordPatchPlane(int zone_idx, int ring_idx, int sector_idx, int n_points);
  /// Record a patch that exceeded the elevation and/or flatness threshold
  void recordThresholdPatch(int zone_idx,
                            int ring_idx,
                            int sector_idx,
                            int global_ring,
                            double elevation,
                            double flatness,
                            double elevation_thr,
                            double flatness_thr,
                            ThresholdFail fail,
                            const std::vector<PointXYZ> &cell);
  /// Checkerboard parity (0/1) of the CZM cell of each input point, -1 = unassigned
  Eigen::VectorXi czm_parity_;
  /// Concentric zone index (0..num_zones-1) of each input point, -1 = unassigned
  Eigen::VectorXi czm_zone_;

  // Reused scratch buffers for R-VPF / R-GPF inside extract_piecewiseground.
  // Promoting these to members avoids per-patch heap (de)allocation, which
  // dominated the per-frame profile (~14 µs avg patch, hundreds of patches
  // per cloud) — see issue #96.
  vector<PointXYZ> src_wo_verticals_;
  vector<PointXYZ> src_tmp_;

  vector<PointXYZ> cloud_ground_, cloud_nonground_;

  vector<PointXYZ> centers_, normals_;

  Eigen::MatrixX3f toEigenCloud(const vector<PointXYZ> &cloud);
  Eigen::VectorXi toIndices(const vector<PointXYZ> &cloud);

  void addCloud(vector<PointXYZ> &cloud, const vector<PointXYZ> &add);

  void flush_patches(std::vector<Zone> &czm);

  void pc2czm(const Eigen::MatrixXf &src, std::vector<Zone> &czm);

  void reflected_noise_removal(Eigen::MatrixXf &cloud_in);

  void temporal_ground_revert(const std::vector<double> &ring_flatness,
                              const std::vector<patchwork::RevertCandidate> &candidates,
                              int concentric_idx);

  double calc_point_to_plane_d(const PointXYZ &p, const Eigen::VectorXf &normal, double d);
  void calc_mean_stdev(const std::vector<double> &vec, double &mean, double &stdev);

  void update_elevation_thr();
  void update_flatness_thr();

  // xy2theta / xy2radius / point_z_cmp now live in patchwork/plane_fit.h
  // (shared with Patchwork classic).
  void estimate_plane(const vector<PointXYZ> &ground);

  void extract_piecewiseground(const int zone_idx,
                               const vector<PointXYZ> &src,
                               vector<PointXYZ> &dst,
                               vector<PointXYZ> &non_ground_dst);

  void extract_initial_seeds(const int zone_idx,
                             const vector<PointXYZ> &p_sorted,
                             vector<PointXYZ> &init_seeds) const;

  void extract_initial_seeds(const int zone_idx,
                             const vector<PointXYZ> &p_sorted,
                             vector<PointXYZ> &init_seeds,
                             double th_seed) const;
};

};  // namespace patchwork

#endif
