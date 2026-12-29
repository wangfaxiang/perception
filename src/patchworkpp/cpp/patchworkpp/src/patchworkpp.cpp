#include "patchwork/patchworkpp.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include "patchwork/plane_fit.h"  // xy2theta, xy2radius, point_z_cmp

using namespace std;
using namespace patchwork;

Eigen::MatrixX3f PatchWorkpp::toEigenCloud(const vector<PointXYZ> &cloud) {
  Eigen::MatrixX3f dst(cloud.size(), 3);
  int j = 0;
  for (auto &p : cloud) {
    dst.row(j++) << p.x, p.y, p.z;
  }
  return dst;
}

Eigen::VectorXi PatchWorkpp::toIndices(const vector<PointXYZ> &cloud) {
  Eigen::VectorXi dst(cloud.size());
  int j = 0;
  for (auto &p : cloud) {
    dst.row(j++) << p.idx;
  }
  return dst;
}

void PatchWorkpp::addCloud(vector<PointXYZ> &cloud, const vector<PointXYZ> &add) {
  cloud.insert(cloud.end(), add.begin(), add.end());
}

void PatchWorkpp::flush_patches(vector<Zone> &czm) {
  for (int k = 0; k < params_.num_zones; k++) {
    for (int i = 0; i < params_.num_rings_each_zone[k]; i++) {
      for (int j = 0; j < params_.num_sectors_each_zone[k]; j++) {
        // czm[k][i][j].resize(MAX_POINTS, 3);
        czm[k][i][j].clear();
      }
    }
  }

  if (params_.verbose)
    cout << "\033[1;31m"
         << "PatchWorkpp::flush_patches() - Flushed patches successfully!"
         << "\033[0m" << endl;
}

void PatchWorkpp::estimate_plane(const vector<PointXYZ> &ground) {
  if (ground.empty()) return;

  // Single-pass accumulation of mean + cross-products. Avoids the
  // per-call Eigen::MatrixX3f / centered / adjoint-product heap
  // allocations that dominated the profile. Cov is computed from the
  // raw second moments via cov_ij = (sum p_i p_j - N * mean_i * mean_j) / (N - 1).
  const size_t n = ground.size();
  double sx = 0.0, sy = 0.0, sz = 0.0;
  double sxx = 0.0, syy = 0.0, szz = 0.0;
  double sxy = 0.0, sxz = 0.0, syz = 0.0;
  for (const auto &p : ground) {
    const double x = p.x, y = p.y, z = p.z;
    sx += x;
    sy += y;
    sz += z;
    sxx += x * x;
    syy += y * y;
    szz += z * z;
    sxy += x * y;
    sxz += x * z;
    syz += y * z;
  }
  const double inv_n = 1.0 / static_cast<double>(n);
  const double mx = sx * inv_n, my = sy * inv_n, mz = sz * inv_n;
  const double denom = (n > 1) ? static_cast<double>(n - 1) : 1.0;
  const double inv_d = 1.0 / denom;

  Eigen::Matrix3f cov;
  cov(0, 0) = static_cast<float>((sxx - n * mx * mx) * inv_d);
  cov(1, 1) = static_cast<float>((syy - n * my * my) * inv_d);
  cov(2, 2) = static_cast<float>((szz - n * mz * mz) * inv_d);
  cov(0, 1) = cov(1, 0) = static_cast<float>((sxy - n * mx * my) * inv_d);
  cov(0, 2) = cov(2, 0) = static_cast<float>((sxz - n * mx * mz) * inv_d);
  cov(1, 2) = cov(2, 1) = static_cast<float>((syz - n * my * mz) * inv_d);

  pc_mean_ << static_cast<float>(mx), static_cast<float>(my), static_cast<float>(mz);

  // Closed-form 3x3 symmetric eigendecomposition. Covariance is PSD,
  // so eigenvalues == singular values; SelfAdjointEigenSolver returns
  // them ascending. col(0) is the plane normal direction (smallest
  // variance); singular_values_ is repacked in descending order so the
  // downstream consumers in estimateGround (line_variable =
  // singular_values_(0)/singular_values_(1), ground_flatness =
  // singular_values_.minCoeff()) keep the same semantics as the old
  // JacobiSVD output.
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> eig;
  eig.computeDirect(cov, Eigen::ComputeEigenvectors);
  const Eigen::Vector3f evals = eig.eigenvalues().cwiseMax(0.0f);

  normal_ = eig.eigenvectors().col(0);
  if (normal_(2) < 0.0f) normal_ = -normal_;

  singular_values_ << evals(2), evals(1), evals(0);

  // according to normal.T*[x,y,z] = -d
  d_ = -normal_.dot(pc_mean_);
}

void PatchWorkpp::extract_initial_seeds(const int zone_idx,
                                        const vector<PointXYZ> &p_sorted,
                                        vector<PointXYZ> &init_seeds,
                                        double th_seed) const {
  init_seeds.clear();

  // LPR is the mean of low point representative
  double sum = 0;
  int cnt    = 0;

  int init_idx = 0;
  if (zone_idx == 0) {
    for (int i = 0; i < p_sorted.size(); i++) {
      if (p_sorted[i].z < params_.adaptive_seed_selection_margin * params_.sensor_height) {
        ++init_idx;
      } else {
        break;
      }
    }
  }

  // Calculate the mean height value.
  for (int i = init_idx; i < p_sorted.size() && cnt < params_.num_lpr; i++) {
    sum += p_sorted[i].z;
    cnt++;
  }
  double lpr_height = cnt != 0 ? sum / cnt : 0;  // in case divide by 0

  int init_seeds_num =
      0;  // iterate pointcloud, filter those height is less than lpr.height+params_.th_seeds
  for (int i = 0; i < p_sorted.size(); i++) {
    if (p_sorted[i].z < lpr_height + th_seed) {
      init_seeds.push_back(p_sorted[i]);
    }
  }
}

void PatchWorkpp::extract_initial_seeds(const int zone_idx,
                                        const vector<PointXYZ> &p_sorted,
                                        vector<PointXYZ> &init_seeds) const {
  init_seeds.clear();

  // LPR is the mean of low point representative
  double sum = 0;
  int cnt    = 0;

  int init_idx = 0;
  if (zone_idx == 0) {
    for (int i = 0; i < p_sorted.size(); i++) {
      if (p_sorted[i].z < params_.adaptive_seed_selection_margin * params_.sensor_height) {
        ++init_idx;
      } else {
        break;
      }
    }
  }

  // Calculate the mean height value.
  for (int i = init_idx; i < p_sorted.size() && cnt < params_.num_lpr; i++) {
    sum += p_sorted[i].z;
    cnt++;
  }
  double lpr_height = cnt != 0 ? sum / cnt : 0;  // in case divide by 0

  int init_seeds_num = 0;
  // iterate pointcloud, filter those height is less than lpr.height+params_.th_seeds
  for (int i = 0; i < p_sorted.size(); i++) {
    if (p_sorted[i].z < lpr_height + params_.th_seeds) {
      init_seeds.push_back(p_sorted[i]);
    }
  }
}

void PatchWorkpp::estimateGround(Eigen::MatrixXf cloud_in) {
  cloud_ground_.clear();
  cloud_nonground_.clear();
  cloud_noise_.clear();
  cloud_rvpf_.clear();
  cloud_seeds_v_.clear();
  rejected_patches_.clear();
  patch_planes_.clear();
  threshold_patches_.clear();

  // Per-stage seed clouds, so every step of a patch can be inspected separately.
  // R-GPF: num_iter + 1 stages (initial seeds + num_iter refined point sets); R-VPF:
  // num_iter stages (one per iteration). resize() instead of assign() keeps the inner
  // buffers' capacity across frames.
  const size_t n_seed_steps = params_.num_iter > 0 ? static_cast<size_t>(params_.num_iter) + 1 : 1;
  if (cloud_seed_steps_.size() != n_seed_steps) cloud_seed_steps_.resize(n_seed_steps);
  for (auto &step_cloud : cloud_seed_steps_) step_cloud.clear();
  const size_t n_rvpf_steps = params_.num_iter > 0 ? static_cast<size_t>(params_.num_iter) : 0;
  if (cloud_seed_v_steps_.size() != n_rvpf_steps) cloud_seed_v_steps_.resize(n_rvpf_steps);
  for (auto &step_cloud : cloud_seed_v_steps_) step_cloud.clear();

  if (params_.verbose)
    cout << "\033[1;32m"
         << "PatchWorkpp::estimateGround() - Estimation starts !"
         << "\033[0m" << endl;

  clock_t beg = clock();

  // 1. Reflected Noise Removal (RNR)
  if (params_.enable_RNR) reflected_noise_removal(cloud_in);

  clock_t t1 = clock();

  // 2. Concentric Zone Model (CZM)
  flush_patches(ConcentricZoneModel_);

  clock_t t1_1 = clock();

  pc2czm(cloud_in, ConcentricZoneModel_);

  // Merge patches that are too sparse (< num_min_pts) into one of their four neighbours
  // instead of rejecting them outright (keeps small bits of ground from becoming nonground).
  merge_small_patches();

  clock_t t2 = clock();

  int concentric_idx = 0;

  centers_.clear();
  normals_.clear();

  double t_flush = t1_1 - t1, t_czm = t2 - t1_1, t_sort = 0.0, t_pca = 0.0, t_gle = 0.0,
         t_revert = 0.0, t_update = 0.0;

  std::vector<patchwork::RevertCandidate> candidates;
  std::vector<double> ringwise_flatness;

  // NOTE: TBB parallelisation was evaluated for this main loop and
  // measurably HURT throughput on KITTI (24-core / 8-core / 4-core all
  // 30-50% slower than single-thread). The per-patch work is small
  // (~14 µs avg) and dominated by short-lived `std::vector` /
  // `Eigen::Matrix` allocations inside R-VPF + R-GPF, so concurrent
  // mallocs serialise on the heap and TBB scheduler overhead exceeds
  // the parallelisation benefit. Single-threaded Patchwork++ already
  // runs ~110 Hz on KITTI HDL-64E (2× the paper's reported 55 Hz on
  // i7-7700K), so there is no real-time motivation to parallelise.
  // The classic Patchwork (see cpp/patchwork/src/patchwork.cpp) does
  // benefit from TBB because it has no R-VPF and fewer allocations
  // per patch.
  for (int zone_idx = 0; zone_idx < params_.num_zones; ++zone_idx) {
    auto &zone = ConcentricZoneModel_[zone_idx];

    for (int ring_idx = 0; ring_idx < params_.num_rings_each_zone[zone_idx]; ++ring_idx) {
      const int num_sectors = params_.num_sectors_each_zone[zone_idx];

      clock_t t_bef_gle = clock();
      for (int sector_idx = 0; sector_idx < num_sectors; ++sector_idx) {
        if (zone[ring_idx][sector_idx].size() < params_.num_min_pts) {
          addCloud(cloud_nonground_, zone[ring_idx][sector_idx]);
          // only cells that actually contain points are worth reporting (empty cells are
          // just uncovered regions, not rejected patches)
          if (!zone[ring_idx][sector_idx].empty()) {
            recordRejectedPatch(zone_idx, ring_idx, sector_idx, zone[ring_idx][sector_idx],
                                PatchRejectReason::FewPoints);
          }
          continue;
        }

        std::sort(
            zone[ring_idx][sector_idx].begin(), zone[ring_idx][sector_idx].end(), point_z_cmp);

        const size_t rvpf_before = cloud_rvpf_.size();
        extract_piecewiseground(
            zone_idx, zone[ring_idx][sector_idx], regionwise_ground_, regionwise_nonground_);

        // No point of this patch survived R-VPF / R-GPF as a ground candidate
        const bool no_ground_candidate = regionwise_ground_.empty();
        if (no_ground_candidate) {
          const size_t rvpf_removed = cloud_rvpf_.size() - rvpf_before;
          recordRejectedPatch(zone_idx, ring_idx, sector_idx, zone[ring_idx][sector_idx],
                              rvpf_removed == zone[ring_idx][sector_idx].size()
                                  ? PatchRejectReason::Rvpf
                                  : PatchRejectReason::NoPlane);
        } else {
          // Plane of the last R-GPF iteration (`estimate_plane(dst)`): keep it for
          // visualisation (`normal_`, `d_`, `pc_mean_` are left by that fit). A patch with
          // no ground candidate left the members of the previous patch untouched -> skipped.
          recordPatchPlane(zone_idx, ring_idx, sector_idx,
                           static_cast<int>(regionwise_ground_.size()));
        }

        centers_.push_back(PointXYZ(pc_mean_(0), pc_mean_(1), pc_mean_(2)));
        normals_.push_back(PointXYZ(normal_(0), normal_(1), normal_(2)));

        const double ground_uprightness = normal_(2);
        const double ground_elevation   = pc_mean_(2);
        const double ground_flatness    = singular_values_.minCoeff();
        const double line_variable      = singular_values_(1) != 0
                                              ? singular_values_(0) / singular_values_(1)
                                              : std::numeric_limits<double>::max();

        double heading = 0.0;
        for (int i = 0; i < 3; ++i) heading += pc_mean_(i) * normal_(i);

        const bool is_upright         = ground_uprightness > params_.uprightness_thr;
        const bool is_near_zone       = concentric_idx < params_.num_rings_of_interest;
        const bool is_heading_outside = heading < 0.0;

        bool is_not_elevated = false;
        bool is_flat         = false;
        if (concentric_idx < params_.num_rings_of_interest) {
          is_not_elevated = ground_elevation < params_.elevation_thr[concentric_idx];
          is_flat         = ground_flatness < params_.flatness_thr[concentric_idx];
          is_not_elevated = true;
          is_flat = true;

          // Diagnostics: print the value and the threshold whenever one of them is exceeded
          if (!is_not_elevated || !is_flat) {
            cout << "[PatchWorkpp] threshold exceeded: zone/ring/sector " << zone_idx << "/"
                 << ring_idx << "/" << sector_idx << " (global ring " << concentric_idx
                 << "): elev " << ground_elevation << " vs thr "
                 << params_.elevation_thr[concentric_idx] << (is_not_elevated ? " ok" : " ELEV!")
                 << ", flatness " << ground_flatness << " vs thr "
                 << params_.flatness_thr[concentric_idx] << (is_flat ? " ok" : " FLAT!")
                 << ", n_points " << regionwise_ground_.size() << endl;
            int aaa = 0;
          }
        }

        if (is_upright && is_not_elevated && is_near_zone) {
          update_elevation_[concentric_idx].push_back(ground_elevation);
          update_flatness_[concentric_idx].push_back(ground_flatness);
          ringwise_flatness.push_back(ground_flatness);
        }

        // Keep every patch that exceeds the elevation and/or flatness threshold of its ring
        // for visualisation (only patches that reach the threshold test, i.e. upright,
        // inside the rings of interest and with the plane below the sensor).
        if (is_upright && is_near_zone && is_heading_outside &&
            !(is_not_elevated && is_flat)) {
          const ThresholdFail fail = (!is_not_elevated && !is_flat)
                                         ? ThresholdFail::Both
                                         : (!is_not_elevated ? ThresholdFail::Elevation
                                                             : ThresholdFail::Flatness);
          recordThresholdPatch(zone_idx, ring_idx, sector_idx, concentric_idx, ground_elevation,
                               ground_flatness, params_.elevation_thr[concentric_idx],
                               params_.flatness_thr[concentric_idx], fail,
                               zone[ring_idx][sector_idx]);
        }

        if (!is_upright) {
          addCloud(cloud_nonground_, regionwise_ground_);
          if (!no_ground_candidate) {
            recordRejectedPatch(zone_idx, ring_idx, sector_idx, zone[ring_idx][sector_idx],
                                PatchRejectReason::NotUpright);
          }
        } else if (!is_near_zone) {
          addCloud(cloud_ground_, regionwise_ground_);
        } else if (!is_heading_outside) {
          addCloud(cloud_nonground_, regionwise_ground_);
          if (!no_ground_candidate) {
            recordRejectedPatch(zone_idx, ring_idx, sector_idx, zone[ring_idx][sector_idx],
                                PatchRejectReason::Heading);
          }
        } else if (is_not_elevated || is_flat) {
          addCloud(cloud_ground_, regionwise_ground_);
        } else {
          candidates.emplace_back(concentric_idx,
                                  sector_idx,
                                  ground_flatness,
                                  line_variable,
                                  pc_mean_,
                                  regionwise_ground_);
        }
        addCloud(cloud_nonground_, regionwise_nonground_);
      }
      clock_t t_aft_gle = clock();
      t_gle += t_aft_gle - t_bef_gle;

      clock_t t_bef_revert = clock();
      params_.enable_TGR = false;
      if (!candidates.empty()) {
        if (params_.enable_TGR) {
          temporal_ground_revert(ringwise_flatness, candidates, concentric_idx);
        } else {
          for (auto &candidate : candidates) {
            addCloud(cloud_nonground_, candidate.regionwise_ground);
          }
        }

        candidates.clear();
      }
      // ringwise_flatness must be cleared every ring; the previous
      // placement inside `if (!candidates.empty())` leaked flatnesses
      // from no-candidate rings into the next ring's TGR statistics
      // (see issue #69).
      ringwise_flatness.clear();
      clock_t t_aft_revert = clock();

      t_revert += t_aft_revert - t_bef_revert;

      concentric_idx++;
    }
  }

  clock_t t_bef_update = clock();
  update_elevation_thr();
  update_flatness_thr();
  clock_t t_aft_update = clock();

  t_update = t_aft_update - t_bef_update;

  clock_t end = clock();
  time_taken_ = end - beg;

  if (params_.verbose) {
    cout << "Time taken : " << time_taken_ / static_cast<double>(1000000)
         << "(sec) ~ "
         //  << t_flush / double(1000000)  << "(flush) + "
         << t_czm / static_cast<double>(1000000) << "(czm) + "
         << t_sort / static_cast<double>(1000000) << "(sort) + "
         << t_pca / static_cast<double>(1000000) << "(pca) + "
         << t_gle / static_cast<double>(1000000) << "(estimate)" << endl;
    //  << t_revert / double(1000000) << "(revert) + "
    //  << t_update / double(1000000) << "(update)" << endl;
  }

  if (params_.verbose)
    cout << "\033[1;32m"
         << "PatchWorkpp::estimateGround() - Estimation is finished !"
         << "\033[0m" << endl;
}

void PatchWorkpp::update_elevation_thr(void) {
  for (int i = 0; i < params_.num_rings_of_interest; i++) {
    if (update_elevation_[i].empty()) continue;

    double update_mean = 0.0, update_stdev = 0.0;
    calc_mean_stdev(update_elevation_[i], update_mean, update_stdev);
    if (i == 0) {
      params_.elevation_thr[i] = update_mean + 3 * update_stdev;
      params_.sensor_height    = -update_mean;
    } else {
      params_.elevation_thr[i] = update_mean + 2 * update_stdev;
    }

    // if (params_.verbose) cout << "elevation threshold [" << i << "]: " <<
    // params_.elevation_thr[i] << endl;

    int exceed_num = update_elevation_[i].size() - params_.max_elevation_storage;
    if (exceed_num > 0)
      update_elevation_[i].erase(update_elevation_[i].begin(),
                                 update_elevation_[i].begin() + exceed_num);
  }
}

void PatchWorkpp::update_flatness_thr(void) {
  for (int i = 0; i < params_.num_rings_of_interest; i++) {
    if (update_flatness_[i].empty()) break;
    if (update_flatness_[i].size() <= 1) break;

    double update_mean = 0.0, update_stdev = 0.0;
    calc_mean_stdev(update_flatness_[i], update_mean, update_stdev);
    params_.flatness_thr[i] = update_mean + update_stdev;

    // if (params_.verbose) { cout << "flatness threshold [" << i << "]: " <<
    // params_.flatness_thr[i] << endl; }

    int exceed_num = update_flatness_[i].size() - params_.max_flatness_storage;
    if (exceed_num > 0)
      update_flatness_[i].erase(update_flatness_[i].begin(),
                                update_flatness_[i].begin() + exceed_num);
  }
}

void PatchWorkpp::reflected_noise_removal(Eigen::MatrixXf &cloud_in) {
  if (cloud_in.cols() < 4) {
    cout << "RNR requires intensity information !" << endl;
    return;
  }

  int cnt = 0;
  for (int i = 0; i < cloud_in.rows(); i++) {
    double r =
        sqrt(cloud_in.row(i)(0) * cloud_in.row(i)(0) + cloud_in.row(i)(1) * cloud_in.row(i)(1));
    double z                = cloud_in.row(i)(2);
    double ver_angle_in_deg = atan2(z, r) * 180 / M_PI;

    if (ver_angle_in_deg < params_.RNR_ver_angle_thr && z < -params_.sensor_height - 0.8 &&
        cloud_in.row(i)(3) < params_.RNR_intensity_thr) {
      cloud_nonground_.push_back(
          PointXYZ(cloud_in.row(i)(0), cloud_in.row(i)(1), cloud_in.row(i)(2), i));
      // keep the RNR-removed points available for dedicated visualisation
      cloud_noise_.push_back(
          PointXYZ(cloud_in.row(i)(0), cloud_in.row(i)(1), cloud_in.row(i)(2), i));
      cloud_in.row(i)(2) = std::numeric_limits<float>::min();
      cnt++;
    }
  }

  if (params_.verbose)
    cout << "PatchWorkpp::reflected_noise_removal() - Number of Noises : " << cnt << endl;
}

void PatchWorkpp::temporal_ground_revert(const std::vector<double> &ring_flatness,
                                         const std::vector<patchwork::RevertCandidate> &candidates,
                                         int concentric_idx) {
  if (params_.verbose)
    std::cout << "\033[1;34m"
              << "=========== Temporal Ground Revert (TGR) ==========="
              << "\033[0m" << endl;

  double mean_flatness = 0.0, stdev_flatness = 0.0;
  calc_mean_stdev(ring_flatness, mean_flatness, stdev_flatness);

  if (params_.verbose) {
    cout << "[" << candidates[0].concentric_idx << ", " << candidates[0].sector_idx << "]"
         << " mean_flatness: " << mean_flatness << ", stdev_flatness: " << stdev_flatness
         << std::endl;
  }

  for (const auto &candidate : candidates) {
    // Debug
    if (params_.verbose) {
      cout << "\033[1;33m" << candidate.sector_idx << "th flat_sector_candidate"
           << " / flatness: " << candidate.ground_flatness
           << " / line_variable: " << candidate.line_variable
           << " / ground_num : " << candidate.regionwise_ground.size() << "\033[0m" << endl;
    }

    double mu_flatness = mean_flatness + 1.5 * stdev_flatness;
    double prob_flatness =
        1 / (1 + exp((candidate.ground_flatness - mu_flatness) / (mu_flatness / 10)));

    if (candidate.regionwise_ground.size() > 1500 &&
        candidate.ground_flatness < params_.th_dist * params_.th_dist)
      prob_flatness = 1.0;

    double prob_line = 1.0;
    if (candidate.line_variable > 8.0) {  //&& candidate.line_dir > M_PI/4)//
      // if (params_.verbose) cout << "line_dir: " << candidate.line_dir << endl;
      prob_line = 0.0;
    }

    bool revert = prob_line * prob_flatness > 0.5;

    if (concentric_idx < params_.num_rings_of_interest) {
      if (revert) {
        if (params_.verbose) {
          cout << "\033[1;32m"
               << "REVERT TRUE"
               << "\033[0m" << endl;
        }
        addCloud(cloud_ground_, candidate.regionwise_ground);
      } else {
        if (params_.verbose) {
          cout << "\033[1;31m"
               << "FINAL REJECT"
               << "\033[0m" << endl;
        }
        addCloud(cloud_nonground_, candidate.regionwise_ground);
        // map the global ring index back to (zone, ring) for visualisation
        int zone = 0, ring = candidate.concentric_idx;
        for (int z = 0; z < params_.num_zones; ++z) {
          const int n_rings = params_.num_rings_each_zone[z];
          if (ring < n_rings) {
            zone = z;
            break;
          }
          ring -= n_rings;
        }
        recordRejectedPatch(zone, ring, candidate.sector_idx, candidate.regionwise_ground,
                            PatchRejectReason::Thresholds);
      }
    }
  }

  if (params_.verbose)
    std::cout << "\033[1;34m"
              << "===================================================="
              << "\033[0m" << endl;
}

// For adaptive
void PatchWorkpp::extract_piecewiseground(const int zone_idx,
                                          const vector<PointXYZ> &src,
                                          vector<PointXYZ> &dst,
                                          vector<PointXYZ> &non_ground_dst) {
  // 0. Initialization
  if (!ground_pc_.empty()) ground_pc_.clear();
  if (!dst.empty()) dst.clear();
  if (!non_ground_dst.empty()) non_ground_dst.clear();

  // 1. Region-wise Vertical Plane Fitting (R-VPF)
  // : removes potential vertical plane under the ground plane
  // src_wo_verticals_ and src_tmp_ are reused instance scratch buffers
  // (see header) — `clear()` keeps capacity, so the per-patch malloc
  // pressure on the glibc heap goes away after the first few patches.
  src_wo_verticals_.clear();
  src_wo_verticals_.insert(src_wo_verticals_.end(), src.begin(), src.end());

  params_.enable_RVPF = false; //临时关闭R-VPF
  if (params_.enable_RVPF) {
    for (int i = 0; i < params_.num_iter; i++) {
      extract_initial_seeds(zone_idx, src_wo_verticals_, ground_pc_, params_.th_seeds_v);
      // keep the R-VPF seeds of every patch for visualisation (aggregate + per iteration)
      cloud_seeds_v_.insert(cloud_seeds_v_.end(), ground_pc_.begin(), ground_pc_.end());
      if (static_cast<size_t>(i) < cloud_seed_v_steps_.size()) {
        auto &rvpf_step = cloud_seed_v_steps_[static_cast<size_t>(i)];
        rvpf_step.insert(rvpf_step.end(), ground_pc_.begin(), ground_pc_.end());
      }
      estimate_plane(ground_pc_);

      if (zone_idx == 0 && normal_(2) < params_.uprightness_thr) {
        src_tmp_.clear();
        src_tmp_.swap(src_wo_verticals_);  // src_tmp_ now holds the old src_wo_verticals_;
                                           // src_wo_verticals_ is empty (capacity retained).

        for (const auto &point : src_tmp_) {
          double distance = calc_point_to_plane_d(point, normal_, d_);

          if (abs(distance) < params_.th_dist_v) {
            non_ground_dst.push_back(point);
            // keep the R-VPF-removed (vertical plane) points for dedicated visualisation
            cloud_rvpf_.push_back(point);
          } else {
            src_wo_verticals_.push_back(point);
          }
        }
      } else
        break;
    }
  }

  // 2. Region-wise Ground Plane Fitting (R-GPF)
  // : fits the ground plane

  extract_initial_seeds(zone_idx, src_wo_verticals_, ground_pc_);
  // stage 0: keep the R-GPF initial seeds of every patch for visualisation
  if (!cloud_seed_steps_.empty()) {
    cloud_seed_steps_[0].insert(
        cloud_seed_steps_[0].end(), ground_pc_.begin(), ground_pc_.end());
  }
  estimate_plane(ground_pc_);

  for (int i = 0; i < params_.num_iter; i++) {
    ground_pc_.clear();

    for (const auto &point : src_wo_verticals_) {
      double distance = calc_point_to_plane_d(point, normal_, d_);

      if (i < params_.num_iter - 1) {
        if (distance < params_.th_dist) {
          ground_pc_.push_back(point);
        }
      } else {
        if (distance < params_.th_dist) {
          dst.push_back(point);
        } else {
          non_ground_dst.push_back(point);
        }
      }
    }

    // stage i + 1: point set selected in this refinement iteration (re-extracted seeds).
    // The last stage (i == num_iter - 1) holds `dst`, the final set handed to the GLE.
    const size_t stage = static_cast<size_t>(i) + 1;
    if (stage < cloud_seed_steps_.size()) {
      const vector<PointXYZ> &selected = (i < params_.num_iter - 1) ? ground_pc_ : dst;
      cloud_seed_steps_[stage].insert(
          cloud_seed_steps_[stage].end(), selected.begin(), selected.end());
    }

    if (i < params_.num_iter - 1) {
      estimate_plane(ground_pc_);
    } else {
      estimate_plane(dst);
    }
  }

  if (dst.size() + non_ground_dst.size() != src.size()) {
    cout << "\033[1;33m"
         << "Points are Missing/Adding !!! Please Check !! "
         << "\033[0m" << endl;
    cout << "gnd size: " << dst.size() << ", non gnd size: " << non_ground_dst.size()
         << ", src: " << src.size() << endl;
  }
}

double PatchWorkpp::calc_point_to_plane_d(const PointXYZ &p,
                                          const Eigen::VectorXf &normal,
                                          double d) {
  return normal(0) * p.x + normal(1) * p.y + normal(2) * p.z + d;
}

void PatchWorkpp::calc_mean_stdev(const std::vector<double> &vec, double &mean, double &stdev) {
  if (vec.size() <= 1) return;

  mean = std::accumulate(vec.begin(), vec.end(), 0.0) / vec.size();

  for (int i = 0; i < vec.size(); i++) {
    stdev += (vec.at(i) - mean) * (vec.at(i) - mean);
  }
  stdev /= vec.size() - 1;
  stdev = sqrt(stdev);
}

void PatchWorkpp::recordRejectedPatch(int zone_idx,
                                      int ring_idx,
                                      int sector_idx,
                                      const std::vector<PointXYZ> &cell,
                                      PatchRejectReason reason) {
  RejectedPatch info;
  info.zone     = zone_idx;
  info.ring     = ring_idx;
  info.sector   = sector_idx;
  info.n_points = static_cast<int>(cell.size());
  double sx = 0.0, sy = 0.0, sz = 0.0;
  for (const auto &p : cell) {
    sx += p.x;
    sy += p.y;
    sz += p.z;
  }
  if (!cell.empty()) {
    sx /= static_cast<double>(cell.size());
    sy /= static_cast<double>(cell.size());
    sz /= static_cast<double>(cell.size());
  }
  info.x      = static_cast<float>(sx);
  info.y      = static_cast<float>(sy);
  info.z      = static_cast<float>(sz);
  info.reason = reason;
  // keep the patch points so the caller can publish / colour the whole rejected patch
  info.points = cell;
  rejected_patches_.push_back(info);
}

void PatchWorkpp::recordPatchPlane(int zone_idx, int ring_idx, int sector_idx, int n_points) {
  PatchPlane info;
  info.zone   = zone_idx;
  info.ring   = ring_idx;
  info.sector = sector_idx;

  // Members left by `estimate_plane(dst)`: centroid, unit normal (nz > 0) and offset
  info.cx = pc_mean_(0);
  info.cy = pc_mean_(1);
  info.cz = pc_mean_(2);
  const float n_norm = normal_.norm();
  const float inv_n  = n_norm > 0.0f ? 1.0f / n_norm : 0.0f;
  info.nx = normal_(0) * inv_n;
  info.ny = normal_(1) * inv_n;
  info.nz = normal_(2) * inv_n;
  info.d  = static_cast<float>(d_);

  // Polar extent of the patch (CZM cell): exact same bounds that pc2czm() used
  const double dr  = ring_sizes_[zone_idx];
  const double dth = sector_sizes_[zone_idx];
  info.r0       = static_cast<float>(min_ranges_[zone_idx] + ring_idx * dr);
  info.r1       = static_cast<float>(min_ranges_[zone_idx] + (ring_idx + 1) * dr);
  info.th0      = static_cast<float>(theta_offset_ + sector_idx * dth);
  info.th1      = static_cast<float>(theta_offset_ + (sector_idx + 1) * dth);
  // ground_flatness of the patch = smallest eigenvalue of the PCA of the final seed set
  info.flatness = static_cast<float>(singular_values_.minCoeff());
  info.n_points = n_points;

  patch_planes_.push_back(info);
}

void PatchWorkpp::recordThresholdPatch(int zone_idx,
                                       int ring_idx,
                                       int sector_idx,
                                       int global_ring,
                                       double elevation,
                                       double flatness,
                                       double elevation_thr,
                                       double flatness_thr,
                                       ThresholdFail fail,
                                       const std::vector<PointXYZ> &cell) {
  ThresholdPatch info;
  info.zone          = zone_idx;
  info.ring          = ring_idx;
  info.sector        = sector_idx;
  info.global_ring   = global_ring;
  info.elevation     = static_cast<float>(elevation);
  info.flatness      = static_cast<float>(flatness);
  info.elevation_thr = static_cast<float>(elevation_thr);
  info.flatness_thr  = static_cast<float>(flatness_thr);
  info.n_points      = static_cast<int>(cell.size());
  info.fail          = fail;
  info.points        = cell;
  threshold_patches_.push_back(info);
}

// ---------------------------------------------------------------------------
// sectorIndex / patchAzimuthSpan helpers
// ---------------------------------------------------------------------------
int PatchWorkpp::sectorIndex(double theta, double sector_size, int n_sectors) const {
  double a = theta;  // xy2theta -> [0, 2*pi)
  if (isPartialFov()) {
    // signed azimuth (-pi, pi] -> [theta_offset_, theta_offset_ + fov]
    if (a > M_PI) a -= 2.0 * M_PI;
    a = std::min(std::max(a, theta_offset_), theta_offset_ + fov_rad_);
  }
  const int s = static_cast<int>((a - theta_offset_) / sector_size);
  return std::min(std::max(s, 0), n_sectors - 1);
}

double PatchWorkpp::patchAzimuthSpan(const std::vector<PointXYZ> &cell) {
  if (cell.size() < 2) return 0.0;
  // Azimuth of the patch centroid is a valid reference direction for the (convex)
  // azimuth range of a patch, also when the patch straddles azimuth 0.
  double sx = 0.0, sy = 0.0;
  for (const auto &p : cell) {
    sx += p.x;
    sy += p.y;
  }
  const double ref = std::atan2(sy, sx);
  double lo = 0.0, hi = 0.0;
  for (const auto &p : cell) {
    double d = std::atan2(p.y, p.x) - ref;
    while (d > M_PI) d -= 2.0 * M_PI;
    while (d < -M_PI) d += 2.0 * M_PI;
    lo = std::min(lo, d);
    hi = std::max(hi, d);
  }
  return hi - lo;
}

// ---------------------------------------------------------------------------
// merge_small_patches
//
// Two kinds of "fragment" patches are merged into a neighbour instead of being rejected:
//
//  (1) too small: the patch holds fewer than num_min_pts points, so R-GPF can never
//      accept it and the whole patch is dumped into nonground — visually a small
//      rectangular hole in the ground. Its points are appended to one of the four
//      neighbours in the polar grid (ring-1 = front, ring+1 = back, sector-1 = left,
//      sector+1 = right) so that they are fitted together with a well-populated patch.
//  (2) sliver: the patch has enough points but they cover less than
//      patch_merge_sliver_ratio of its sector width in azimuth. Such slivers appear on
//      the left/right boundary of the sensor FOV and where the occupied azimuth range
//      varies with the distance. A sliver is merged tangentially only (sector-1 /
//      sector+1), so the radial resolution is kept.
//
// Neighbour selection for (1):
//   1. the merged patch must stay compact: aspect ratio (radial extent / tangential
//      extent) of the merged cell <= patch_merge_max_aspect, i.e. no long thin patches;
//   2. among the neighbours passing (1) the one with the FEWEST points is taken;
//   3. if no neighbour satisfies (1), the most square one is used.
// A neighbour holding fewer than num_min_pts points may be used when the merged patch
// reaches num_min_pts points (two fragments add up to a valid patch); this is what
// makes the multi-pass loop below necessary.
// ---------------------------------------------------------------------------
void PatchWorkpp::merge_small_patches() {
  num_merged_patches_ = 0;
  if (!params_.enable_patch_merge || params_.num_zones <= 0) return;

  const int min_pts = params_.num_min_pts;
  if (min_pts <= 0) return;

  // On a full circle sector 0 and sector N-1 are neighbours; on a partial FOV they are the
  // two opposite edges of the FOV and must not be merged.
  const bool wrap_sector   = !isPartialFov();
  const double sliver_frac = std::max(0.0, params_.patch_merge_sliver_ratio);
  const double max_log_aspect = std::log(std::max(1.0, params_.patch_merge_max_aspect));

  // Global ring offset of every zone (only needed to keep the checkerboard parity of the
  // merged points consistent with the patch they end up in).
  int ring_offset[4] = {0, 0, 0, 0};
  for (int z = 1; z < params_.num_zones && z < 4; ++z) {
    ring_offset[z] = ring_offset[z - 1] + params_.num_rings_each_zone[z - 1];
  }

  for (int pass = 0; pass < 4; ++pass) {
    int merged_this_pass = 0;

    for (int zone_idx = 0; zone_idx < params_.num_zones; ++zone_idx) {
      const int n_rings   = params_.num_rings_each_zone[zone_idx];
      const int n_sectors = params_.num_sectors_each_zone[zone_idx];
      const double dr     = ring_sizes_[zone_idx];    // radial extent of one patch [m]
      const double dtheta = sector_sizes_[zone_idx];  // angular extent of one patch [rad]
      auto &zone          = ConcentricZoneModel_[zone_idx];

      for (int ring_idx = 0; ring_idx < n_rings; ++ring_idx) {
        const double r_mid = min_ranges_[zone_idx] + (ring_idx + 0.5) * dr;
        const double dt    = r_mid * dtheta;  // tangential extent of one patch [m]

        for (int sector_idx = 0; sector_idx < n_sectors; ++sector_idx) {
          auto &cell = zone[ring_idx][sector_idx];
          const int n_cell = static_cast<int>(cell.size());
          if (n_cell == 0) continue;

          const bool is_small = n_cell < min_pts;
          const bool is_sliver =
              !is_small && sliver_frac > 0.0 &&
              patchAzimuthSpan(cell) < sliver_frac * dtheta;
          if (!is_small && !is_sliver) continue;

          // 4-neighbours: (ring-1) front, (ring+1) back, (sector-1) left, (sector+1) right
          int nb_sec[4] = {sector_idx, sector_idx, sector_idx - 1, sector_idx + 1};
          if (wrap_sector) {
            nb_sec[2] = (nb_sec[2] + n_sectors) % n_sectors;
            nb_sec[3] = nb_sec[3] % n_sectors;
          }
          const int nb_ring[4] = {ring_idx - 1, ring_idx + 1, ring_idx, ring_idx};
          const bool radial[4] = {true, true, false, false};

          int best_k = -1, best_pts = 0;
          double best_aspect = 0.0;
          int fallback_k = -1, fallback_pts = 0;
          double fallback_aspect = 0.0;

          // A sliver is only merged tangentially (k = 2, 3)
          for (int k = is_sliver ? 2 : 0; k < 4; ++k) {
            const int nr = nb_ring[k], ns = nb_sec[k];
            if (nr < 0 || nr >= n_rings) continue;
            if (ns < 0 || ns >= n_sectors) continue;
            const int n_nb = static_cast<int>(zone[nr][ns].size());
            if (n_nb == 0) continue;
            // merging into another fragment is fine as long as the result is valid
            if (n_nb < min_pts && n_nb + n_cell < min_pts) continue;

            // Dimensions of the merged patch: merging along a direction doubles that side.
            const double w      = radial[k] ? 2.0 * dr : dr;
            const double h      = radial[k] ? dt : 2.0 * dt;
            const double aspect = std::fabs(std::log(w / h));  // 0 = square patch

            if (aspect <= max_log_aspect) {
              // rule 2: fewest points wins (sliver: fullest neighbour wins), ties -> squarer
              const bool better =
                  (best_k < 0) ||
                  (is_sliver ? (n_nb > best_pts) : (n_nb < best_pts)) ||
                  (n_nb == best_pts && aspect < best_aspect);
              if (better) {
                best_k      = k;
                best_pts    = n_nb;
                best_aspect = aspect;
              }
            }
            // rule 3: fallback = most square neighbour (only for fragments, a sliver is
            // never stretched into a long thin patch)
            if (!is_sliver &&
                (fallback_k < 0 || aspect < fallback_aspect ||
                 (aspect == fallback_aspect && n_nb < fallback_pts))) {
              fallback_k      = k;
              fallback_pts    = n_nb;
              fallback_aspect = aspect;
            }
          }

          const int pick = (best_k >= 0) ? best_k : fallback_k;
          if (pick < 0) continue;  // no usable neighbour -> leave the patch as it is

          const int nr = nb_ring[pick], ns = nb_sec[pick];
          auto &target = zone[nr][ns];
          target.insert(target.end(), cell.begin(), cell.end());

          const int parity = (ring_offset[zone_idx] + nr + ns) % 2;
          for (const auto &p : cell) {
            if (p.idx >= 0 && p.idx < czm_parity_.size()) czm_parity_(p.idx) = parity;
          }
          cell.clear();
          ++merged_this_pass;
          ++num_merged_patches_;
        }
      }
    }

    if (merged_this_pass == 0) break;  // nothing left to merge
  }

  if (params_.verbose) {
    cout << "[PatchWorkpp] merge_small_patches(): merged " << num_merged_patches_
         << " fragment patch(es) (< " << min_pts << " pts or azimuth coverage < "
         << sliver_frac << " of the sector)" << endl;
  }
}

void PatchWorkpp::pc2czm(const Eigen::MatrixXf &src, std::vector<Zone> &czm) {
  double max_range = params_.max_range, min_range = params_.min_range;
  double min_range_0 = min_ranges_[0], min_range_1 = min_ranges_[1], min_range_2 = min_ranges_[2],
         min_range_3 = min_ranges_[3];
  int num_ring_0 = params_.num_rings_each_zone[0], num_sector_0 = params_.num_sectors_each_zone[0];
  int num_ring_1 = params_.num_rings_each_zone[1], num_sector_1 = params_.num_sectors_each_zone[1];
  int num_ring_2 = params_.num_rings_each_zone[2], num_sector_2 = params_.num_sectors_each_zone[2];
  int num_ring_3 = params_.num_rings_each_zone[3], num_sector_3 = params_.num_sectors_each_zone[3];

  // Offset of the first ring of each zone -> global ring index for the checkerboard parity
  const int ring_offset_1 = num_ring_0;
  const int ring_offset_2 = ring_offset_1 + num_ring_1;
  const int ring_offset_3 = ring_offset_2 + num_ring_2;

  // Per-point CZM cell parity: 0 / 1 = (global ring index + sector index) % 2, -1 = unassigned
  czm_parity_.setConstant(src.rows(), -1);
  // Per-point concentric zone index: 0..num_zones-1, -1 = unassigned
  czm_zone_.setConstant(src.rows(), -1);

  for (int i = 0; i < src.rows(); i++) {
    float x = src.row(i)(0), y = src.row(i)(1), z = src.row(i)(2);

    if (z == std::numeric_limits<float>::min()) continue;

    double r = xy2radius(x, y);
    int ring_idx, sector_idx;
    if ((r <= max_range) && (r > min_range)) {
      // double theta = xy2theta(pt.x, pt.y);
      double theta = xy2theta(x, y);

      if (r < min_range_1) {  // In First rings
        ring_idx   = min(static_cast<int>(((r - min_range_0) / ring_sizes_[0])), num_ring_0 - 1);
        sector_idx = sectorIndex(theta, sector_sizes_[0], num_sector_0);
        czm[0][ring_idx][sector_idx].emplace_back(PointXYZ(x, y, z, i));
        czm_parity_(i) = (ring_idx + sector_idx) % 2;
        czm_zone_(i)   = 0;
      } else if (r < min_range_2) {
        ring_idx   = min(static_cast<int>(((r - min_range_1) / ring_sizes_[1])), num_ring_1 - 1);
        sector_idx = sectorIndex(theta, sector_sizes_[1], num_sector_1);
        czm[1][ring_idx][sector_idx].emplace_back(PointXYZ(x, y, z, i));
        czm_parity_(i) = (ring_offset_1 + ring_idx + sector_idx) % 2;
        czm_zone_(i)   = 1;
      } else if (r < min_range_3) {
        ring_idx   = min(static_cast<int>(((r - min_range_2) / ring_sizes_[2])), num_ring_2 - 1);
        sector_idx = sectorIndex(theta, sector_sizes_[2], num_sector_2);
        czm[2][ring_idx][sector_idx].emplace_back(PointXYZ(x, y, z, i));
        czm_parity_(i) = (ring_offset_2 + ring_idx + sector_idx) % 2;
        czm_zone_(i)   = 2;
      } else {  // Far!
        ring_idx   = min(static_cast<int>(((r - min_range_3) / ring_sizes_[3])), num_ring_3 - 1);
        sector_idx = sectorIndex(theta, sector_sizes_[3], num_sector_3);
        czm[3][ring_idx][sector_idx].emplace_back(PointXYZ(x, y, z, i));
        czm_parity_(i) = (ring_offset_3 + ring_idx + sector_idx) % 2;
        czm_zone_(i)   = 3;
      }

    } else {
      cloud_nonground_.push_back(PointXYZ(x, y, z, i));
    }
  }
  if (params_.verbose)
    cout << "\033[1;33m"
         << "PatchWorkpp::pc2czm() - Divides pointcloud into the concentric zone model successfully"
         << "\033[0m" << endl;
}
