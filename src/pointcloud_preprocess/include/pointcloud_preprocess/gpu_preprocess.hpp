#pragma once

#include <cstdint>
#include <memory>
#include <vector>

namespace pcp_gpu
{

struct IntensityParams
{
  double threshold;
  double connect_radius;
  int min_cluster_size;
  double protect_cos_az2;   // cos²(azimuth 保护角)
  double protect_tan_el;    // tan(elevation 保护角)
};

struct DustParams
{
  double horiz_angle_res_deg;
  double vert_angle_res_deg;
  double range_res;
  double range_growth;
  int min_density;
};

struct VoxelPoint
{
  float x, y, z, intensity;
};

// 降采样后的两步后处理（均在 GPU 上做，点云已很小）
struct PostParams
{
  bool do_sor;          // 统计离群点过滤
  int sor_k;            // 近邻数（与 outlier_mean_k 一致）
  double sor_std_mul;   // 均值 + std_mul * 标准差阈值
  bool do_smooth;       // 双边滤波高度平滑
  int smooth_k;         // k 近邻数（含自身）
  double sigma_s;       // 水平空间核 σ_s（<=0 关闭）
  double sigma_z;       // 高度差核 σ_r（<=0 关闭）
};

// GPU 版预处理：强度连通过滤（含膨胀）+ 扬尘网格密度过滤 + 体素质心降采样。
// 仅在 CUDA 编译可用；init() 失败或运行出错时调用方应回退 CPU 实现。
class GpuPreprocess
{
public:
  GpuPreprocess();
  ~GpuPreprocess();

  GpuPreprocess(const GpuPreprocess &) = delete;
  GpuPreprocess & operator=(const GpuPreprocess &) = delete;

  bool init();
  bool available() const;

  // raw: 原始 PointCloud2 数据首地址（AoS），num_points 个点，point_step 字节/点；
  // off_* 为 x/y/z/intensity 字段在点内的字节偏移（必须 4 字节对齐）。
  // out_voxels：体素降采样后的点云（调试/降采样话题用）；
  // out_final：再经过 SOR + 平滑（按 post 开关）后的最终点云。
  bool process(
    const std::uint8_t * raw, int num_points, int point_step,
    int off_x, int off_y, int off_z, int off_i,
    bool enable_intensity, const IntensityParams & ip,
    bool enable_dust, const DustParams & dp,
    double leaf_size,
    const PostParams & post,
    std::vector<VoxelPoint> & out_voxels,
    std::vector<VoxelPoint> & out_final,
    // 可选：强度过滤剔除点的原始字节（原字段布局，供调试话题发布）
    std::vector<std::uint8_t> * out_removed_raw,
    std::uint32_t * out_removed_count);

  const char * lastError() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace pcp_gpu
