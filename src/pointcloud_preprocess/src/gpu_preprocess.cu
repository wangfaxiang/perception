// GPU 版点云预处理（CUDA）：强度连通过滤 / 扬尘网格密度过滤 / 体素质心降采样
//
// 算法与 pointcloud_preprocess_node.cpp 中的 CPU 实现保持一致，只是把逐点循环、
// 开放寻址哈希表与并查集搬到 GPU 上并行执行：
//   1) 强度过滤：低强度点为种子，按 cell(connect_radius) 建哈希网格 + 27 邻域并查集，
//      连通分量 >= min_cluster 的点做 27 邻域膨胀，把邻域内所有点标记剔除；
//   2) 扬尘过滤：球坐标网格 (azimuth/elevation/range) 计数，计数 < min_density 的点剔除；
//   3) 降采样：保留下来的点按体素累加质心与强度均值，输出紧凑体素点云。
//
// 全部在设备端一步到位，只在首尾做一次 H2D（原始点云）与一次 D2H（体素点云）。

#include "pointcloud_preprocess/gpu_preprocess.hpp"

#include <cuda_runtime.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

namespace pcp_gpu
{
namespace
{

constexpr std::uint64_t kEmptyKey = 0xFFFFFFFFFFFFFFFFull;
constexpr std::uint32_t kNoIdx = 0xFFFFFFFFu;
constexpr int kBlock = 256;

// ---------------- 设备端基础工具 ----------------

__device__ __forceinline__ std::uint64_t hash_slot(std::uint64_t key, std::uint32_t mask)
{
  key ^= key >> 33;
  key *= 0xff51afd7ed558ccdULL;
  key ^= key >> 33;
  return key & mask;
}

__device__ __forceinline__ std::int64_t encode_bins(
  std::int64_t ia, std::int64_t ie, std::int64_t ir)
{
  return ((ia & 0x1FFFFF) << 42) | ((ie & 0x1FFFFF) << 21) | (ir & 0x1FFFFF);
}

// 开放寻址线性探查插入；返回槽位（kNoIdx 表示表满），*is_new 表示本次新建
__device__ __forceinline__ std::uint32_t table_insert(
  std::uint64_t * keys, std::uint32_t mask, std::uint64_t key, bool * is_new)
{
  std::uint32_t idx = static_cast<std::uint32_t>(hash_slot(key, mask));
  for (std::uint32_t probes = 0; probes <= mask; ++probes) {
    const std::uint64_t cur = *(volatile std::uint64_t *)&keys[idx];
    if (cur == key) {
      *is_new = false;
      return idx;
    }
    if (cur == kEmptyKey) {
      const unsigned long long old = atomicCAS(
        reinterpret_cast<unsigned long long *>(&keys[idx]),
        static_cast<unsigned long long>(kEmptyKey),
        static_cast<unsigned long long>(key));
      if (old == static_cast<unsigned long long>(kEmptyKey)) {
        *is_new = true;
        return idx;
      }
      if (old == static_cast<unsigned long long>(key)) {
        *is_new = false;
        return idx;
      }
    }
    idx = (idx + 1) & mask;
  }
  *is_new = false;
  return kNoIdx;
}

__device__ __forceinline__ int table_find(
  const std::uint64_t * keys, std::uint32_t mask, std::uint64_t key)
{
  std::uint32_t idx = static_cast<std::uint32_t>(hash_slot(key, mask));
  for (std::uint32_t probes = 0; probes <= mask; ++probes) {
    const std::uint64_t cur = keys[idx];
    if (cur == kEmptyKey) return -1;
    if (cur == key) return static_cast<int>(idx);
    idx = (idx + 1) & mask;
  }
  return -1;
}

// 并查集：hook 到较小下标（与 CPU 端 ufUnion 的合并方向无关，只求连通分量）
__device__ __forceinline__ std::int32_t find_root(std::int32_t * parent, std::int32_t i)
{
  while (true) {
    const std::int32_t p = parent[i];
    if (p == i) return i;
    const std::int32_t gp = parent[p];
    if (gp != p) {
      atomicMin(&parent[i], gp);  // 单调减小，可并发
      i = gp;
    } else {
      return p;
    }
  }
}

__device__ __forceinline__ void unite(
  std::int32_t * parent, std::int32_t a, std::int32_t b)
{
  while (true) {
    const std::int32_t ra = find_root(parent, a);
    const std::int32_t rb = find_root(parent, b);
    if (ra == rb) return;
    const std::int32_t hi = ra > rb ? ra : rb;
    const std::int32_t lo = ra > rb ? rb : ra;
    const std::int32_t old = atomicMin(&parent[hi], lo);
    if (old >= lo) return;  // 已 hook 成功（old>lo）或已被别人 hook 到 <=lo
  }
}

// ---------------- Kernel ----------------

// AoS -> SoA 解交织
__global__ void k_deinterleave(
  const std::uint8_t * raw, int n, int step,
  int ox, int oy, int oz, int oi,
  float * xs, float * ys, float * zs, float * is)
{
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= n) return;
  const std::uint8_t * p = raw + static_cast<std::size_t>(i) * step;
  xs[i] = *reinterpret_cast<const float *>(p + ox);
  ys[i] = *reinterpret_cast<const float *>(p + oy);
  zs[i] = *reinterpret_cast<const float *>(p + oz);
  is[i] = (oi >= 0) ? *reinterpret_cast<const float *>(p + oi) : 0.0f;
}

struct IntensityParamsD
{
  float threshold;
  float inv_cell;
  int min_cluster;
  float protect_cos_az2;
  float protect_tan_el;
};

// 强度过滤第一遍：算保护区域 / 建全点网格 / 找低强度点并建低强度网格
__global__ void k_intensity_mark(
  const float * xs, const float * ys, const float * zs, const float * inten,
  int n, IntensityParamsD p,
  std::uint64_t * cell_keys, std::uint32_t cell_mask, std::uint32_t * cell_head,
  std::uint32_t * next_idx,
  std::uint64_t * low_keys, std::uint32_t low_mask, std::uint32_t * low_head,
  std::uint32_t * low_next, std::int32_t * low_cx, std::int32_t * low_cy,
  std::int32_t * low_cz,
  std::int32_t * parent, std::uint8_t * pass, std::uint32_t * nlow)
{
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= n) return;
  pass[i] = 1;
  const float fx = xs[i], fy = ys[i], fz = zs[i];
  if (!isfinite(fx) || !isfinite(fy) || !isfinite(fz)) return;  // 非有限点：保留，不入网格

  // 保护区域：水平视场两侧 / 最朝下的近处地面，不参与强度过滤
  const float r2 = fx * fx + fy * fy;
  if (fx * fx <= p.protect_cos_az2 * r2) return;
  if (fz <= p.protect_tan_el * sqrtf(r2)) return;

  const std::int64_t cx = static_cast<std::int64_t>(floorf(fx * p.inv_cell));
  const std::int64_t cy = static_cast<std::int64_t>(floorf(fy * p.inv_cell));
  const std::int64_t cz = static_cast<std::int64_t>(floorf(fz * p.inv_cell));
  const std::uint64_t key = static_cast<std::uint64_t>(encode_bins(cx, cy, cz));

  bool is_new = false;
  const std::uint32_t slot = table_insert(cell_keys, cell_mask, key, &is_new);
  next_idx[i] = (slot != kNoIdx)
    ? atomicExch(&cell_head[slot], static_cast<std::uint32_t>(i))
    : kNoIdx;

  const float fv = inten[i];
  if (isfinite(fv) && fv < p.threshold) {
    pass[i] = 0;
    const std::uint32_t k = atomicAdd(nlow, 1u);
    parent[k] = static_cast<std::int32_t>(k);
    low_cx[k] = static_cast<std::int32_t>(cx);
    low_cy[k] = static_cast<std::int32_t>(cy);
    low_cz[k] = static_cast<std::int32_t>(cz);
    bool lnew = false;
    const std::uint32_t lslot = table_insert(low_keys, low_mask, key, &lnew);
    low_next[k] = (lslot != kNoIdx) ? atomicExch(&low_head[lslot], k) : kNoIdx;
  }
}

// 强度过滤第二遍：27 邻域并查集连通
__global__ void k_intensity_union(
  const std::int32_t * low_cx, const std::int32_t * low_cy, const std::int32_t * low_cz,
  const std::uint64_t * low_keys, std::uint32_t low_mask,
  const std::uint32_t * low_head, const std::uint32_t * low_next,
  std::int32_t * parent, const std::uint32_t * nlow)
{
  const std::uint32_t n = *nlow;
  for (std::uint32_t k = blockIdx.x * blockDim.x + threadIdx.x; k < n;
       k += gridDim.x * blockDim.x)
  {
    const std::int64_t cx = low_cx[k], cy = low_cy[k], cz = low_cz[k];
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dz = -1; dz <= 1; ++dz) {
          const std::uint64_t nkey = static_cast<std::uint64_t>(
            encode_bins(cx + dx, cy + dy, cz + dz));
          const int slot = table_find(low_keys, low_mask, nkey);
          if (slot < 0) continue;
          for (std::uint32_t j = low_head[slot]; j != kNoIdx; j = low_next[j]) {
            if (j == k) continue;
            unite(parent, static_cast<std::int32_t>(k), static_cast<std::int32_t>(j));
          }
        }
      }
    }
  }
}

// 路径压平：parent 指向根
__global__ void k_flatten(std::int32_t * parent, const std::uint32_t * nlow)
{
  const std::uint32_t n = *nlow;
  for (std::uint32_t k = blockIdx.x * blockDim.x + threadIdx.x; k < n;
       k += gridDim.x * blockDim.x)
  {
    parent[k] = find_root(parent, k);
  }
}

__global__ void k_sizes(
  const std::int32_t * parent, std::uint32_t * sizes, const std::uint32_t * nlow)
{
  const std::uint32_t n = *nlow;
  for (std::uint32_t k = blockIdx.x * blockDim.x + threadIdx.x; k < n;
       k += gridDim.x * blockDim.x)
  {
    atomicAdd(&sizes[parent[k]], 1u);
  }
}

// 膨胀：成团低强度点（簇大小 >= min_cluster）把 27 邻域内的所有点标记剔除
__global__ void k_intensity_dilate(
  const std::int32_t * low_cx, const std::int32_t * low_cy, const std::int32_t * low_cz,
  const std::int32_t * parent, const std::uint32_t * sizes, int min_cluster,
  const std::uint32_t * nlow,
  const std::uint64_t * cell_keys, std::uint32_t cell_mask,
  const std::uint32_t * cell_head, const std::uint32_t * next_idx,
  std::uint8_t * pass)
{
  const std::uint32_t n = *nlow;
  for (std::uint32_t k = blockIdx.x * blockDim.x + threadIdx.x; k < n;
       k += gridDim.x * blockDim.x)
  {
    if (sizes[parent[k]] < static_cast<std::uint32_t>(min_cluster)) continue;
    const std::int64_t cx = low_cx[k], cy = low_cy[k], cz = low_cz[k];
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dz = -1; dz <= 1; ++dz) {
          const std::uint64_t nkey = static_cast<std::uint64_t>(
            encode_bins(cx + dx, cy + dy, cz + dz));
          const int slot = table_find(cell_keys, cell_mask, nkey);
          if (slot < 0) continue;
          for (std::uint32_t pi = cell_head[slot]; pi != kNoIdx; pi = next_idx[pi]) {
            pass[pi] = 0;
          }
        }
      }
    }
  }
}

// 强度过滤剔除点 gather（保留原始字节布局，供调试话题发布）
__global__ void k_gather_removed(
  const std::uint8_t * raw, int n, int step, const std::uint8_t * pass,
  std::uint8_t * out, std::uint32_t * out_cnt)
{
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= n) return;
  if (pass[i] != 0) return;
  const std::uint32_t pos = atomicAdd(out_cnt, 1u);
  const std::uint32_t * src = reinterpret_cast<const std::uint32_t *>(
    raw + static_cast<std::size_t>(i) * step);
  std::uint32_t * dst = reinterpret_cast<std::uint32_t *>(
    out + static_cast<std::size_t>(pos) * step);
  const int words = step >> 2;
  for (int w = 0; w < words; ++w) dst[w] = src[w];
}

struct DustParamsD
{
  float inv_horiz_res;
  float inv_vert_res;
  float range_res;
  float range_growth;
  int min_density;
  float inv_leaf;
};

// 扬尘过滤第一遍：球坐标网格计数
__global__ void k_dust_count(
  const float * xs, const float * ys, const float * zs, int n,
  const std::uint8_t * pass, int use_pass,
  DustParamsD p,
  std::uint64_t * dust_keys, std::uint32_t dust_mask, std::uint32_t * dust_cnt,
  std::uint64_t * pt_dust_keys)
{
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= n) return;
  if (use_pass && pass[i] == 0) {
    pt_dust_keys[i] = kEmptyKey;  // 强度过滤剔除：不参与密度统计
    return;
  }
  const float fx = xs[i], fy = ys[i], fz = zs[i];
  if (!isfinite(fx) || !isfinite(fy) || !isfinite(fz)) {
    pt_dust_keys[i] = kEmptyKey;
    return;
  }
  const float range = sqrtf(fx * fx + fy * fy);
  const float az = atan2f(fy, fx);
  const float el = atan2f(fz, range);
  const float eff = p.range_res + p.range_growth * range;
  const std::int64_t ia = static_cast<std::int64_t>(floorf(az * p.inv_horiz_res));
  const std::int64_t ie = static_cast<std::int64_t>(floorf(el * p.inv_vert_res));
  const std::int64_t ir = static_cast<std::int64_t>(floorf(range / eff));
  const std::uint64_t key = static_cast<std::uint64_t>(encode_bins(ia, ie, ir));
  pt_dust_keys[i] = key;

  bool is_new = false;
  const std::uint32_t slot = table_insert(dust_keys, dust_mask, key, &is_new);
  if (slot != kNoIdx) atomicAdd(&dust_cnt[slot], 1u);
}

// 扬尘过滤第二遍 + 体素质心/强度累加
__global__ void k_dust_voxel(
  const float * xs, const float * ys, const float * zs, const float * inten, int n,
  DustParamsD p,
  const std::uint64_t * dust_keys, std::uint32_t dust_mask,
  const std::uint32_t * dust_cnt,
  const std::uint64_t * pt_dust_keys,
  std::uint64_t * vox_keys, std::uint32_t vox_mask,
  float * vox_sx, float * vox_sy, float * vox_sz, float * vox_si, std::uint32_t * vox_n,
  std::uint32_t * vox_used, std::uint32_t * vox_used_cnt)
{
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= n) return;
  const std::uint64_t dkey = pt_dust_keys[i];
  if (dkey == kEmptyKey) return;  // 强度过滤剔除 / 非有限点
  const int dslot = table_find(dust_keys, dust_mask, dkey);
  const std::uint32_t cnt = (dslot >= 0) ? dust_cnt[dslot] : 0u;
  if (cnt < static_cast<std::uint32_t>(p.min_density)) return;  // 扬尘格：整格剔除

  const float fx = xs[i], fy = ys[i], fz = zs[i];
  const std::uint64_t vkey = static_cast<std::uint64_t>(encode_bins(
    static_cast<std::int64_t>(floorf(fx * p.inv_leaf)),
    static_cast<std::int64_t>(floorf(fy * p.inv_leaf)),
    static_cast<std::int64_t>(floorf(fz * p.inv_leaf))));

  bool is_new = false;
  const std::uint32_t vslot = table_insert(vox_keys, vox_mask, vkey, &is_new);
  if (vslot == kNoIdx) return;
  if (is_new) {
    const std::uint32_t pos = atomicAdd(vox_used_cnt, 1u);
    vox_used[pos] = vslot;
  }
  atomicAdd(&vox_sx[vslot], fx);
  atomicAdd(&vox_sy[vslot], fy);
  atomicAdd(&vox_sz[vslot], fz);
  atomicAdd(&vox_si[vslot], inten[i]);
  atomicAdd(&vox_n[vslot], 1u);
}

// 输出：质心（x,y,z,intensity）
__global__ void k_voxel_output(
  const std::uint32_t * vox_used, const std::uint32_t * vox_used_cnt,
  const float * vox_sx, const float * vox_sy, const float * vox_sz, const float * vox_si,
  const std::uint32_t * vox_n, VoxelPoint * out)
{
  const std::uint32_t k = blockIdx.x * blockDim.x + threadIdx.x;
  if (k >= *vox_used_cnt) return;
  const std::uint32_t slot = vox_used[k];
  const float inv = 1.0f / static_cast<float>(vox_n[slot]);
  VoxelPoint v;
  v.x = vox_sx[slot] * inv;
  v.y = vox_sy[slot] * inv;
  v.z = vox_sz[slot] * inv;
  v.intensity = vox_si[slot] * inv;
  out[k] = v;
}

// ---------------- 后处理（SOR + 高度平滑）：体素化后点云很小，直接暴力 top-k ----------------
// 输入点数 n <= 3 万，n² 比较在 GPU 上仅 1~2 ms，且查询间完全无依赖。
// 128 线程/块、共享内存 tile=128 点，逐块扫描全部源点，每线程维护前 K 个最近邻。

template<int MAXK>
__device__ __forceinline__ void topk_insert(
  float * best_d, int * best_i, int & cnt, int k, float d, int idx)
{
  if (cnt < k || d < best_d[k - 1]) {
    int pos = (cnt < k) ? cnt : (k - 1);
    while (pos > 0 && best_d[pos - 1] > d) {
      best_d[pos] = best_d[pos - 1];
      best_i[pos] = best_i[pos - 1];
      --pos;
    }
    best_d[pos] = d;
    best_i[pos] = idx;
    if (cnt < k) ++cnt;
  }
}

// 统计离群点过滤：每点到 k 近邻的平均距离
template<int MAXK>
__global__ void k_knn_mean_dist(
  const VoxelPoint * pts, int n, int k, float * mean_dist)
{
  __shared__ float sx[128];
  __shared__ float sy[128];
  __shared__ float sz[128];
  const int ti = threadIdx.x;
  const int i = blockIdx.x * blockDim.x + ti;
  const bool active = (i < n);
  float best_d[MAXK];
  int best_i[MAXK];
  int cnt = 0;
  const float qx = active ? pts[i].x : 0.0f;
  const float qy = active ? pts[i].y : 0.0f;
  const float qz = active ? pts[i].z : 0.0f;

  for (int t = 0; t < n; t += 128) {
    const int j = t + ti;
    if (j < n) {
      sx[ti] = pts[j].x;
      sy[ti] = pts[j].y;
      sz[ti] = pts[j].z;
    }
    __syncthreads();
    if (active) {
      const int tile_n = (n - t < 128) ? (n - t) : 128;
      for (int m = 0; m < tile_n; ++m) {
        const int jj = t + m;
        if (jj == i) continue;
        const float dx = qx - sx[m];
        const float dy = qy - sy[m];
        const float dz = qz - sz[m];
        const float d = dx * dx + dy * dy + dz * dz;
        topk_insert<MAXK>(best_d, best_i, cnt, k, d, jj);
      }
    }
    __syncthreads();
  }

  if (active) {
    double sum = 0.0;
    for (int m = 0; m < cnt; ++m) sum += sqrtf(best_d[m]);
    mean_dist[i] = (cnt > 0)
      ? static_cast<float>(sum / static_cast<double>(k)) : 0.0f;
  }
}

// 双边滤波高度平滑：水平 k 近邻（不含自身，调用方传 k = smooth_k - 1）
template<int MAXK>
__global__ void k_knn_smooth(
  const VoxelPoint * in, int n, int k,
  float inv2_s2, float inv2_z2, VoxelPoint * out)
{
  __shared__ float sx[128];
  __shared__ float sy[128];
  const int ti = threadIdx.x;
  const int i = blockIdx.x * blockDim.x + ti;
  const bool active = (i < n);
  float best_d[MAXK];
  int best_i[MAXK];
  int cnt = 0;
  const float qx = active ? in[i].x : 0.0f;
  const float qy = active ? in[i].y : 0.0f;

  for (int t = 0; t < n; t += 128) {
    const int j = t + ti;
    if (j < n) {
      sx[ti] = in[j].x;
      sy[ti] = in[j].y;
    }
    __syncthreads();
    if (active) {
      const int tile_n = (n - t < 128) ? (n - t) : 128;
      for (int m = 0; m < tile_n; ++m) {
        const int jj = t + m;
        if (jj == i) continue;
        const float dx = qx - sx[m];
        const float dy = qy - sy[m];
        const float d = dx * dx + dy * dy;
        topk_insert<MAXK>(best_d, best_i, cnt, k, d, jj);
      }
    }
    __syncthreads();
  }

  if (active) {
    const VoxelPoint p = in[i];
    double z_num = static_cast<double>(p.z);  // 自身权重 1
    double w_sum = 1.0;
    for (int m = 0; m < cnt; ++m) {
      const float zj = in[best_i[m]].z;
      const double dz = static_cast<double>(zj) - static_cast<double>(p.z);
      double w = 1.0;
      if (inv2_z2 != 0.0f) {
        const double dz2 = dz * dz;
        w *= static_cast<double>(expf(inv2_z2 * static_cast<float>(dz2)));
      }
      if (inv2_s2 != 0.0f) {
        w *= static_cast<double>(expf(inv2_s2 * best_d[m]));
      }
      z_num += w * static_cast<double>(zj);
      w_sum += w;
    }
    VoxelPoint o = p;
    o.z = static_cast<float>(z_num / w_sum);
    out[i] = o;
  }
}

// 全局求和（平均距离的 sum 与 sum of squares）
__global__ void k_reduce_sum2(const float * v, int n, double * out2)
{
  double s = 0.0, ss = 0.0;
  for (int i = blockIdx.x * blockDim.x + threadIdx.x; i < n;
       i += gridDim.x * blockDim.x)
  {
    const double d = static_cast<double>(v[i]);
    s += d;
    ss += d * d;
  }
  __shared__ double sh_s[256];
  __shared__ double sh_ss[256];
  const int ti = threadIdx.x;
  sh_s[ti] = s;
  sh_ss[ti] = ss;
  __syncthreads();
  for (int stride = static_cast<int>(blockDim.x) / 2; stride > 0; stride >>= 1) {
    if (ti < stride) {
      sh_s[ti] += sh_s[ti + stride];
      sh_ss[ti] += sh_ss[ti + stride];
    }
    __syncthreads();
  }
  if (ti == 0) {
    atomicAdd(&out2[0], sh_s[0]);
    atomicAdd(&out2[1], sh_ss[0]);
  }
}

// SOR 紧凑输出：保留平均距离 <= threshold 的点
__global__ void k_sor_compact(
  const VoxelPoint * in, const float * mean_dist, int n, float threshold,
  VoxelPoint * out, std::uint32_t * out_cnt)
{
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= n) return;
  if (mean_dist[i] > threshold) return;
  const std::uint32_t pos = atomicAdd(out_cnt, 1u);
  out[pos] = in[i];
}

// ---------------- Host 侧 ----------------

std::size_t next_pow2(std::size_t v)
{
  std::size_t p = 1;
  while (p < v) p <<= 1;
  return p;
}

int div_up(int a, int b) { return (a + b - 1) / b; }

struct Buf
{
  void * ptr{nullptr};
  std::size_t bytes{0};

  bool ensure(std::size_t need)
  {
    if (need <= bytes) return true;
    if (ptr) { cudaFree(ptr); ptr = nullptr; bytes = 0; }
    if (need == 0) return true;
    if (cudaMalloc(&ptr, need) != cudaSuccess) return false;
    bytes = need;
    return true;
  }

  template<typename T>
  T * as() { return static_cast<T *>(ptr); }
  template<typename T>
  const T * as() const { return static_cast<const T *>(ptr); }
};

}  // namespace

struct GpuPreprocess::Impl
{
  bool ready{false};
  std::string err;
  cudaStream_t stream{nullptr};

  int cap_n{0};
  int cap_step{0};
  std::uint32_t hash_mask{0};

  // per-point
  Buf b_raw, b_x, b_y, b_z, b_i, b_pass;
  Buf b_next_idx, b_low_next, b_low_cx, b_low_cy, b_low_cz;
  Buf b_parent, b_sizes, b_pt_dust_keys;
  // hash tables
  Buf b_cell_keys, b_cell_head, b_low_keys, b_low_head;
  Buf b_dust_keys, b_dust_cnt;
  Buf b_vox_keys, b_vox_sx, b_vox_sy, b_vox_sz, b_vox_si, b_vox_n, b_vox_used;
  // scalars
  Buf b_nlow, b_vox_used_cnt;
  // output
  Buf b_out;
  // 后处理（SOR + 平滑）
  Buf b_mean_dist, b_sums, b_sor_cnt, b_knn_out, b_final;
  // 强度过滤剔除点云
  Buf b_removed_raw, b_removed_cnt;
  // host 回读缓冲
  std::uint32_t h_used_cnt{0};

  bool allocate(int n, int step)
  {
    const std::size_t cap = next_pow2(
      std::max<std::size_t>(2048, static_cast<std::size_t>(n) * 2));
    hash_mask = static_cast<std::uint32_t>(cap - 1);
    cap_n = n;
    cap_step = step;

    const std::size_t nb = static_cast<std::size_t>(n);
    bool ok = true;
    ok &= b_raw.ensure(nb * static_cast<std::size_t>(step));
    ok &= b_x.ensure(nb * sizeof(float));
    ok &= b_y.ensure(nb * sizeof(float));
    ok &= b_z.ensure(nb * sizeof(float));
    ok &= b_i.ensure(nb * sizeof(float));
    ok &= b_pass.ensure(nb * sizeof(std::uint8_t));
    ok &= b_next_idx.ensure(nb * sizeof(std::uint32_t));
    ok &= b_low_next.ensure(nb * sizeof(std::uint32_t));
    ok &= b_low_cx.ensure(nb * sizeof(std::int32_t));
    ok &= b_low_cy.ensure(nb * sizeof(std::int32_t));
    ok &= b_low_cz.ensure(nb * sizeof(std::int32_t));
    ok &= b_parent.ensure(nb * sizeof(std::int32_t));
    ok &= b_sizes.ensure(nb * sizeof(std::uint32_t));
    ok &= b_pt_dust_keys.ensure(nb * sizeof(std::uint64_t));

    ok &= b_cell_keys.ensure(cap * sizeof(std::uint64_t));
    ok &= b_cell_head.ensure(cap * sizeof(std::uint32_t));
    ok &= b_low_keys.ensure(cap * sizeof(std::uint64_t));
    ok &= b_low_head.ensure(cap * sizeof(std::uint32_t));
    ok &= b_dust_keys.ensure(cap * sizeof(std::uint64_t));
    ok &= b_dust_cnt.ensure(cap * sizeof(std::uint32_t));
    ok &= b_vox_keys.ensure(cap * sizeof(std::uint64_t));
    ok &= b_vox_sx.ensure(cap * sizeof(float));
    ok &= b_vox_sy.ensure(cap * sizeof(float));
    ok &= b_vox_sz.ensure(cap * sizeof(float));
    ok &= b_vox_si.ensure(cap * sizeof(float));
    ok &= b_vox_n.ensure(cap * sizeof(std::uint32_t));
    ok &= b_vox_used.ensure(cap * sizeof(std::uint32_t));

    ok &= b_nlow.ensure(sizeof(std::uint32_t));
    ok &= b_vox_used_cnt.ensure(sizeof(std::uint32_t));
    ok &= b_out.ensure(nb * sizeof(VoxelPoint));
    ok &= b_mean_dist.ensure(nb * sizeof(float));
    ok &= b_sums.ensure(2 * sizeof(double));
    ok &= b_sor_cnt.ensure(sizeof(std::uint32_t));
    ok &= b_knn_out.ensure(nb * sizeof(VoxelPoint));
    ok &= b_final.ensure(nb * sizeof(VoxelPoint));
    ok &= b_removed_raw.ensure(nb * static_cast<std::size_t>(step));
    ok &= b_removed_cnt.ensure(sizeof(std::uint32_t));
    if (!ok) { err = "cudaMalloc failed"; ready = false; }
    return ok;
  }

  bool process(
    const std::uint8_t * raw, int n, int step,
    int ox, int oy, int oz, int oi,
    bool enable_intensity, const IntensityParams & ip,
    bool enable_dust, const DustParams & dp,
    double leaf_size,
    const PostParams & post,
    std::vector<VoxelPoint> & out_voxels,
    std::vector<VoxelPoint> & out_final,
    std::vector<std::uint8_t> * out_removed_raw,
    std::uint32_t * out_removed_count)
  {
    if (!ready) return false;
    (void)enable_dust;  // 当前 GPU 路径恒执行扬尘过滤（与节点侧前提一致）
    if (n <= 0) {
      out_voxels.clear();
      out_final.clear();
      if (out_removed_raw) out_removed_raw->clear();
      if (out_removed_count) *out_removed_count = 0;
      return true;
    }
    if (n > cap_n || step > cap_step) {
      if (!allocate(std::max(n, cap_n), std::max(step, cap_step))) return false;
    }
    const std::uint32_t mask = hash_mask;
    const std::size_t hash_bytes_u64 = (static_cast<std::size_t>(mask) + 1) * sizeof(std::uint64_t);
    const std::size_t hash_bytes_u32 = (static_cast<std::size_t>(mask) + 1) * sizeof(std::uint32_t);
    const std::size_t hash_bytes_f = (static_cast<std::size_t>(mask) + 1) * sizeof(float);

    // 1) 上传 + 解交织
    if (cudaMemcpyAsync(
        b_raw.ptr, raw, static_cast<std::size_t>(n) * step,
        cudaMemcpyHostToDevice, stream) != cudaSuccess)
    {
      err = "H2D copy failed";
      return false;
    }
    k_deinterleave<<<div_up(n, kBlock), kBlock, 0, stream>>>(
      b_raw.as<std::uint8_t>(), n, step, ox, oy, oz, oi,
      b_x.as<float>(), b_y.as<float>(), b_z.as<float>(), b_i.as<float>());

    // 2) 强度过滤（可选）
    const int use_pass = enable_intensity ? 1 : 0;
    if (enable_intensity) {
      cudaMemsetAsync(b_cell_keys.ptr, 0xFF, hash_bytes_u64, stream);
      cudaMemsetAsync(b_cell_head.ptr, 0xFF, hash_bytes_u32, stream);
      cudaMemsetAsync(b_low_keys.ptr, 0xFF, hash_bytes_u64, stream);
      cudaMemsetAsync(b_low_head.ptr, 0xFF, hash_bytes_u32, stream);
      cudaMemsetAsync(b_sizes.ptr, 0x00, static_cast<std::size_t>(n) * sizeof(std::uint32_t), stream);
      cudaMemsetAsync(b_nlow.ptr, 0x00, sizeof(std::uint32_t), stream);

      IntensityParamsD d;
      d.threshold = static_cast<float>(ip.threshold);
      d.inv_cell = static_cast<float>(1.0 / ip.connect_radius);
      d.min_cluster = ip.min_cluster_size;
      d.protect_cos_az2 = static_cast<float>(ip.protect_cos_az2);
      d.protect_tan_el = static_cast<float>(ip.protect_tan_el);

      k_intensity_mark<<<div_up(n, kBlock), kBlock, 0, stream>>>(
        b_x.as<float>(), b_y.as<float>(), b_z.as<float>(), b_i.as<float>(), n, d,
        b_cell_keys.as<std::uint64_t>(), mask, b_cell_head.as<std::uint32_t>(),
        b_next_idx.as<std::uint32_t>(),
        b_low_keys.as<std::uint64_t>(), mask, b_low_head.as<std::uint32_t>(),
        b_low_next.as<std::uint32_t>(), b_low_cx.as<std::int32_t>(),
        b_low_cy.as<std::int32_t>(), b_low_cz.as<std::int32_t>(),
        b_parent.as<std::int32_t>(), b_pass.as<std::uint8_t>(),
        b_nlow.as<std::uint32_t>());

      const int ugrid = std::min(div_up(n, kBlock), 1024);
      k_intensity_union<<<ugrid, kBlock, 0, stream>>>(
        b_low_cx.as<std::int32_t>(), b_low_cy.as<std::int32_t>(),
        b_low_cz.as<std::int32_t>(),
        b_low_keys.as<std::uint64_t>(), mask,
        b_low_head.as<std::uint32_t>(), b_low_next.as<std::uint32_t>(),
        b_parent.as<std::int32_t>(), b_nlow.as<std::uint32_t>());
      k_flatten<<<ugrid, kBlock, 0, stream>>>(
        b_parent.as<std::int32_t>(), b_nlow.as<std::uint32_t>());
      k_sizes<<<ugrid, kBlock, 0, stream>>>(
        b_parent.as<std::int32_t>(), b_sizes.as<std::uint32_t>(),
        b_nlow.as<std::uint32_t>());
      k_intensity_dilate<<<ugrid, kBlock, 0, stream>>>(
        b_low_cx.as<std::int32_t>(), b_low_cy.as<std::int32_t>(),
        b_low_cz.as<std::int32_t>(),
        b_parent.as<std::int32_t>(), b_sizes.as<std::uint32_t>(), ip.min_cluster_size,
        b_nlow.as<std::uint32_t>(),
        b_cell_keys.as<std::uint64_t>(), mask,
        b_cell_head.as<std::uint32_t>(), b_next_idx.as<std::uint32_t>(),
        b_pass.as<std::uint8_t>());
    }
    // 2.5) 可选：强度过滤剔除点云（调试话题）
    if (out_removed_raw && out_removed_count) {
      out_removed_raw->clear();
      *out_removed_count = 0;
      if (enable_intensity) {
        cudaMemsetAsync(b_removed_cnt.ptr, 0, sizeof(std::uint32_t), stream);
        k_gather_removed<<<div_up(n, kBlock), kBlock, 0, stream>>>(
          b_raw.as<std::uint8_t>(), n, step, b_pass.as<std::uint8_t>(),
          b_removed_raw.as<std::uint8_t>(), b_removed_cnt.as<std::uint32_t>());
        std::uint32_t rcnt = 0;
        if (cudaMemcpyAsync(
            &rcnt, b_removed_cnt.ptr, sizeof(std::uint32_t),
            cudaMemcpyDeviceToHost, stream) != cudaSuccess)
        {
          err = "D2H removed cnt failed";
          return false;
        }
        if (cudaStreamSynchronize(stream) != cudaSuccess) {
          err = "removed cnt sync failed";
          return false;
        }
        *out_removed_count = rcnt;
        if (rcnt > 0) {
          out_removed_raw->resize(
            static_cast<std::size_t>(rcnt) * static_cast<std::size_t>(step));
          if (cudaMemcpyAsync(
              out_removed_raw->data(), b_removed_raw.ptr,
              out_removed_raw->size(), cudaMemcpyDeviceToHost, stream) != cudaSuccess)
          {
            err = "D2H removed raw failed";
            return false;
          }
          if (cudaStreamSynchronize(stream) != cudaSuccess) {
            err = "removed raw sync failed";
            return false;
          }
        }
      }
    }
    // 3) 扬尘过滤 + 体素降采样
    cudaMemsetAsync(b_dust_keys.ptr, 0xFF, hash_bytes_u64, stream);
    cudaMemsetAsync(b_dust_cnt.ptr, 0x00, hash_bytes_u32, stream);
    cudaMemsetAsync(b_vox_keys.ptr, 0xFF, hash_bytes_u64, stream);
    cudaMemsetAsync(b_vox_sx.ptr, 0x00, hash_bytes_f, stream);
    cudaMemsetAsync(b_vox_sy.ptr, 0x00, hash_bytes_f, stream);
    cudaMemsetAsync(b_vox_sz.ptr, 0x00, hash_bytes_f, stream);
    cudaMemsetAsync(b_vox_si.ptr, 0x00, hash_bytes_f, stream);
    cudaMemsetAsync(b_vox_n.ptr, 0x00, hash_bytes_u32, stream);
    cudaMemsetAsync(b_vox_used_cnt.ptr, 0x00, sizeof(std::uint32_t), stream);

    DustParamsD dpd;
    dpd.inv_horiz_res = static_cast<float>(1.0 / (dp.horiz_angle_res_deg * M_PI / 180.0));
    dpd.inv_vert_res = static_cast<float>(1.0 / (dp.vert_angle_res_deg * M_PI / 180.0));
    dpd.range_res = static_cast<float>(dp.range_res);
    dpd.range_growth = static_cast<float>(dp.range_growth);
    dpd.min_density = dp.min_density;
    dpd.inv_leaf = static_cast<float>(1.0 / leaf_size);

    k_dust_count<<<div_up(n, kBlock), kBlock, 0, stream>>>(
      b_x.as<float>(), b_y.as<float>(), b_z.as<float>(), n,
      b_pass.as<std::uint8_t>(), use_pass, dpd,
      b_dust_keys.as<std::uint64_t>(), mask, b_dust_cnt.as<std::uint32_t>(),
      b_pt_dust_keys.as<std::uint64_t>());
    k_dust_voxel<<<div_up(n, kBlock), kBlock, 0, stream>>>(
      b_x.as<float>(), b_y.as<float>(), b_z.as<float>(), b_i.as<float>(), n, dpd,
      b_dust_keys.as<std::uint64_t>(), mask, b_dust_cnt.as<std::uint32_t>(),
      b_pt_dust_keys.as<std::uint64_t>(),
      b_vox_keys.as<std::uint64_t>(), mask,
      b_vox_sx.as<float>(), b_vox_sy.as<float>(), b_vox_sz.as<float>(),
      b_vox_si.as<float>(), b_vox_n.as<std::uint32_t>(),
      b_vox_used.as<std::uint32_t>(), b_vox_used_cnt.as<std::uint32_t>());

    const int vgrid = std::min(div_up(n, kBlock), 4096);
    k_voxel_output<<<vgrid, kBlock, 0, stream>>>(
      b_vox_used.as<std::uint32_t>(), b_vox_used_cnt.as<std::uint32_t>(),
      b_vox_sx.as<float>(), b_vox_sy.as<float>(), b_vox_sz.as<float>(),
      b_vox_si.as<float>(), b_vox_n.as<std::uint32_t>(),
      b_out.as<VoxelPoint>());

    // 回读体素数量 + 体素点云
    if (cudaMemcpyAsync(
        &h_used_cnt, b_vox_used_cnt.ptr, sizeof(std::uint32_t),
        cudaMemcpyDeviceToHost, stream) != cudaSuccess)
    {
      err = "D2H used_cnt failed";
      return false;
    }
    if (cudaStreamSynchronize(stream) != cudaSuccess) {
      err = "kernel execution failed";
      return false;
    }
    const std::uint32_t used = h_used_cnt;
    out_voxels.resize(used);
    if (used > 0) {
      if (cudaMemcpyAsync(
          out_voxels.data(), b_out.ptr,
          static_cast<std::size_t>(used) * sizeof(VoxelPoint),
          cudaMemcpyDeviceToHost, stream) != cudaSuccess)
      {
        err = "D2H voxels failed";
        return false;
      }
      if (cudaStreamSynchronize(stream) != cudaSuccess) {
        err = "D2H sync failed";
        return false;
      }
    }

    // ---- 后处理：SOR + 高度平滑（均基于体素点云，仍留在 GPU 上）----
    const VoxelPoint * cur = b_out.as<VoxelPoint>();
    std::uint32_t cur_n = used;

    if (post.do_sor && cur_n > static_cast<std::uint32_t>(post.sor_k) + 1u) {
      const int k = std::min(post.sor_k, static_cast<int>(cur_n) - 1);
      const int grid = div_up(static_cast<int>(cur_n), 128);
      if (k <= 16) {
        k_knn_mean_dist<16><<<grid, 128, 0, stream>>>(
          cur, static_cast<int>(cur_n), k, b_mean_dist.as<float>());
      } else if (k <= 24) {
        k_knn_mean_dist<24><<<grid, 128, 0, stream>>>(
          cur, static_cast<int>(cur_n), k, b_mean_dist.as<float>());
      } else {
        k_knn_mean_dist<32><<<grid, 128, 0, stream>>>(
          cur, static_cast<int>(cur_n), k, b_mean_dist.as<float>());
      }
      cudaMemsetAsync(b_sums.ptr, 0, 2 * sizeof(double), stream);
      k_reduce_sum2<<<64, 256, 0, stream>>>(
        b_mean_dist.as<float>(), static_cast<int>(cur_n), b_sums.as<double>());
      double sums[2] = {0.0, 0.0};
      if (cudaMemcpyAsync(
          sums, b_sums.ptr, 2 * sizeof(double),
          cudaMemcpyDeviceToHost, stream) != cudaSuccess)
      {
        err = "D2H sums failed";
        return false;
      }
      if (cudaStreamSynchronize(stream) != cudaSuccess) {
        err = "reduce sync failed";
        return false;
      }
      const double dn = static_cast<double>(cur_n);
      const double mean = sums[0] / dn;
      double variance = (sums[1] - sums[0] * sums[0] / dn) / (dn - 1.0);
      if (variance < 0.0) variance = 0.0;
      const double threshold = mean + post.sor_std_mul * std::sqrt(variance);

      cudaMemsetAsync(b_sor_cnt.ptr, 0, sizeof(std::uint32_t), stream);
      k_sor_compact<<<grid, 128, 0, stream>>>(
        cur, b_mean_dist.as<float>(), static_cast<int>(cur_n),
        static_cast<float>(threshold),
        b_knn_out.as<VoxelPoint>(), b_sor_cnt.as<std::uint32_t>());
      std::uint32_t kept = 0;
      if (cudaMemcpyAsync(
          &kept, b_sor_cnt.ptr, sizeof(std::uint32_t),
          cudaMemcpyDeviceToHost, stream) != cudaSuccess)
      {
        err = "D2H sor count failed";
        return false;
      }
      if (cudaStreamSynchronize(stream) != cudaSuccess) {
        err = "sor compact sync failed";
        return false;
      }
      cur = b_knn_out.as<VoxelPoint>();
      cur_n = kept;
    }

    if (post.do_smooth && cur_n > 1) {
      const int k = std::min(std::max(0, post.smooth_k - 1), static_cast<int>(cur_n) - 1);
      if (k >= 1) {
        const float inv2_s2 = (post.sigma_s > 0.0)
          ? static_cast<float>(-0.5 / (post.sigma_s * post.sigma_s)) : 0.0f;
        const float inv2_z2 = (post.sigma_z > 0.0)
          ? static_cast<float>(-0.5 / (post.sigma_z * post.sigma_z)) : 0.0f;
        const int grid = div_up(static_cast<int>(cur_n), 128);
        if (k <= 24) {
          k_knn_smooth<24><<<grid, 128, 0, stream>>>(
            cur, static_cast<int>(cur_n), k, inv2_s2, inv2_z2,
            b_final.as<VoxelPoint>());
        } else {
          k_knn_smooth<32><<<grid, 128, 0, stream>>>(
            cur, static_cast<int>(cur_n), k, inv2_s2, inv2_z2,
            b_final.as<VoxelPoint>());
        }
        cur = b_final.as<VoxelPoint>();
      }
    }

    out_final.resize(cur_n);
    if (cur_n > 0) {
      if (cudaMemcpyAsync(
          out_final.data(), cur,
          static_cast<std::size_t>(cur_n) * sizeof(VoxelPoint),
          cudaMemcpyDeviceToHost, stream) != cudaSuccess)
      {
        err = "D2H final failed";
        return false;
      }
      if (cudaStreamSynchronize(stream) != cudaSuccess) {
        err = "final sync failed";
        return false;
      }
    }
    return true;
  }
};

GpuPreprocess::GpuPreprocess()
: impl_(new Impl())
{
}

GpuPreprocess::~GpuPreprocess() = default;

bool GpuPreprocess::init()
{
  int count = 0;
  if (cudaGetDeviceCount(&count) != cudaSuccess || count <= 0) {
    impl_->err = "no CUDA device";
    return false;
  }
  if (cudaSetDevice(0) != cudaSuccess) {
    impl_->err = "cudaSetDevice failed";
    return false;
  }
  if (cudaStreamCreate(&impl_->stream) != cudaSuccess) {
    impl_->err = "cudaStreamCreate failed";
    return false;
  }
  impl_->ready = true;
  return true;
}

bool GpuPreprocess::available() const
{
  return impl_ && impl_->ready;
}

bool GpuPreprocess::process(
  const std::uint8_t * raw, int num_points, int point_step,
  int off_x, int off_y, int off_z, int off_i,
  bool enable_intensity, const IntensityParams & ip,
  bool enable_dust, const DustParams & dp,
  double leaf_size,
  const PostParams & post,
  std::vector<VoxelPoint> & out_voxels,
  std::vector<VoxelPoint> & out_final,
  std::vector<std::uint8_t> * out_removed_raw,
  std::uint32_t * out_removed_count)
{
  if (!impl_ || !impl_->ready) return false;
  if ((point_step % 4) != 0 || (off_x % 4) != 0 || (off_y % 4) != 0 ||
    (off_z % 4) != 0 || (off_i >= 0 && (off_i % 4) != 0))
  {
    impl_->err = "unaligned point fields";
    return false;
  }
  return impl_->process(
    raw, num_points, point_step, off_x, off_y, off_z, off_i,
    enable_intensity, ip, enable_dust, dp, leaf_size, post,
    out_voxels, out_final, out_removed_raw, out_removed_count);
}

const char * GpuPreprocess::lastError() const
{
  return impl_ ? impl_->err.c_str() : "not initialized";
}

}  // namespace pcp_gpu
