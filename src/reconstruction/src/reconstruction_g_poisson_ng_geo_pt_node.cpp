//
// reconstruction_g_poisson_ng_geo_pt_node.cpp
// 在 reconstruction_g_poisson_ng_obb_pt_node 的基础上，针对城区先验建筑数据集优化：
//   - 不再依赖 clustering 节点的聚类结果（/clustering/clustered_pointcloud）
//   - 启动时从离线 GeoJSON（overture_buildings.geojson）预加载建筑物轮廓与楼层/高度先验
//   - 结合与本帧严格同步的载机 GPS/航向（PlaneState）及地面泊松地形高程网格（TerrainHeightGrid），
//     将视场内建筑轮廓投影至局部雷达坐标系并拉伸为防穿模、带法线与顶点色的 3D 建筑白模
//   - 可选订阅地面分割节点的非地面点云（/gs/non_ground_pointcloud）为缺失高度字段的建筑估算楼高
//   - 保留 QueryNearbyTowers 服务查询与高压塔 CAD 白模插入，输出格式（O3DMesh / .ply）与 obb_pt 节点完全一致
//

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#if __has_include(<nlohmann/json.hpp>)
#include <nlohmann/json.hpp>
#else
#include "../../io_handlers/include/nlohmann/json.hpp"
#endif

#if __has_include("message_filters/subscriber.hpp")
#include "message_filters/subscriber.hpp"
#include "message_filters/sync_policies/approximate_time.hpp"
#include "message_filters/synchronizer.hpp"
#else
#include "message_filters/subscriber.h"
#include "message_filters/sync_policies/approximate_time.h"
#include "message_filters/synchronizer.h"
#endif

#include "open3d/Open3D.h"
#include "../include/reconstruction/terrain_height_grid.hpp"
#include "pc_msgs/msg/o3_d_mesh.hpp"
#include "pc_msgs/msg/o3_d_point_cloud.hpp"
#include "pc_msgs/msg/plane_state.hpp"
#include "pc_msgs/srv/query_nearby_towers.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/version.h"
#include "rclcpp/executors/single_threaded_executor.hpp"

using std::placeholders::_1;
using std::placeholders::_2;
using std::placeholders::_3;
namespace fs = std::filesystem;
using json = nlohmann::json;

// ─────────────────────────────────────────────────────────────────────────────
// 地理工具：WGS84 GPS → ENU → 载机局部雷达坐标（x右, y前, z上）
// ─────────────────────────────────────────────────────────────────────────────
namespace geo {

static constexpr double kA  = 6378137.0;             // WGS84 长半轴 (m)
static constexpr double kF  = 1.0 / 298.257223563;   // WGS84 扁率
static constexpr double kE2 = 2.0 * kF - kF * kF;    // 第一偏心率平方

static inline double deg2rad(double d) { return d * M_PI / 180.0; }

static inline Eigen::Vector3d to_ecef(double lat_deg, double lon_deg, double alt_m) {
    const double lat = deg2rad(lat_deg);
    const double lon = deg2rad(lon_deg);
    const double sin_lat = std::sin(lat);
    const double N = kA / std::sqrt(1.0 - kE2 * sin_lat * sin_lat);
    return {
        (N + alt_m) * std::cos(lat) * std::cos(lon),
        (N + alt_m) * std::cos(lat) * std::sin(lon),
        (N * (1.0 - kE2) + alt_m) * sin_lat
    };
}

class LocalFrameProjector {
public:
    LocalFrameProjector(double ref_lat_deg, double ref_lon_deg, double ref_alt_m, double ref_course_deg)
        : ref_lat_deg_(ref_lat_deg)
        , ref_lon_deg_(ref_lon_deg)
        , ref_ecef_(to_ecef(ref_lat_deg, ref_lon_deg, ref_alt_m))
    {
        const double lat = deg2rad(ref_lat_deg);
        const double lon = deg2rad(ref_lon_deg);
        R_ecef_to_enu_ << -std::sin(lon),                   std::cos(lon),                  0.0,
                          -std::sin(lat) * std::cos(lon),  -std::sin(lat) * std::sin(lon), std::cos(lat),
                           std::cos(lat) * std::cos(lon),   std::cos(lat) * std::sin(lon), std::sin(lat);

        const double c = deg2rad(ref_course_deg);
        cos_c_ = std::cos(c);
        sin_c_ = std::sin(c);
    }

    Eigen::Vector3d gps_to_enu(double tgt_lat_deg, double tgt_lon_deg, double tgt_alt_m) const {
        const Eigen::Vector3d tgt_ecef = to_ecef(tgt_lat_deg, tgt_lon_deg, tgt_alt_m);
        return R_ecef_to_enu_ * (tgt_ecef - ref_ecef_);
    }

    Eigen::Vector3d enu_to_local(const Eigen::Vector3d& enu) const {
        return {
            cos_c_ * enu.x() - sin_c_ * enu.y(),
            sin_c_ * enu.x() + cos_c_ * enu.y(),
            enu.z()
        };
    }

    Eigen::Vector3d gps_to_local(double tgt_lat_deg, double tgt_lon_deg, double tgt_alt_m) const {
        return enu_to_local(gps_to_enu(tgt_lat_deg, tgt_lon_deg, tgt_alt_m));
    }

    double ref_lat_deg() const { return ref_lat_deg_; }
    double ref_lon_deg() const { return ref_lon_deg_; }

private:
    double ref_lat_deg_{0.0};
    double ref_lon_deg_{0.0};
    Eigen::Vector3d ref_ecef_{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d R_ecef_to_enu_{Eigen::Matrix3d::Identity()};
    double cos_c_{1.0};
    double sin_c_{0.0};
};

}  // namespace geo

// ─────────────────────────────────────────────────────────────────────────────
// 建筑先验数据结构、2D 几何三角剖分与非地面点云高度索引
// ─────────────────────────────────────────────────────────────────────────────
namespace building_geo {

struct BuildingPrior {
    std::vector<Eigen::Vector2d> ring_lonlat;  // 外轮廓顶点 (lon, lat)，不含末尾闭合重复点
    double min_lon{0.0};
    double max_lon{0.0};
    double min_lat{0.0};
    double max_lat{0.0};
    double center_lon{0.0};
    double center_lat{0.0};
    double known_height_m{-1.0};               // > 0 表示 GeoJSON 自带高度或楼层估算高度
};

inline double signed_area_2d(const std::vector<Eigen::Vector2d>& ring) {
    if (ring.size() < 3) return 0.0;
    double area2 = 0.0;
    const size_t n = ring.size();
    for (size_t i = 0; i < n; ++i) {
        const auto& p0 = ring[i];
        const auto& p1 = ring[(i + 1) % n];
        area2 += p0.x() * p1.y() - p1.x() * p0.y();
    }
    return 0.5 * area2;
}

inline std::vector<Eigen::Vector2d> clean_and_orient_ccw(
    const std::vector<Eigen::Vector2d>& raw_pts,
    double min_area_m2)
{
    std::vector<Eigen::Vector2d> pts;
    pts.reserve(raw_pts.size());
    for (const auto& p : raw_pts) {
        if (pts.empty() || (p - pts.back()).norm() > 1e-3) {
            pts.push_back(p);
        }
    }
    if (pts.size() >= 2 && (pts.front() - pts.back()).norm() <= 1e-3) {
        pts.pop_back();
    }
    if (pts.size() < 3) {
        return {};
    }

    double area = signed_area_2d(pts);
    if (std::abs(area) < min_area_m2) {
        return {};
    }
    if (area < 0.0) {
        std::reverse(pts.begin(), pts.end());
    }

    // 剔除近似共线顶点，减少冗余边并提高耳切稳定性
    std::vector<Eigen::Vector2d> simplified;
    simplified.reserve(pts.size());
    const size_t n = pts.size();
    for (size_t i = 0; i < n; ++i) {
        const auto& prev = pts[(i + n - 1) % n];
        const auto& curr = pts[i];
        const auto& next = pts[(i + 1) % n];
        const Eigen::Vector2d e1 = curr - prev;
        const Eigen::Vector2d e2 = next - curr;
        const double len1 = e1.norm();
        const double len2 = e2.norm();
        if (len1 < 1e-4 || len2 < 1e-4) {
            continue;
        }
        const double cross_sin = std::abs(e1.x() * e2.y() - e1.y() * e2.x()) / (len1 * len2);
        if (cross_sin > 1e-4 || pts.size() <= 4) {
            simplified.push_back(curr);
        }
    }

    if (simplified.size() < 3 || std::abs(signed_area_2d(simplified)) < min_area_m2) {
        return pts;
    }
    return simplified;
}

inline std::vector<Eigen::Vector2d> compute_min_area_obb_corners(
    const std::vector<Eigen::Vector2d>& pts_in)
{
    if (pts_in.size() < 3) return {};

    std::vector<Eigen::Vector2d> pts = pts_in;
    std::sort(pts.begin(), pts.end(), [](const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
        if (std::abs(a.x() - b.x()) > 1e-6) return a.x() < b.x();
        return a.y() < b.y();
    });

    std::vector<Eigen::Vector2d> uniq;
    uniq.reserve(pts.size());
    for (const auto& p : pts) {
        if (uniq.empty() || (p - uniq.back()).norm() > 1e-3) {
            uniq.push_back(p);
        }
    }
    if (uniq.size() < 3) return {};

    auto cross = [](const Eigen::Vector2d& O, const Eigen::Vector2d& A, const Eigen::Vector2d& B) {
        return (A.x() - O.x()) * (B.y() - O.y()) - (A.y() - O.y()) * (B.x() - O.x());
    };

    std::vector<Eigen::Vector2d> hull(2 * uniq.size());
    size_t k = 0;
    for (size_t i = 0; i < uniq.size(); ++i) {
        while (k >= 2 && cross(hull[k - 2], hull[k - 1], uniq[i]) <= 1e-9) {
            --k;
        }
        hull[k++] = uniq[i];
    }
    for (size_t i = uniq.size() - 1, t = k + 1; i > 0; --i) {
        while (k >= t && cross(hull[k - 2], hull[k - 1], uniq[i - 1]) <= 1e-9) {
            --k;
        }
        hull[k++] = uniq[i - 1];
    }
    hull.resize(k > 1 ? k - 1 : k);
    if (hull.size() < 3) return {};

    Eigen::Vector2d best_u(1.0, 0.0);
    Eigen::Vector2d best_v(0.0, 1.0);
    double best_min_u = 0.0, best_max_u = 0.0, best_min_v = 0.0, best_max_v = 0.0;
    double best_area = std::numeric_limits<double>::infinity();

    for (size_t i = 0; i < hull.size(); ++i) {
        const Eigen::Vector2d edge = hull[(i + 1) % hull.size()] - hull[i];
        const double len = edge.norm();
        if (len < 1e-6) continue;
        const Eigen::Vector2d u = edge / len;
        const Eigen::Vector2d v(-u.y(), u.x());

        double min_u = std::numeric_limits<double>::infinity();
        double max_u = -std::numeric_limits<double>::infinity();
        double min_v = std::numeric_limits<double>::infinity();
        double max_v = -std::numeric_limits<double>::infinity();
        for (const auto& p : hull) {
            const double pu = p.dot(u);
            const double pv = p.dot(v);
            min_u = std::min(min_u, pu);
            max_u = std::max(max_u, pu);
            min_v = std::min(min_v, pv);
            max_v = std::max(max_v, pv);
        }
        const double area = (max_u - min_u) * (max_v - min_v);
        if (area < best_area) {
            best_area = area;
            best_u = u;
            best_v = v;
            best_min_u = min_u;
            best_max_u = max_u;
            best_min_v = min_v;
            best_max_v = max_v;
        }
    }

    return {
        best_min_u * best_u + best_min_v * best_v,
        best_max_u * best_u + best_min_v * best_v,
        best_max_u * best_u + best_max_v * best_v,
        best_min_u * best_u + best_max_v * best_v
    };
}

inline bool point_in_triangle_2d(
    const Eigen::Vector2d& p,
    const Eigen::Vector2d& a,
    const Eigen::Vector2d& b,
    const Eigen::Vector2d& c)
{
    const double c1 = (b.x() - a.x()) * (p.y() - a.y()) - (b.y() - a.y()) * (p.x() - a.x());
    const double c2 = (c.x() - b.x()) * (p.y() - b.y()) - (c.y() - b.y()) * (p.x() - b.x());
    const double c3 = (a.x() - c.x()) * (p.y() - c.y()) - (a.y() - c.y()) * (p.x() - c.x());
    return (c1 >= -1e-9 && c2 >= -1e-9 && c3 >= -1e-9);
}

inline std::vector<Eigen::Vector3i> triangulate_polygon_earclip(
    const std::vector<Eigen::Vector2d>& ccw_ring)
{
    const size_t n = ccw_ring.size();
    std::vector<Eigen::Vector3i> tris;
    if (n < 3) return tris;
    if (n == 3) {
        tris.emplace_back(0, 1, 2);
        return tris;
    }

    std::vector<int> idx(n);
    for (size_t i = 0; i < n; ++i) idx[i] = static_cast<int>(i);

    tris.reserve(n - 2);
    size_t fail_guard = 0;
    size_t cursor = 0;
    while (idx.size() > 3) {
        const size_t m = idx.size();
        if (cursor >= m) cursor = 0;
        const size_t prev_k = (cursor + m - 1) % m;
        const size_t next_k = (cursor + 1) % m;

        const int ia = idx[prev_k];
        const int ib = idx[cursor];
        const int ic = idx[next_k];
        const auto& A = ccw_ring[static_cast<size_t>(ia)];
        const auto& B = ccw_ring[static_cast<size_t>(ib)];
        const auto& C = ccw_ring[static_cast<size_t>(ic)];

        const double cross = (B.x() - A.x()) * (C.y() - A.y()) - (B.y() - A.y()) * (C.x() - A.x());
        bool is_ear = (cross > 1e-9);
        if (is_ear) {
            for (size_t t = 0; t < m; ++t) {
                if (t == prev_k || t == cursor || t == next_k) continue;
                const auto& P = ccw_ring[static_cast<size_t>(idx[t])];
                if ((P - A).squaredNorm() < 1e-10 ||
                    (P - B).squaredNorm() < 1e-10 ||
                    (P - C).squaredNorm() < 1e-10) {
                    continue;
                }
                if (point_in_triangle_2d(P, A, B, C)) {
                    is_ear = false;
                    break;
                }
            }
        }

        if (is_ear) {
            tris.emplace_back(ia, ib, ic);
            idx.erase(idx.begin() + static_cast<std::ptrdiff_t>(cursor));
            fail_guard = 0;
        } else {
            ++cursor;
            ++fail_guard;
            if (fail_guard > 2 * m) {
                // 异常自交多边形耳切失败时返回空，交由调用方回退至 OBB 四角形
                tris.clear();
                return tris;
            }
        }
    }

    if (idx.size() == 3) {
        tris.emplace_back(idx[0], idx[1], idx[2]);
    }
    return tris;
}

inline void append_extruded_polygon_mesh(
    open3d::geometry::TriangleMesh& mesh,
    const std::vector<Eigen::Vector2d>& ccw_ring_in,
    double z_bottom,
    double z_top,
    const Eigen::Vector3d& roof_color,
    const Eigen::Vector3d& wall_color,
    const Eigen::Vector3d& floor_color,
    bool include_floor = true)
{
    if (ccw_ring_in.size() < 3 || z_top <= z_bottom) return;

    const std::vector<Eigen::Vector2d>* ring_ptr = &ccw_ring_in;
    std::vector<Eigen::Vector2d> obb_fallback;
    std::vector<Eigen::Vector3i> roof_tris = triangulate_polygon_earclip(*ring_ptr);
    if (roof_tris.empty()) {
        obb_fallback = compute_min_area_obb_corners(ccw_ring_in);
        if (obb_fallback.size() < 3) return;
        ring_ptr = &obb_fallback;
        roof_tris = {{0, 1, 2}, {0, 2, 3}};
    }

    const auto& ring = *ring_ptr;
    const size_t n = ring.size();

    // 1. 顶面 (+Z)
    const int roof_base = static_cast<int>(mesh.vertices_.size());
    for (const auto& p : ring) {
        mesh.vertices_.emplace_back(p.x(), p.y(), z_top);
        mesh.vertex_normals_.emplace_back(0.0, 0.0, 1.0);
        mesh.vertex_colors_.push_back(roof_color);
    }
    for (const auto& t : roof_tris) {
        mesh.triangles_.emplace_back(roof_base + t.x(), roof_base + t.y(), roof_base + t.z());
    }

    // 2. 底面 (-Z)
    if (include_floor) {
        const int floor_base = static_cast<int>(mesh.vertices_.size());
        for (const auto& p : ring) {
            mesh.vertices_.emplace_back(p.x(), p.y(), z_bottom);
            mesh.vertex_normals_.emplace_back(0.0, 0.0, -1.0);
            mesh.vertex_colors_.push_back(floor_color);
        }
        for (const auto& t : roof_tris) {
            mesh.triangles_.emplace_back(floor_base + t.x(), floor_base + t.z(), floor_base + t.y());
        }
    }

    // 3. 侧面外墙（每条边 4 个独立顶点保证 90° 硬边法线锐利）
    for (size_t i = 0; i < n; ++i) {
        const auto& a = ring[i];
        const auto& b = ring[(i + 1) % n];
        const double dx = b.x() - a.x();
        const double dy = b.y() - a.y();
        const double len = std::hypot(dx, dy);
        if (len < 1e-4) continue;
        const Eigen::Vector3d normal(dy / len, -dx / len, 0.0);

        const int w_base = static_cast<int>(mesh.vertices_.size());
        mesh.vertices_.emplace_back(a.x(), a.y(), z_bottom);
        mesh.vertices_.emplace_back(b.x(), b.y(), z_bottom);
        mesh.vertices_.emplace_back(b.x(), b.y(), z_top);
        mesh.vertices_.emplace_back(a.x(), a.y(), z_top);
        for (int k = 0; k < 4; ++k) {
            mesh.vertex_normals_.push_back(normal);
            mesh.vertex_colors_.push_back(wall_color);
        }
        mesh.triangles_.emplace_back(w_base + 0, w_base + 1, w_base + 2);
        mesh.triangles_.emplace_back(w_base + 0, w_base + 2, w_base + 3);
    }
}

inline bool point_in_polygon_2d(double px, double py, const std::vector<Eigen::Vector2d>& ring) {
    bool inside = false;
    const size_t n = ring.size();
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
        const double xi = ring[i].x(), yi = ring[i].y();
        const double xj = ring[j].x(), yj = ring[j].y();
        const bool intersect = ((yi > py) != (yj > py)) &&
                               (px < (xj - xi) * (py - yi) / ((yj - yi) + 1e-12) + xi);
        if (intersect) inside = !inside;
    }
    return inside;
}

inline double dist_sq_point_to_polygon_edges(
    double px, double py,
    const std::vector<Eigen::Vector2d>& ring)
{
    double min_d2 = std::numeric_limits<double>::infinity();
    const size_t n = ring.size();
    for (size_t i = 0; i < n; ++i) {
        const auto& a = ring[i];
        const auto& b = ring[(i + 1) % n];
        const double vx = b.x() - a.x();
        const double vy = b.y() - a.y();
        const double wx = px - a.x();
        const double wy = py - a.y();
        const double vv = vx * vx + vy * vy;
        double t = (vv > 1e-12) ? ((wx * vx + wy * vy) / vv) : 0.0;
        t = std::clamp(t, 0.0, 1.0);
        const double dx = px - (a.x() + t * vx);
        const double dy = py - (a.y() + t * vy);
        min_d2 = std::min(min_d2, dx * dx + dy * dy);
    }
    return min_d2;
}

struct BuildingPointQueryResult {
    size_t hit_count{0};
    std::optional<double> p90_z;
};

class NonGroundHeightIndex {
public:
    void build(const pc_msgs::msg::O3DPointCloud::ConstSharedPtr& msg, double cell_size = 10.0) {
        valid_ = false;
        pts_.clear();
        cell_offsets_.clear();
        point_indices_.clear();
        if (!msg || msg->points.size() < 3) return;

        const size_t n = msg->points.size() / 3;
        pts_.reserve(n);
        min_x_ = std::numeric_limits<double>::infinity();
        max_x_ = -std::numeric_limits<double>::infinity();
        min_y_ = std::numeric_limits<double>::infinity();
        max_y_ = -std::numeric_limits<double>::infinity();

        for (size_t i = 0; i < n; ++i) {
            const double x = static_cast<double>(msg->points[i * 3 + 0]);
            const double y = static_cast<double>(msg->points[i * 3 + 1]);
            const double z = static_cast<double>(msg->points[i * 3 + 2]);
            pts_.emplace_back(x, y, z);
            min_x_ = std::min(min_x_, x);
            max_x_ = std::max(max_x_, x);
            min_y_ = std::min(min_y_, y);
            max_y_ = std::max(max_y_, y);
        }

        cell_size_ = std::max(cell_size, 4.0);
        const double span_x = std::max(max_x_ - min_x_, cell_size_);
        const double span_y = std::max(max_y_ - min_y_, cell_size_);
        nx_ = std::clamp(static_cast<int>(std::ceil(span_x / cell_size_)), 1, 512);
        ny_ = std::clamp(static_cast<int>(std::ceil(span_y / cell_size_)), 1, 512);
        dx_ = span_x / static_cast<double>(nx_);
        dy_ = span_y / static_cast<double>(ny_);

        // 扁平 CSR 空间索引，消除逐格网动态数组内存分配
        const size_t num_cells = static_cast<size_t>(nx_) * static_cast<size_t>(ny_);
        cell_offsets_.assign(num_cells + 1, 0);
        for (size_t i = 0; i < pts_.size(); ++i) {
            const size_t c_idx = static_cast<size_t>(clamp_y(pts_[i].y())) * nx_ +
                                 static_cast<size_t>(clamp_x(pts_[i].x()));
            ++cell_offsets_[c_idx + 1];
        }
        for (size_t c = 0; c < num_cells; ++c) {
            cell_offsets_[c + 1] += cell_offsets_[c];
        }

        point_indices_.resize(pts_.size());
        std::vector<uint32_t> write_pos = cell_offsets_;
        for (size_t i = 0; i < pts_.size(); ++i) {
            const size_t c_idx = static_cast<size_t>(clamp_y(pts_[i].y())) * nx_ +
                                 static_cast<size_t>(clamp_x(pts_[i].x()));
            point_indices_[write_pos[c_idx]++] = static_cast<uint32_t>(i);
        }
        valid_ = true;
    }

    bool valid() const { return valid_; }

    bool has_any_point_in_aabb(
        double q_min_x, double q_max_x,
        double q_min_y, double q_max_y) const
    {
        if (!valid_) return false;
        if (q_max_x < min_x_ || q_min_x > max_x_ || q_max_y < min_y_ || q_min_y > max_y_) {
            return false;
        }
        const int gx0 = clamp_x(q_min_x);
        const int gx1 = clamp_x(q_max_x);
        const int gy0 = clamp_y(q_min_y);
        const int gy1 = clamp_y(q_max_y);
        for (int cy = gy0; cy <= gy1; ++cy) {
            const size_t row_off = static_cast<size_t>(cy) * nx_;
            for (int cx = gx0; cx <= gx1; ++cx) {
                const size_t c_idx = row_off + static_cast<size_t>(cx);
                if (cell_offsets_[c_idx + 1] > cell_offsets_[c_idx]) {
                    return true;
                }
            }
        }
        return false;
    }

    BuildingPointQueryResult query_building(
        const std::vector<Eigen::Vector2d>& ring_local,
        double aabb_min_x, double aabb_max_x,
        double aabb_min_y, double aabb_max_y,
        double z_ground_ref,
        double margin_m,
        double min_dz_above_ground,
        int min_pts_for_p90,
        bool need_p90,
        std::vector<double>& scratch_zs) const
    {
        BuildingPointQueryResult res;
        scratch_zs.clear();
        if (!valid_) return res;

        const double q_min_x = aabb_min_x - margin_m;
        const double q_max_x = aabb_max_x + margin_m;
        const double q_min_y = aabb_min_y - margin_m;
        const double q_max_y = aabb_max_y + margin_m;
        if (q_max_x < min_x_ || q_min_x > max_x_ || q_max_y < min_y_ || q_min_y > max_y_) {
            return res;
        }

        const int gx0 = clamp_x(q_min_x);
        const int gx1 = clamp_x(q_max_x);
        const int gy0 = clamp_y(q_min_y);
        const int gy1 = clamp_y(q_max_y);
        const double margin_sq = margin_m * margin_m;
        const double z_thresh = z_ground_ref + min_dz_above_ground;

        for (int cy = gy0; cy <= gy1; ++cy) {
            const size_t row_off = static_cast<size_t>(cy) * nx_;
            for (int cx = gx0; cx <= gx1; ++cx) {
                const size_t c_idx = row_off + static_cast<size_t>(cx);
                const uint32_t begin = cell_offsets_[c_idx];
                const uint32_t end = cell_offsets_[c_idx + 1];
                for (uint32_t pos = begin; pos < end; ++pos) {
                    const auto& p = pts_[point_indices_[pos]];
                    if (p.x() < q_min_x || p.x() > q_max_x ||
                        p.y() < q_min_y || p.y() > q_max_y ||
                        p.z() <= z_thresh) {
                        continue;
                    }
                    if (point_in_polygon_2d(p.x(), p.y(), ring_local) ||
                        (margin_m > 0.0 && dist_sq_point_to_polygon_edges(p.x(), p.y(), ring_local) <= margin_sq)) {
                        scratch_zs.push_back(p.z());
                    }
                }
            }
        }

        res.hit_count = scratch_zs.size();
        if (need_p90 && res.hit_count >= static_cast<size_t>(std::max(min_pts_for_p90, 1))) {
            const size_t k_idx = static_cast<size_t>(
                std::floor(0.90 * static_cast<double>(res.hit_count - 1)));
            std::nth_element(
                scratch_zs.begin(),
                scratch_zs.begin() + static_cast<std::ptrdiff_t>(k_idx),
                scratch_zs.end());
            res.p90_z = scratch_zs[k_idx];
        }
        return res;
    }

private:
    int clamp_x(double x) const {
        return std::clamp(static_cast<int>(std::floor((x - min_x_) / dx_)), 0, nx_ - 1);
    }
    int clamp_y(double y) const {
        return std::clamp(static_cast<int>(std::floor((y - min_y_) / dy_)), 0, ny_ - 1);
    }

    bool valid_{false};
    double cell_size_{10.0};
    int nx_{1};
    int ny_{1};
    double min_x_{0.0};
    double max_x_{0.0};
    double min_y_{0.0};
    double max_y_{0.0};
    double dx_{1.0};
    double dy_{1.0};
    std::vector<Eigen::Vector3d> pts_;
    std::vector<uint32_t> cell_offsets_;
    std::vector<uint32_t> point_indices_;
};

}  // namespace building_geo

// ─────────────────────────────────────────────────────────────────────────────
// 节点类
// ─────────────────────────────────────────────────────────────────────────────
class ReconstructionPoissonGeoPTNode : public rclcpp::Node {
public:
    using SyncPolicy2 = message_filters::sync_policies::ApproximateTime<
        pc_msgs::msg::O3DPointCloud,
        pc_msgs::msg::PlaneState>;

    using SyncPolicy3 = message_filters::sync_policies::ApproximateTime<
        pc_msgs::msg::O3DPointCloud,
        pc_msgs::msg::O3DPointCloud,
        pc_msgs::msg::PlaneState>;

    ReconstructionPoissonGeoPTNode() : Node("reconstruction_g_poisson_ng_geo_pt_node") {

        // 1. 声明并读取所有参数
        this->declare_parameter<std::string>("sub_ground_topic", "/gs/ground_pointcloud");
        this->declare_parameter<std::string>("sub_non_ground_topic", "/gs/non_ground_pointcloud");
        this->declare_parameter<std::string>("pub_mesh_topic", "/reconstruction/white_mesh");

        // 泊松地面重建参数
        this->declare_parameter<int>("poisson_depth", 6);
        this->declare_parameter<double>("normal_radius", 20.0);
        this->declare_parameter<int>("normal_max_nn", 15);
        this->declare_parameter<double>("density_quantile", 0.06);

        // 离线 GeoJSON 建筑先验参数
        this->declare_parameter<std::string>("dataset_dir", "");
        this->declare_parameter<std::string>("buildings_geojson_path", "");
        this->declare_parameter<std::string>("building_mesh_mode", "footprint");
        this->declare_parameter<double>("building_query_radius_m", 4600.0);
        this->declare_parameter<double>("building_ground_search_radius", 30.0);
        this->declare_parameter<double>("min_building_area_m2", 10.0);
        this->declare_parameter<double>("floor_height_m", 3.0);
        this->declare_parameter<double>("default_building_height", 12.0);
        this->declare_parameter<double>("min_building_height", 3.0);
        this->declare_parameter<double>("max_building_height", 150.0);
        this->declare_parameter<bool>("use_nonground_height_estimation", true);
        this->declare_parameter<double>("nonground_height_margin_m", 3.0);
        this->declare_parameter<int>("nonground_height_min_pts", 3);
        this->declare_parameter<bool>("enable_pointcloud_hit_filter", true);
        this->declare_parameter<double>("pointcloud_hit_margin_m", 3.0);
        this->declare_parameter<int>("pointcloud_hit_min_pts", 5);
        this->declare_parameter<double>("pointcloud_hit_min_height_above_ground", 2.0);
        this->declare_parameter<std::vector<double>>(
            "building_color", std::vector<double>{0.9, 0.9, 0.9});

        // 白模保存参数
        this->declare_parameter<std::string>("data_saved_dir", "");
        this->declare_parameter<bool>("enable_terrain_mesh_saving", false);
        this->declare_parameter<bool>("enable_architecture_mesh_saving", false);
        this->declare_parameter<bool>("enable_combined_mesh_saving", false);

        // 载机状态与高压塔参数
        this->declare_parameter<std::string>("sub_plane_state_topic", "/io/plane/state");
        this->declare_parameter<std::string>("tower_query_service", "/io/query_nearby_towers");
        this->declare_parameter<double>("tower_query_radius_km", 5.0);
        this->declare_parameter<double>("sync_slop_sec", 0.05);
        this->declare_parameter<bool>("use_estimated_powertower_z", true);
        this->declare_parameter<double>("tower_ground_search_radius", 25.0);
        this->declare_parameter<std::string>("tower_model_path", "");
        this->declare_parameter<std::vector<double>>(
            "tower_model_rotation_deg",
            std::vector<double>{1.0, 0.0, 0.0,
                                0.0, 1.0, 0.0,
                                0.0, 0.0, 1.0});
        this->declare_parameter<double>("tower_model_scale", 1.0);
        this->declare_parameter<std::vector<double>>(
            "tower_model_color",
            std::vector<double>{0.8, 0.5, 0.1});

        auto sub_g_topic  = this->get_parameter("sub_ground_topic").as_string();
        auto sub_ng_topic = this->get_parameter("sub_non_ground_topic").as_string();
        auto pub_m_topic  = this->get_parameter("pub_mesh_topic").as_string();

        poisson_depth_    = this->get_parameter("poisson_depth").as_int();
        normal_radius_    = this->get_parameter("normal_radius").as_double();
        normal_max_nn_    = this->get_parameter("normal_max_nn").as_int();
        density_quantile_ = this->get_parameter("density_quantile").as_double();

        dataset_dir_                    = this->get_parameter("dataset_dir").as_string();
        buildings_geojson_path_         = this->get_parameter("buildings_geojson_path").as_string();
        building_mesh_mode_             = this->get_parameter("building_mesh_mode").as_string();
        building_query_radius_m_        = this->get_parameter("building_query_radius_m").as_double();
        building_ground_search_radius_  = this->get_parameter("building_ground_search_radius").as_double();
        min_building_area_m2_           = this->get_parameter("min_building_area_m2").as_double();
        floor_height_m_                 = this->get_parameter("floor_height_m").as_double();
        default_building_height_        = this->get_parameter("default_building_height").as_double();
        min_building_height_            = this->get_parameter("min_building_height").as_double();
        max_building_height_            = this->get_parameter("max_building_height").as_double();
        use_nonground_height_est_       = this->get_parameter("use_nonground_height_estimation").as_bool();
        nonground_height_margin_m_      = this->get_parameter("nonground_height_margin_m").as_double();
        nonground_height_min_pts_       = this->get_parameter("nonground_height_min_pts").as_int();
        enable_pointcloud_hit_filter_   = this->get_parameter("enable_pointcloud_hit_filter").as_bool();
        pointcloud_hit_margin_m_        = this->get_parameter("pointcloud_hit_margin_m").as_double();
        pointcloud_hit_min_pts_         = this->get_parameter("pointcloud_hit_min_pts").as_int();
        pointcloud_hit_min_dz_          = this->get_parameter("pointcloud_hit_min_height_above_ground").as_double();

        auto bcolor_v = this->get_parameter("building_color").as_double_array();
        if (bcolor_v.size() == 3) {
            building_color_ = Eigen::Vector3d(bcolor_v[0], bcolor_v[1], bcolor_v[2]);
        } else {
            building_color_ = Eigen::Vector3d(0.9, 0.9, 0.9);
        }

        data_saved_dir_                  = this->get_parameter("data_saved_dir").as_string();
        enable_terrain_mesh_saving_      = this->get_parameter("enable_terrain_mesh_saving").as_bool();
        enable_architecture_mesh_saving_ = this->get_parameter("enable_architecture_mesh_saving").as_bool();
        enable_combined_mesh_saving_     = this->get_parameter("enable_combined_mesh_saving").as_bool();

        sub_plane_state_topic_      = this->get_parameter("sub_plane_state_topic").as_string();
        tower_query_service_        = this->get_parameter("tower_query_service").as_string();
        tower_query_radius_km_      = this->get_parameter("tower_query_radius_km").as_double();
        sync_slop_sec_              = this->get_parameter("sync_slop_sec").as_double();
        use_estimated_powertower_z_ = this->get_parameter("use_estimated_powertower_z").as_bool();
        tower_ground_search_radius_ = this->get_parameter("tower_ground_search_radius").as_double();
        tower_model_path_           = this->get_parameter("tower_model_path").as_string();
        tower_model_scale_          = this->get_parameter("tower_model_scale").as_double();

        auto rot_flat = this->get_parameter("tower_model_rotation_deg").as_double_array();
        auto color_v  = this->get_parameter("tower_model_color").as_double_array();

        tower_rotation_ = Eigen::Matrix3d::Identity();
        if (rot_flat.size() == 9) {
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    tower_rotation_(r, c) = rot_flat[static_cast<size_t>(r * 3 + c)];
        } else {
            RCLCPP_WARN(this->get_logger(),
                "[?] tower_model_rotation_deg should have exactly 9 elements; using identity.");
        }

        if (color_v.size() == 3) {
            tower_color_ = Eigen::Vector3d(color_v[0], color_v[1], color_v[2]);
        } else {
            tower_color_ = Eigen::Vector3d(0.8, 0.5, 0.1);
        }

        // 2. 保存目录初始化
        const bool need_saving = enable_terrain_mesh_saving_ ||
                                 enable_architecture_mesh_saving_ ||
                                 enable_combined_mesh_saving_;
        if (need_saving && !data_saved_dir_.empty()) {
            if (data_saved_dir_.back() != '/' && data_saved_dir_.back() != '\\') {
                data_saved_dir_ += "/";
            }
            if (!fs::exists(data_saved_dir_)) {
                fs::create_directories(data_saved_dir_);
                RCLCPP_INFO(this->get_logger(),
                    "[+] Created mesh saving directory: %s", data_saved_dir_.c_str());
            }
        }

        // 3. 预加载离线 GeoJSON 建筑先验与高压塔模型
        load_buildings_geojson();
        load_tower_model();

        // 4. 创建消息同步订阅者（完全不订阅 clustering）
        const bool need_non_ground = use_nonground_height_est_ || enable_pointcloud_hit_filter_;
        auto qos = rclcpp::QoS(rclcpp::KeepLast(5))
            .reliable()
            .durability_volatile();
#if __has_include("message_filters/subscriber.hpp")
        ground_sub_.subscribe(this, sub_g_topic, qos);
        plane_state_sub_.subscribe(this, sub_plane_state_topic_, qos);
        if (need_non_ground) {
            non_ground_sub_.subscribe(this, sub_ng_topic, qos);
        }
#else
        ground_sub_.subscribe(this, sub_g_topic, qos.get_rmw_qos_profile());
        plane_state_sub_.subscribe(this, sub_plane_state_topic_, qos.get_rmw_qos_profile());
        if (need_non_ground) {
            non_ground_sub_.subscribe(this, sub_ng_topic, qos.get_rmw_qos_profile());
        }
#endif

        if (need_non_ground) {
            sync3_ = std::make_shared<message_filters::Synchronizer<SyncPolicy3>>(
                SyncPolicy3(10), ground_sub_, non_ground_sub_, plane_state_sub_);
            sync3_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(sync_slop_sec_));
            sync3_->registerCallback(
                std::bind(&ReconstructionPoissonGeoPTNode::sync3_callback, this, _1, _2, _3));
        } else {
            sync2_ = std::make_shared<message_filters::Synchronizer<SyncPolicy2>>(
                SyncPolicy2(10), ground_sub_, plane_state_sub_);
            sync2_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(sync_slop_sec_));
            sync2_->registerCallback(
                std::bind(&ReconstructionPoissonGeoPTNode::sync2_callback, this, _1, _2));
        }

        // 5. 创建 Service 客户端（独立回调组 + 独立 Executor）
        srv_cbg_ = this->create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive,
            false);
#if RCLCPP_VERSION_GTE(28, 0, 0)
        tower_client_ = this->create_client<pc_msgs::srv::QueryNearbyTowers>(
            tower_query_service_,
            rclcpp::ServicesQoS(),
            srv_cbg_);
#else
        tower_client_ = this->create_client<pc_msgs::srv::QueryNearbyTowers>(
            tower_query_service_,
            rmw_qos_profile_services_default,
            srv_cbg_);
#endif
        srv_executor_.add_callback_group(srv_cbg_, this->get_node_base_interface());

        // 6. 创建发布者
        publisher_ = this->create_publisher<pc_msgs::msg::O3DMesh>(pub_m_topic, 10);

        RCLCPP_INFO(this->get_logger(),
            "[*] ReconstructionPoissonGeoPT node ready (clustering bypassed).\n"
            "    Ground topic     : %s\n"
            "    Non-ground topic : %s (%s)\n"
            "    Plane state      : %s\n"
            "    Buildings GeoJSON: %s (%zu priors)\n"
            "    Building mode    : %s (query_r=%.0fm, default_h=%.1fm)\n"
            "    PC hit filter    : %s (margin=%.1fm, min_pts=%d, min_dz=%.1fm)\n"
            "    Tower service    : %s (radius=%.1f km)\n"
            "    Sync slop        : %.3f s",
            sub_g_topic.c_str(),
            sub_ng_topic.c_str(), need_non_ground ? "enabled" : "disabled",
            sub_plane_state_topic_.c_str(),
            resolved_geojson_path_.c_str(), buildings_.size(),
            building_mesh_mode_.c_str(), building_query_radius_m_, default_building_height_,
            enable_pointcloud_hit_filter_ ? "enabled" : "disabled",
            pointcloud_hit_margin_m_, pointcloud_hit_min_pts_, pointcloud_hit_min_dz_,
            tower_query_service_.c_str(), tower_query_radius_km_,
            sync_slop_sec_);
    }

private:

    // ── 预加载离线 GeoJSON 建筑先验 ─────────────────────────────────────────
    void load_buildings_geojson() {
        resolved_geojson_path_ = buildings_geojson_path_;
        if (resolved_geojson_path_.empty() && !dataset_dir_.empty()) {
            resolved_geojson_path_ = (fs::path(dataset_dir_) / "overture_buildings.geojson").string();
        }
        if (resolved_geojson_path_.empty()) {
            RCLCPP_WARN(this->get_logger(),
                "[?] Both buildings_geojson_path and dataset_dir are empty; GeoJSON building generation skipped.");
            return;
        }
        if (!fs::exists(resolved_geojson_path_)) {
            RCLCPP_ERROR(this->get_logger(),
                "[!] GeoJSON file not found: %s; GeoJSON building generation skipped.",
                resolved_geojson_path_.c_str());
            return;
        }

        const auto t0 = std::chrono::high_resolution_clock::now();
        try {
            std::ifstream ifs(resolved_geojson_path_);
            if (!ifs.is_open()) {
                RCLCPP_ERROR(this->get_logger(),
                    "[!] Failed to open GeoJSON: %s", resolved_geojson_path_.c_str());
                return;
            }
            json fc;
            ifs >> fc;
            if (!fc.contains("features") || !fc["features"].is_array()) {
                RCLCPP_ERROR(this->get_logger(),
                    "[!] Invalid GeoJSON (missing features array): %s",
                    resolved_geojson_path_.c_str());
                return;
            }

            size_t known_h_count = 0;
            auto add_ring = [&](const json& ring_json, double known_h) {
                if (!ring_json.is_array() || ring_json.size() < 3) return;
                building_geo::BuildingPrior bp;
                bp.known_height_m = known_h;
                bp.min_lon = std::numeric_limits<double>::infinity();
                bp.max_lon = -std::numeric_limits<double>::infinity();
                bp.min_lat = std::numeric_limits<double>::infinity();
                bp.max_lat = -std::numeric_limits<double>::infinity();

                double sum_lon = 0.0;
                double sum_lat = 0.0;
                bp.ring_lonlat.reserve(ring_json.size());
                for (const auto& pt : ring_json) {
                    if (!pt.is_array() || pt.size() < 2) continue;
                    if (!pt[0].is_number() || !pt[1].is_number()) continue;
                    const double lon = pt[0].get<double>();
                    const double lat = pt[1].get<double>();
                    bp.ring_lonlat.emplace_back(lon, lat);
                    bp.min_lon = std::min(bp.min_lon, lon);
                    bp.max_lon = std::max(bp.max_lon, lon);
                    bp.min_lat = std::min(bp.min_lat, lat);
                    bp.max_lat = std::max(bp.max_lat, lat);
                    sum_lon += lon;
                    sum_lat += lat;
                }

                // 去掉末尾闭合重复点
                if (bp.ring_lonlat.size() >= 2 &&
                    (bp.ring_lonlat.front() - bp.ring_lonlat.back()).norm() < 1e-12) {
                    sum_lon -= bp.ring_lonlat.back().x();
                    sum_lat -= bp.ring_lonlat.back().y();
                    bp.ring_lonlat.pop_back();
                }

                if (bp.ring_lonlat.size() < 3) return;
                bp.center_lon = sum_lon / static_cast<double>(bp.ring_lonlat.size());
                bp.center_lat = sum_lat / static_cast<double>(bp.ring_lonlat.size());
                if (known_h > 0.0) ++known_h_count;
                buildings_.push_back(std::move(bp));
            };

            for (const auto& feat : fc["features"]) {
                if (!feat.contains("geometry") || feat["geometry"].is_null()) continue;
                const auto& geom = feat["geometry"];
                if (!geom.contains("type") || !geom.contains("coordinates")) continue;

                double known_h = -1.0;
                if (feat.contains("properties") && feat["properties"].is_object()) {
                    const auto& props = feat["properties"];
                    if (props.contains("height") && props["height"].is_number()) {
                        const double h = props["height"].get<double>();
                        if (h > 0.0) known_h = h;
                    } else if (props.contains("num_floors") && props["num_floors"].is_number()) {
                        const double fl = props["num_floors"].get<double>();
                        if (fl > 0.0) known_h = fl * floor_height_m_;
                    }
                }

                const std::string gtype = geom["type"].get<std::string>();
                const auto& coords = geom["coordinates"];
                if (gtype == "Polygon" && coords.is_array() && !coords.empty()) {
                    add_ring(coords[0], known_h);
                } else if (gtype == "MultiPolygon" && coords.is_array()) {
                    for (const auto& poly_coords : coords) {
                        if (poly_coords.is_array() && !poly_coords.empty()) {
                            add_ring(poly_coords[0], known_h);
                        }
                    }
                }
            }

            const double load_ms = std::chrono::duration<double, std::milli>(
                std::chrono::high_resolution_clock::now() - t0).count();
            RCLCPP_INFO(this->get_logger(),
                "[*] Loaded %zu GeoJSON building priors (%zu with height/floors) from %s in %.1f ms",
                buildings_.size(), known_h_count, resolved_geojson_path_.c_str(), load_ms);
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(),
                "[!] Exception parsing GeoJSON %s: %s",
                resolved_geojson_path_.c_str(), e.what());
            buildings_.clear();
        }
    }

    // ── 预加载高压塔模型 ──────────────────────────────────────────────────
    void load_tower_model() {
        if (tower_model_path_.empty()) {
            RCLCPP_WARN(this->get_logger(),
                "[?] tower_model_path is empty; power tower insertion will be skipped.");
            return;
        }
        if (!fs::exists(tower_model_path_)) {
            RCLCPP_ERROR(this->get_logger(),
                "[!] tower_model_path not found: %s", tower_model_path_.c_str());
            return;
        }

        try {
            tower_mesh_ = std::make_shared<open3d::geometry::TriangleMesh>();
            const bool ok = open3d::io::ReadTriangleMesh(tower_model_path_, *tower_mesh_);
            if (!ok || tower_mesh_->vertices_.empty()) {
                RCLCPP_WARN(this->get_logger(),
                    "[?] ReadTriangleMesh failed or empty; trying point cloud + ConvexHull...");
                auto pcd = open3d::io::CreatePointCloudFromFile(tower_model_path_);
                if (!pcd || pcd->points_.empty()) {
                    RCLCPP_ERROR(this->get_logger(),
                        "[!] Cannot read tower model as TriangleMesh or PointCloud: %s",
                        tower_model_path_.c_str());
                    tower_mesh_ = nullptr;
                    return;
                }
                auto [hull, unused_idx] = pcd->ComputeConvexHull();
                (void)unused_idx;
                tower_mesh_ = hull;
            }

            if (std::abs(tower_model_scale_ - 1.0) > 1e-9) {
                tower_mesh_->Scale(tower_model_scale_, tower_mesh_->GetCenter());
            }

            const Eigen::Vector3d raw_center = tower_mesh_->GetCenter();
            tower_mesh_->Translate(-raw_center);
            tower_mesh_->Rotate(tower_rotation_, Eigen::Vector3d::Zero());

            const Eigen::Vector3d min_bound = tower_mesh_->GetMinBound();
            const Eigen::Vector3d cur_center = tower_mesh_->GetCenter();
            tower_mesh_->Translate(Eigen::Vector3d(-cur_center.x(), -cur_center.y(), -min_bound.z()));

            tower_mesh_->PaintUniformColor(tower_color_);
            tower_mesh_->ComputeVertexNormals();

            tower_model_loaded_ = true;
            RCLCPP_INFO(this->get_logger(),
                "[*] Tower model loaded: %s (%zu vertices, %zu triangles)",
                tower_model_path_.c_str(),
                tower_mesh_->vertices_.size(),
                tower_mesh_->triangles_.size());
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(),
                "[!] Exception while loading tower model: %s", e.what());
            tower_mesh_ = nullptr;
        }
    }

    // ── 同步回调入口 ──────────────────────────────────────────────────────
    void sync2_callback(
        const pc_msgs::msg::O3DPointCloud::ConstSharedPtr& ground_msg,
        const pc_msgs::msg::PlaneState::ConstSharedPtr& plane_state_msg)
    {
        process_frame(ground_msg, nullptr, plane_state_msg);
    }

    void sync3_callback(
        const pc_msgs::msg::O3DPointCloud::ConstSharedPtr& ground_msg,
        const pc_msgs::msg::O3DPointCloud::ConstSharedPtr& non_ground_msg,
        const pc_msgs::msg::PlaneState::ConstSharedPtr& plane_state_msg)
    {
        process_frame(ground_msg, non_ground_msg, plane_state_msg);
    }

    // ── 主帧处理流程：地面重建 → GeoJSON 建筑白模 → 高压塔 → 保存/发布 ─────
    void process_frame(
        const pc_msgs::msg::O3DPointCloud::ConstSharedPtr& ground_msg,
        const pc_msgs::msg::O3DPointCloud::ConstSharedPtr& non_ground_msg,
        const pc_msgs::msg::PlaneState::ConstSharedPtr& plane_state_msg)
    {
        const auto start_time = std::chrono::high_resolution_clock::now();

        const size_t ground_points_count = ground_msg->points.size() / 3;

        auto combined_mesh     = std::make_shared<open3d::geometry::TriangleMesh>();
        auto architecture_mesh = std::make_shared<open3d::geometry::TriangleMesh>();
        std::shared_ptr<open3d::geometry::TriangleMesh> final_terrain_mesh = nullptr;
        std::shared_ptr<open3d::geometry::PointCloud> ground_pcd = nullptr;

        // ─── 阶段 1：地面 Poisson 重建 ────────────────────────────────────
        if (ground_points_count > 0) {
            ground_pcd = std::make_shared<open3d::geometry::PointCloud>();
            ground_pcd->points_.reserve(ground_points_count);
            for (size_t i = 0; i < ground_points_count; ++i) {
                ground_pcd->points_.emplace_back(
                    static_cast<double>(ground_msg->points[i * 3 + 0]),
                    static_cast<double>(ground_msg->points[i * 3 + 1]),
                    static_cast<double>(ground_msg->points[i * 3 + 2]));
            }

            try {
                ground_pcd->EstimateNormals(
                    open3d::geometry::KDTreeSearchParamHybrid(normal_radius_, normal_max_nn_));
                ground_pcd->OrientNormalsToAlignWithDirection(Eigen::Vector3d(0.0, 0.0, 1.0));

                auto poisson_result = open3d::geometry::TriangleMesh::CreateFromPointCloudPoisson(
                    *ground_pcd, poisson_depth_, 0, 1.1, true, -1);
                auto terrain_mesh = std::get<0>(poisson_result);
                auto densities    = std::get<1>(poisson_result);

                if (!densities.empty() && density_quantile_ > 0.0) {
                    std::vector<double> sorted_d = densities;
                    std::sort(sorted_d.begin(), sorted_d.end());
                    size_t q_idx = static_cast<size_t>(
                        std::floor(sorted_d.size() * density_quantile_));
                    if (q_idx >= sorted_d.size()) q_idx = sorted_d.size() - 1;
                    const double thr = sorted_d[q_idx];
                    std::vector<bool> to_remove(densities.size());
                    for (size_t i = 0; i < densities.size(); ++i) {
                        to_remove[i] = (densities[i] < thr);
                    }
                    terrain_mesh->RemoveVerticesByMask(to_remove);
                }

                auto bbox = ground_pcd->GetAxisAlignedBoundingBox();
                terrain_mesh = terrain_mesh->Crop(bbox);
                terrain_mesh->ComputeVertexNormals();
                terrain_mesh->PaintUniformColor(Eigen::Vector3d(0.9, 0.9, 0.9));

                *combined_mesh += *terrain_mesh;
                final_terrain_mesh = terrain_mesh;
            } catch (const std::exception& e) {
                RCLCPP_WARN(this->get_logger(),
                    "[!] Ground Poisson Reconstruction failed: %s", e.what());
            }
        }

        // 构建 2D 地形高程网格索引（供建筑物与高压塔防穿模贴地使用）
        const double poisson_ms = std::chrono::duration<double, std::milli>(
            std::chrono::high_resolution_clock::now() - start_time).count();

        reconstruction::TerrainHeightGrid terrain_grid;
        if (final_terrain_mesh) {
            terrain_grid.build(final_terrain_mesh);
        }

        // ─── 阶段 2：基于离线 GeoJSON 先验生成建筑物白模 ───────────────────
        const auto t_bld0 = std::chrono::high_resolution_clock::now();
        const geo::LocalFrameProjector projector(
            plane_state_msg->latitude,
            plane_state_msg->longitude,
            plane_state_msg->altitude,
            plane_state_msg->course);

        const size_t built_count = build_geojson_buildings(
            architecture_mesh, projector, terrain_grid, ground_pcd, non_ground_msg);

        if (!architecture_mesh->vertices_.empty()) {
            *combined_mesh += *architecture_mesh;
        }
        const double bld_ms = std::chrono::duration<double, std::milli>(
            std::chrono::high_resolution_clock::now() - t_bld0).count();

        // ─── 阶段 3：高压塔白模插入 ────────────────────────────────────────
        insert_power_towers(combined_mesh, projector, plane_state_msg, terrain_grid, ground_pcd);

        // ─── 阶段 4：本地文件保存 ─────────────────────────────────────────
        if (!data_saved_dir_.empty()) {
            const std::string ts = std::to_string(ground_msg->header.stamp.sec) + "_" +
                                   std::to_string(ground_msg->header.stamp.nanosec);
            if (enable_terrain_mesh_saving_ && final_terrain_mesh &&
                !final_terrain_mesh->vertices_.empty()) {
                open3d::io::WriteTriangleMesh(
                    data_saved_dir_ + "terrain_" + ts + ".ply", *final_terrain_mesh);
            }
            if (enable_architecture_mesh_saving_ && !architecture_mesh->vertices_.empty()) {
                open3d::io::WriteTriangleMesh(
                    data_saved_dir_ + "architecture_" + ts + ".ply", *architecture_mesh);
            }
            if (enable_combined_mesh_saving_ && !combined_mesh->vertices_.empty()) {
                open3d::io::WriteTriangleMesh(
                    data_saved_dir_ + "combined_" + ts + ".ply", *combined_mesh);
            }
        }

        // ─── 阶段 5：序列化并发布（与 obb_pt 节点完全一致）──────────────────
        if (combined_mesh->vertices_.empty()) {
            RCLCPP_WARN(this->get_logger(), "[?] No valid mesh generated. Skipped publish.");
            return;
        }

        auto out_msg = pc_msgs::msg::O3DMesh();
        out_msg.header = ground_msg->header;

        out_msg.vertices.reserve(combined_mesh->vertices_.size() * 3);
        for (const auto& v : combined_mesh->vertices_) {
            out_msg.vertices.push_back(static_cast<float>(v.x()));
            out_msg.vertices.push_back(static_cast<float>(v.y()));
            out_msg.vertices.push_back(static_cast<float>(v.z()));
        }

        out_msg.triangles.reserve(combined_mesh->triangles_.size() * 3);
        for (const auto& t : combined_mesh->triangles_) {
            out_msg.triangles.push_back(t.x());
            out_msg.triangles.push_back(t.y());
            out_msg.triangles.push_back(t.z());
        }

        if (combined_mesh->HasVertexNormals()) {
            out_msg.vertex_normals.reserve(combined_mesh->vertex_normals_.size() * 3);
            for (const auto& n : combined_mesh->vertex_normals_) {
                out_msg.vertex_normals.push_back(static_cast<float>(n.x()));
                out_msg.vertex_normals.push_back(static_cast<float>(n.y()));
                out_msg.vertex_normals.push_back(static_cast<float>(n.z()));
            }
        }

        if (combined_mesh->HasVertexColors()) {
            out_msg.vertex_colors.reserve(combined_mesh->vertex_colors_.size() * 3);
            for (const auto& c : combined_mesh->vertex_colors_) {
                out_msg.vertex_colors.push_back(static_cast<float>(c.x()));
                out_msg.vertex_colors.push_back(static_cast<float>(c.y()));
                out_msg.vertex_colors.push_back(static_cast<float>(c.z()));
            }
        }

        publisher_->publish(out_msg);

        const double elapsed_ms = std::chrono::duration<double, std::milli>(
            std::chrono::high_resolution_clock::now() - start_time).count();

        static size_t r_frame_seq = 0;
        ++r_frame_seq;
        RCLCPP_INFO(this->get_logger(),
            "[STAGE-DONE] reconstruction: Frame %zu processed | Vertices: %zu, Triangles: %zu | Buildings: %zu | Poisson: %.1f ms | Bld: %.1f ms | Time: %.2f ms",
            r_frame_seq, out_msg.vertices.size() / 3, out_msg.triangles.size() / 3,
            built_count, poisson_ms, bld_ms, elapsed_ms);
    }

    // ── GeoJSON 建筑投影、点云命中过滤、地形贴地与白模生成 ────────────────
    size_t build_geojson_buildings(
        const std::shared_ptr<open3d::geometry::TriangleMesh>& architecture_mesh,
        const geo::LocalFrameProjector& projector,
        const reconstruction::TerrainHeightGrid& terrain_grid,
        const std::shared_ptr<open3d::geometry::PointCloud>& ground_pcd,
        const pc_msgs::msg::O3DPointCloud::ConstSharedPtr& non_ground_msg)
    {
        if (buildings_.empty()) {
            return 0;
        }

        // 若启用了点云命中过滤或高度估算，构建本帧 O(N) 扁平 CSR 2D 网格索引
        building_geo::NonGroundHeightIndex ng_index;
        const bool need_ng_index = use_nonground_height_est_ || enable_pointcloud_hit_filter_;
        if (need_ng_index && non_ground_msg && !non_ground_msg->points.empty()) {
            ng_index.build(non_ground_msg, 10.0);
        }
        if (enable_pointcloud_hit_filter_ && !ng_index.valid()) {
            return 0;
        }

        // WGS-84 粗筛选窗口（将局部搜索半径换算为经纬度余量）
        const double cos_lat = std::max(0.1, std::cos(geo::deg2rad(projector.ref_lat_deg())));
        const double d_lat = building_query_radius_m_ / 110574.0;
        const double d_lon = building_query_radius_m_ / (111320.0 * cos_lat);
        const double q_min_lon = projector.ref_lon_deg() - d_lon;
        const double q_max_lon = projector.ref_lon_deg() + d_lon;
        const double q_min_lat = projector.ref_lat_deg() - d_lat;
        const double q_max_lat = projector.ref_lat_deg() + d_lat;
        const double max_r_sq = building_query_radius_m_ * building_query_radius_m_;

        const Eigen::Vector3d roof_color = building_color_;
        const Eigen::Vector3d wall_color = 0.88 * building_color_;
        const Eigen::Vector3d floor_color = 0.80 * building_color_;

        const bool use_obb_mode = (building_mesh_mode_ == "obb");
        const bool same_margin =
            std::abs(pointcloud_hit_margin_m_ - nonground_height_margin_m_) < 1e-6;
        const int hit_min_pts = std::max(pointcloud_hit_min_pts_, 1);

        std::vector<Eigen::Vector2d> raw_ring;
        std::vector<double> scratch_zs;
        scratch_zs.reserve(128);
        size_t built_count = 0;

        for (const auto& b : buildings_) {
            if (b.max_lon < q_min_lon || b.min_lon > q_max_lon ||
                b.max_lat < q_min_lat || b.min_lat > q_max_lat) {
                continue;
            }

            // 1. 先检查建筑中心是否在本帧距离范围内
            const Eigen::Vector3d c_local = projector.gps_to_local(b.center_lat, b.center_lon, 0.0);
            if ((c_local.x() * c_local.x() + c_local.y() * c_local.y()) > max_r_sq) {
                continue;
            }

            // 2. 将外轮廓投影到局部雷达 XY 平面并统计原始 AABB
            raw_ring.clear();
            raw_ring.reserve(b.ring_lonlat.size());
            double raw_min_x = std::numeric_limits<double>::infinity();
            double raw_max_x = -std::numeric_limits<double>::infinity();
            double raw_min_y = std::numeric_limits<double>::infinity();
            double raw_max_y = -std::numeric_limits<double>::infinity();
            for (const auto& ll : b.ring_lonlat) {
                const Eigen::Vector3d p_local = projector.gps_to_local(ll.y(), ll.x(), 0.0);
                raw_ring.emplace_back(p_local.x(), p_local.y());
                raw_min_x = std::min(raw_min_x, p_local.x());
                raw_max_x = std::max(raw_max_x, p_local.x());
                raw_min_y = std::min(raw_min_y, p_local.y());
                raw_max_y = std::max(raw_max_y, p_local.y());
            }

            // 3. 提前用 CSR 网格 AABB 占据判定快速剔除未命中区域
            if (enable_pointcloud_hit_filter_ &&
                !ng_index.has_any_point_in_aabb(
                    raw_min_x - pointcloud_hit_margin_m_,
                    raw_max_x + pointcloud_hit_margin_m_,
                    raw_min_y - pointcloud_hit_margin_m_,
                    raw_max_y + pointcloud_hit_margin_m_)) {
                continue;
            }

            std::vector<Eigen::Vector2d> clean_ring =
                building_geo::clean_and_orient_ccw(raw_ring, min_building_area_m2_);
            if (clean_ring.size() < 3) {
                continue;
            }

            double min_x = std::numeric_limits<double>::infinity();
            double max_x = -std::numeric_limits<double>::infinity();
            double min_y = std::numeric_limits<double>::infinity();
            double max_y = -std::numeric_limits<double>::infinity();
            double sum_x = 0.0;
            double sum_y = 0.0;
            for (const auto& p : clean_ring) {
                min_x = std::min(min_x, p.x());
                max_x = std::max(max_x, p.x());
                min_y = std::min(min_y, p.y());
                max_y = std::max(max_y, p.y());
                sum_x += p.x();
                sum_y += p.y();
            }
            const double cx = sum_x / static_cast<double>(clean_ring.size());
            const double cy = sum_y / static_cast<double>(clean_ring.size());

            // 4. 先查中心点地面高程（中心未命中时回退检查轮廓顶点），获取基准 z_ground_init
            bool has_ground = false;
            double z_ground_min = std::numeric_limits<double>::infinity();
            double z_ground_max = -std::numeric_limits<double>::infinity();
            size_t first_hit_vertex = clean_ring.size();

            if (terrain_grid.valid()) {
                auto gz_center = terrain_grid.get_height(cx, cy, building_ground_search_radius_);
                if (gz_center.has_value()) {
                    z_ground_min = *gz_center;
                    z_ground_max = *gz_center;
                    has_ground = true;
                } else {
                    for (size_t vi = 0; vi < clean_ring.size(); ++vi) {
                        auto gz = terrain_grid.get_height(
                            clean_ring[vi].x(), clean_ring[vi].y(), building_ground_search_radius_);
                        if (gz.has_value()) {
                            z_ground_min = *gz;
                            z_ground_max = *gz;
                            has_ground = true;
                            first_hit_vertex = vi;
                            break;
                        }
                    }
                }
                if (!has_ground) {
                    continue;
                }
            } else {
                if (cy < 0.0) continue;
                auto gz = get_ground_height_at(
                    cx, cy, terrain_grid, ground_pcd, building_ground_search_radius_);
                if (!gz.has_value()) continue;
                z_ground_min = *gz;
                z_ground_max = *gz;
                has_ground = true;
            }

            const double z_ground_init = z_ground_max;

            // 5. 点云命中过滤 +（同距条件下）复用命中点集计算高度估算
            std::optional<double> est_p90_z;
            if (enable_pointcloud_hit_filter_) {
                const bool compute_p90_now =
                    use_nonground_height_est_ && (b.known_height_m <= 0.0) && same_margin;
                const auto qres = ng_index.query_building(
                    clean_ring,
                    min_x, max_x, min_y, max_y,
                    z_ground_init,
                    pointcloud_hit_margin_m_,
                    pointcloud_hit_min_dz_,
                    nonground_height_min_pts_,
                    compute_p90_now,
                    scratch_zs);
                if (qres.hit_count < static_cast<size_t>(hit_min_pts)) {
                    continue;
                }
                est_p90_z = qres.p90_z;
            }

            // 6. 仅对通过筛选的保留建筑采样轮廓全部顶点，获取坡面最小/最大贴地高程
            if (terrain_grid.valid()) {
                for (size_t vi = 0; vi < clean_ring.size(); ++vi) {
                    if (vi == first_hit_vertex) continue;
                    auto gz = terrain_grid.get_height(
                        clean_ring[vi].x(), clean_ring[vi].y(), building_ground_search_radius_);
                    if (gz.has_value()) {
                        z_ground_min = std::min(z_ground_min, *gz);
                        z_ground_max = std::max(z_ground_max, *gz);
                    }
                }
            }

            // 7. 确定建筑高度：GeoJSON 先验高度/楼层 → 非地面点云估算 → 默认高度
            double height_m = default_building_height_;
            if (b.known_height_m > 0.0) {
                height_m = b.known_height_m;
            } else if (use_nonground_height_est_ && ng_index.valid()) {
                if (enable_pointcloud_hit_filter_ && same_margin) {
                    if (est_p90_z.has_value()) {
                        const double dz = *est_p90_z - z_ground_max;
                        if (dz >= min_building_height_) {
                            height_m = dz;
                        }
                    }
                } else {
                    const auto qres = ng_index.query_building(
                        clean_ring,
                        min_x, max_x, min_y, max_y,
                        z_ground_max,
                        nonground_height_margin_m_,
                        2.0,
                        nonground_height_min_pts_,
                        true,
                        scratch_zs);
                    if (qres.p90_z.has_value()) {
                        const double dz = *qres.p90_z - z_ground_max;
                        if (dz >= min_building_height_) {
                            height_m = dz;
                        }
                    }
                }
            }
            height_m = std::clamp(height_m, min_building_height_, max_building_height_);

            const double z_bottom = z_ground_min;
            const double z_top = z_ground_max + height_m;

            if (use_obb_mode) {
                const auto obb_ring = building_geo::compute_min_area_obb_corners(clean_ring);
                if (obb_ring.size() < 3) continue;
                building_geo::append_extruded_polygon_mesh(
                    *architecture_mesh, obb_ring, z_bottom, z_top,
                    roof_color, wall_color, floor_color, true);
            } else {
                building_geo::append_extruded_polygon_mesh(
                    *architecture_mesh, clean_ring, z_bottom, z_top,
                    roof_color, wall_color, floor_color, true);
            }
            ++built_count;
        }

        return built_count;
    }

    // ── 从地面模型获取指定 (target_x, target_y) 处的地面高度 ─────────────
    std::optional<double> get_ground_height_at(
        double target_x, double target_y,
        const reconstruction::TerrainHeightGrid& terrain_grid,
        const std::shared_ptr<open3d::geometry::PointCloud>& ground_pcd,
        double max_dist_threshold) const
    {
        if (terrain_grid.valid()) {
            return terrain_grid.get_height(target_x, target_y, max_dist_threshold);
        }

        if (ground_pcd && !ground_pcd->points_.empty()) {
            const double max_dist_sq = max_dist_threshold * max_dist_threshold;
            double min_dist_sq = std::numeric_limits<double>::infinity();
            double closest_z = 0.0;
            bool found = false;

            for (const auto& pt : ground_pcd->points_) {
                const double dx = pt.x() - target_x;
                const double dy = pt.y() - target_y;
                const double d2 = dx * dx + dy * dy;
                if (d2 < min_dist_sq && d2 <= max_dist_sq) {
                    min_dist_sq = d2;
                    closest_z = pt.z();
                    found = true;
                }
            }
            if (found) {
                return closest_z;
            }
        }

        return std::nullopt;
    }

    // ── 高压塔插入：查询 Service → GPS→局部坐标 → 插入模型 ────────────────
    void insert_power_towers(
        std::shared_ptr<open3d::geometry::TriangleMesh>& combined_mesh,
        const geo::LocalFrameProjector& projector,
        const pc_msgs::msg::PlaneState::ConstSharedPtr& plane_state,
        const reconstruction::TerrainHeightGrid& terrain_grid,
        const std::shared_ptr<open3d::geometry::PointCloud>& ground_pcd)
    {
        if (!tower_model_loaded_ || !tower_mesh_) {
            return;
        }

        if (!plane_state) {
            RCLCPP_DEBUG(this->get_logger(),
                "[~] Plane state is null in this sync frame; skipping tower insertion.");
            return;
        }

        if (!tower_client_->service_is_ready()) {
            RCLCPP_DEBUG(this->get_logger(),
                "[~] Tower query service not ready; skipping tower insertion.");
            return;
        }

        auto request = std::make_shared<pc_msgs::srv::QueryNearbyTowers::Request>();
        request->latitude  = plane_state->latitude;
        request->longitude = plane_state->longitude;
        request->radius_km = tower_query_radius_km_;

        auto future = tower_client_->async_send_request(request);
        const auto wait_result = srv_executor_.spin_until_future_complete(
            future, std::chrono::milliseconds(500));

        if (wait_result != rclcpp::FutureReturnCode::SUCCESS) {
            RCLCPP_WARN(this->get_logger(),
                "[?] Tower query service call timed out or failed; skipping insertion.");
            return;
        }

        auto response = future.get();
        if (!response->success || response->latitudes.empty()) {
            RCLCPP_DEBUG(this->get_logger(),
                "[~] No nearby towers found (%s).", response->message.c_str());
            return;
        }

        const size_t n_towers = response->latitudes.size();
        size_t inserted_count = 0;

        for (size_t i = 0; i < n_towers; ++i) {
            Eigen::Vector3d target_pos = projector.gps_to_local(
                response->latitudes[i], response->longitudes[i], response->altitudes[i]);

            if (use_estimated_powertower_z_) {
                auto ground_z = get_ground_height_at(
                    target_pos.x(), target_pos.y(),
                    terrain_grid, ground_pcd, tower_ground_search_radius_);
                if (!ground_z.has_value()) {
                    continue;
                }
                target_pos.z() = *ground_z;
            }

            auto tower_instance = std::make_shared<open3d::geometry::TriangleMesh>(*tower_mesh_);
            tower_instance->Translate(target_pos);

            *combined_mesh += *tower_instance;
            ++inserted_count;
        }

        if (inserted_count > 0) {
            RCLCPP_INFO(this->get_logger(),
                "[*] Inserting %zu power tower model(s) into the scene (queried %zu).",
                inserted_count, n_towers);
        }
    }

    // ── 泊松地面重建参数 ──────────────────────────────────────────────────
    int    poisson_depth_;
    double normal_radius_;
    int    normal_max_nn_;
    double density_quantile_;

    // ── GeoJSON 建筑先验参数 ──────────────────────────────────────────────
    std::string dataset_dir_;
    std::string buildings_geojson_path_;
    std::string resolved_geojson_path_;
    std::string building_mesh_mode_;
    double      building_query_radius_m_;
    double      building_ground_search_radius_;
    double      min_building_area_m2_;
    double      floor_height_m_;
    double      default_building_height_;
    double      min_building_height_;
    double      max_building_height_;
    bool        use_nonground_height_est_{true};
    double      nonground_height_margin_m_;
    int         nonground_height_min_pts_;
    bool        enable_pointcloud_hit_filter_{true};
    double      pointcloud_hit_margin_m_{3.0};
    int         pointcloud_hit_min_pts_{5};
    double      pointcloud_hit_min_dz_{2.0};
    Eigen::Vector3d building_color_{0.9, 0.9, 0.9};

    std::vector<building_geo::BuildingPrior> buildings_;

    // ── 文件保存参数 ──────────────────────────────────────────────────────
    std::string data_saved_dir_;
    bool enable_terrain_mesh_saving_;
    bool enable_architecture_mesh_saving_;
    bool enable_combined_mesh_saving_;

    // ── 载机状态与高压塔参数 ──────────────────────────────────────────────
    std::string sub_plane_state_topic_;
    std::string tower_query_service_;
    double      tower_query_radius_km_;
    double      sync_slop_sec_;
    bool        use_estimated_powertower_z_{true};
    double      tower_ground_search_radius_{25.0};
    std::string tower_model_path_;
    double      tower_model_scale_;
    Eigen::Matrix3d tower_rotation_;
    Eigen::Vector3d tower_color_;

    std::shared_ptr<open3d::geometry::TriangleMesh> tower_mesh_{nullptr};
    bool tower_model_loaded_{false};

    // ── ROS 2 订阅/同步/服务/发布对象 ─────────────────────────────────────
    message_filters::Subscriber<pc_msgs::msg::O3DPointCloud> ground_sub_;
    message_filters::Subscriber<pc_msgs::msg::O3DPointCloud> non_ground_sub_;
    message_filters::Subscriber<pc_msgs::msg::PlaneState>    plane_state_sub_;
    std::shared_ptr<message_filters::Synchronizer<SyncPolicy2>> sync2_;
    std::shared_ptr<message_filters::Synchronizer<SyncPolicy3>> sync3_;

    rclcpp::CallbackGroup::SharedPtr          srv_cbg_;
    rclcpp::executors::SingleThreadedExecutor srv_executor_;

    rclcpp::Client<pc_msgs::srv::QueryNearbyTowers>::SharedPtr tower_client_;
    rclcpp::Publisher<pc_msgs::msg::O3DMesh>::SharedPtr        publisher_;
};

// ─────────────────────────────────────────────────────────────────────────────
// main
// ─────────────────────────────────────────────────────────────────────────────
int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ReconstructionPoissonGeoPTNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
