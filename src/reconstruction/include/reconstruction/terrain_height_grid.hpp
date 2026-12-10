#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <vector>

#include <Eigen/Core>
#include "open3d/Open3D.h"

namespace reconstruction {

/**
 * @brief 2D 均匀网格空间索引，用于从泊松重建地形三角网格快速查询任意 (x, y) 处的地面高程。
 *
 * 查询策略：
 * 1. 先检查 (x, y) 所属网格单元中注册的三角面片，做 2D 重心坐标包含测试与高程插值；
 * 2. 若未落入任何三角面片且 max_fallback_dist > 0，在半径容差覆盖的网格单元内检索
 *    最近 4 个地形顶点做反距离加权 (IDW) 高程插值；
 * 3. 超出整体包围盒容差范围时返回 std::nullopt。
 */
class TerrainHeightGrid {
public:
    TerrainHeightGrid() = default;

    void build(
        const std::shared_ptr<open3d::geometry::TriangleMesh>& terrain_mesh,
        int grid_nx = 128,
        int grid_ny = 128)
    {
        valid_ = false;
        tris_.clear();
        vertices_.clear();
        cell_triangles_.clear();
        cell_vertices_.clear();

        if (!terrain_mesh || terrain_mesh->vertices_.empty() || terrain_mesh->triangles_.empty()) {
            return;
        }

        grid_nx_ = std::max(grid_nx, 1);
        grid_ny_ = std::max(grid_ny, 1);
        vertices_ = terrain_mesh->vertices_;

        min_x_ = std::numeric_limits<double>::infinity();
        max_x_ = -std::numeric_limits<double>::infinity();
        min_y_ = std::numeric_limits<double>::infinity();
        max_y_ = -std::numeric_limits<double>::infinity();

        for (const auto& v : vertices_) {
            min_x_ = std::min(min_x_, v.x());
            max_x_ = std::max(max_x_, v.x());
            min_y_ = std::min(min_y_, v.y());
            max_y_ = std::max(max_y_, v.y());
        }

        const double span_x = std::max(max_x_ - min_x_, 1.0);
        const double span_y = std::max(max_y_ - min_y_, 1.0);
        cell_dx_ = span_x / static_cast<double>(grid_nx_);
        cell_dy_ = span_y / static_cast<double>(grid_ny_);

        const size_t num_cells = static_cast<size_t>(grid_nx_) * static_cast<size_t>(grid_ny_);
        cell_triangles_.resize(num_cells);
        cell_vertices_.resize(num_cells);

        // 注册三角面片到其 2D AABB 覆盖的所有网格单元
        tris_.reserve(terrain_mesh->triangles_.size());
        for (const auto& tri : terrain_mesh->triangles_) {
            const Eigen::Vector3d& A = vertices_[static_cast<size_t>(tri.x())];
            const Eigen::Vector3d& B = vertices_[static_cast<size_t>(tri.y())];
            const Eigen::Vector3d& C = vertices_[static_cast<size_t>(tri.z())];

            const double denom = (B.y() - C.y()) * (A.x() - C.x()) + (C.x() - B.x()) * (A.y() - C.y());
            if (std::abs(denom) <= 1e-9) {
                continue;
            }

            TriCache tc;
            tc.A = A;
            tc.B = B;
            tc.C = C;
            tc.min_x = std::min({A.x(), B.x(), C.x()});
            tc.max_x = std::max({A.x(), B.x(), C.x()});
            tc.min_y = std::min({A.y(), B.y(), C.y()});
            tc.max_y = std::max({A.y(), B.y(), C.y()});
            tc.denom = denom;

            const size_t tri_idx = tris_.size();
            tris_.push_back(tc);

            const int gx_min = clamp_x(tc.min_x - 1e-3);
            const int gx_max = clamp_x(tc.max_x + 1e-3);
            const int gy_min = clamp_y(tc.min_y - 1e-3);
            const int gy_max = clamp_y(tc.max_y + 1e-3);

            for (int cy = gy_min; cy <= gy_max; ++cy) {
                for (int cx = gx_min; cx <= gx_max; ++cx) {
                    cell_triangles_[static_cast<size_t>(cy) * grid_nx_ + cx].push_back(tri_idx);
                }
            }
        }

        // 注册顶点用于容差范围内的快速 IDW 回退
        for (size_t i = 0; i < vertices_.size(); ++i) {
            const int cx = clamp_x(vertices_[i].x());
            const int cy = clamp_y(vertices_[i].y());
            cell_vertices_[static_cast<size_t>(cy) * grid_nx_ + cx].push_back(i);
        }

        valid_ = !tris_.empty();
    }

    bool valid() const { return valid_; }

    std::optional<double> get_height(double target_x, double target_y, double max_fallback_dist = 25.0) const {
        if (!valid_) {
            return std::nullopt;
        }

        // 1. 整体 2D AABB + 容差粗筛
        if (target_x < min_x_ - max_fallback_dist || target_x > max_x_ + max_fallback_dist ||
            target_y < min_y_ - max_fallback_dist || target_y > max_y_ + max_fallback_dist) {
            return std::nullopt;
        }

        // 2. 精确三角形包含判定与重心坐标插值
        if (target_x >= min_x_ - 1e-3 && target_x <= max_x_ + 1e-3 &&
            target_y >= min_y_ - 1e-3 && target_y <= max_y_ + 1e-3) {
            const int cx = clamp_x(target_x);
            const int cy = clamp_y(target_y);
            const auto& tri_list = cell_triangles_[static_cast<size_t>(cy) * grid_nx_ + cx];

            bool hit = false;
            double best_z = -std::numeric_limits<double>::infinity();

            for (size_t tri_idx : tri_list) {
                const auto& tc = tris_[tri_idx];
                if (target_x < tc.min_x - 1e-3 || target_x > tc.max_x + 1e-3 ||
                    target_y < tc.min_y - 1e-3 || target_y > tc.max_y + 1e-3) {
                    continue;
                }

                const double wA = ((tc.B.y() - tc.C.y()) * (target_x - tc.C.x())
                                 + (tc.C.x() - tc.B.x()) * (target_y - tc.C.y())) / tc.denom;
                const double wB = ((tc.C.y() - tc.A.y()) * (target_x - tc.C.x())
                                 + (tc.A.x() - tc.C.x()) * (target_y - tc.C.y())) / tc.denom;
                const double wC = 1.0 - wA - wB;

                if (wA >= -1e-4 && wB >= -1e-4 && wC >= -1e-4) {
                    const double z = wA * tc.A.z() + wB * tc.B.z() + wC * tc.C.z();
                    if (!hit || z > best_z) {
                        best_z = z;
                        hit = true;
                    }
                }
            }

            if (hit) {
                return best_z;
            }
        }

        // 3. 未命中三角面片时，在 max_fallback_dist 容差内做最近 4 顶点 IDW 插值
        if (max_fallback_dist <= 0.0) {
            return std::nullopt;
        }

        const double max_dist_sq = max_fallback_dist * max_fallback_dist;
        const int gx_min = clamp_x(target_x - max_fallback_dist);
        const int gx_max = clamp_x(target_x + max_fallback_dist);
        const int gy_min = clamp_y(target_y - max_fallback_dist);
        const int gy_max = clamp_y(target_y + max_fallback_dist);

        struct Neighbor {
            double dist_sq;
            double z;
        };
        Neighbor nearest[4];
        int nearest_count = 0;

        for (int cy = gy_min; cy <= gy_max; ++cy) {
            for (int cx = gx_min; cx <= gx_max; ++cx) {
                const auto& v_list = cell_vertices_[static_cast<size_t>(cy) * grid_nx_ + cx];
                for (size_t v_idx : v_list) {
                    const auto& v = vertices_[v_idx];
                    const double dx = v.x() - target_x;
                    const double dy = v.y() - target_y;
                    const double d2 = dx * dx + dy * dy;
                    if (d2 > max_dist_sq) {
                        continue;
                    }

                    if (nearest_count < 4) {
                        nearest[nearest_count++] = {d2, v.z()};
                        if (nearest_count == 4) {
                            std::sort(nearest, nearest + 4, [](const Neighbor& a, const Neighbor& b) {
                                return a.dist_sq < b.dist_sq;
                            });
                        }
                    } else if (d2 < nearest[3].dist_sq) {
                        nearest[3] = {d2, v.z()};
                        std::sort(nearest, nearest + 4, [](const Neighbor& a, const Neighbor& b) {
                            return a.dist_sq < b.dist_sq;
                        });
                    }
                }
            }
        }

        if (nearest_count == 0) {
            return std::nullopt;
        }

        if (nearest_count < 4) {
            std::sort(nearest, nearest + nearest_count, [](const Neighbor& a, const Neighbor& b) {
                return a.dist_sq < b.dist_sq;
            });
        }

        if (nearest[0].dist_sq < 1e-4) {
            return nearest[0].z;
        }

        double weight_sum = 0.0;
        double z_weighted = 0.0;
        for (int i = 0; i < nearest_count; ++i) {
            const double w = 1.0 / (nearest[i].dist_sq + 1e-6);
            weight_sum += w;
            z_weighted += w * nearest[i].z;
        }
        return z_weighted / weight_sum;
    }

private:
    struct TriCache {
        Eigen::Vector3d A;
        Eigen::Vector3d B;
        Eigen::Vector3d C;
        double min_x{0.0};
        double max_x{0.0};
        double min_y{0.0};
        double max_y{0.0};
        double denom{0.0};
    };

    int clamp_x(double x) const {
        const int gx = static_cast<int>(std::floor((x - min_x_) / cell_dx_));
        return std::clamp(gx, 0, grid_nx_ - 1);
    }

    int clamp_y(double y) const {
        const int gy = static_cast<int>(std::floor((y - min_y_) / cell_dy_));
        return std::clamp(gy, 0, grid_ny_ - 1);
    }

    bool valid_{false};
    int grid_nx_{128};
    int grid_ny_{128};
    double min_x_{0.0};
    double max_x_{0.0};
    double min_y_{0.0};
    double max_y_{0.0};
    double cell_dx_{1.0};
    double cell_dy_{1.0};

    std::vector<TriCache> tris_;
    std::vector<Eigen::Vector3d> vertices_;
    std::vector<std::vector<size_t>> cell_triangles_;
    std::vector<std::vector<size_t>> cell_vertices_;
};

/**
 * @brief 使用地形高程网格对单个聚类簇内的地面以下点进行过滤，保留高于地面净空阈值的点索引。
 */
inline std::vector<size_t> filter_cluster_above_terrain(
    const open3d::geometry::PointCloud& pcd,
    const std::vector<size_t>& cluster_indices,
    const TerrainHeightGrid& terrain_grid,
    double clearance,
    double fallback_dist = 10.0)
{
    if (!terrain_grid.valid()) {
        return cluster_indices;
    }
    std::vector<size_t> filtered;
    filtered.reserve(cluster_indices.size());
    for (size_t idx : cluster_indices) {
        const auto& pt = pcd.points_[idx];
        auto gz = terrain_grid.get_height(pt.x(), pt.y(), fallback_dist);
        if (!gz.has_value() || pt.z() >= *gz + clearance) {
            filtered.push_back(idx);
        }
    }
    return filtered;
}

/**
 * @brief 对 OBB 网格顶点与三角面中心执行地面防穿模抬升约束；若退化扁平（高差 < min_height）返回 false。
 */
inline bool clamp_obb_mesh_above_terrain(
    open3d::geometry::TriangleMesh& obb_mesh,
    const TerrainHeightGrid& terrain_grid,
    double clearance,
    double fallback_dist = 10.0,
    double min_height = 0.5)
{
    if (obb_mesh.vertices_.empty()) {
        return false;
    }
    if (!terrain_grid.valid()) {
        return true;
    }

    // 1. 逐顶点防穿模抬升
    for (auto& v : obb_mesh.vertices_) {
        auto gz = terrain_grid.get_height(v.x(), v.y(), fallback_dist);
        if (gz.has_value() && v.z() < *gz + clearance) {
            v.z() = *gz + clearance;
        }
    }

    // 2. 逐三角面中心防穿模抬升（防止底面跨过凸起山脊时中部穿模）
    for (const auto& tri : obb_mesh.triangles_) {
        auto& v0 = obb_mesh.vertices_[static_cast<size_t>(tri.x())];
        auto& v1 = obb_mesh.vertices_[static_cast<size_t>(tri.y())];
        auto& v2 = obb_mesh.vertices_[static_cast<size_t>(tri.z())];
        const Eigen::Vector3d center = (v0 + v1 + v2) / 3.0;
        auto gz_c = terrain_grid.get_height(center.x(), center.y(), fallback_dist);
        if (gz_c.has_value() && center.z() < *gz_c + clearance) {
            const double delta = (*gz_c + clearance) - center.z();
            v0.z() += delta;
            v1.z() += delta;
            v2.z() += delta;
        }
    }

    // 3. 检查修正后高度跨度，丢弃被地面压扁的退化包围盒
    double min_z = std::numeric_limits<double>::infinity();
    double max_z = -std::numeric_limits<double>::infinity();
    for (const auto& v : obb_mesh.vertices_) {
        min_z = std::min(min_z, v.z());
        max_z = std::max(max_z, v.z());
    }
    return (max_z - min_z) >= min_height;
}

/**
 * @brief 为建筑/非地面聚类点云构造 2.5D 竖直旋转外接长方体 (Upright OBB)：
 *        在 XY 平面内基于 2D 凸包求面积最小的旋转外接矩形，Z 轴严格竖直拉伸至地面高程与簇顶之间，
 *        避免单面雷达扫描下 3D PCA OBB 倾斜倾倒或退化成细针/薄片。
 */
inline std::shared_ptr<open3d::geometry::TriangleMesh> create_upright_obb_mesh(
    const open3d::geometry::PointCloud& cluster_pcd,
    const TerrainHeightGrid& terrain_grid,
    double min_xy_extent = 6.0,
    double min_height = 0.5,
    double fallback_dist = 25.0)
{
    if (cluster_pcd.points_.empty()) {
        return nullptr;
    }

    std::vector<Eigen::Vector2d> pts_2d;
    pts_2d.reserve(cluster_pcd.points_.size());
    double z_min = std::numeric_limits<double>::infinity();
    double z_max = -std::numeric_limits<double>::infinity();

    for (const auto& p : cluster_pcd.points_) {
        pts_2d.emplace_back(p.x(), p.y());
        z_min = std::min(z_min, p.z());
        z_max = std::max(z_max, p.z());
    }

    // 排序并去重近距离点，确保 2D 凸包数值稳定
    std::sort(pts_2d.begin(), pts_2d.end(), [](const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
        if (std::abs(a.x() - b.x()) > 1e-6) return a.x() < b.x();
        return a.y() < b.y();
    });
    std::vector<Eigen::Vector2d> unique_pts;
    unique_pts.reserve(pts_2d.size());
    for (const auto& p : pts_2d) {
        if (unique_pts.empty() || (p - unique_pts.back()).norm() > 1e-3) {
            unique_pts.push_back(p);
        }
    }

    Eigen::Vector2d best_u(1.0, 0.0);
    Eigen::Vector2d best_v(0.0, 1.0);
    double best_min_u = 0.0, best_max_u = 0.0;
    double best_min_v = 0.0, best_max_v = 0.0;

    auto project_bounds = [](const std::vector<Eigen::Vector2d>& pts,
                             const Eigen::Vector2d& u,
                             const Eigen::Vector2d& v,
                             double& out_min_u, double& out_max_u,
                             double& out_min_v, double& out_max_v) {
        out_min_u = std::numeric_limits<double>::infinity();
        out_max_u = -std::numeric_limits<double>::infinity();
        out_min_v = std::numeric_limits<double>::infinity();
        out_max_v = -std::numeric_limits<double>::infinity();
        for (const auto& p : pts) {
            const double pu = p.dot(u);
            const double pv = p.dot(v);
            out_min_u = std::min(out_min_u, pu);
            out_max_u = std::max(out_max_u, pu);
            out_min_v = std::min(out_min_v, pv);
            out_max_v = std::max(out_max_v, pv);
        }
    };

    if (unique_pts.size() >= 3) {
        // Andrew 单调链求 2D 凸包
        auto cross = [](const Eigen::Vector2d& O, const Eigen::Vector2d& A, const Eigen::Vector2d& B) {
            return (A.x() - O.x()) * (B.y() - O.y()) - (A.y() - O.y()) * (B.x() - O.x());
        };
        std::vector<Eigen::Vector2d> hull(2 * unique_pts.size());
        size_t k = 0;
        for (size_t i = 0; i < unique_pts.size(); ++i) {
            while (k >= 2 && cross(hull[k - 2], hull[k - 1], unique_pts[i]) <= 1e-9) {
                --k;
            }
            hull[k++] = unique_pts[i];
        }
        for (size_t i = unique_pts.size() - 1, t = k + 1; i > 0; --i) {
            while (k >= t && cross(hull[k - 2], hull[k - 1], unique_pts[i - 1]) <= 1e-9) {
                --k;
            }
            hull[k++] = unique_pts[i - 1];
        }
        hull.resize(k > 1 ? k - 1 : k);

        if (hull.size() >= 3) {
            double best_area = std::numeric_limits<double>::infinity();
            for (size_t i = 0; i < hull.size(); ++i) {
                const Eigen::Vector2d edge = hull[(i + 1) % hull.size()] - hull[i];
                const double len = edge.norm();
                if (len < 1e-6) continue;
                const Eigen::Vector2d u = edge / len;
                const Eigen::Vector2d v(-u.y(), u.x());

                double min_u, max_u, min_v, max_v;
                project_bounds(hull, u, v, min_u, max_u, min_v, max_v);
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
        } else {
            const Eigen::Vector2d d = unique_pts.back() - unique_pts.front();
            if (d.norm() > 1e-6) {
                best_u = d.normalized();
                best_v = Eigen::Vector2d(-best_u.y(), best_u.x());
            }
            project_bounds(unique_pts, best_u, best_v, best_min_u, best_max_u, best_min_v, best_max_v);
        }
    } else {
        if (unique_pts.size() == 2) {
            const Eigen::Vector2d d = unique_pts[1] - unique_pts[0];
            if (d.norm() > 1e-6) {
                best_u = d.normalized();
                best_v = Eigen::Vector2d(-best_u.y(), best_u.x());
            }
        }
        project_bounds(unique_pts, best_u, best_v, best_min_u, best_max_u, best_min_v, best_max_v);
    }

    // 对过窄边缘对称扩展至 min_xy_extent，防止退化成细针/纸片
    if (min_xy_extent > 0.0) {
        if ((best_max_u - best_min_u) < min_xy_extent) {
            const double mid_u = 0.5 * (best_min_u + best_max_u);
            best_min_u = mid_u - 0.5 * min_xy_extent;
            best_max_u = mid_u + 0.5 * min_xy_extent;
        }
        if ((best_max_v - best_min_v) < min_xy_extent) {
            const double mid_v = 0.5 * (best_min_v + best_max_v);
            best_min_v = mid_v - 0.5 * min_xy_extent;
            best_max_v = mid_v + 0.5 * min_xy_extent;
        }
    }

    const Eigen::Vector2d c0 = best_min_u * best_u + best_min_v * best_v;
    const Eigen::Vector2d c1 = best_max_u * best_u + best_min_v * best_v;
    const Eigen::Vector2d c2 = best_max_u * best_u + best_max_v * best_v;
    const Eigen::Vector2d c3 = best_min_u * best_u + best_max_v * best_v;
    const Eigen::Vector2d center_xy = 0.25 * (c0 + c1 + c2 + c3);

    double z_bottom = z_min;
    if (terrain_grid.valid()) {
        const Eigen::Vector2d sample_pts[5] = {center_xy, c0, c1, c2, c3};
        bool found_ground = false;
        double ground_min = std::numeric_limits<double>::infinity();
        for (const auto& sp : sample_pts) {
            auto gz = terrain_grid.get_height(sp.x(), sp.y(), fallback_dist);
            if (gz.has_value()) {
                ground_min = std::min(ground_min, *gz);
                found_ground = true;
            }
        }
        if (found_ground) {
            z_bottom = std::min(z_min, ground_min);
        }
    }

    const double z_top = z_max;
    if ((z_top - z_bottom) < min_height) {
        return nullptr;
    }

    auto mesh = std::make_shared<open3d::geometry::TriangleMesh>();
    mesh->vertices_.reserve(8);
    mesh->vertices_.emplace_back(c0.x(), c0.y(), z_bottom);
    mesh->vertices_.emplace_back(c1.x(), c1.y(), z_bottom);
    mesh->vertices_.emplace_back(c2.x(), c2.y(), z_bottom);
    mesh->vertices_.emplace_back(c3.x(), c3.y(), z_bottom);
    mesh->vertices_.emplace_back(c0.x(), c0.y(), z_top);
    mesh->vertices_.emplace_back(c1.x(), c1.y(), z_top);
    mesh->vertices_.emplace_back(c2.x(), c2.y(), z_top);
    mesh->vertices_.emplace_back(c3.x(), c3.y(), z_top);

    mesh->triangles_ = {
        {0, 2, 1}, {0, 3, 2},  // 底面 (-Z)
        {4, 5, 6}, {4, 6, 7},  // 顶面 (+Z)
        {0, 1, 5}, {0, 5, 4},  // 侧面 0-1
        {1, 2, 6}, {1, 6, 5},  // 侧面 1-2
        {2, 3, 7}, {2, 7, 6},  // 侧面 2-3
        {3, 0, 4}, {3, 4, 7}   // 侧面 3-0
    };
    return mesh;
}

}  // namespace reconstruction
