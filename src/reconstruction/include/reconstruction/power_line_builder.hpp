#pragma once

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include "open3d/Open3D.h"

namespace reconstruction {

constexpr double kPowerLinePi = 3.14159265358979323846;

enum class PowerLineMode {
    Single,
    Multi
};

/**
 * @brief Parse string mode ("single" / "multi", case-insensitive).
 *        Unrecognized strings fall back to Multi and set *recognized = false.
 */
inline PowerLineMode parse_powerline_mode(
    const std::string& mode_str,
    bool* recognized = nullptr)
{
    std::string lower = mode_str;
    std::transform(lower.begin(), lower.end(), lower.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    if (lower == "single") {
        if (recognized) *recognized = true;
        return PowerLineMode::Single;
    }
    if (lower == "multi") {
        if (recognized) *recognized = true;
        return PowerLineMode::Multi;
    }
    if (recognized) *recognized = false;
    return PowerLineMode::Multi;
}

struct PowerLineConfig {
    bool enabled = true;
    bool align_tower_yaw = true;
    PowerLineMode mode = PowerLineMode::Multi;
    bool include_ground_wire = true;
    double wire_radius = 0.6;
    int segments = 14;
    int radial_sides = 4;
    double sag_ratio = 0.04;
    double max_sag_m = 20.0;
    Eigen::Vector3d wire_color = Eigen::Vector3d(0.9, 0.2, 0.1);
};

struct CrossArmPair {
    Eigen::Vector3d neg_tip = Eigen::Vector3d::Zero();
    Eigen::Vector3d pos_tip = Eigen::Vector3d::Zero();
};

struct TowerAnchorProfile {
    int arm_axis = 1;  // 1 = Y axis (default for powerTransmissionTower*.ply), 0 = X axis
    Eigen::Vector3d apex = Eigen::Vector3d::Zero();
    std::vector<CrossArmPair> cross_arms;
    bool valid = false;
};

struct TowerPlacement {
    int32_t line_id = 0;
    int32_t point_index = 0;
    Eigen::Vector3d pos = Eigen::Vector3d::Zero();
    bool has_valid_z = false;
    double yaw_rad = 0.0;
};

/**
 * @brief Automatically extract apex and cross-arm tip anchors from a preprocessed
 *        tower TriangleMesh (already scaled, rotated, XY-centered, and base at Z=0).
 */
inline TowerAnchorProfile extract_tower_anchors(
    const open3d::geometry::TriangleMesh& tower_mesh)
{
    TowerAnchorProfile profile;
    if (tower_mesh.vertices_.empty()) {
        return profile;
    }

    const Eigen::Vector3d min_b = tower_mesh.GetMinBound();
    const Eigen::Vector3d max_b = tower_mesh.GetMaxBound();
    const Eigen::Vector3d ext   = max_b - min_b;
    const double H = ext.z();
    if (H <= 1e-3) {
        return profile;
    }

    const int arm_axis  = (ext.y() >= ext.x()) ? 1 : 0;
    const int line_axis = 1 - arm_axis;
    profile.arm_axis = arm_axis;

    // 1. Extract tower apex (mean XY of top 2% vertices, Z = max_b.z())
    const double apex_z_thr = max_b.z() - 0.02 * H;
    double sum_x = 0.0;
    double sum_y = 0.0;
    size_t apex_count = 0;
    for (const auto& v : tower_mesh.vertices_) {
        if (v.z() >= apex_z_thr) {
            sum_x += v.x();
            sum_y += v.y();
            ++apex_count;
        }
    }
    if (apex_count > 0) {
        profile.apex = Eigen::Vector3d(
            sum_x / static_cast<double>(apex_count),
            sum_y / static_cast<double>(apex_count),
            max_b.z());
    } else {
        profile.apex = Eigen::Vector3d(
            0.5 * (min_b.x() + max_b.x()),
            0.5 * (min_b.y() + max_b.y()),
            max_b.z());
    }

    // 2. Detect cross-arms via anisotropic Z-slice width ratio (arm_span > 1.5 * line_span)
    constexpr int kBins = 40;
    std::vector<double> z_edges(static_cast<size_t>(kBins + 1));
    for (int b = 0; b <= kBins; ++b) {
        z_edges[static_cast<size_t>(b)] =
            min_b.z() + H * (static_cast<double>(b) / static_cast<double>(kBins));
    }

    std::vector<double> bin_arm_min(kBins, std::numeric_limits<double>::infinity());
    std::vector<double> bin_arm_max(kBins, -std::numeric_limits<double>::infinity());
    std::vector<double> bin_line_min(kBins, std::numeric_limits<double>::infinity());
    std::vector<double> bin_line_max(kBins, -std::numeric_limits<double>::infinity());
    std::vector<size_t> bin_count(kBins, 0);

    for (const auto& v : tower_mesh.vertices_) {
        const double norm_z = (v.z() - min_b.z()) / H;
        int b = static_cast<int>(std::floor(norm_z * static_cast<double>(kBins)));
        if (b < 0) b = 0;
        if (b >= kBins) b = kBins - 1;
        const size_t idx = static_cast<size_t>(b);
        bin_arm_min[idx]  = std::min(bin_arm_min[idx],  v[arm_axis]);
        bin_arm_max[idx]  = std::max(bin_arm_max[idx],  v[arm_axis]);
        bin_line_min[idx] = std::min(bin_line_min[idx], v[line_axis]);
        bin_line_max[idx] = std::max(bin_line_max[idx], v[line_axis]);
        ++bin_count[idx];
    }

    const int b_begin = (20 * kBins) / 100;  // 20% height
    const int b_end   = (95 * kBins) / 100;  // 95% height
    std::vector<bool> is_arm_bin(kBins, false);
    for (int b = b_begin; b < b_end; ++b) {
        const size_t idx = static_cast<size_t>(b);
        if (bin_count[idx] < 2) continue;
        const double span_arm  = bin_arm_max[idx]  - bin_arm_min[idx];
        const double span_line = std::max(bin_line_max[idx] - bin_line_min[idx], 1e-6);
        if (span_arm > 1.5 * span_line) {
            is_arm_bin[idx] = true;
        }
    }

    bool in_arm = false;
    int arm_start = 0;
    for (int b = 0; b < kBins; ++b) {
        const bool active = is_arm_bin[static_cast<size_t>(b)];
        if (active && !in_arm) {
            in_arm = true;
            arm_start = b;
        }
        if ((!active || b == kBins - 1) && in_arm) {
            const int arm_end = active ? (b + 1) : b;
            in_arm = false;

            const double z_lo = z_edges[static_cast<size_t>(arm_start)];
            const double z_hi = z_edges[static_cast<size_t>(arm_end)];

            double amin = std::numeric_limits<double>::infinity();
            double amax = -std::numeric_limits<double>::infinity();
            double lmin = std::numeric_limits<double>::infinity();
            double lmax = -std::numeric_limits<double>::infinity();
            size_t sub_count = 0;

            for (const auto& v : tower_mesh.vertices_) {
                if (v.z() >= z_lo && v.z() <= z_hi) {
                    amin = std::min(amin, v[arm_axis]);
                    amax = std::max(amax, v[arm_axis]);
                    lmin = std::min(lmin, v[line_axis]);
                    lmax = std::max(lmax, v[line_axis]);
                    ++sub_count;
                }
            }
            if (sub_count < 2 || amax <= amin) {
                continue;
            }

            const double line_mid = 0.5 * (lmin + lmax);
            const double tol = std::max(0.03 * (amax - amin), 0.3 * (H / 85.0));

            double neg_min_z = std::numeric_limits<double>::infinity();
            double pos_min_z = std::numeric_limits<double>::infinity();
            for (const auto& v : tower_mesh.vertices_) {
                if (v.z() >= z_lo && v.z() <= z_hi) {
                    if (v[arm_axis] <= amin + tol) {
                        neg_min_z = std::min(neg_min_z, v.z());
                    }
                    if (v[arm_axis] >= amax - tol) {
                        pos_min_z = std::min(pos_min_z, v.z());
                    }
                }
            }
            if (!std::isfinite(neg_min_z)) neg_min_z = z_lo;
            if (!std::isfinite(pos_min_z)) pos_min_z = z_lo;

            CrossArmPair pair;
            pair.neg_tip[line_axis] = line_mid;
            pair.neg_tip[arm_axis]  = amin;
            pair.neg_tip.z()        = neg_min_z;

            pair.pos_tip[line_axis] = line_mid;
            pair.pos_tip[arm_axis]  = amax;
            pair.pos_tip.z()        = pos_min_z;

            profile.cross_arms.push_back(pair);
        }
    }

    profile.valid = true;
    return profile;
}

/**
 * @brief Compute per-tower Z-rotation (yaw) so the tower's cross-arms lie
 *        perpendicular to the local transmission line tangent in XY.
 *        Uses all queried towers (including boundary towers without valid ground Z)
 *        to keep edge-tower headings stable across frames.
 */
inline void compute_tower_yaws(
    std::vector<TowerPlacement>& towers,
    int arm_axis)
{
    std::map<int32_t, std::vector<size_t>> groups;
    for (size_t i = 0; i < towers.size(); ++i) {
        if (towers[i].line_id > 0) {
            groups[towers[i].line_id].push_back(i);
        }
    }

    for (auto& kv : groups) {
        auto& idxs = kv.second;
        std::sort(idxs.begin(), idxs.end(),
                  [&towers](size_t a, size_t b) {
                      return towers[a].point_index < towers[b].point_index;
                  });

        const size_t n = idxs.size();
        for (size_t k = 0; k < n; ++k) {
            TowerPlacement& cur = towers[idxs[k]];
            Eigen::Vector2d d_prev = Eigen::Vector2d::Zero();
            Eigen::Vector2d d_next = Eigen::Vector2d::Zero();
            bool has_prev = false;
            bool has_next = false;

            if (k > 0) {
                const TowerPlacement& prev = towers[idxs[k - 1]];
                if (prev.point_index + 1 == cur.point_index) {
                    const Eigen::Vector2d delta = (cur.pos - prev.pos).head<2>();
                    const double len = delta.norm();
                    if (len > 1e-6) {
                        d_prev = delta / len;
                        has_prev = true;
                    }
                }
            }
            if (k + 1 < n) {
                const TowerPlacement& next = towers[idxs[k + 1]];
                if (cur.point_index + 1 == next.point_index) {
                    const Eigen::Vector2d delta = (next.pos - cur.pos).head<2>();
                    const double len = delta.norm();
                    if (len > 1e-6) {
                        d_next = delta / len;
                        has_next = true;
                    }
                }
            }

            Eigen::Vector2d dir = Eigen::Vector2d::Zero();
            if (has_prev && has_next) {
                dir = d_prev + d_next;
                const double len = dir.norm();
                if (len > 1e-6) {
                    dir /= len;
                } else {
                    dir = d_next;
                }
            } else if (has_next) {
                dir = d_next;
            } else if (has_prev) {
                dir = d_prev;
            } else {
                cur.yaw_rad = 0.0;
                continue;
            }

            const double line_angle = std::atan2(dir.y(), dir.x());
            // When arm_axis == 1 (Y), local +X aligns with line direction at yaw = line_angle.
            // When arm_axis == 0 (X), local +Y aligns with line direction at yaw = line_angle - pi/2.
            cur.yaw_rad = (arm_axis == 1) ? line_angle : (line_angle - 0.5 * kPowerLinePi);
        }
    }
}

/**
 * @brief Sweep a polygonal tube with outward normals and uniform color along
 *        a parabolic sag curve between p0 and p1 and append it to out_mesh.
 */
inline void append_catenary_tube(
    open3d::geometry::TriangleMesh& out_mesh,
    const Eigen::Vector3d& p0,
    const Eigen::Vector3d& p1,
    const PowerLineConfig& cfg)
{
    if ((p1 - p0).norm() < 1e-3 || cfg.wire_radius <= 0.0) {
        return;
    }

    const double horiz = (p1.head<2>() - p0.head<2>()).norm();
    double sag = (cfg.sag_ratio > 0.0) ? (cfg.sag_ratio * horiz) : 0.0;
    if (cfg.max_sag_m > 0.0 && sag > cfg.max_sag_m) {
        sag = cfg.max_sag_m;
    }

    const int N = (sag <= 1e-6) ? 1 : std::max(2, cfg.segments);
    const int M = std::max(3, cfg.radial_sides);

    std::vector<Eigen::Vector3d> pts;
    pts.reserve(static_cast<size_t>(N + 1));
    for (int k = 0; k <= N; ++k) {
        const double t = static_cast<double>(k) / static_cast<double>(N);
        Eigen::Vector3d p = (1.0 - t) * p0 + t * p1;
        p.z() -= 4.0 * sag * t * (1.0 - t);
        pts.push_back(p);
    }

    const int base_v = static_cast<int>(out_mesh.vertices_.size());
    const size_t add_v = static_cast<size_t>((N + 1) * M);
    const size_t add_t = static_cast<size_t>(N * M * 2);
    out_mesh.vertices_.reserve(out_mesh.vertices_.size() + add_v);
    out_mesh.vertex_normals_.reserve(out_mesh.vertex_normals_.size() + add_v);
    out_mesh.vertex_colors_.reserve(out_mesh.vertex_colors_.size() + add_v);
    out_mesh.triangles_.reserve(out_mesh.triangles_.size() + add_t);

    for (int k = 0; k <= N; ++k) {
        Eigen::Vector3d T = Eigen::Vector3d::Zero();
        if (k == 0) {
            T = (pts[1] - pts[0]).normalized();
        } else if (k == N) {
            T = (pts[static_cast<size_t>(N)] - pts[static_cast<size_t>(N - 1)]).normalized();
        } else {
            const Eigen::Vector3d t0 =
                (pts[static_cast<size_t>(k)] - pts[static_cast<size_t>(k - 1)]).normalized();
            const Eigen::Vector3d t1 =
                (pts[static_cast<size_t>(k + 1)] - pts[static_cast<size_t>(k)]).normalized();
            T = t0 + t1;
            if (T.norm() > 1e-9) {
                T.normalize();
            } else {
                T = (pts[static_cast<size_t>(k + 1)] - pts[static_cast<size_t>(k - 1)]).normalized();
            }
        }

        const Eigen::Vector3d ref =
            (std::abs(T.z()) < 0.99) ? Eigen::Vector3d::UnitZ() : Eigen::Vector3d::UnitX();
        const Eigen::Vector3d U = T.cross(ref).normalized();
        const Eigen::Vector3d V = T.cross(U).normalized();

        for (int j = 0; j < M; ++j) {
            const double theta =
                2.0 * kPowerLinePi * static_cast<double>(j) / static_cast<double>(M);
            const Eigen::Vector3d normal = std::cos(theta) * U + std::sin(theta) * V;
            out_mesh.vertices_.push_back(pts[static_cast<size_t>(k)] + cfg.wire_radius * normal);
            out_mesh.vertex_normals_.push_back(normal);
            out_mesh.vertex_colors_.push_back(cfg.wire_color);
        }
    }

    for (int k = 0; k < N; ++k) {
        for (int j = 0; j < M; ++j) {
            const int j_next = (j + 1) % M;
            const int a = base_v + k * M + j;
            const int b = base_v + k * M + j_next;
            const int c = base_v + (k + 1) * M + j;
            const int d = base_v + (k + 1) * M + j_next;
            out_mesh.triangles_.emplace_back(a, b, c);
            out_mesh.triangles_.emplace_back(b, d, c);
        }
    }
}

/**
 * @brief Build power-line TriangleMesh connecting consecutive placed towers
 *        (same line_id > 0 and b.point_index == a.point_index + 1).
 */
inline std::shared_ptr<open3d::geometry::TriangleMesh> build_power_lines_mesh(
    const std::vector<TowerPlacement>& towers,
    const TowerAnchorProfile& anchors,
    const PowerLineConfig& cfg,
    size_t* out_span_count = nullptr,
    size_t* out_wire_count = nullptr)
{
    auto wires = std::make_shared<open3d::geometry::TriangleMesh>();
    size_t span_count = 0;
    size_t wire_count = 0;

    if (!cfg.enabled || !anchors.valid) {
        if (out_span_count) *out_span_count = 0;
        if (out_wire_count) *out_wire_count = 0;
        return wires;
    }

    std::map<int32_t, std::vector<size_t>> valid_groups;
    for (size_t i = 0; i < towers.size(); ++i) {
        if (towers[i].has_valid_z && towers[i].line_id > 0) {
            valid_groups[towers[i].line_id].push_back(i);
        }
    }

    auto transform_anchor = [&cfg](const TowerPlacement& t,
                                   const Eigen::Vector3d& local_pt) -> Eigen::Vector3d {
        if (cfg.align_tower_yaw && std::abs(t.yaw_rad) > 1e-9) {
            const Eigen::Matrix3d R =
                Eigen::AngleAxisd(t.yaw_rad, Eigen::Vector3d::UnitZ()).toRotationMatrix();
            return (R * local_pt + t.pos).eval();
        }
        return (local_pt + t.pos).eval();
    };

    for (auto& kv : valid_groups) {
        auto& idxs = kv.second;
        if (idxs.size() < 2) continue;
        std::sort(idxs.begin(), idxs.end(),
                  [&towers](size_t a, size_t b) {
                      return towers[a].point_index < towers[b].point_index;
                  });

        for (size_t k = 0; k + 1 < idxs.size(); ++k) {
            const TowerPlacement& a = towers[idxs[k]];
            const TowerPlacement& b = towers[idxs[k + 1]];
            if (b.point_index != a.point_index + 1) {
                continue;
            }

            ++span_count;
            if (cfg.mode == PowerLineMode::Single || anchors.cross_arms.empty()) {
                append_catenary_tube(
                    *wires,
                    transform_anchor(a, anchors.apex),
                    transform_anchor(b, anchors.apex),
                    cfg);
                ++wire_count;
            } else {
                for (const auto& arm : anchors.cross_arms) {
                    append_catenary_tube(
                        *wires,
                        transform_anchor(a, arm.neg_tip),
                        transform_anchor(b, arm.neg_tip),
                        cfg);
                    append_catenary_tube(
                        *wires,
                        transform_anchor(a, arm.pos_tip),
                        transform_anchor(b, arm.pos_tip),
                        cfg);
                    wire_count += 2;
                }
                if (cfg.include_ground_wire) {
                    append_catenary_tube(
                        *wires,
                        transform_anchor(a, anchors.apex),
                        transform_anchor(b, anchors.apex),
                        cfg);
                    ++wire_count;
                }
            }
        }
    }

    if (out_span_count) *out_span_count = span_count;
    if (out_wire_count) *out_wire_count = wire_count;
    return wires;
}

}  // namespace reconstruction
