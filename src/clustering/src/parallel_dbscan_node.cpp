#include <chrono>
#include <cstddef>
#include <filesystem>
#include <memory>
#include <string>
#include <system_error>
#include <vector>
#include <cmath>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "pc_msgs/msg/o3_d_point_cloud.hpp"
#include "pc_msgs/msg/clustered_point_cloud.hpp"

// 引入 Open3D 核心头文件
#include "open3d/Open3D.h"

using std::placeholders::_1;

class ParallelDbscanNode : public rclcpp::Node {
public:
    ParallelDbscanNode() : Node("parallel_dbscan_node") {
        // 1. 声明并读取参数
        this->declare_parameter<std::string>("subscribe_topic", "/gs/non_ground_pointcloud");
        this->declare_parameter<std::string>("publish_topic", "/clustering/clustered_pointcloud");

        this->declare_parameter<bool>("use_polar_features", true);
        this->declare_parameter<double>("sensor_origin_x", 0.0);
        this->declare_parameter<double>("sensor_origin_y", 0.0);
        this->declare_parameter<double>("sensor_origin_z", 0.0);
        this->declare_parameter<double>("r_ref", 2000.0);
        this->declare_parameter<double>("r_weight", 3.5);
        this->declare_parameter<double>("theta_weight", 1.0);
        this->declare_parameter<double>("phi_weight", 1.0);

        this->declare_parameter<double>("cluster_eps", 8.0);
        this->declare_parameter<int>("cluster_min_samples", 5);
        this->declare_parameter<int>("cluster_max_samples", 3000);
        this->declare_parameter<double>("max_cluster_extent", 150.0);
        this->declare_parameter<double>("min_cluster_height", 4.0);
        this->declare_parameter<double>("max_horizontal_to_height_ratio", 0.0);
        this->declare_parameter<bool>("enable_range_balancing", true);

        this->declare_parameter<std::string>("data_saved_dir", "");
        this->declare_parameter<bool>("enable_colored_pc_saving", false);
        this->declare_parameter<bool>("save_noise_points", false);

        auto sub_topic = this->get_parameter("subscribe_topic").as_string();
        auto pub_topic = this->get_parameter("publish_topic").as_string();

        use_polar_features_ = this->get_parameter("use_polar_features").as_bool();
        sensor_origin_x_ = this->get_parameter("sensor_origin_x").as_double();
        sensor_origin_y_ = this->get_parameter("sensor_origin_y").as_double();
        sensor_origin_z_ = this->get_parameter("sensor_origin_z").as_double();
        r_ref_ = this->get_parameter("r_ref").as_double();
        r_weight_ = this->get_parameter("r_weight").as_double();
        theta_weight_ = this->get_parameter("theta_weight").as_double();
        phi_weight_ = this->get_parameter("phi_weight").as_double();
        cluster_eps_ = this->get_parameter("cluster_eps").as_double();
        cluster_min_samples_ = this->get_parameter("cluster_min_samples").as_int();
        cluster_max_samples_ = this->get_parameter("cluster_max_samples").as_int();
        max_cluster_extent_ = this->get_parameter("max_cluster_extent").as_double();
        min_cluster_height_ = this->get_parameter("min_cluster_height").as_double();
        max_horizontal_to_height_ratio_ = this->get_parameter("max_horizontal_to_height_ratio").as_double();
        enable_range_balancing_ = this->get_parameter("enable_range_balancing").as_bool();

        data_saved_dir_ = this->get_parameter("data_saved_dir").as_string();
        enable_colored_pc_saving_ = this->get_parameter("enable_colored_pc_saving").as_bool();
        save_noise_points_ = this->get_parameter("save_noise_points").as_bool();

        if (enable_colored_pc_saving_) {
            std::filesystem::path save_dir;
            ensure_save_directory(data_saved_dir_, save_dir);
        }

        // 2. 创建订阅者与发布者
        auto qos = rclcpp::QoS(rclcpp::KeepLast(5))
            .reliable()
            .durability_volatile();
        subscription_ = this->create_subscription<pc_msgs::msg::O3DPointCloud>(
            sub_topic, qos, std::bind(&ParallelDbscanNode::pointcloud_callback, this, _1)
        );

        publisher_ = this->create_publisher<pc_msgs::msg::ClusteredPointCloud>(pub_topic, 10);

        RCLCPP_INFO(this->get_logger(),
                    "[*] Clustering node brought up. Max points cap: %d, Max extent: %.1fm, Colored saving: %s (dir: '%s', save_noise: %s)",
                    cluster_max_samples_, max_cluster_extent_,
                    enable_colored_pc_saving_ ? "true" : "false",
                    data_saved_dir_.c_str(),
                    save_noise_points_ ? "true" : "false");
    }

private:
    void pointcloud_callback(const pc_msgs::msg::O3DPointCloud::SharedPtr msg) const {
        auto start_time = std::chrono::high_resolution_clock::now();
        const size_t num_points = msg->points.size() / 3;
        std::vector<int> labels;
        int max_label = -1;
        int valid_cluster_count = 0;

        // 1. 检查输入（空包或不足一个完整三维点时直接透传空聚类结果，避免下游同步阻塞）
        if (num_points == 0) {
            RCLCPP_WARN(this->get_logger(), "[?] Received empty point cloud message. Publishing empty clustered message.");
        } else {
            // 2 & 3. 特征工程：极坐标特征物理量纲对齐与距离密度平衡（或局部欧氏坐标）
            auto feature_pcd = std::make_shared<open3d::geometry::PointCloud>();
            feature_pcd->points_.reserve(num_points);

            for (size_t i = 0; i < num_points; ++i) {
                double x = msg->points[i * 3 + 0];
                double y = msg->points[i * 3 + 1];
                double z = msg->points[i * 3 + 2];

                double rx = x - sensor_origin_x_;
                double ry = y - sensor_origin_y_;
                double rz = z - sensor_origin_z_;

                if (use_polar_features_) {
                    double r = std::hypot(rx, ry, rz);
                    double theta = std::atan2(ry, rx);
                    double r_safe = std::max(r, 1e-6);
                    double phi = std::asin(std::clamp(rz / r_safe, -1.0, 1.0));

                    // 距离密度平衡缩放：在远端平衡点云稀疏度，在近端拉开特征间距
                    double effective_r = enable_range_balancing_ ? std::sqrt(r_safe * r_ref_) : r_safe;

                    double r_meter = r;
                    double theta_meter = effective_r * theta;
                    double phi_meter = effective_r * phi;

                    feature_pcd->points_.emplace_back(
                        r_meter * r_weight_,
                        theta_meter * theta_weight_,
                        phi_meter * phi_weight_
                    );
                } else {
                    feature_pcd->points_.emplace_back(
                        rx * r_weight_,
                        ry * theta_weight_,
                        rz * phi_weight_
                    );
                }
            }

            // 4. 执行 DBSCAN 聚类
            try {
                labels = feature_pcd->ClusterDBSCAN(cluster_eps_, cluster_min_samples_, false);
            } catch (const std::exception& e) {
                RCLCPP_ERROR(this->get_logger(), "[!] Failed to clustering: %s. Publishing empty clustered message.", e.what());
                labels.clear();
            }

            // 4.5 过滤超标巨型团及贴地低矮扁平噪点团
            const bool has_cluster_filters =
                (cluster_max_samples_ > 0 || max_cluster_extent_ > 0.0 ||
                 min_cluster_height_ > 0.0 || max_horizontal_to_height_ratio_ > 0.0);
            if (!labels.empty() && labels.size() == num_points) {
                int current_max = *std::max_element(labels.begin(), labels.end());
                if (current_max >= 0) {
                    if (has_cluster_filters) {
                        size_t num_labels = static_cast<size_t>(current_max + 1);
                        std::vector<size_t> cluster_counts(num_labels, 0);
                        std::vector<double> min_x(num_labels, 1e9), max_x(num_labels, -1e9);
                        std::vector<double> min_y(num_labels, 1e9), max_y(num_labels, -1e9);
                        std::vector<double> min_z(num_labels, 1e9), max_z(num_labels, -1e9);

                        for (size_t i = 0; i < num_points; ++i) {
                            int label = labels[i];
                            if (label < 0) continue;

                            cluster_counts[label]++;

                            double x = msg->points[i * 3 + 0];
                            double y = msg->points[i * 3 + 1];
                            double z = msg->points[i * 3 + 2];

                            min_x[label] = std::min(min_x[label], x);
                            max_x[label] = std::max(max_x[label], x);
                            min_y[label] = std::min(min_y[label], y);
                            max_y[label] = std::max(max_y[label], y);
                            min_z[label] = std::min(min_z[label], z);
                            max_z[label] = std::max(max_z[label], z);
                        }

                        // 标记超标或扁平低矮噪声类别
                        std::vector<bool> is_invalid(num_labels, false);
                        for (size_t l = 0; l < num_labels; ++l) {
                            if (cluster_counts[l] == 0) continue;

                            if (cluster_max_samples_ > 0 && cluster_counts[l] > static_cast<size_t>(cluster_max_samples_)) {
                                is_invalid[l] = true;
                                continue;
                            }

                            double dx = max_x[l] - min_x[l];
                            double dy = max_y[l] - min_y[l];
                            double dz = max_z[l] - min_z[l];

                            if (max_cluster_extent_ > 0.0 && std::max({dx, dy, dz}) > max_cluster_extent_) {
                                is_invalid[l] = true;
                                continue;
                            }

                            if (min_cluster_height_ > 0.0 && dz < min_cluster_height_) {
                                is_invalid[l] = true;
                                continue;
                            }

                            if (max_horizontal_to_height_ratio_ > 0.0 &&
                                (std::max(dx, dy) / std::max(dz, 0.1)) > max_horizontal_to_height_ratio_) {
                                is_invalid[l] = true;
                                continue;
                            }

                            valid_cluster_count++;
                        }

                        // 将超标/异常团的点重置为 -1 噪声
                        for (size_t i = 0; i < labels.size(); ++i) {
                            int l = labels[i];
                            if (l >= 0 && is_invalid[l]) {
                                labels[i] = -1;
                            }
                        }
                    } else {
                        valid_cluster_count = current_max + 1;
                    }
                }
            }

            // 获取最大类标签
            if (!labels.empty() && labels.size() == num_points) {
                max_label = *std::max_element(labels.begin(), labels.end());
            }
        }

        // 5. 构建并发布带有聚类标签的自定义消息
        auto out_msg = pc_msgs::msg::ClusteredPointCloud();
        out_msg.header = msg->header;
        if (num_points > 0 && labels.size() == num_points) {
            out_msg.points.assign(msg->points.begin(), msg->points.begin() + static_cast<std::ptrdiff_t>(num_points * 3));
            out_msg.labels.assign(labels.begin(), labels.end());
        }
        out_msg.max_label = max_label;

        publisher_->publish(out_msg);

        static size_t c_frame_seq = 0;
        ++c_frame_seq;
        auto end_time = std::chrono::high_resolution_clock::now();
        double elapsed_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
        RCLCPP_INFO(this->get_logger(),
            "[STAGE-DONE] clustering: Frame %zu processed | Input: %zu, Clusters: %d | Time: %.2f ms",
            c_frame_seq, (num_points > 0 && labels.size() == num_points) ? num_points : 0, valid_cluster_count, elapsed_ms);

        // 6. 可选：为聚类簇点云着色并落盘 (.ply)
        save_colored_pointcloud(msg, labels, max_label, valid_cluster_count, num_points);
    }

    /** Convert HSV (h in [0, 1), s/v in [0, 1]) to normalized RGB in [0, 1]. */
    static Eigen::Vector3d hsv_to_rgb(double h, double s, double v) {
        const double h_wrapped = h - std::floor(h);
        const double h6 = h_wrapped * 6.0;
        const int sector = static_cast<int>(std::floor(h6)) % 6;
        const double f = h6 - std::floor(h6);
        const double p = v * (1.0 - s);
        const double q = v * (1.0 - f * s);
        const double t = v * (1.0 - (1.0 - f) * s);

        switch (sector) {
            case 0: return Eigen::Vector3d(v, t, p);
            case 1: return Eigen::Vector3d(q, v, p);
            case 2: return Eigen::Vector3d(p, v, t);
            case 3: return Eigen::Vector3d(p, q, v);
            case 4: return Eigen::Vector3d(t, p, v);
            default: return Eigen::Vector3d(v, p, q);
        }
    }

    /** Generate maximally distinct vivid colors across consecutive cluster ranks. */
    static Eigen::Vector3d generate_cluster_color(size_t cluster_rank) {
        constexpr double kGoldenRatioConjugate = 0.6180339887498949;
        constexpr double kSaturations[3] = {0.85, 0.65, 0.95};
        constexpr double kValues[3] = {0.95, 0.78, 0.88};

        const double hue = std::fmod(0.08 + static_cast<double>(cluster_rank) * kGoldenRatioConjugate, 1.0);
        const double sat = kSaturations[(cluster_rank / 6) % 3];
        const double val = kValues[(cluster_rank / 18) % 3];
        return hsv_to_rgb(hue, sat, val);
    }

    /** Validate data_saved_dir and create missing directories safely without throwing. */
    bool ensure_save_directory(const std::string& dir_str, std::filesystem::path& out_dir_path) const {
        if (dir_str.empty()) {
            RCLCPP_WARN(this->get_logger(), "[?] Colored point cloud saving is enabled, but data_saved_dir is empty.");
            return false;
        }

        // 归一化路径并去除多余末尾斜杠，避免旧版 libstdc++ 下 create_directories 对末尾 '/' 报错
        std::string normalized = std::filesystem::path(dir_str).lexically_normal().string();
        while (normalized.size() > 1 && (normalized.back() == '/' || normalized.back() == '\\')) {
            normalized.pop_back();
        }
        if (normalized.empty()) {
            RCLCPP_WARN(this->get_logger(), "[?] Invalid data_saved_dir: '%s'", dir_str.c_str());
            return false;
        }

        std::filesystem::path dir_path(normalized);
        std::error_code ec;
        const bool exists = std::filesystem::exists(dir_path, ec);
        if (ec) {
            RCLCPP_ERROR(this->get_logger(), "[!] Failed to check saving directory '%s': %s",
                         dir_path.string().c_str(), ec.message().c_str());
            return false;
        }

        if (exists) {
            const bool is_dir = std::filesystem::is_directory(dir_path, ec);
            if (ec || !is_dir) {
                RCLCPP_ERROR(this->get_logger(), "[!] Saving path '%s' exists but is not a directory%s%s",
                             dir_path.string().c_str(), ec ? ": " : "", ec ? ec.message().c_str() : "");
                return false;
            }
            out_dir_path = dir_path;
            return true;
        }

        const bool created = std::filesystem::create_directories(dir_path, ec);
        if (ec) {
            RCLCPP_ERROR(this->get_logger(), "[!] Failed to create colored point cloud saving directory '%s': %s",
                         dir_path.string().c_str(), ec.message().c_str());
            return false;
        }
        if (created) {
            RCLCPP_INFO(this->get_logger(), "[+] Created colored point cloud saving directory: %s",
                        dir_path.string().c_str());
        }
        out_dir_path = dir_path;
        return true;
    }

    /** Color clustered points by label (original Cartesian coordinates) and save to a PLY file. */
    void save_colored_pointcloud(const pc_msgs::msg::O3DPointCloud::SharedPtr& msg,
                                 const std::vector<int>& labels,
                                 int max_label,
                                 int valid_cluster_count,
                                 size_t num_points) const {
        if (!enable_colored_pc_saving_ || num_points == 0 || labels.size() != num_points) {
            return;
        }

        std::filesystem::path save_dir;
        if (!ensure_save_directory(data_saved_dir_, save_dir)) {
            return;
        }

        // 仅对经过过滤后仍然存活的有效标签分配连续排名，避免色相冲突或越界
        std::vector<Eigen::Vector3d> label_colors;
        if (max_label >= 0) {
            const size_t num_label_slots = static_cast<size_t>(max_label) + 1;
            std::vector<bool> label_present(num_label_slots, false);
            for (int l : labels) {
                if (l >= 0 && static_cast<size_t>(l) < num_label_slots) {
                    label_present[static_cast<size_t>(l)] = true;
                }
            }

            label_colors.resize(num_label_slots);
            size_t rank = 0;
            for (size_t l = 0; l < num_label_slots; ++l) {
                if (label_present[l]) {
                    label_colors[l] = generate_cluster_color(rank++);
                }
            }
        }

        auto colored_pcd = std::make_shared<open3d::geometry::PointCloud>();
        colored_pcd->points_.reserve(num_points);
        colored_pcd->colors_.reserve(num_points);

        const Eigen::Vector3d kNoiseColor(0.5, 0.5, 0.5);
        for (size_t i = 0; i < num_points; ++i) {
            // 使用原始笛卡尔坐标而非极坐标/加权特征坐标
            const double x = static_cast<double>(msg->points[i * 3 + 0]);
            const double y = static_cast<double>(msg->points[i * 3 + 1]);
            const double z = static_cast<double>(msg->points[i * 3 + 2]);

            const int label = labels[i];
            if (label >= 0 && static_cast<size_t>(label) < label_colors.size()) {
                colored_pcd->points_.emplace_back(x, y, z);
                colored_pcd->colors_.push_back(label_colors[static_cast<size_t>(label)]);
            } else if (save_noise_points_) {
                colored_pcd->points_.emplace_back(x, y, z);
                colored_pcd->colors_.push_back(kNoiseColor);
            }
        }

        if (colored_pcd->points_.empty()) {
            RCLCPP_WARN(this->get_logger(),
                        "[?] Colored point cloud has no points to save (Clusters: %d, save_noise: %s).",
                        valid_cluster_count, save_noise_points_ ? "true" : "false");
            return;
        }

        const std::string timestamp = std::to_string(msg->header.stamp.sec) + "_" +
                                      std::to_string(msg->header.stamp.nanosec);
        const std::filesystem::path file_path = save_dir / ("colored_clustered_pcd_" + timestamp + ".ply");

        if (open3d::io::WritePointCloud(file_path.string(), *colored_pcd)) {
            RCLCPP_INFO(this->get_logger(),
                        "  [save] Saved colored clustered point cloud (%zu points, %d clusters) to %s",
                        colored_pcd->points_.size(), valid_cluster_count, file_path.string().c_str());
        } else {
            RCLCPP_ERROR(this->get_logger(),
                         "[!] Failed to write colored clustered point cloud to %s",
                         file_path.string().c_str());
        }
    }

    bool use_polar_features_;
    double sensor_origin_x_;
    double sensor_origin_y_;
    double sensor_origin_z_;
    double r_ref_;
    double r_weight_;
    double theta_weight_;
    double phi_weight_;
    double cluster_eps_;
    int cluster_min_samples_;
    int cluster_max_samples_;
    double max_cluster_extent_;
    double min_cluster_height_;
    double max_horizontal_to_height_ratio_;
    bool enable_range_balancing_;
    std::string data_saved_dir_;
    bool enable_colored_pc_saving_;
    bool save_noise_points_;

    rclcpp::Subscription<pc_msgs::msg::O3DPointCloud>::SharedPtr subscription_;
    rclcpp::Publisher<pc_msgs::msg::ClusteredPointCloud>::SharedPtr publisher_;
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ParallelDbscanNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
