#include <chrono>
#include <cstddef>
#include <memory>
#include <string>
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

        // 2. 创建订阅者与发布者
        auto qos = rclcpp::QoS(rclcpp::KeepLast(5))
            .reliable()
            .durability_volatile();
        subscription_ = this->create_subscription<pc_msgs::msg::O3DPointCloud>(
            sub_topic, qos, std::bind(&ParallelDbscanNode::pointcloud_callback, this, _1)
        );

        publisher_ = this->create_publisher<pc_msgs::msg::ClusteredPointCloud>(pub_topic, 10);

        RCLCPP_INFO(this->get_logger(), "[*] Clustering node brought up. Max points cap: %d, Max extent: %.1fm",
                    cluster_max_samples_, max_cluster_extent_);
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
