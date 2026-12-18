#include <map>
#include <pc_msgs/msg/plane_state.hpp>
#include <deque>
#include "offline_terrain_display.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <mutex>
#include <thread>
#include <unordered_set>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "pc_msgs/msg/o3_d_mesh.hpp"
#include "visualization/dis_frame_interpolator.hpp"
#include "visualization/native_frame_window.hpp"

// 引入 Open3D 核心与可视化头文件
#include "open3d/Open3D.h"
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

using std::placeholders::_1;

namespace {

int parse_dis_preset(std::string preset) {
    std::transform(
        preset.begin(), preset.end(), preset.begin(),
        [](unsigned char character) {
            return static_cast<char>(std::tolower(character));
        });

    if (preset == "ultrafast") {
        return cv::DISOpticalFlow::PRESET_ULTRAFAST;
    }
    if (preset == "fast") {
        return cv::DISOpticalFlow::PRESET_FAST;
    }
    if (preset == "medium") {
        return cv::DISOpticalFlow::PRESET_MEDIUM;
    }

    throw std::invalid_argument(
        "interpolation_dis_preset must be ultrafast, fast, or medium");
}

double elapsed_ms(
    std::chrono::steady_clock::time_point started_at,
    std::chrono::steady_clock::time_point finished_at) {
    return std::chrono::duration<double, std::milli>(
        finished_at - started_at).count();
}

cv::Mat open3d_float_rgb_to_bgr8(open3d::geometry::Image& image) {
    if (image.width_ <= 0 || image.height_ <= 0) {
        throw std::invalid_argument("captured Open3D image is empty");
    }
    if (image.num_of_channels_ != 3 ||
        image.bytes_per_channel_ != static_cast<int>(sizeof(float))) {
        throw std::invalid_argument(
            "captured Open3D image must contain three float RGB channels");
    }

    cv::Mat rgb_float(
        image.height_, image.width_, CV_32FC3,
        static_cast<void*>(image.data_.data()));
    cv::Mat rgb8;
    rgb_float.convertTo(rgb8, CV_8UC3, 255.0);

    cv::Mat bgr8;
    cv::cvtColor(rgb8, bgr8, cv::COLOR_RGB2BGR);
    return bgr8;
}

}  // namespace

struct FpsWindow {
    bool initialized = false;
    std::chrono::steady_clock::time_point window_started_at;
    std::chrono::steady_clock::time_point last_frame_at;
    std::size_t interval_count = 0;
    double maximum_gap_ms = 0.0;
    std::size_t playback_interval_count = 0;
    double playback_interval_sum_sec = 0.0;
};

// Lightweight rolling diagnostics. These summaries are updated on the
// thread that owns each pipeline stage and emitted only once per window.
struct TimingAccumulator {
    std::size_t sample_count = 0;
    double total_ms = 0.0;
    double maximum_ms = 0.0;

    void Add(double milliseconds) {
        if (!std::isfinite(milliseconds) || milliseconds < 0.0) {
            return;
        }
        ++sample_count;
        total_ms += milliseconds;
        maximum_ms = std::max(maximum_ms, milliseconds);
    }

    double Average() const {
        return sample_count > 0 ?
            total_ms / static_cast<double>(sample_count) :
            0.0;
    }

    void Reset() {
        sample_count = 0;
        total_ms = 0.0;
        maximum_ms = 0.0;
    }
};

struct RenderTimingSample {
    double source_age_ms = 0.0;
    double poll_events_ms = 0.0;
    double geometry_update_ms = 0.0;
    double capture_ms = 0.0;
    double conversion_ms = 0.0;
    double validation_ms = 0.0;
    double submit_ms = 0.0;
    double total_ms = 0.0;
};

struct RenderDiagnosticsWindow {
    bool initialized = false;
    std::chrono::steady_clock::time_point window_started_at;
    TimingAccumulator source_age;
    TimingAccumulator poll_events;
    TimingAccumulator geometry_update;
    TimingAccumulator capture;
    TimingAccumulator conversion;
    TimingAccumulator validation;
    TimingAccumulator submit;
    TimingAccumulator total;
};

struct RawDisplayDiagnostics {
    FpsWindow fps;
    TimingAccumulator source_age;
    TimingAccumulator geometry_update;
    TimingAccumulator poll_events;
    TimingAccumulator update_render;
    TimingAccumulator total;
    std::uint64_t last_reported_superseded = 0;
};

struct InterpolationDisplayDiagnostics {
    TimingAccumulator presentation;
    TimingAccumulator scheduled_lateness;
    TimingAccumulator source_end_age;
    bool order_initialized = false;
    std::uint64_t last_sequence_id = 0;
    std::size_t last_frame_index = 0;
    std::size_t last_frame_count = 0;
    std::uint64_t order_errors_window = 0;
    std::uint64_t order_errors_total = 0;
    std::uint64_t sequences_started_window = 0;
    std::uint64_t last_reported_coalesced = 0;
};

struct RxDiagnostics {
    FpsWindow fps;
    TimingAccumulator callback;
    std::uint64_t vertex_count_sum = 0;
    std::uint64_t triangle_count_sum = 0;
    std::uint64_t superseded_window = 0;
};

struct DisplayEventDiagnostics {
    bool initialized = false;
    std::chrono::steady_clock::time_point window_started_at;
    TimingAccumulator event_processing;
};

// Per-camera configuration, renderer state, and diagnostics.
struct CamConfig {
    std::string name;
    int width;
    int height;
    Eigen::Vector3d bg_color;
    double pt_size;
    Eigen::Vector3d front;
    Eigen::Vector3d lookat;
    Eigen::Vector3d up;
    double zoom;
    bool is_first_frame = true;
    std::shared_ptr<open3d::visualization::Visualizer> vis;
    std::shared_ptr<open3d::geometry::TriangleMesh> interpolation_render_mesh;
    std::string interpolation_window_name;
    std::unique_ptr<pointcloud_visualization::DisFrameInterpolator> interpolator;
    std::unique_ptr<pointcloud_visualization::NativeFrameWindow>
        native_interpolation_window;
    cv::Mat displayed_interpolated_frame;
    FpsWindow source_fps;
    FpsWindow interpolation_fps;
    RenderDiagnosticsWindow render_diagnostics;
    RawDisplayDiagnostics raw_display_diagnostics;
    InterpolationDisplayDiagnostics
        interpolation_display_diagnostics;
    std::uint64_t source_last_reported_superseded = 0;
    bool display_failure_reported = false;
};

class VisualizationNode : public rclcpp::Node {
public:
    VisualizationNode() : Node("visualization_node"), new_mesh_available_(false) {
        offline_display_ = this->declare_parameter<bool>("offline_terrain_display", false);
        if (offline_display_) {
            const auto topic = this->declare_parameter<std::string>("subscribe_topic", "/flow/aligned_mesh");
            subscribe_navigation();
            subscription_ = this->create_subscription<MeshMessage>(topic, 10,
                [this](MeshMessage::SharedPtr mesh) { queue_mesh(mesh); });
            return;
        }
        // 1. 声明节点的基础话题和相机列表
        this->declare_parameter<std::string>("subscribe_topic", "/reconstruction/white_mesh");
        this->declare_parameter<std::vector<std::string>>("camera_ids", {"cam_front"});
        this->declare_parameter<bool>("fps_logging_enabled", true);
        this->declare_parameter<double>("fps_logging_interval_sec", 5.0);
        this->declare_parameter<bool>("interpolation_enabled", false);
        this->declare_parameter<int>("interpolation_intermediate_frames", 4);
        this->declare_parameter<double>("interpolation_flow_scale", 0.25);
        this->declare_parameter<std::string>("interpolation_dis_preset", "ultrafast");
        this->declare_parameter<bool>("interpolation_bidirectional_flow", false);
        this->declare_parameter<std::string>(
            "interpolation_timing_source", "arrival");
        this->declare_parameter<bool>("interpolation_lock_camera", false);
        this->declare_parameter<bool>("interpolation_show_source_window", false);
        this->declare_parameter<std::string>(
            "interpolation_display_backend", "auto");
        this->declare_parameter<bool>(
            "interpolation_diagnostic_overlay", false);
        this->declare_parameter<std::string>(
            "interpolation_window_suffix", " - DIS Interpolated");

        auto sub_topic = this->get_parameter("subscribe_topic").as_string();
        auto camera_ids = this->get_parameter("camera_ids").as_string_array();
        if (camera_ids.empty()) {
            throw std::invalid_argument(
                "camera_ids must contain at least one camera");
        }
        std::unordered_set<std::string> unique_camera_ids;
        for (const auto& camera_id : camera_ids) {
            if (camera_id.empty() ||
                !unique_camera_ids.insert(camera_id).second) {
                throw std::invalid_argument(
                    "camera_ids must be non-empty and unique");
            }
        }
        fps_logging_enabled_ =
            this->get_parameter("fps_logging_enabled").as_bool();
        fps_logging_interval_sec_ =
            this->get_parameter("fps_logging_interval_sec").as_double();
        interpolation_enabled_ =
            this->get_parameter("interpolation_enabled").as_bool();
        interpolation_intermediate_frames_ =
            this->get_parameter(
                "interpolation_intermediate_frames").as_int();
        interpolation_flow_scale_ =
            this->get_parameter("interpolation_flow_scale").as_double();
        interpolation_dis_preset_name_ =
            this->get_parameter("interpolation_dis_preset").as_string();
        interpolation_bidirectional_flow_ =
            this->get_parameter("interpolation_bidirectional_flow").as_bool();
        interpolation_timing_source_ =
            this->get_parameter(
                "interpolation_timing_source").as_string();
        interpolation_lock_camera_ =
            this->get_parameter("interpolation_lock_camera").as_bool();
        interpolation_show_source_window_ =
            this->get_parameter("interpolation_show_source_window").as_bool();
        interpolation_display_backend_requested_ =
            this->get_parameter(
                "interpolation_display_backend").as_string();
        interpolation_diagnostic_overlay_ =
            this->get_parameter(
                "interpolation_diagnostic_overlay").as_bool();
        interpolation_window_suffix_ =
            this->get_parameter("interpolation_window_suffix").as_string();

        if (fps_logging_enabled_ &&
            (!std::isfinite(fps_logging_interval_sec_) ||
             fps_logging_interval_sec_ <= 0.0)) {
            throw std::invalid_argument(
                "fps_logging_interval_sec must be greater than zero");
        }

        if (interpolation_enabled_) {
            if (interpolation_intermediate_frames_ < 0) {
                throw std::invalid_argument(
                    "interpolation_intermediate_frames must be "
                    "greater than or equal to zero");
            }
            if (interpolation_intermediate_frames_ > 120) {
                throw std::invalid_argument(
                    "interpolation_intermediate_frames must not "
                    "exceed 120");
            }
            if (!std::isfinite(interpolation_flow_scale_) ||
                interpolation_flow_scale_ <= 0.0 ||
                interpolation_flow_scale_ > 1.0) {
                throw std::invalid_argument(
                    "interpolation_flow_scale must be in (0, 1]");
            }
            interpolation_dis_preset_ =
                parse_dis_preset(interpolation_dis_preset_name_);
            std::transform(
                interpolation_display_backend_requested_.begin(),
                interpolation_display_backend_requested_.end(),
                interpolation_display_backend_requested_.begin(),
                [](unsigned char character) {
                    return static_cast<char>(
                        std::tolower(character));
                });
            if (interpolation_display_backend_requested_ == "auto") {
                interpolation_use_native_display_ =
                    pointcloud_visualization::NativeFrameWindow::
                        IsSupported();
            } else if (
                interpolation_display_backend_requested_ == "native") {
                if (!pointcloud_visualization::NativeFrameWindow::
                        IsSupported()) {
                    throw std::invalid_argument(
                        "interpolation_display_backend=native is "
                        "not supported on this platform");
                }
                interpolation_use_native_display_ = true;
            } else if (
                interpolation_display_backend_requested_ == "highgui") {
                interpolation_use_native_display_ = false;
            } else {
                throw std::invalid_argument(
                    "interpolation_display_backend must be auto, "
                    "native, or highgui");
            }
            interpolation_display_backend_resolved_ =
                interpolation_use_native_display_ ?
                    pointcloud_visualization::NativeFrameWindow::
                        BackendName() :
                    "highgui";
            std::transform(
                interpolation_timing_source_.begin(),
                interpolation_timing_source_.end(),
                interpolation_timing_source_.begin(),
                [](unsigned char character) {
                    return static_cast<char>(
                        std::tolower(character));
                });
            if (interpolation_timing_source_ == "arrival") {
                interpolation_use_message_timestamps_ = false;
            } else if (
                interpolation_timing_source_ == "message_stamp") {
                interpolation_use_message_timestamps_ = true;
            } else {
                throw std::invalid_argument(
                    "interpolation_timing_source must be arrival "
                    "or message_stamp");
            }
        }

        // 2. 遍历参数，动态加载所有视角的窗口配置
        const auto read_vector3_parameter =
            [this](const std::string& parameter_name) {
                const auto values =
                    this->get_parameter(
                        parameter_name).as_double_array();
                if (values.size() != 3 ||
                    !std::all_of(
                        values.begin(),
                        values.end(),
                        [](double value) {
                            return std::isfinite(value);
                        })) {
                    throw std::invalid_argument(
                        parameter_name +
                        " must contain exactly three finite values");
                }
                return Eigen::Vector3d(
                    values[0], values[1], values[2]);
            };

        std::unordered_set<std::string> unique_window_names;
        for (const auto& cam_id : camera_ids) {
            CamConfig cfg;
            this->declare_parameter<std::string>(cam_id + ".name", "Render - " + cam_id);
            this->declare_parameter<int>(cam_id + ".width", 1280);
            this->declare_parameter<int>(cam_id + ".height", 720);
            this->declare_parameter<std::vector<double>>(cam_id + ".background_color", {0.1, 0.1, 0.1});
            this->declare_parameter<double>(cam_id + ".point_size", 2.0);
            this->declare_parameter<std::vector<double>>(cam_id + ".front", {0.0, -1.0, 0.35});
            this->declare_parameter<std::vector<double>>(cam_id + ".lookat", {-17.5, 2213.0, -86.0});
            this->declare_parameter<std::vector<double>>(cam_id + ".up", {0.0, 0.35, 1.0});
            this->declare_parameter<double>(cam_id + ".zoom", 0.7);

            cfg.name = this->get_parameter(cam_id + ".name").as_string();
            if (cfg.name.empty() ||
                !unique_window_names.insert(cfg.name).second) {
                throw std::invalid_argument(
                    "camera window names must be non-empty and unique");
            }
            cfg.width = this->get_parameter(cam_id + ".width").as_int();
            cfg.height = this->get_parameter(cam_id + ".height").as_int();
            if (cfg.width <= 0 || cfg.height <= 0) {
                throw std::invalid_argument(
                    cam_id + " width and height must be positive");
            }

            cfg.bg_color =
                read_vector3_parameter(
                    cam_id + ".background_color");
            if ((cfg.bg_color.array() < 0.0).any() ||
                (cfg.bg_color.array() > 1.0).any()) {
                throw std::invalid_argument(
                    cam_id +
                    ".background_color values must be in [0, 1]");
            }
            cfg.pt_size = this->get_parameter(cam_id + ".point_size").as_double();
            if (!std::isfinite(cfg.pt_size) || cfg.pt_size <= 0.0) {
                throw std::invalid_argument(
                    cam_id +
                    ".point_size must be positive and finite");
            }

            cfg.front =
                read_vector3_parameter(cam_id + ".front");
            cfg.lookat =
                read_vector3_parameter(cam_id + ".lookat");
            cfg.up =
                read_vector3_parameter(cam_id + ".up");
            if (cfg.front.norm() <= 1e-9 ||
                cfg.up.norm() <= 1e-9 ||
                cfg.front.cross(cfg.up).norm() <= 1e-9) {
                throw std::invalid_argument(
                    cam_id +
                    " front and up must be non-zero and non-parallel");
            }

            cfg.zoom = this->get_parameter(cam_id + ".zoom").as_double();
            if (!std::isfinite(cfg.zoom) || cfg.zoom <= 0.0) {
                throw std::invalid_argument(
                    cam_id + ".zoom must be positive and finite");
            }

            // 实例化并创建 Open3D 窗口
            cfg.vis = std::make_shared<open3d::visualization::Visualizer>();
            const bool source_window_visible =
                !interpolation_enabled_ || interpolation_show_source_window_;
            if (!cfg.vis->CreateVisualizerWindow(
                    cfg.name,
                    cfg.width,
                    cfg.height,
                    50,
                    50,
                    source_window_visible)) {
                throw std::runtime_error(
                    "failed to create Open3D source renderer for " + cam_id);
            }

            // 配置渲染选项 (对应原 Python 代码的 vis.get_render_option())
            auto& opt = cfg.vis->GetRenderOption();
            opt.background_color_ = cfg.bg_color;
            opt.point_size_ = cfg.pt_size;
            opt.light_on_ = true;
            opt.mesh_show_wireframe_ = true;
            opt.line_width_ = 1.5;
            opt.mesh_show_back_face_ = true;
            opt.mesh_color_option_ = open3d::visualization::RenderOption::MeshColorOption::Color;

            if (interpolation_enabled_) {
                pointcloud_visualization::DisInterpolationConfig interpolation_config;
                interpolation_config.intermediate_frame_count =
                    static_cast<std::size_t>(
                        interpolation_intermediate_frames_);
                interpolation_config.flow_scale = interpolation_flow_scale_;
                interpolation_config.dis_preset = interpolation_dis_preset_;
                interpolation_config.use_bidirectional_flow =
                    interpolation_bidirectional_flow_;
                interpolation_config.use_source_timestamps =
                    interpolation_use_message_timestamps_;
                interpolation_config.border_color_bgr = cv::Scalar(
                    cfg.bg_color.z() * 255.0,
                    cfg.bg_color.y() * 255.0,
                    cfg.bg_color.x() * 255.0);

                cfg.interpolation_window_name =
                    cfg.name + interpolation_window_suffix_;
                cfg.interpolator =
                    std::make_unique<
                        pointcloud_visualization::DisFrameInterpolator>(
                        interpolation_config);

                if (interpolation_use_native_display_) {
                    cfg.native_interpolation_window =
                        std::make_unique<
                            pointcloud_visualization::
                                NativeFrameWindow>();
                    if (!cfg.native_interpolation_window->Create(
                            cfg.interpolation_window_name,
                            cfg.width,
                            cfg.height)) {
                        throw std::runtime_error(
                            "failed to create native interpolation "
                            "window: " +
                            cfg.native_interpolation_window->
                                LastError());
                    }
                } else {
                    cv::namedWindow(
                        cfg.interpolation_window_name,
                        cv::WINDOW_NORMAL);
                    cv::resizeWindow(
                        cfg.interpolation_window_name,
                        cfg.width,
                        cfg.height);
                }
            }

            visualizers_.push_back(std::move(cfg));
        }

        if (interpolation_enabled_ &&
            !interpolation_use_native_display_) {
            highgui_window_thread_started_ =
                cv::startWindowThread() > 0;
        }

        // 3. 订阅话题 (运行在 ROS 线程)
        auto qos = rclcpp::QoS(rclcpp::KeepLast(5))
            .reliable()
            .durability_volatile();
        subscription_ = this->create_subscription<pc_msgs::msg::O3DMesh>(
            sub_topic,
            qos,
            std::bind(&VisualizationNode::mesh_callback, this, _1)
        );

        RCLCPP_INFO(this->get_logger(), "[*] Visualization started. %zu windows have been brought up.", visualizers_.size());
        if (fps_logging_enabled_) {
            RCLCPP_INFO(
                this->get_logger(),
                "[FPS] Logging enabled with a %.1f s measurement window.",
                fps_logging_interval_sec_);
            RCLCPP_INFO(
                this->get_logger(),
                "[DIAG] Stage timing enabled. DISPLAY counts successful "
                "display-backend submissions; physical monitor refresh "
                "is verified separately with the optional frame overlay.");
        }
        if (interpolation_enabled_) {
            RCLCPP_INFO(
                this->get_logger(),
                "[*] %s DIS interpolation enabled: %d intermediate "
                "frames per real-frame pair (approximately %dx source "
                "frame count), scale %.2f, preset %s.",
                interpolation_bidirectional_flow_ ?
                    "Bidirectional" : "Single-direction",
                interpolation_intermediate_frames_,
                interpolation_intermediate_frames_ + 1,
                interpolation_flow_scale_,
                interpolation_dis_preset_name_.c_str());
            RCLCPP_INFO(
                this->get_logger(),
                "[*] Interpolation timing source: %s.",
                interpolation_timing_source_.c_str());
            RCLCPP_INFO(
                this->get_logger(),
                "[*] Interpolation display backend: %s "
                "(requested %s).",
                interpolation_display_backend_resolved_.c_str(),
                interpolation_display_backend_requested_.c_str());
            RCLCPP_INFO(
                this->get_logger(),
                "[DIAG] Interpolation frame overlay is %s.",
                interpolation_diagnostic_overlay_ ?
                    "enabled" : "disabled");
            RCLCPP_DEBUG(
                this->get_logger(),
                "[*] Source render window is %s; only the interpolated "
                "window is intended for normal viewing.",
                interpolation_show_source_window_ ? "visible" : "hidden");
            if (!interpolation_use_native_display_) {
                RCLCPP_DEBUG(
                    this->get_logger(),
                    "[*] OpenCV HighGUI event thread is %s.",
                    highgui_window_thread_started_ ?
                        "enabled" :
                        "not available; using waitKey fallback");
            }
        }
    }

    // 维持 UI 心跳的主循环函数
    void update_ui() {
        if (offline_display_) { update_offline_display(); return; }
        std::shared_ptr<open3d::geometry::TriangleMesh> mesh_to_render = nullptr;
        std::chrono::steady_clock::time_point mesh_received_at;
        std::optional<std::chrono::nanoseconds>
            mesh_source_timestamp;

        // 从交换区安全地取出新数据
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (new_mesh_available_) {
                mesh_to_render = latest_mesh_;
                mesh_received_at = latest_mesh_received_at_;
                mesh_source_timestamp =
                    latest_mesh_source_timestamp_;
                new_mesh_available_ = false;
            }
        }

        // 遍历更新所有渲染窗口
        // Present every due interpolation frame before any Open3D source
        // rendering. A slow source capture must not delay another camera's
        // already-ready display frame.
        if (interpolation_enabled_) {
            for (auto& item : visualizers_) {
                if (item.interpolator != nullptr) {
                    ShowReadyInterpolatedFrame(item);
                }
            }
            ProcessDisplayEvents();
        }

        for (auto& item : visualizers_) {
            const auto source_processing_started_at =
                std::chrono::steady_clock::now();
            RenderTimingSample render_timing;
            if (mesh_to_render != nullptr) {
                render_timing.source_age_ms = elapsed_ms(
                    mesh_received_at, source_processing_started_at);
            }

            try {
            if (mesh_to_render != nullptr) {
                if (interpolation_enabled_) {
                    // Keep one Open3D geometry and update its buffers. Recreating
                    // all render resources for every source mesh blocks image
                    // playback on large meshes.
                    const auto poll_started_at =
                        std::chrono::steady_clock::now();
                    item.vis->PollEvents();
                    render_timing.poll_events_ms += elapsed_ms(
                        poll_started_at,
                        std::chrono::steady_clock::now());
                }

                const auto geometry_update_started_at =
                    std::chrono::steady_clock::now();
                if (interpolation_enabled_) {
                    if (item.interpolation_render_mesh == nullptr) {
                        item.interpolation_render_mesh =
                            std::make_shared<
                                open3d::geometry::TriangleMesh>(
                                *mesh_to_render);
                        if (!item.vis->AddGeometry(
                                item.interpolation_render_mesh, true)) {
                            throw std::runtime_error(
                                "failed to add interpolation source mesh");
                        }
                    } else {
                        *item.interpolation_render_mesh = *mesh_to_render;
                        if (!item.vis->UpdateGeometry(
                                item.interpolation_render_mesh)) {
                            throw std::runtime_error(
                                "failed to update interpolation source mesh");
                        }
                    }
                } else {
                    item.vis->ClearGeometries();
                    if (!item.vis->AddGeometry(
                            mesh_to_render, item.is_first_frame)) {
                        throw std::runtime_error(
                            "failed to add source mesh");
                    }
                }

                // 光流要求相邻两张图使用相同视角；启用插帧时可锁定相机。
                if (item.is_first_frame ||
                    (interpolation_enabled_ && interpolation_lock_camera_)) {
                    auto& view_ctl = item.vis->GetViewControl();
                    view_ctl.SetFront(item.front);
                    view_ctl.SetLookat(item.lookat);
                    view_ctl.SetUp(item.up);
                    view_ctl.SetZoom(item.zoom);
                }
                item.is_first_frame = false;
                render_timing.geometry_update_ms = elapsed_ms(
                    geometry_update_started_at,
                    std::chrono::steady_clock::now());
            }

            if (!interpolation_enabled_) {
                // Preserve the original visualizer behavior when interpolation
                // is disabled.
                const auto poll_started_at =
                    std::chrono::steady_clock::now();
                item.vis->PollEvents();
                const double poll_events_ms = elapsed_ms(
                    poll_started_at,
                    std::chrono::steady_clock::now());
                const auto update_render_started_at =
                    std::chrono::steady_clock::now();
                item.vis->UpdateRender();
                const double update_render_ms = elapsed_ms(
                    update_render_started_at,
                    std::chrono::steady_clock::now());
                if (mesh_to_render != nullptr) {
                    const auto displayed_at =
                        std::chrono::steady_clock::now();
                    RecordRawDisplayFrame(
                        item,
                        displayed_at,
                        render_timing.source_age_ms,
                        render_timing.geometry_update_ms,
                        poll_events_ms,
                        update_render_ms,
                        elapsed_ms(
                            source_processing_started_at,
                            displayed_at));
                }
            } else if (interpolation_show_source_window_) {
                // A visible debug source window still needs event handling,
                // but it must not request a continuous redraw.
                const auto poll_started_at =
                    std::chrono::steady_clock::now();
                item.vis->PollEvents();
                render_timing.poll_events_ms += elapsed_ms(
                    poll_started_at,
                    std::chrono::steady_clock::now());
            }

            if (mesh_to_render != nullptr && item.interpolator != nullptr) {
                try {
                    const auto capture_started_at =
                        std::chrono::steady_clock::now();
                    auto captured_image =
                        item.vis->CaptureScreenFloatBuffer(true);
                    render_timing.capture_ms = elapsed_ms(
                        capture_started_at,
                        std::chrono::steady_clock::now());
                    if (captured_image == nullptr) {
                        throw std::runtime_error(
                            "Open3D returned no captured RGB image");
                    }

                    const auto conversion_started_at =
                        std::chrono::steady_clock::now();
                    cv::Mat rendered_frame =
                        open3d_float_rgb_to_bgr8(*captured_image);
                    render_timing.conversion_ms = elapsed_ms(
                        conversion_started_at,
                        std::chrono::steady_clock::now());

                    const auto validation_started_at =
                        std::chrono::steady_clock::now();
                    cv::Mat background_difference;
                    cv::absdiff(
                        rendered_frame,
                        cv::Scalar(
                            item.bg_color.z() * 255.0,
                            item.bg_color.y() * 255.0,
                            item.bg_color.x() * 255.0),
                        background_difference);
                    double maximum_background_difference = 0.0;
                    cv::minMaxLoc(
                        background_difference.reshape(1),
                        nullptr,
                        &maximum_background_difference);
                    if (maximum_background_difference <= 1.0) {
                        throw std::runtime_error(
                            "Open3D captured only the background; "
                            "the source mesh was not rendered");
                    }
                    render_timing.validation_ms = elapsed_ms(
                        validation_started_at,
                        std::chrono::steady_clock::now());

                    const auto submit_started_at =
                        std::chrono::steady_clock::now();
                    item.interpolator->SubmitFrame(
                        rendered_frame,
                        mesh_received_at,
                        mesh_source_timestamp);
                    render_timing.submit_ms = elapsed_ms(
                        submit_started_at,
                        std::chrono::steady_clock::now());
                    const auto source_processing_finished_at =
                        std::chrono::steady_clock::now();
                    render_timing.total_ms = elapsed_ms(
                        source_processing_started_at,
                        source_processing_finished_at);
                    RecordSourceFrame(
                        item, source_processing_finished_at);
                    RecordRenderDiagnostics(
                        item,
                        source_processing_finished_at,
                        render_timing);
                    RCLCPP_DEBUG(
                        this->get_logger(),
                        "[*] Source mesh update, render, and capture "
                        "completed in %.1f ms.",
                        render_timing.total_ms);
                } catch (const std::exception& error) {
                    RCLCPP_ERROR(
                        this->get_logger(),
                        "[!] Failed to capture rendered frame for interpolation: %s",
                        error.what());
                }
            }
            } catch (const std::exception& error) {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "[!] Source visualization update failed: %s",
                    error.what());
            }

            if (item.interpolator != nullptr) {
                const std::string interpolation_status =
                    item.interpolator->ConsumeStatus();
                if (!interpolation_status.empty()) {
                    RCLCPP_INFO(
                        this->get_logger(), "[GEN] %s",
                        interpolation_status.c_str());
                }

                const std::string interpolation_error =
                    item.interpolator->ConsumeError();
                if (!interpolation_error.empty()) {
                    RCLCPP_WARN(
                        this->get_logger(), "[?] %s",
                        interpolation_error.c_str());
                }
            }
        }

        // Source rendering may have taken longer than one display period.
        // Give the continuous timeline one immediate catch-up opportunity.
        if (interpolation_enabled_) {
            for (auto& item : visualizers_) {
                if (item.interpolator != nullptr) {
                    ShowReadyInterpolatedFrame(item);
                }
            }
            ProcessDisplayEvents();
        }
    }

    void cleanup() {
        for (auto& item : visualizers_) {
            item.interpolator.reset();
            if (item.native_interpolation_window != nullptr) {
                item.native_interpolation_window->Destroy();
            } else if (!item.interpolation_window_name.empty()) {
                cv::destroyWindow(item.interpolation_window_name);
            }
            item.vis->DestroyVisualizerWindow();
        }
    }

private:
    void ProcessDisplayEvents() {
        if (!interpolation_use_native_display_ &&
            highgui_window_thread_started_) {
            return;
        }

        const auto event_processing_started_at =
            std::chrono::steady_clock::now();
        if (interpolation_use_native_display_) {
            for (auto& item : visualizers_) {
                if (item.native_interpolation_window != nullptr) {
                    item.native_interpolation_window->PollEvents();
                }
            }
        } else {
            cv::waitKey(1);
        }
        const auto event_processing_finished_at =
            std::chrono::steady_clock::now();
        const double event_processing_ms =
            elapsed_ms(
                event_processing_started_at,
                event_processing_finished_at);
        if (fps_logging_enabled_) {
            DisplayEventDiagnostics& diagnostics =
                display_event_diagnostics_;
            if (!diagnostics.initialized) {
                diagnostics.initialized = true;
                diagnostics.window_started_at =
                    event_processing_finished_at;
            }
            diagnostics.event_processing.Add(event_processing_ms);
            const double elapsed_sec =
                std::chrono::duration<double>(
                    event_processing_finished_at -
                    diagnostics.window_started_at).count();
            if (elapsed_sec >= fps_logging_interval_sec_) {
                RCLCPP_INFO(
                    this->get_logger(),
                    "[DISPLAY-EVENT] %s event pump: %zu calls | "
                    "avg %.1f ms | max %.1f ms | %.1f s window.",
                    interpolation_display_backend_resolved_.c_str(),
                    diagnostics.event_processing.sample_count,
                    diagnostics.event_processing.Average(),
                    diagnostics.event_processing.maximum_ms,
                    elapsed_sec);
                diagnostics.event_processing.Reset();
                diagnostics.window_started_at =
                    event_processing_finished_at;
            }
        }
        if (event_processing_ms > 100.0 &&
            event_processing_finished_at -
                last_display_event_slow_warning_at_ >
                std::chrono::seconds(2)) {
            RCLCPP_WARN(
                this->get_logger(),
                "[?] %s display event pump blocked for %.1f ms.",
                interpolation_display_backend_resolved_.c_str(),
                event_processing_ms);
            last_display_event_slow_warning_at_ =
                event_processing_finished_at;
        }
    }

    void ShowReadyInterpolatedFrame(CamConfig& item) {
        cv::Mat interpolated_frame;
        pointcloud_visualization::DisDisplayTiming timing;
        if (!item.interpolator->TryGetDisplayFrame(
                interpolated_frame, &timing)) {
            return;
        }

        if (interpolation_diagnostic_overlay_) {
            item.displayed_interpolated_frame =
                interpolated_frame.clone();
            const std::string diagnostic_label =
                "S" + std::to_string(timing.sequence_id) + " " +
                std::to_string(timing.frame_index) + "/" +
                std::to_string(timing.frame_count);
            cv::putText(
                item.displayed_interpolated_frame,
                diagnostic_label,
                cv::Point(18, 36),
                cv::FONT_HERSHEY_SIMPLEX,
                0.8,
                cv::Scalar(0, 0, 0),
                4,
                cv::LINE_AA);
            cv::putText(
                item.displayed_interpolated_frame,
                diagnostic_label,
                cv::Point(18, 36),
                cv::FONT_HERSHEY_SIMPLEX,
                0.8,
                cv::Scalar(255, 255, 255),
                1,
                cv::LINE_AA);
        } else {
            item.displayed_interpolated_frame =
                std::move(interpolated_frame);
        }
        const auto presentation_started_at =
            std::chrono::steady_clock::now();
        bool presentation_succeeded = true;
        if (item.native_interpolation_window != nullptr) {
            presentation_succeeded =
                item.native_interpolation_window->Present(
                    item.displayed_interpolated_frame);
        } else {
            cv::imshow(
                item.interpolation_window_name,
                item.displayed_interpolated_frame);
        }
        const auto presentation_finished_at =
            std::chrono::steady_clock::now();
        if (!presentation_succeeded) {
            if (!item.display_failure_reported) {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "[!] %s display presentation failed: %s",
                    interpolation_display_backend_resolved_.c_str(),
                    item.native_interpolation_window->
                        LastError().c_str());
                item.display_failure_reported = true;
            }
            return;
        }
        item.display_failure_reported = false;
        const double presentation_ms = elapsed_ms(
            presentation_started_at,
            presentation_finished_at);
        if (presentation_ms > 100.0 &&
            presentation_finished_at -
                last_display_presentation_slow_warning_at_ >
                std::chrono::seconds(2)) {
            RCLCPP_WARN(
                this->get_logger(),
                "[?] %s frame presentation blocked for %.1f ms.",
                interpolation_display_backend_resolved_.c_str(),
                presentation_ms);
            last_display_presentation_slow_warning_at_ =
                presentation_finished_at;
        }
        RecordInterpolatedFrame(
            item,
            presentation_finished_at,
            timing,
            presentation_ms);
    }

    void InitializeFpsWindow(
        FpsWindow& window,
        std::chrono::steady_clock::time_point now) {
        window.initialized = true;
        window.window_started_at = now;
        window.last_frame_at = now;
        window.interval_count = 0;
        window.maximum_gap_ms = 0.0;
        window.playback_interval_count = 0;
        window.playback_interval_sum_sec = 0.0;
    }

    void RecordRenderDiagnostics(
        CamConfig& item,
        std::chrono::steady_clock::time_point now,
        const RenderTimingSample& sample) {
        if (!fps_logging_enabled_) {
            return;
        }

        RenderDiagnosticsWindow& diagnostics =
            item.render_diagnostics;
        if (!diagnostics.initialized) {
            diagnostics.initialized = true;
            diagnostics.window_started_at = now;
        }
        diagnostics.source_age.Add(sample.source_age_ms);
        diagnostics.poll_events.Add(sample.poll_events_ms);
        diagnostics.geometry_update.Add(
            sample.geometry_update_ms);
        diagnostics.capture.Add(sample.capture_ms);
        diagnostics.conversion.Add(sample.conversion_ms);
        diagnostics.validation.Add(sample.validation_ms);
        diagnostics.submit.Add(sample.submit_ms);
        diagnostics.total.Add(sample.total_ms);

        const double elapsed_sec = std::chrono::duration<double>(
            now - diagnostics.window_started_at).count();
        if (elapsed_sec < fps_logging_interval_sec_) {
            return;
        }

        RCLCPP_INFO(
            this->get_logger(),
            "[RENDER] \"%s\": %zu source frames | age avg/max "
            "%.1f/%.1f ms | poll %.1f/%.1f | geometry %.1f/%.1f | "
            "capture %.1f/%.1f | convert %.1f/%.1f | validate "
            "%.1f/%.1f | submit %.1f/%.1f | total %.1f/%.1f ms | "
            "%.1f s window.",
            item.name.c_str(),
            diagnostics.total.sample_count,
            diagnostics.source_age.Average(),
            diagnostics.source_age.maximum_ms,
            diagnostics.poll_events.Average(),
            diagnostics.poll_events.maximum_ms,
            diagnostics.geometry_update.Average(),
            diagnostics.geometry_update.maximum_ms,
            diagnostics.capture.Average(),
            diagnostics.capture.maximum_ms,
            diagnostics.conversion.Average(),
            diagnostics.conversion.maximum_ms,
            diagnostics.validation.Average(),
            diagnostics.validation.maximum_ms,
            diagnostics.submit.Average(),
            diagnostics.submit.maximum_ms,
            diagnostics.total.Average(),
            diagnostics.total.maximum_ms,
            elapsed_sec);

        diagnostics.source_age.Reset();
        diagnostics.poll_events.Reset();
        diagnostics.geometry_update.Reset();
        diagnostics.capture.Reset();
        diagnostics.conversion.Reset();
        diagnostics.validation.Reset();
        diagnostics.submit.Reset();
        diagnostics.total.Reset();
        diagnostics.window_started_at = now;
    }

    void RecordRawDisplayFrame(
        CamConfig& item,
        std::chrono::steady_clock::time_point now,
        double source_age_ms,
        double geometry_update_ms,
        double poll_events_ms,
        double update_render_ms,
        double total_ms) {
        if (!fps_logging_enabled_) {
            return;
        }

        RawDisplayDiagnostics& diagnostics =
            item.raw_display_diagnostics;
        diagnostics.source_age.Add(source_age_ms);
        diagnostics.geometry_update.Add(geometry_update_ms);
        diagnostics.poll_events.Add(poll_events_ms);
        diagnostics.update_render.Add(update_render_ms);
        diagnostics.total.Add(total_ms);

        FpsWindow& window = diagnostics.fps;
        if (!window.initialized) {
            InitializeFpsWindow(window, now);
            return;
        }

        const double gap_sec = std::chrono::duration<double>(
            now - window.last_frame_at).count();
        window.last_frame_at = now;
        ++window.interval_count;
        window.maximum_gap_ms =
            std::max(window.maximum_gap_ms, gap_sec * 1000.0);

        const double elapsed_sec = std::chrono::duration<double>(
            now - window.window_started_at).count();
        if (elapsed_sec < fps_logging_interval_sec_) {
            return;
        }

        const double measured_fps =
            static_cast<double>(window.interval_count) / elapsed_sec;
        const std::uint64_t superseded_total =
            superseded_mesh_count_.load();
        const std::uint64_t superseded_delta =
            superseded_total -
            diagnostics.last_reported_superseded;
        diagnostics.last_reported_superseded =
            superseded_total;
        RCLCPP_INFO(
            this->get_logger(),
            "[DISPLAY-RAW] \"%s\": content-boundary %.2f FPS | "
            "%.1f s window | max gap %.0f ms | source age avg/max "
            "%.1f/%.1f ms | geometry %.1f/%.1f | poll %.1f/%.1f | "
            "update-render %.1f/%.1f | total %.1f/%.1f ms | "
            "superseded +%llu (total %llu).",
            item.name.c_str(),
            measured_fps,
            elapsed_sec,
            window.maximum_gap_ms,
            diagnostics.source_age.Average(),
            diagnostics.source_age.maximum_ms,
            diagnostics.geometry_update.Average(),
            diagnostics.geometry_update.maximum_ms,
            diagnostics.poll_events.Average(),
            diagnostics.poll_events.maximum_ms,
            diagnostics.update_render.Average(),
            diagnostics.update_render.maximum_ms,
            diagnostics.total.Average(),
            diagnostics.total.maximum_ms,
            static_cast<unsigned long long>(superseded_delta),
            static_cast<unsigned long long>(superseded_total));

        diagnostics.source_age.Reset();
        diagnostics.geometry_update.Reset();
        diagnostics.poll_events.Reset();
        diagnostics.update_render.Reset();
        diagnostics.total.Reset();
        InitializeFpsWindow(window, now);
    }

    void RecordSourceFrame(
        CamConfig& item,
        std::chrono::steady_clock::time_point now) {
        if (!fps_logging_enabled_) {
            return;
        }

        FpsWindow& window = item.source_fps;
        if (!window.initialized) {
            InitializeFpsWindow(window, now);
            return;
        }

        const double gap_sec = std::chrono::duration<double>(
            now - window.last_frame_at).count();
        window.last_frame_at = now;
        ++window.interval_count;
        window.maximum_gap_ms =
            std::max(window.maximum_gap_ms, gap_sec * 1000.0);

        const double elapsed_sec = std::chrono::duration<double>(
            now - window.window_started_at).count();
        if (elapsed_sec < fps_logging_interval_sec_) {
            return;
        }

        const double measured_fps =
            static_cast<double>(window.interval_count) / elapsed_sec;
        const std::uint64_t superseded_total =
            superseded_mesh_count_.load();
        const std::uint64_t superseded_delta =
            superseded_total -
            item.source_last_reported_superseded;
        item.source_last_reported_superseded =
            superseded_total;
        RCLCPP_INFO(
            this->get_logger(),
            "[SOURCE] Captured \"%s\": %.2f FPS | %.1f s window | "
            "max gap %.0f ms | superseded +%llu (total %llu).",
            item.name.c_str(),
            measured_fps,
            elapsed_sec,
            window.maximum_gap_ms,
            static_cast<unsigned long long>(superseded_delta),
            static_cast<unsigned long long>(superseded_total));

        InitializeFpsWindow(window, now);
    }

    void RecordInterpolatedFrame(
        CamConfig& item,
        std::chrono::steady_clock::time_point now,
        const pointcloud_visualization::DisDisplayTiming& timing,
        double presentation_ms) {
        if (!fps_logging_enabled_) {
            return;
        }

        InterpolationDisplayDiagnostics& diagnostics =
            item.interpolation_display_diagnostics;
        diagnostics.presentation.Add(presentation_ms);
        diagnostics.scheduled_lateness.Add(
            timing.scheduled_lateness_ms);
        diagnostics.source_end_age.Add(
            timing.source_end_age_ms);
        if (timing.starts_new_sequence) {
            ++diagnostics.sequences_started_window;
        }

        bool order_error =
            timing.frame_count == 0 ||
            timing.frame_index == 0 ||
            timing.frame_index > timing.frame_count;
        if (diagnostics.order_initialized) {
            if (timing.sequence_id ==
                    diagnostics.last_sequence_id) {
                order_error =
                    order_error ||
                    timing.frame_index !=
                        diagnostics.last_frame_index + 1;
            } else {
                order_error =
                    order_error ||
                    timing.sequence_id !=
                        diagnostics.last_sequence_id + 1 ||
                    diagnostics.last_frame_index !=
                        diagnostics.last_frame_count ||
                    timing.frame_index != 1;
            }
        }
        if (order_error) {
            ++diagnostics.order_errors_window;
            ++diagnostics.order_errors_total;
        }
        diagnostics.order_initialized = true;
        diagnostics.last_sequence_id = timing.sequence_id;
        diagnostics.last_frame_index = timing.frame_index;
        diagnostics.last_frame_count = timing.frame_count;

        FpsWindow& window = item.interpolation_fps;
        if (!window.initialized) {
            InitializeFpsWindow(window, now);
            return;
        }

        const double gap_sec = std::chrono::duration<double>(
            now - window.last_frame_at).count();
        window.last_frame_at = now;
        ++window.interval_count;
        window.maximum_gap_ms =
            std::max(window.maximum_gap_ms, gap_sec * 1000.0);
        if (!timing.starts_new_sequence) {
            ++window.playback_interval_count;
            window.playback_interval_sum_sec += gap_sec;
        }

        const double elapsed_sec = std::chrono::duration<double>(
            now - window.window_started_at).count();
        if (elapsed_sec < fps_logging_interval_sec_) {
            return;
        }

        const double effective_fps =
            static_cast<double>(window.interval_count) / elapsed_sec;
        const double playback_fps =
            window.playback_interval_count > 0 &&
                    window.playback_interval_sum_sec > 0.0 ?
                static_cast<double>(
                    window.playback_interval_count) /
                    window.playback_interval_sum_sec :
                effective_fps;
        const auto queue_stats =
            item.interpolator->GetQueueStats();
        const std::uint64_t coalesced_delta =
            queue_stats.coalesced_source_frames -
            diagnostics.last_reported_coalesced;
        diagnostics.last_reported_coalesced =
            queue_stats.coalesced_source_frames;
        RCLCPP_INFO(
            this->get_logger(),
            "[DISPLAY] \"%s\": backend %s | submit %.1f FPS | "
            "playback %.1f FPS | %.1f s window | max gap %.0f ms | "
            "present avg/max %.1f/%.1f ms | scheduled late avg/max "
            "%.1f/%.1f ms | endpoint age avg/max %.1f/%.1f ms | "
            "sequences +%llu | order errors +%llu (total %llu).",
            item.interpolation_window_name.c_str(),
            interpolation_display_backend_resolved_.c_str(),
            effective_fps,
            playback_fps,
            elapsed_sec,
            window.maximum_gap_ms,
            diagnostics.presentation.Average(),
            diagnostics.presentation.maximum_ms,
            diagnostics.scheduled_lateness.Average(),
            diagnostics.scheduled_lateness.maximum_ms,
            diagnostics.source_end_age.Average(),
            diagnostics.source_end_age.maximum_ms,
            static_cast<unsigned long long>(
                diagnostics.sequences_started_window),
            static_cast<unsigned long long>(
                diagnostics.order_errors_window),
            static_cast<unsigned long long>(
                diagnostics.order_errors_total));
        RCLCPP_INFO(
            this->get_logger(),
            "[PIPE] Last S%llu %zu/%zu source %llu->%llu | span "
            "%.1f ms | segment coalesced %zu | queue %zu pending / "
            "%zu ready / %zu active | worker %s | generated %llu | "
            "coalesced +%llu (total %llu).",
            static_cast<unsigned long long>(timing.sequence_id),
            timing.frame_index,
            timing.frame_count,
            static_cast<unsigned long long>(
                timing.source_begin_id),
            static_cast<unsigned long long>(
                timing.source_end_id),
            timing.source_span_ms,
            timing.coalesced_source_frames,
            queue_stats.pending_pairs,
            queue_stats.ready_sequences,
            queue_stats.active_frames_remaining,
            queue_stats.worker_busy ? "busy" : "idle",
            static_cast<unsigned long long>(
                queue_stats.generated_sequences),
            static_cast<unsigned long long>(coalesced_delta),
            static_cast<unsigned long long>(
                queue_stats.coalesced_source_frames));

        diagnostics.presentation.Reset();
        diagnostics.scheduled_lateness.Reset();
        diagnostics.source_end_age.Reset();
        diagnostics.order_errors_window = 0;
        diagnostics.sequences_started_window = 0;
        InitializeFpsWindow(window, now);
    }

    void RecordReceivedMesh(
        std::chrono::steady_clock::time_point received_at,
        std::chrono::steady_clock::time_point callback_finished_at,
        std::size_t vertex_count,
        std::size_t triangle_count,
        bool superseded_previous_mesh) {
        if (!fps_logging_enabled_) {
            return;
        }

        rx_diagnostics_.callback.Add(
            elapsed_ms(received_at, callback_finished_at));
        rx_diagnostics_.vertex_count_sum += vertex_count;
        rx_diagnostics_.triangle_count_sum += triangle_count;
        if (superseded_previous_mesh) {
            ++rx_diagnostics_.superseded_window;
        }

        FpsWindow& window = rx_diagnostics_.fps;
        if (!window.initialized) {
            InitializeFpsWindow(window, received_at);
            return;
        }

        const double gap_sec = std::chrono::duration<double>(
            received_at - window.last_frame_at).count();
        window.last_frame_at = received_at;
        ++window.interval_count;
        window.maximum_gap_ms =
            std::max(window.maximum_gap_ms, gap_sec * 1000.0);

        const double elapsed_sec = std::chrono::duration<double>(
            received_at - window.window_started_at).count();
        if (elapsed_sec < fps_logging_interval_sec_) {
            return;
        }

        const double received_fps =
            static_cast<double>(window.interval_count) / elapsed_sec;
        const std::size_t sample_count =
            rx_diagnostics_.callback.sample_count;
        const double average_vertices = sample_count > 0 ?
            static_cast<double>(
                rx_diagnostics_.vertex_count_sum) /
                static_cast<double>(sample_count) :
            0.0;
        const double average_triangles = sample_count > 0 ?
            static_cast<double>(
                rx_diagnostics_.triangle_count_sum) /
                static_cast<double>(sample_count) :
            0.0;
        RCLCPP_INFO(
            this->get_logger(),
            "[RX] Accepted mesh: %.2f FPS | %.1f s window | max gap "
            "%.0f ms | callback avg/max %.1f/%.1f ms | vertices avg "
            "%.0f | triangles avg %.0f | superseded in handoff "
            "+%llu.",
            received_fps,
            elapsed_sec,
            window.maximum_gap_ms,
            rx_diagnostics_.callback.Average(),
            rx_diagnostics_.callback.maximum_ms,
            average_vertices,
            average_triangles,
            static_cast<unsigned long long>(
                rx_diagnostics_.superseded_window));

        rx_diagnostics_.callback.Reset();
        rx_diagnostics_.vertex_count_sum = 0;
        rx_diagnostics_.triangle_count_sum = 0;
        rx_diagnostics_.superseded_window = 0;
        InitializeFpsWindow(window, received_at);
    }


    // Pair by the acquisition stamp, never by callback arrival order.
    using Nav = pc_msgs::msg::PlaneState;
    using MeshMessage = pc_msgs::msg::O3DMesh;
    std::map<int64_t, Nav::ConstSharedPtr> nav_pending_;
    std::map<int64_t, MeshMessage::SharedPtr> mesh_pending_;
    rclcpp::Subscription<Nav>::SharedPtr nav_sub_;
    Nav::ConstSharedPtr nav_origin_;
    Eigen::Matrix4d current_nav_ = Eigen::Matrix4d::Identity();
    static int64_t stamp_key(const std_msgs::msg::Header& h) {
        return int64_t(h.stamp.sec)*1000000000LL+h.stamp.nanosec;
    }
    void pair_messages() {
        while (!mesh_pending_.empty()) {
            auto mesh = mesh_pending_.begin();
            auto state = nav_pending_.find(mesh->first);
            if (state == nav_pending_.end()) break;
            const auto& n = *state->second;
            if (!nav_origin_) nav_origin_ = state->second;
            const auto& o = *nav_origin_;
            const double c = o.course*M_PI/180.;
            const double e = (n.longitude-o.longitude)*111320.*std::cos(o.latitude*M_PI/180.);
            const double north = (n.latitude-o.latitude)*111320.;
            // Local scan -> first scan's navigation reference frame.
            current_nav_.setIdentity();
            current_nav_.block<3,3>(0,0) =
                Eigen::AngleAxisd(c-n.course*M_PI/180., Eigen::Vector3d::UnitZ()).toRotationMatrix();
            current_nav_.block<3,1>(0,3) << std::cos(c)*e-std::sin(c)*north,
                std::sin(c)*e+std::cos(c)*north, n.altitude-o.altitude;
            auto message = mesh->second;
            mesh_pending_.erase(mesh);
            nav_pending_.erase(state);
            mesh_callback(message);
        }
    }
    void subscribe_navigation() {
        const auto topic = this->declare_parameter<std::string>("plane_state_topic", "/io/plane/state");
        nav_sub_ = this->create_subscription<Nav>(topic, 32, [this](Nav::ConstSharedPtr nav) {
            nav_pending_[stamp_key(nav->header)] = nav;
            if (nav_pending_.size() > 32) nav_pending_.erase(nav_pending_.begin());
            pair_messages();
        });
    }
    void queue_mesh(MeshMessage::SharedPtr mesh) {
        mesh_pending_[stamp_key(mesh->header)] = mesh;
        if (mesh_pending_.size() > 8) {
            RCLCPP_WARN(this->get_logger(), "No matching PlaneState stamp for oldest mesh");
            mesh_pending_.erase(mesh_pending_.begin());
        }
        pair_messages();
    }

    bool offline_display_ = false;
    std::deque<offline_terrain::SceneFrame> offline_frames_;
    offline_terrain::Coverage offline_coverage_;
    std::optional<offline_terrain::SceneFrame> offline_previous_, offline_next_;
    std::optional<offline_terrain::Segment> offline_segment_;
    Eigen::Vector2d offline_heading_{0., 1.};
    unsigned offline_step_ = 0;
    std::chrono::steady_clock::time_point offline_due_{};
    pointcloud_visualization::NativeFrameWindow offline_window_;

    // The main thread owns the window and plays each adjacent pair over 60 steps.
    void update_offline_display() {
        if (!offline_window_.IsOpen() && !offline_window_.Create("Terrain", 800, 600)) {
            RCLCPP_ERROR(this->get_logger(), "%s", offline_window_.LastError().c_str());
            rclcpp::shutdown();
            return;
        }
        offline_window_.PollEvents();
        if (!offline_window_.IsOpen()) { rclcpp::shutdown(); return; }
        auto take_frame = [this]() -> std::optional<offline_terrain::SceneFrame> {
            offline_terrain::SceneFrame frame;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (offline_frames_.empty()) return std::nullopt;
                frame = std::move(offline_frames_.front());
                offline_frames_.pop_front();
            }
            frame.cumulative = offline_coverage_.append(frame.update, Eigen::Matrix4d::Identity());
            return frame;
        };
        if (!offline_previous_) offline_previous_ = take_frame();
        if (!offline_previous_) return;
        if (!offline_next_) {
            offline_next_ = take_frame();
            if (!offline_next_) return;
            offline_segment_.emplace(*offline_previous_, *offline_next_, offline_heading_, offline_step_ == 0);
            offline_due_ = std::chrono::steady_clock::now();
        }
        if (std::chrono::steady_clock::now() < offline_due_) return;
        auto image = offline_segment_->draw(*offline_previous_, *offline_next_, offline_step_/60.);
        cv::Mat rgb(600, 800, CV_8UC3, image.data_.data()), bgr;
        cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
        offline_window_.Present(bgr);
        offline_due_ += std::chrono::microseconds(33333);
        if (++offline_step_ > 60) {
            offline_heading_ = offline_segment_->desired;
            offline_previous_ = std::move(offline_next_);
            offline_next_.reset();
            offline_step_ = 1; // The common endpoint was already shown.
        }
    }

    void mesh_callback(const pc_msgs::msg::O3DMesh::SharedPtr msg) {
        const auto mesh_received_at =
            std::chrono::steady_clock::now();
        if (msg->vertices.empty() ||
            msg->vertices.size() % 3 != 0) {
            RCLCPP_WARN(
                this->get_logger(),
                "[?] Rejected mesh with an empty or malformed "
                "vertex array.");
            return;
        }
        if (msg->triangles.empty() ||
            msg->triangles.size() % 3 != 0) {
            RCLCPP_WARN(
                this->get_logger(),
                "[?] Rejected mesh with an empty or malformed "
                "triangle array.");
            return;
        }
        if ((!msg->vertex_normals.empty() &&
             msg->vertex_normals.size() != msg->vertices.size()) ||
            (!msg->vertex_colors.empty() &&
             msg->vertex_colors.size() != msg->vertices.size())) {
            RCLCPP_WARN(
                this->get_logger(),
                "[?] Rejected mesh whose normal/color count does "
                "not match its vertex count.");
            return;
        }

        std::optional<std::chrono::nanoseconds>
            mesh_source_timestamp;
        if (msg->header.stamp.sec != 0 ||
            msg->header.stamp.nanosec != 0U) {
            mesh_source_timestamp =
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::seconds(
                        msg->header.stamp.sec) +
                    std::chrono::nanoseconds(
                        msg->header.stamp.nanosec));
        }
        auto mesh = std::make_shared<open3d::geometry::TriangleMesh>();

        // 1. 反序列化：还原顶点
        size_t num_vertices = msg->vertices.size() / 3;
        mesh->vertices_.reserve(num_vertices);
        for (size_t i = 0; i < num_vertices; ++i) {
            if (!std::isfinite(msg->vertices[i*3]) ||
                !std::isfinite(msg->vertices[i*3+1]) ||
                !std::isfinite(msg->vertices[i*3+2])) {
                RCLCPP_WARN(
                    this->get_logger(),
                    "[?] Rejected mesh containing a non-finite vertex.");
                return;
            }
            mesh->vertices_.emplace_back(msg->vertices[i*3], msg->vertices[i*3+1], msg->vertices[i*3+2]);
        }

        // 2. 反序列化：还原面片 (Triangle indices)
        size_t num_triangles = msg->triangles.size() / 3;
        mesh->triangles_.reserve(num_triangles);
        for (size_t i = 0; i < num_triangles; ++i) {
            const auto first_index = msg->triangles[i*3];
            const auto second_index = msg->triangles[i*3+1];
            const auto third_index = msg->triangles[i*3+2];
            if (first_index < 0 ||
                second_index < 0 ||
                third_index < 0 ||
                static_cast<size_t>(first_index) >= num_vertices ||
                static_cast<size_t>(second_index) >= num_vertices ||
                static_cast<size_t>(third_index) >= num_vertices) {
                RCLCPP_WARN(
                    this->get_logger(),
                    "[?] Rejected mesh containing an out-of-range "
                    "triangle index.");
                return;
            }
            mesh->triangles_.emplace_back(msg->triangles[i*3], msg->triangles[i*3+1], msg->triangles[i*3+2]);
        }

        // 3. 反序列化：还原法线
        if (!msg->vertex_normals.empty()) {
            size_t num_normals = msg->vertex_normals.size() / 3;
            mesh->vertex_normals_.reserve(num_normals);
            for (size_t i = 0; i < num_normals; ++i) {
                if (!std::isfinite(msg->vertex_normals[i*3]) ||
                    !std::isfinite(msg->vertex_normals[i*3+1]) ||
                    !std::isfinite(msg->vertex_normals[i*3+2])) {
                    RCLCPP_WARN(
                        this->get_logger(),
                        "[?] Rejected mesh containing a non-finite "
                        "vertex normal.");
                    return;
                }
                mesh->vertex_normals_.emplace_back(msg->vertex_normals[i*3], msg->vertex_normals[i*3+1], msg->vertex_normals[i*3+2]);
            }
        }

        // 4. 反序列化：还原颜色
        if (!msg->vertex_colors.empty()) {
            size_t num_colors = msg->vertex_colors.size() / 3;
            mesh->vertex_colors_.reserve(num_colors);
            for (size_t i = 0; i < num_colors; ++i) {
                if (!std::isfinite(msg->vertex_colors[i*3]) ||
                    !std::isfinite(msg->vertex_colors[i*3+1]) ||
                    !std::isfinite(msg->vertex_colors[i*3+2])) {
                    RCLCPP_WARN(
                        this->get_logger(),
                        "[?] Rejected mesh containing a non-finite "
                        "vertex color.");
                    return;
                }
                mesh->vertex_colors_.emplace_back(msg->vertex_colors[i*3], msg->vertex_colors[i*3+1], msg->vertex_colors[i*3+2]);
            }
        }

        if (offline_display_) {
            // Aligned mesh is already in world coordinates. Navigation drives only the camera.
            std::lock_guard<std::mutex> lock(mutex_);
            offline_frames_.push_back({current_nav_, mesh, {}});
        } else {
            // 5. 线程安全的数据投递
            bool superseded_previous_mesh = false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (new_mesh_available_) {
                    ++superseded_mesh_count_;
                    superseded_previous_mesh = true;
                }
                latest_mesh_ = mesh;
                latest_mesh_received_at_ = mesh_received_at;
                latest_mesh_source_timestamp_ =
                    mesh_source_timestamp;
                new_mesh_available_ = true;
            }
            RecordReceivedMesh(
                mesh_received_at,
                std::chrono::steady_clock::now(),
                num_vertices,
                num_triangles,
                superseded_previous_mesh);
        }

        static size_t rx_frame_seq = 0;
        ++rx_frame_seq;
        auto callback_end_at = std::chrono::steady_clock::now();
        double proc_ms = std::chrono::duration<double, std::milli>(callback_end_at - mesh_received_at).count();
        RCLCPP_INFO(this->get_logger(),
            "[STAGE-DONE] visualization: Frame %zu received | Vertices: %zu, Triangles: %zu | Time: %.2f ms",
            rx_frame_seq, num_vertices, num_triangles, proc_ms);
    }

    std::vector<CamConfig> visualizers_;
    bool fps_logging_enabled_ = true;
    double fps_logging_interval_sec_ = 5.0;
    bool interpolation_enabled_ = false;
    int interpolation_intermediate_frames_ = 4;
    double interpolation_flow_scale_ = 0.25;
    int interpolation_dis_preset_ =
        cv::DISOpticalFlow::PRESET_ULTRAFAST;
    std::string interpolation_dis_preset_name_ = "ultrafast";
    bool interpolation_bidirectional_flow_ = false;
    std::string interpolation_timing_source_ = "arrival";
    bool interpolation_use_message_timestamps_ = false;
    bool interpolation_lock_camera_ = false;
    bool interpolation_show_source_window_ = false;
    std::string interpolation_display_backend_requested_ = "auto";
    std::string interpolation_display_backend_resolved_ = "highgui";
    bool interpolation_use_native_display_ = false;
    bool interpolation_diagnostic_overlay_ = false;
    std::string interpolation_window_suffix_ = " - DIS Interpolated";
    bool highgui_window_thread_started_ = false;
    std::chrono::steady_clock::time_point
        last_display_event_slow_warning_at_;
    std::chrono::steady_clock::time_point
        last_display_presentation_slow_warning_at_;
    RxDiagnostics rx_diagnostics_;
    DisplayEventDiagnostics display_event_diagnostics_;

    // 线程同步
    std::mutex mutex_;
    std::shared_ptr<open3d::geometry::TriangleMesh> latest_mesh_;
    std::chrono::steady_clock::time_point latest_mesh_received_at_;
    std::optional<std::chrono::nanoseconds>
        latest_mesh_source_timestamp_;
    std::atomic<std::uint64_t> superseded_mesh_count_{0};
    bool new_mesh_available_;

    rclcpp::Subscription<pc_msgs::msg::O3DMesh>::SharedPtr subscription_;
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<VisualizationNode>();

    // 1. 将 ROS 2 的通讯自旋(spin) 放到后台线程
    std::thread ros_thread([&node]() {
        rclcpp::spin(node);
    });

    // 2. 将主线程保留给 Open3D，维持 UI 刷新
    while (rclcpp::ok()) {
        node->update_ui();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // 3. 清理流程
    node->cleanup();
    rclcpp::shutdown();

    if (ros_thread.joinable()) {
        ros_thread.join();
    }

    return 0;
}
