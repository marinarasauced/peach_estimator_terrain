// =================================================================================================
// node.cpp
//
// Date : 2026-12-08
// Created by : Marina NELSON
//
// This file implements the ROS 2 terrain estimator node, sensor callbacks, time-aligned pose and
// joint buffers, diagnostics, and marker visualization.
//
// =================================================================================================

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <utility>

#include "peach_estimators_terrain/node.hpp"


namespace peach::estimators::terrain {

    namespace impl {

        /// Length of the odometry history in seconds.
        inline constexpr double POSE_HISTORY = 1.0;

        /// Backward timestamp jump in seconds treated as a simulator or clock reset rather than packet reordering.
        inline constexpr double RESET_JUMP = 0.2;

        using visualization_msgs::msg::Marker;


        /**
         * @brief Converts a period to a duration.
         * 
         * @param seconds Period in seconds.
         * 
         * @return The period in nanoseconds.
         */
        std::chrono::nanoseconds period(
            double seconds
        )
        {
            return std::chrono::nanoseconds(static_cast<std::int64_t>(seconds * 1e9));
        }


        /**
         * @brief Returns the color of a height on a blue to red scale.
         * 
         * @param fraction Height between 0 (blue) and 1 (red); clamped.
         * 
         * @return The color with alpha 1.
         */
        std_msgs::msg::ColorRGBA color(
            float fraction
        )
        {
            static constexpr float STOPS[5][3] = {
                {0.08f, 0.20f, 0.82f}, // blue
                {0.00f, 0.70f, 0.92f}, // cyan
                {0.18f, 0.82f, 0.32f}, // green
                {0.98f, 0.80f, 0.08f}, // yellow
                {0.86f, 0.12f, 0.08f}, // red
            };
            const float x = std::clamp(fraction, 0.0f, 1.0f) * 4.0f;
            const int i = std::min(static_cast<int>(x), 3);
            const float u = x - static_cast<float>(i);
            std_msgs::msg::ColorRGBA c;
            c.r = STOPS[i][0] + u * (STOPS[i + 1][0] - STOPS[i][0]);
            c.g = STOPS[i][1] + u * (STOPS[i + 1][1] - STOPS[i][1]);
            c.b = STOPS[i][2] + u * (STOPS[i + 1][2] - STOPS[i][2]);
            c.a = 1.0f;

            return c;
        }

    } // namespace impl


    Node::Node(
        const rclcpp::NodeOptions& options
    ) :
        rclcpp::Node("peach_estimators_terrain", options),
        config_(declare_config(*this)),
        map_(config_.map)
    {
        const auto sensor_qos = rclcpp::SensorDataQoS();
        const rclcpp::QoS depth_qos = config_.depth_qos == "default" ? rclcpp::QoS(config_.depth_qos_depth) : rclcpp::SensorDataQoS().keep_last(config_.depth_qos_depth);
        if (!config_.topics.depth.empty()) {
            depth_sub_ = create_subscription<sensor_msgs::msg::Image>(config_.topics.depth, depth_qos, [this](const sensor_msgs::msg::Image& m) { on_depth(m); });
            camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(config_.topics.camera_info, sensor_qos, [this](const sensor_msgs::msg::CameraInfo& m) { on_camera_info(m); });
        }
        if (!config_.topics.cloud.empty()) {
            cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(config_.topics.cloud, sensor_qos, [this](const sensor_msgs::msg::PointCloud2& m) { on_cloud(m); });
        }
        odometry_sub_ = create_subscription<nav_msgs::msg::Odometry>(config_.topics.odometry, sensor_qos, [this](const nav_msgs::msg::Odometry& m) { on_odometry(m); });
        self_filter_.body = config_.body;
        if (config_.legs.enabled) {
            joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(config_.topics.joint_states, sensor_qos, [this](const sensor_msgs::msg::JointState& m) { on_joint_state(m); });
        }
        terrain_pub_ = create_publisher<peach_estimators_terrain::msg::Terrain>(config_.topics.terrain, sensor_qos);
        if (!config_.topics.diagnostic.empty()) {
            diagnostic_pub_ = create_publisher<peach_estimators_terrain::msg::Diagnostic>(config_.topics.diagnostic, rclcpp::QoS(10));
        }
        publish_timer_ = rclcpp::create_timer(this, get_clock(), impl::period(1.0 / config_.publish_rate), [this] { publish(); });
        if (config_.visualization.enabled) {
            markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(config_.topics.markers, rclcpp::QoS(1));
            markers_timer_ = rclcpp::create_timer(this, get_clock(), impl::period(1.0 / config_.visualization.rate), [this] { publish_markers(); });
        }

        terrain_msg_.header.frame_id = config_.frame_id;
        terrain_msg_.spacing = config_.map.spacing;
        terrain_msg_.columns = static_cast<std::uint32_t>(config_.map.columns);
        terrain_msg_.rows = static_cast<std::uint32_t>(config_.map.rows);
        diagnostic_msg_.header.frame_id = config_.frame_id;

        RCLCPP_INFO(get_logger(), "terrain estimator : %zu x %zu cells of %.3f m, depth '%s', cloud '%s', publish %.1f Hz, visibility %s, markers %s", config_.map.columns, config_.map.rows, config_.map.spacing, config_.topics.depth.c_str(), config_.topics.cloud.c_str(), config_.publish_rate, config_.visibility.enabled ? "on" : "off", config_.visualization.enabled ? config_.visualization.style.c_str() : "off");
    }


    void Node::on_camera_info(
        const sensor_msgs::msg::CameraInfo& msg
    )
    {
        const Pinhole p{msg.width, msg.height, static_cast<float>(msg.k[0]), static_cast<float>(msg.k[4]), static_cast<float>(msg.k[2]), static_cast<float>(msg.k[5])};
        if (!p.valid()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "camera info ignored : it needs a size and focal lengths greater than 0");
            return;
        }
        camera_ = p;
    }


    void Node::on_odometry(
        const nav_msgs::msg::Odometry& msg
    )
    {
        const auto& p = msg.pose.pose;
        const Quaternion q{static_cast<float>(p.orientation.w), static_cast<float>(p.orientation.x), static_cast<float>(p.orientation.y), static_cast<float>(p.orientation.z)};
        const Vector3 position{static_cast<float>(p.position.x), static_cast<float>(p.position.y), static_cast<float>(p.position.z)};
        const float norm_squared = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
        const bool finite = std::isfinite(position.x) && std::isfinite(position.y) && std::isfinite(position.z) && std::isfinite(norm_squared);
        if (!finite || !(norm_squared > 1e-12f)) {
            return;
        }
        const float n = std::sqrt(norm_squared);
        const auto& cov = msg.pose.covariance;
        const auto variance = [](double v) { return std::isfinite(v) && v > 0.0 ? static_cast<float>(v) : 0.0f; };

        const float z_var = config_.use_odometry_z_variance ? variance(cov[14]) : 0.0f;
        PoseSample s{stamp(msg.header.stamp), {position, {q.w / n, q.x / n, q.y / n, q.z / n}}, {z_var, variance(cov[21]), variance(cov[28])}};
        if (!poses_.empty() && s.stamp < poses_.back().stamp - impl::RESET_JUMP) {
            poses_.clear();
            joints_.clear();
            self_filter_.legs.clear();
            map_.clear();
            heights_.clear();
            filled_.clear();
            last_grow_.reset();
            ++reset_count_;
            RCLCPP_INFO(get_logger(), "odometry stamp went back : map cleared");
        } else if (!poses_.empty() && s.stamp < poses_.back().stamp) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "odometry ignored : out-of-order stamp (%.3f s behind)", poses_.back().stamp - s.stamp);
            return;
        }
        poses_.push_back(s);
        while (poses_.size() > 2 && poses_.front().stamp < s.stamp - impl::POSE_HISTORY) {
            poses_.pop_front();
        }
    }


    void Node::on_joint_state(
        const sensor_msgs::msg::JointState& msg
    )
    {
        JointSample sample{};
        sample.stamp = stamp(msg.header.stamp);
        for (std::size_t k = 0; k < 12; ++k) {
            const auto it = std::find(msg.name.begin(), msg.name.end(), config_.legs.joint_names[k]);
            const auto i = static_cast<std::size_t>(it - msg.name.begin());
            if (it == msg.name.end() || i >= msg.position.size() || !std::isfinite(msg.position[i])) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "joint state ignored : no finite position of '%s'", config_.legs.joint_names[k].c_str());
                return;
            }
            sample.q[k / 3][k % 3] = static_cast<float>(msg.position[i]);
        }
        if (!joints_.empty() && sample.stamp < joints_.back().stamp - impl::RESET_JUMP) {
            joints_.clear();
        } else if (!joints_.empty() && sample.stamp < joints_.back().stamp) {
            return;
        }
        joints_.push_back(sample);
        while (joints_.size() > 2 && joints_.front().stamp < sample.stamp - impl::POSE_HISTORY) {
            joints_.pop_front();
        }
    }


    void Node::update_legs_at(
        double t
    )
    {
        if (!config_.legs.enabled || joints_.empty()) {
            return;
        }
        float q[4][3];
        const auto after = std::lower_bound(joints_.begin(), joints_.end(), t, [](const JointSample& s, double v) { return s.stamp < v; });
        if (after == joints_.begin() || after == joints_.end()) {
            const JointSample& nearest = after == joints_.begin() ? joints_.front() : joints_.back();
            if (std::abs(nearest.stamp - t) > config_.odometry_tolerance) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "joint state is %.3f s from sensor stamp (> %.3f s)", std::abs(nearest.stamp - t), config_.odometry_tolerance);
            }
            std::memcpy(q, nearest.q, sizeof(q));
        } else {
            const JointSample& b = *after;
            const JointSample& a = *(after - 1);
            const double span = b.stamp - a.stamp;
            const float alpha = span > 0.0 ? std::clamp(static_cast<float>((t - a.stamp) / span), 0.0f, 1.0f) : 0.0f;
            for (int leg = 0; leg < 4; ++leg) {
                for (int j = 0; j < 3; ++j) {
                    q[leg][j] = (1.0f - alpha) * a.q[leg][j] + alpha * b.q[leg][j];
                }
            }
        }
        leg_capsules(config_.legs.geometry, q, config_.legs.radius, self_filter_.legs);
    }


    bool Node::pose_at(
        double t,
        PoseSample& sample_out
    ) const
    {
        if (poses_.empty()) {
            return false;
        }

        const auto after = std::lower_bound(poses_.begin(), poses_.end(), t, [](const PoseSample& s, double v) { return s.stamp < v; });
        if (after == poses_.begin() || after == poses_.end()) {
            const PoseSample& nearest = after == poses_.begin() ? poses_.front() : poses_.back();
            if (std::abs(nearest.stamp - t) > config_.odometry_tolerance) {
                return false;
            }
            sample_out = nearest;
            return true;
        }

        const PoseSample& b = *after;
        const PoseSample& a = *(after - 1);
        if (b.stamp - a.stamp > 2.0 * config_.odometry_tolerance) {
            return false;
        }
        const double span = b.stamp - a.stamp;
        const auto fraction = static_cast<float>(span > 0.0 ? (t - a.stamp) / span : 0.0);
        sample_out = {t, interpolate(a.pose, b.pose, fraction), fraction < 0.5f ? a.variance : b.variance};

        return true;
    }


    void Node::on_depth(
        const sensor_msgs::msg::Image& msg
    )
    {
        if (!camera_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "depth ignored : no camera info on %s yet", config_.topics.camera_info.c_str());
            return;
        }
        const Pinhole& camera = *camera_;
        if (msg.width != camera.width || msg.height != camera.height) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "depth ignored : image %u x %u but camera info %zu x %zu", msg.width, msg.height, camera.width, camera.height);
            return;
        }
        if (msg.is_bigendian != 0) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "depth ignored : big-endian images are not supported");
            return;
        }
        const bool metric = msg.encoding == "32FC1";
        if (!metric && msg.encoding != "16UC1") {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "depth ignored : encoding '%s' is not 32FC1 or 16UC1", msg.encoding.c_str());
            return;
        }
        const std::size_t bytes = metric ? 4 : 2;
        if (msg.step < msg.width * bytes || msg.data.size() < static_cast<std::size_t>(msg.step) * msg.height) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "depth ignored : data is smaller than step x height");
            return;
        }

        const double sensor_t = stamp(msg.header.stamp);
        PoseSample base;
        if (!pose_at(sensor_t, base)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "depth ignored : no odometry within %.3f s of the image stamp", config_.odometry_tolerance);
            return;
        }
        update_legs_at(sensor_t);

        const auto start = std::chrono::steady_clock::now();
        depth_.resize(static_cast<std::size_t>(msg.width) * msg.height);
        for (std::size_t v = 0; v < msg.height; ++v) {
            const std::uint8_t* row = msg.data.data() + v * msg.step;
            float* out = depth_.data() + v * msg.width;
            if (metric) {
                std::memcpy(out, row, msg.width * sizeof(float));
                continue;
            }
            for (std::size_t u = 0; u < msg.width; ++u) {
                std::uint16_t mm;
                std::memcpy(&mm, row + 2 * u, sizeof(mm));
                out[u] = mm == 0 ? std::numeric_limits<float>::quiet_NaN() : 0.001f * static_cast<float>(mm);
            }
        }

        robot_points_ += project(depth_.data(), camera, config_.base_camera, base.pose, base.variance, config_.projection, self_filter_, points_);
        const std::size_t cleared = integrate(base.pose.apply(config_.base_camera.position), config_.visibility.stride * config_.visibility.stride);

        const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        last_integrate_seconds_ += seconds;
        const double ms = 1e3 * seconds;
        ++depth_count_;
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "depth : %zu images, %zu points in the last, %zu cleared cells, %.2f ms", depth_count_, points_.size(), cleared, ms);
    }


    void Node::on_cloud(
        const sensor_msgs::msg::PointCloud2& msg
    )
    {
        const std::size_t missing = std::numeric_limits<std::size_t>::max();
        std::size_t offsets[3] = {missing, missing, missing};
        for (const auto& f : msg.fields) {
            const int axis = f.name == "x" ? 0 : f.name == "y" ? 1 : f.name == "z" ? 2 : -1;
            if (axis >= 0 && f.datatype == sensor_msgs::msg::PointField::FLOAT32 && f.count >= 1) {
                offsets[axis] = static_cast<std::size_t>(f.offset);
            }
        }
        const std::size_t width = static_cast<std::size_t>(msg.width);
        const std::size_t height = static_cast<std::size_t>(msg.height);
        const std::size_t point_step = static_cast<std::size_t>(msg.point_step);
        const std::size_t count = width * height;
        const bool fields = point_step >= sizeof(float) &&
            offsets[0] != missing && offsets[1] != missing && offsets[2] != missing &&
            offsets[0] <= point_step - sizeof(float) &&
            offsets[1] <= point_step - sizeof(float) &&
            offsets[2] <= point_step - sizeof(float);
        const std::size_t min_row_step = width * point_step;
        const std::size_t row_step = (height <= 1 && msg.row_step == 0) ? min_row_step : static_cast<std::size_t>(msg.row_step);
        const bool shape = fields && !msg.is_bigendian && row_step >= min_row_step && msg.data.size() >= height * row_step;
        if (!shape) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "cloud ignored : it needs little-endian x, y, z float32 fields inside point_step, valid row_step, and height x row_step bytes");
            return;
        }

        ranges_.clear();
        ranges_.reserve(count);
        for (std::size_t row = 0; row < height; ++row) {
            const std::uint8_t* row_ptr = msg.data.data() + row * row_step;
            for (std::size_t col = 0; col < width; ++col) {
                const std::uint8_t* point = row_ptr + col * point_step;
                Vector3 p;
                std::memcpy(&p.x, point + offsets[0], sizeof(float));
                std::memcpy(&p.y, point + offsets[1], sizeof(float));
                std::memcpy(&p.z, point + offsets[2], sizeof(float));
                if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
                    ranges_.push_back(p);
                }
            }
        }
        const double sensor_t = stamp(msg.header.stamp);
        PoseSample base;
        if (!pose_at(sensor_t, base)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "cloud ignored : no odometry within %.3f s of the stamp", config_.odometry_tolerance);
            return;
        }
        update_legs_at(sensor_t);

        const auto start = std::chrono::steady_clock::now();
        robot_points_ += measure(ranges_.data(), ranges_.size(), config_.cloud.base_sensor, base.pose, base.variance, config_.cloud.parameters, self_filter_, points_);
        const std::size_t cleared = integrate(base.pose.apply(config_.cloud.base_sensor.position), config_.cloud.visibility_stride);

        const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        last_integrate_seconds_ += seconds;
        const double ms = 1e3 * seconds;
        ++cloud_count_;
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "cloud : %zu points in the last, %zu cleared cells, %zu robot points in total, %.2f ms", points_.size(), cleared, robot_points_, ms);
    }


    std::size_t Node::integrate(
        const Vector3& sensor,
        std::size_t visibility_stride
    )
    {
        if (!poses_.empty()) {
            map_.move(poses_.back().pose.position.x, poses_.back().pose.position.y);
        }

        std::size_t cleared = 0;
        if (config_.visibility.enabled) {
            const std::size_t step = std::max<std::size_t>(visibility_stride, 1);
            for (std::size_t k = 0; k < points_.size(); k += step) {
                cleared += map_.clear_ray(sensor.x, sensor.y, sensor.z, points_[k], config_.visibility.margin, config_.visibility.end_cells);
            }
        }
        FuseReport report;
        map_.fuse(points_, report);
        last_report_.fused += report.fused;
        last_report_.initialized += report.initialized;
        last_report_.replaced += report.replaced;
        last_report_.pending += report.pending;
        last_report_.rejected += report.rejected;
        last_report_.reset += report.reset;
        last_report_.outside += report.outside;
        last_report_.innovation_sum += report.innovation_sum;
        last_report_.innovation_sq_sum += report.innovation_sq_sum;
        last_report_.innovation_variance_sum += report.innovation_variance_sum;
        last_report_.normalized_innovation_squared_sum += report.normalized_innovation_squared_sum;
        last_cleared_ += cleared;
        fused_total_ += report.fused;
        RCLCPP_DEBUG(get_logger(), "%zu points, %zu fused, %zu new, %zu replaced, %zu pending, %zu rejected, %zu reset, %zu outside, %zu cleared", points_.size(), report.fused, report.initialized, report.replaced, report.pending, report.rejected, report.reset, report.outside, cleared);

        return cleared;
    }


    void Node::publish(
    )
    {
        if (poses_.empty()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "no height map : no odometry on %s yet", config_.topics.odometry.c_str());
            return;
        }

        const auto start = std::chrono::steady_clock::now();
        const PoseSample& base = poses_.back();
        const double t = base.stamp;
        if (last_grow_ && t >= *last_grow_) {
            map_.grow(t - *last_grow_);
        }
        last_grow_ = t;

        map_.move(base.pose.position.x, base.pose.position.y);
        const float fallback_ground = base.pose.position.z - config_.initialize.base_height;
        ground_ = map_.local_ground(base.pose.position.x, base.pose.position.y, 2.0f * config_.initialize.radius, fallback_ground);
        if (config_.initialize.enabled) {
            map_.initialize(base.pose.position.x, base.pose.position.y, config_.initialize.radius, ground_, config_.initialize.variance);
        }
        map_.fill(config_.fill, ground_, heights_, filled_);
        marker_origin_[0] = map_.origin_x();
        marker_origin_[1] = map_.origin_y();

        const builtin_interfaces::msg::Time stamp_now = now();
        terrain_msg_.header.stamp = stamp_now;
        terrain_msg_.origin_x = marker_origin_[0];
        terrain_msg_.origin_y = marker_origin_[1];
        terrain_msg_.heights = heights_;
        terrain_pub_->publish(terrain_msg_);
        ++publish_count_;

        if (diagnostic_pub_) {
            const auto& vars = map_.variances();
            const auto& priors = map_.priors();
            const std::size_t total = vars.size();
            std::size_t known = 0;
            std::size_t filled_count = 0;
            double var_trace = 0.0;
            for (std::size_t i = 0; i < total; ++i) {
                if (std::isfinite(vars[i]) && !priors[i]) {
                    ++known;
                    var_trace += static_cast<double>(vars[i]);
                }
                if (i < filled_.size() && filled_[i]) {
                    ++filled_count;
                }
            }

            const double publish_seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
            const double n_fused = static_cast<double>(last_report_.fused);
            const double mean_inn = last_report_.fused > 0 ? last_report_.innovation_sum / n_fused : 0.0;
            const double rms_inn = last_report_.fused > 0 ? std::sqrt(last_report_.innovation_sq_sum / n_fused) : 0.0;

            peach_estimators_terrain::msg::Diagnostic& d = diagnostic_msg_;
            d.header.stamp = stamp_now;
            d.initialized = !poses_.empty();
            d.duration = last_integrate_seconds_ + publish_seconds;

            d.innovation_norm = std::sqrt(last_report_.innovation_sq_sum);
            d.innovation_covariance_trace = last_report_.innovation_variance_sum;
            d.nis = last_report_.normalized_innovation_squared_sum;
            d.nis_dimensions = static_cast<std::uint32_t>(last_report_.fused);
            d.state_covariance_trace = var_trace;

            d.accepted = static_cast<std::uint32_t>(last_report_.fused);
            d.rejected = static_cast<std::uint32_t>(last_report_.rejected);

            d.steps = static_cast<std::uint64_t>(publish_count_);
            d.updates = static_cast<std::uint64_t>(fused_total_);
            d.resets = static_cast<std::uint64_t>(reset_count_);

            d.coverage = total > 0 ? static_cast<double>(known) / static_cast<double>(total) : 0.0;
            d.known_cells = static_cast<std::uint32_t>(known);
            d.filled_cells = static_cast<std::uint32_t>(filled_count);
            d.mean_state_variance = known > 0 ? var_trace / static_cast<double>(known) : 0.0;
            d.mean_innovation = mean_inn;
            d.rms_innovation = rms_inn;
            d.mean_innovation_variance = last_report_.fused > 0 ? last_report_.innovation_variance_sum / n_fused : 0.0;

            d.initialized_cells = static_cast<std::uint32_t>(last_report_.initialized);
            d.replaced_cells = static_cast<std::uint32_t>(last_report_.replaced);
            d.cleared_cells = static_cast<std::uint32_t>(last_cleared_);
            d.depth_frames = static_cast<std::uint64_t>(depth_count_);
            d.cloud_frames = static_cast<std::uint64_t>(cloud_count_);
            d.robot_points = static_cast<std::uint64_t>(robot_points_);

            diagnostic_pub_->publish(d);
        }

        last_report_ = {};
        last_cleared_ = 0;
        last_integrate_seconds_ = 0.0;
    }


    void Node::publish_markers(
    )
    {
        if (heights_.empty()) {
            return;
        }

        const VisualizationParameters& z = config_.visualization;
        const MapParameters& m = config_.map;
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = config_.frame_id;
        marker.header.stamp = now();
        marker.ns = "terrain";
        marker.id = 0;
        marker.action = impl::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.text = "colorbar:" + std::to_string(z.height_min) + ":" + std::to_string(z.height_max) + ":" + (z.reference == "world" ? "Height (m)" : "Rel. height (m)");
        if (z.style == "ticks") {
            marker.type = impl::Marker::LINE_LIST;
            marker.scale.x = 0.25 * z.size;
        } else {
            marker.type = z.style == "points" ? impl::Marker::POINTS : impl::Marker::SPHERE_LIST;
            marker.scale.x = z.size;
            marker.scale.y = z.size;
            marker.scale.z = z.size;
        }

        std_msgs::msg::ColorRGBA gray;
        gray.r = gray.g = gray.b = 0.5f;
        gray.a = 1.0f;
        for (std::size_t row = 0; row < m.rows; row += z.stride) {
            for (std::size_t column = 0; column < m.columns; column += z.stride) {
                const std::size_t i = row * m.columns + column;
                if (filled_[i] && !z.show_filled) {
                    continue;
                }
                geometry_msgs::msg::Point p;
                p.x = marker_origin_[0] + static_cast<float>(column) * m.spacing;
                p.y = marker_origin_[1] + static_cast<float>(row) * m.spacing;
                p.z = heights_[i];
                const float reference = z.reference == "world" ? 0.0f : ground_;
                const auto c = filled_[i] ? gray : impl::color((heights_[i] - reference - z.height_min) / (z.height_max - z.height_min));
                marker.points.push_back(p);
                marker.colors.push_back(c);
                if (marker.type == impl::Marker::LINE_LIST) {
                    p.z += z.size;
                    marker.points.push_back(p);
                    marker.colors.push_back(c);
                }
            }
        }

        visualization_msgs::msg::MarkerArray msg;
        msg.markers.push_back(std::move(marker));
        markers_pub_->publish(msg);
    }


    double Node::stamp(
        const builtin_interfaces::msg::Time& header
    ) const
    {
        if (!config_.use_message_stamps || (header.sec == 0 && header.nanosec == 0)) {
            return now().seconds();
        }

        return rclcpp::Time(header, get_clock()->get_clock_type()).seconds();
    }

} // namespace peach::estimators::terrain
