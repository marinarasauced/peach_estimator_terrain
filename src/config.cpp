// =================================================================================================
// config.cpp
//
// Date : 2026-12-08
// Created by : Marina NELSON
//
// This file declares and validates the ROS 2 parameters for the peach_estimators_terrain node.
//
// =================================================================================================

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include "peach_estimators_terrain/config.hpp"


namespace peach::estimators::terrain {

    namespace impl {

        /**
         * @brief Declares the parameters of a node with a description.
         * 
         * @details
         * All parameters are read only.
         */
        class Declarer {
        public:

            /**
             * @brief Makes a declarer of the parameters of a node.
             * 
             * @param node Node.
             */
            explicit Declarer(
                rclcpp::Node& node
            ) :
                node_(node)
            {
            }


            /**
             * @brief Declares a parameter and reads it.
             * 
             * @tparam V Value type.
             * 
             * @param name Name of the parameter.
             * @param fallback Value if the parameters do not set it.
             * @param about Description of the parameter.
             * 
             * @return The value.
             */
            template <typename V>
            V declare(
                const std::string& name,
                const V& fallback,
                const std::string& about
            )
            {
                rcl_interfaces::msg::ParameterDescriptor d;
                d.description = about;
                d.read_only = true;

                return node_.declare_parameter<V>(name, fallback, d);
            }


            /**
             * @brief Declares a real parameter and reads it as a float.
             * 
             * @param name Name of the parameter.
             * @param fallback Value if the parameters do not set it.
             * @param about Description of the parameter.
             * 
             * @return The value.
             * 
             * @note Throws `std::invalid_argument` if the value is not finite.
             */
            float real(
                const std::string& name,
                float fallback,
                const std::string& about
            )
            {
                const double v = declare<double>(name, fallback, about);
                if (!std::isfinite(v)) {
                    throw std::invalid_argument(name + " must be finite");
                }

                return static_cast<float>(v);
            }


            /**
             * @brief Declares a real parameter that must be greater than a bound.
             * 
             * @param name Name of the parameter.
             * @param fallback Value if the parameters do not set it.
             * @param above Bound.
             * @param about Description of the parameter.
             * 
             * @return The value.
             * 
             * @note Throws `std::invalid_argument` if the value is not finite or not greater than the bound.
             */
            float real_above(
                const std::string& name,
                float fallback,
                float above,
                const std::string& about
            )
            {
                const float v = real(name, fallback, about);
                if (!(v > above)) {
                    throw std::invalid_argument(name + " must be greater than " + std::to_string(above));
                }

                return v;
            }


            /**
             * @brief Declares a real parameter that must be greater than or equal to a bound.
             * 
             * @param name Name of the parameter.
             * @param fallback Value if the parameters do not set it.
             * @param at_least Bound.
             * @param about Description of the parameter.
             * 
             * @return The value.
             * 
             * @note Throws `std::invalid_argument` if the value is not finite or less than the bound.
             */
            float real_at_least(
                const std::string& name,
                float fallback,
                float at_least,
                const std::string& about
            )
            {
                const float v = real(name, fallback, about);
                if (!(v >= at_least)) {
                    throw std::invalid_argument(name + " must be greater than or equal to " + std::to_string(at_least));
                }

                return v;
            }


            /**
             * @brief Declares an integer parameter that cannot be negative.
             * 
             * @param name Name of the parameter.
             * @param fallback Value if the parameters do not set it.
             * @param about Description of the parameter.
             * 
             * @return The value.
             * 
             * @note Throws `std::invalid_argument` if the value is negative.
             */
            std::size_t whole(
                const std::string& name,
                std::size_t fallback,
                const std::string& about
            )
            {
                const std::int64_t v = declare<std::int64_t>(name, static_cast<std::int64_t>(fallback), about);
                if (v < 0) {
                    throw std::invalid_argument(name + " must be greater than or equal to 0");
                }

                return static_cast<std::size_t>(v);
            }


            /**
             * @brief Declares an integer parameter that must be at least 1.
             * 
             * @param name Name of the parameter.
             * @param fallback Value if the parameters do not set it.
             * @param about Description of the parameter.
             * 
             * @return The value.
             * 
             * @note Throws `std::invalid_argument` if the value is less than 1.
             */
            std::size_t count(
                const std::string& name,
                std::size_t fallback,
                const std::string& about
            )
            {
                const std::int64_t v = declare<std::int64_t>(name, static_cast<std::int64_t>(fallback), about);
                if (v < 1) {
                    throw std::invalid_argument(name + " must be greater than or equal to 1");
                }

                return static_cast<std::size_t>(v);
            }


            /**
             * @brief Declares a list of real parameters with a fixed size.
             * 
             * @param name Name of the parameter.
             * @param fallback Values if the parameters do not set them.
             * @param about Description of the parameter.
             * 
             * @return The values.
             * 
             * @note Throws `std::invalid_argument` if the size is not the size of `fallback` or a value is not finite.
             */
            std::vector<double> reals(
                const std::string& name,
                const std::vector<double>& fallback,
                const std::string& about
            )
            {
                const std::vector<double> v = declare<std::vector<double>>(name, fallback, about);
                if (v.size() != fallback.size()) {
                    throw std::invalid_argument(name + " must have " + std::to_string(fallback.size()) + " values");
                }
                for (double x : v) {
                    if (!std::isfinite(x)) {
                        throw std::invalid_argument(name + " must have finite values");
                    }
                }

                return v;
            }

        private:

            rclcpp::Node& node_;
        };


        /**
         * @brief Returns a vector of three values.
         * 
         * @param v Three values.
         * 
         * @return The vector.
         */
        Vector3 vector3(
            const std::vector<double>& v
        )
        {
            return {static_cast<float>(v[0]), static_cast<float>(v[1]), static_cast<float>(v[2])};
        }

    } // namespace impl


    Config declare_config(
        rclcpp::Node& node
    )
    {
        impl::Declarer d(node);
        Config c;

        c.topics.depth = d.declare<std::string>("topics.depth", "depth", "depth image, 32FC1 in m or 16UC1 in mm");
        c.topics.camera_info = d.declare<std::string>("topics.camera_info", "camera_info", "intrinsics of the depth camera");
        c.topics.cloud = d.declare<std::string>("topics.cloud", "", "point cloud of a 3D lidar (x, y, z float32 fields); empty: off");
        if (c.topics.depth.empty() && c.topics.cloud.empty()) {
            throw std::invalid_argument("topics.depth and topics.cloud are both empty : the node needs at least one input");
        }
        if (!c.topics.depth.empty() && c.topics.camera_info.empty()) {
            throw std::invalid_argument("topics.camera_info must not be empty when topics.depth is set");
        }
        c.topics.odometry = d.declare<std::string>("topics.odometry", "odometry", "base pose in the world frame");
        if (c.topics.odometry.empty()) {
            throw std::invalid_argument("topics.odometry must not be empty");
        }
        c.topics.joint_states = d.declare<std::string>("topics.joint_states", "joint_states", "joint positions for the leg capsules of the self filter");
        c.topics.terrain = d.declare<std::string>("topics.terrain", "terrain", "output height map (peach_estimators_terrain/msg/Terrain)");
        c.topics.markers = d.declare<std::string>("topics.markers", "terrain/markers", "output markers of the height map");
        c.topics.diagnostic = d.declare<std::string>("topics.diagnostic", "estimators/terrain/diagnostic", "output diagnostic topic (peach_estimators_terrain/Diagnostic); empty: off");
        c.frame_id = d.declare<std::string>("frame_id", "odom", "world frame of the odometry and of the output");

        const std::vector<double> offset = d.reals("camera.offset", {0.30, 0.0, 0.05, 0.0, 0.52, 0.0}, "pose of the camera frame (x forward, y left, z up) in the base frame [x, y, z, roll, pitch, yaw] in m and rad");
        const Pose camera = Pose::from_xyzrpy(static_cast<float>(offset[0]), static_cast<float>(offset[1]), static_cast<float>(offset[2]), static_cast<float>(offset[3]), static_cast<float>(offset[4]), static_cast<float>(offset[5]));
        c.base_camera = camera.compose(optical_in_camera());
        c.odometry_tolerance = d.real_above("odometry_tolerance", 0.05f, 0.0f, "longest time between a depth image and the nearest odometry in s");
        c.publish_rate = d.real_above("publish_rate", 20.0f, 0.0f, "rate of the terrain message in Hz");
        c.use_message_stamps = d.declare<bool>("use_message_stamps", true, "use the header stamps; false: the receive times");
        c.use_odometry_z_variance = d.declare<bool>("use_odometry_z_variance", false, "include pose.covariance[14] (base z variance) in point height variance; keep false for drifting odometry");
        c.depth_qos = d.declare<std::string>("depth_qos", "default", "'default' (reliable) || 'sensor_data' (best effort) QoS of the depth image");
        if (c.depth_qos != "default" && c.depth_qos != "sensor_data") {
            throw std::invalid_argument("depth_qos must be 'default' or 'sensor_data'");
        }
        c.depth_qos_depth = d.count("depth_qos_depth", 2, "history depth of the depth image QoS");

        MapParameters& m = c.map;
        m.columns = d.count("map.columns", m.columns, "number of grid points along x");
        m.rows = d.count("map.rows", m.rows, "number of grid points along y");
        m.spacing = d.real_above("map.spacing", m.spacing, 0.0f, "distance between grid points in m");
        m.mahalanobis_threshold = d.real_above("map.mahalanobis_threshold", m.mahalanobis_threshold, 0.0f, "gate of the Kalman update in standard deviations");
        m.multi_height_variance = d.real_at_least("map.multi_height_variance", m.multi_height_variance, 0.0f, "variance added for a measurement below the gate in m^2");
        const std::size_t replace_confirmations = d.count("map.replace_confirmations", m.replace_confirmations, "frames in a row above the gate before a measurement replaces a cell");
        if (replace_confirmations > 255) {
            throw std::invalid_argument("map.replace_confirmations must be between 1 and 255");
        }
        m.replace_confirmations = static_cast<std::uint32_t>(replace_confirmations);
        m.time_variance = d.real_at_least("map.time_variance", m.time_variance, 0.0f, "variance added per second in m^2/s");
        m.min_variance = d.real_above("map.min_variance", m.min_variance, 0.0f, "smallest variance in m^2");
        m.max_variance = d.real_above("map.max_variance", m.max_variance, 0.0f, "variance above which a cell is unknown in m^2");
        if (!m.valid()) {
            throw std::invalid_argument("map needs columns and rows >= 2, variances >= 0, min_variance < max_variance, and replace_confirmations <= 255");
        }

        const std::string fill = d.declare<std::string>("map.fill", "mean", "'mean' || 'min' value of the unknown cells from their known neighbors");
        if (fill != "min" && fill != "mean") {
            throw std::invalid_argument("map.fill must be 'min' or 'mean'");
        }
        c.fill = fill == "min" ? FillMethod::Min : FillMethod::Mean;

        ProjectionParameters& p = c.projection;
        p.stride = d.count("depth.stride", p.stride, "step in pixels of the projected depth image");
        p.min_range = d.real_at_least("depth.min_range", p.min_range, 0.0f, "smallest depth in m");
        p.max_range = d.real_above("depth.max_range", p.max_range, p.min_range, "largest depth in m");
        p.max_height = d.real("depth.max_height", p.max_height, "largest height of a point above the base in m");
        c.body.enabled = d.declare<bool>("body.enabled", true, "ignore the points in the body box");
        c.body.min = impl::vector3(d.reals("body.min", {-0.45, -0.25, -0.20}, "lower corner of the body box in the base frame in m"));
        c.body.max = impl::vector3(d.reals("body.max", {0.45, 0.25, 0.20}, "upper corner of the body box in the base frame in m"));
        if (c.body.enabled && (c.body.min.x > c.body.max.x || c.body.min.y > c.body.max.y || c.body.min.z > c.body.max.z)) {
            throw std::invalid_argument("body.min must be less than or equal to body.max on each axis");
        }

        LegFilterParameters& l = c.legs;
        l.enabled = d.declare<bool>("legs.enabled", l.enabled, "ignore the points in the leg capsules");
        l.radius = d.real_above("legs.radius", l.radius, 0.0f, "radius of the leg capsules in m");
        l.geometry.hip_x = d.real("legs.hip_x", l.geometry.hip_x, "x of the hip joints in the base frame in m");
        l.geometry.hip_y = d.real("legs.hip_y", l.geometry.hip_y, "y of the hip joints in the base frame in m");
        l.geometry.thigh_y = d.real("legs.thigh_y", l.geometry.thigh_y, "y offset of the thigh joints from the hip joints in m");
        l.geometry.thigh = d.real_above("legs.thigh", l.geometry.thigh, 0.0f, "length of the thighs in m");
        l.geometry.calf = d.real_above("legs.calf", l.geometry.calf, 0.0f, "length from the knees to the foot centers in m");
        l.joint_names = d.declare<std::vector<std::string>>("legs.joint_names", {
            "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint", "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
            "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint", "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint"}, "12 joint names FR, FL, RR, RL x (hip, thigh, calf)");
        if (l.joint_names.size() != 12) {
            throw std::invalid_argument("legs.joint_names must have 12 names");
        }
        p.noise.axial_a = d.real_at_least("depth.noise.axial_a", p.noise.axial_a, 0.0f, "constant axial standard deviation in m");
        p.noise.axial_b = d.real_at_least("depth.noise.axial_b", p.noise.axial_b, 0.0f, "quadratic axial standard deviation in 1/m");
        p.noise.axial_d0 = d.real_at_least("depth.noise.axial_d0", p.noise.axial_d0, 0.0f, "depth of the smallest axial standard deviation in m");
        p.noise.lateral_pixels = d.real_at_least("depth.noise.lateral_pixels", p.noise.lateral_pixels, 0.0f, "lateral standard deviation in pixels");

        const std::vector<double> cloud_offset = d.reals("cloud.offset", {0.28945, 0.0, -0.046825, 0.0, 2.8782, 0.0}, "pose of the sensor frame in the base frame [x, y, z, roll, pitch, yaw] in m and rad");
        c.cloud.base_sensor = Pose::from_xyzrpy(static_cast<float>(cloud_offset[0]), static_cast<float>(cloud_offset[1]), static_cast<float>(cloud_offset[2]), static_cast<float>(cloud_offset[3]), static_cast<float>(cloud_offset[4]), static_cast<float>(cloud_offset[5]));
        RangeParameters& q = c.cloud.parameters;
        q.stride = d.count("cloud.stride", q.stride, "step in points");
        q.min_range = d.real_at_least("cloud.min_range", q.min_range, 0.0f, "smallest range in m");
        q.max_range = d.real_above("cloud.max_range", 10.0f, q.min_range, "largest range in m");
        q.max_height = d.real("cloud.max_height", q.max_height, "largest height of a point above the base in m");
        q.noise.range = d.real_at_least("cloud.noise.range", q.noise.range, 0.0f, "standard deviation of the range in m");
        q.noise.angle = d.real_at_least("cloud.noise.angle", q.noise.angle, 0.0f, "standard deviation of the ray direction in rad");
        c.cloud.visibility_stride = d.count("cloud.visibility_stride", c.cloud.visibility_stride, "step in points of the checked rays");

        InitializeParameters& i = c.initialize;
        i.enabled = d.declare<bool>("initialize.enabled", i.enabled, "set the unknown cells below the base");
        i.radius = d.real_above("initialize.radius", i.radius, 0.0f, "radius of the disk below the base in m");
        i.base_height = d.real("initialize.base_height", i.base_height, "height of the base above the ground when it stands in m");
        i.variance = d.real_above("initialize.variance", i.variance, 0.0f, "variance of the cells below the base in m^2");

        VisibilityParameters& v = c.visibility;
        v.enabled = d.declare<bool>("visibility.enabled", v.enabled, "clear the cells above the rays");
        v.stride = d.count("visibility.stride", v.stride, "step in projected points of the checked rays");
        v.margin = d.real("visibility.margin", v.margin, "height margin above the ray in m");
        v.end_cells = d.whole("visibility.end_cells", v.end_cells, "cells at the end of the ray that are not checked");

        VisualizationParameters& z = c.visualization;
        z.enabled = d.declare<bool>("visualization.enabled", z.enabled, "publish the markers");
        z.style = d.declare<std::string>("visualization.style", z.style, "'ticks' || 'points' || 'spheres'");
        if (z.style != "ticks" && z.style != "points" && z.style != "spheres") {
            throw std::invalid_argument("visualization.style must be 'ticks', 'points', or 'spheres'");
        }
        z.rate = d.real_above("visualization.rate", static_cast<float>(z.rate), 0.0f, "rate of the markers in Hz");
        z.stride = d.count("visualization.stride", z.stride, "step in cells of the drawn grid");
        z.size = d.real_above("visualization.size", z.size, 0.0f, "length of a tick or diameter of a point in m");
        z.height_min = d.real("visualization.height_min", z.height_min, "height of blue in m (see visualization.reference)");
        z.height_max = d.real_above("visualization.height_max", z.height_max, z.height_min, "height of red in m (see visualization.reference)");
        z.reference = d.declare<std::string>("visualization.reference", z.reference, "'ground' (relative to the ground below the base) || 'world' (world z) reference of the colors");
        if (z.reference != "ground" && z.reference != "world") {
            throw std::invalid_argument("visualization.reference must be 'ground' or 'world'");
        }
        z.show_filled = d.declare<bool>("visualization.show_filled", z.show_filled, "draw the filled cells in gray");

        return c;
    }

} // namespace peach::estimators::terrain
