// =================================================================================================
// config.hpp
//
// Date : 2026-12-08
// Created by : Marina NELSON
//
// This file declares the ROS 2 parameter structures and loader for the terrain estimator node.
//
// =================================================================================================

#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "peach_estimators_terrain/elevation/map.hpp"
#include "peach_estimators_terrain/elevation/projection.hpp"


namespace peach::estimators::terrain {

    /**
     * @brief Topics used by the terrain estimator node.
     * 
     * @details
     * The depth and camera_info are the image and the intrinsics of the depth camera.
     * The cloud is the point cloud of a 3D lidar.
     * An empty depth or cloud topic turns that input off.
     * The odometry is the estimate of the base pose in the world frame.
     * The joint_states are the joint positions, which place the leg capsules of the self filter.
     * The terrain is the output height map, which `controllers_mppi` reads.
     * The markers are the cells of the height map for the newtonian viewer or RViz.
     */
    struct Topics {

        std::string depth;
        std::string camera_info;
        std::string cloud;
        std::string odometry;
        std::string joint_states;
        std::string terrain;
        std::string markers;
        std::string diagnostic;
    };


    /**
     * @brief Settings of one range sensor input.
     * 
     * @details
     * The `base_sensor` is the pose of the sensor frame of the messages in the base frame.
     * The node checks the ray of one point in `visibility_stride` points.
     */
    struct RangeSensor {

        Pose base_sensor;
        RangeParameters parameters;
        std::size_t visibility_stride = 1;
    };


    /**
     * @brief Settings of the leg capsules of the self filter.
     * 
     * @details
     * The `joint_names` are the 12 joint names in the order FR, FL, RR, RL x (hip, thigh, calf).
     * The `radius` covers the leg, the foot, and the leg motion during the sensor latency.
     */
    struct LegFilterParameters {

        bool enabled = true;
        float radius = 0.04f;
        LegGeometry geometry;
        std::vector<std::string> joint_names;
    };


    /**
     * @brief Settings of the start of the map below the robot.
     * 
     * @details
     * The unknown cells within `radius` of the base get the height of the base minus `base_height`, with the variance `variance`.
     * The node does this on each map update if `enabled`.
     */
    struct InitializeParameters {

        bool enabled = true;
        float radius = 0.35f;
        float base_height = 0.27f;
        float variance = 1.0e-4f;
    };


    /**
     * @brief Settings of the visibility clean-up.
     * 
     * @details
     * The node checks one ray in `stride` x `stride` of the projected points.
     */
    struct VisibilityParameters {

        bool enabled = true;
        std::size_t stride = 4;
        float margin = 0.03f;
        std::size_t end_cells = 2;
    };


    /**
     * @brief Settings of the markers of the height map.
     * 
     * @details
     * The `style` is 'ticks' (one short vertical line per cell, which the newtonian 'markers' input draws), 'points', or 'spheres'.
     * The `stride` is the step in cells of the drawn grid.
     * The colors go from blue at `height_min` to red at `height_max`; filled cells are gray.
     * The `reference` is 'ground' (the heights are relative to the ground below the base) or 'world' (the heights are world z).
     */
    struct VisualizationParameters {

        bool enabled = true;
        std::string style = "ticks";
        double rate = 5.0;
        std::size_t stride = 1;
        float size = 0.015f;
        float height_min = -0.2f;
        float height_max = 0.3f;
        std::string reference = "ground";
        bool show_filled = true;
    };


    /**
     * @brief Settings of the terrain estimator node.
     * 
     * @details
     * The `frame_id` is the world frame of the odometry and of the published messages.
     * The `camera_offset` is the pose of the camera frame (x forward, y left, z up) in the base frame, [x, y, z, roll, pitch, yaw].
     * The `odometry_tolerance` is the longest time in seconds between a depth image and the nearest odometry message.
     * The `publish_rate` is the rate of the terrain message in Hz.
     * The `use_message_stamps` uses the header stamps of the depth image and of the odometry; false: the receive times.
     * The `use_odometry_z_variance` includes `pose.covariance[14]` (base z variance) in point height variance; keep false for drifting odometry whose vertical variance grows unbounded.
     * The `depth_qos` is 'default' (reliable, `depth_qos_depth` messages) or 'sensor_data' (best effort); a large image is often lost with best effort.
     * The `fill` is the value of the unknown cells in the published height map.
     */
    struct Config {

        Topics topics;
        std::string frame_id;
        Pose base_camera;
        double odometry_tolerance;
        double publish_rate;
        bool use_message_stamps;
        bool use_odometry_z_variance = false;
        std::string depth_qos;
        std::size_t depth_qos_depth;
        MapParameters map;
        FillMethod fill;
        Box body;
        LegFilterParameters legs;
        ProjectionParameters projection;
        RangeSensor cloud;
        InitializeParameters initialize;
        VisibilityParameters visibility;
        VisualizationParameters visualization;
    };


    /**
     * @brief Declares the parameters of the node and reads them.
     * 
     * @param node Node.
     * 
     * @return The settings.
     * 
     * @note Throws `std::invalid_argument` for a parameter out of range.
     */
    Config declare_config(
        rclcpp::Node& node
    );

} // namespace peach::estimators::terrain
