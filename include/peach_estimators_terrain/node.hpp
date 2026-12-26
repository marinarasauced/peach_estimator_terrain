// =================================================================================================
// node.hpp
//
// Date : 2026-12-08
// Created by : Marina NELSON
//
// This file declares the ROS 2 terrain estimator node and its time-aligned sample buffers.
//
// =================================================================================================

#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "peach_estimators_terrain/config.hpp"
#include "peach_estimators_terrain/elevation/map.hpp"
#include "peach_estimators_terrain/elevation/projection.hpp"
#include "peach_estimators_terrain/msg/diagnostic.hpp"
#include "peach_estimators_terrain/msg/terrain.hpp"


namespace peach::estimators::terrain {

    /**
     * @brief Base pose of one odometry message.
     */
    struct PoseSample {

        double stamp;
        Pose pose;
        PoseVariance variance;
    };


    /**
     * @brief Joint angles of one joint-state message for timestamp-aligned leg self-filtering.
     */
    struct JointSample {

        double stamp;
        float q[4][3];
    };


    /**
     * @brief ROS 2 node of the terrain estimator.
     * 
     * @details
     * The node fuses each depth image and point cloud into the elevation map at the base pose of the message stamp.
     * At `publish_rate`, it moves the map to the newest base position, fills the unknown cells, and publishes the height map.
     * At `visualization.rate`, it publishes the markers of the last height map.
     * All callbacks run on one single-threaded executor, so the members need no mutex.
     * The `poses_` are the odometry poses of the last second, oldest first.
     * The `heights_` and `filled_` are the last published heights and their fill flags.
     * The map moves only to the newest base position, so a sensor with a latency does not move it back; its points use the base pose of their stamp.
     * The `self_filter_` is the body box and the leg capsules of the last joint state.
     */
    class Node : public rclcpp::Node {
    public:

        /**
         * @brief Makes the node.
         * 
         * @param options Node options.
         * 
         * @note Throws `std::invalid_argument` for a parameter out of range.
         */
        explicit Node(
            const rclcpp::NodeOptions& options = rclcpp::NodeOptions()
        );

    private:

        /**
         * @brief Stores the intrinsics of the depth camera.
         * 
         * @param msg Camera info message.
         */
        void on_camera_info(
            const sensor_msgs::msg::CameraInfo& msg
        );


        /**
         * @brief Fuses a depth image into the map.
         * 
         * @details
         * An image without intrinsics, with an encoding other than 32FC1 or 16UC1, or without a base pose within `odometry_tolerance` is ignored.
         * 
         * @param msg Depth image message.
         */
        void on_depth(
            const sensor_msgs::msg::Image& msg
        );


        /**
         * @brief Fuses a point cloud of a 3D lidar into the map.
         * 
         * @details
         * A cloud without x, y, and z float32 fields, a big-endian cloud, or a cloud without a base pose within `odometry_tolerance` is ignored.
         * The node uses the header stamp for all the points, so it does not correct the motion during a scan.
         * 
         * @param msg Point cloud message.
         */
        void on_cloud(
            const sensor_msgs::msg::PointCloud2& msg
        );


        /**
         * @brief Moves the map to the newest base position, clears the cells above the rays, and fuses the points of `points_`.
         * 
         * @param sensor Position of the sensor in the world frame.
         * @param visibility_stride Step in points of the checked rays.
         * 
         * @return The number of cleared cells.
         */
        std::size_t integrate(
            const Vector3& sensor,
            std::size_t visibility_stride
        );


        /**
         * @brief Moves the leg capsules of the self filter to the joint positions of a message.
         * 
         * @details
         * A message without one of the `legs.joint_names` or with a position that is not finite is ignored.
         * 
         * @param msg Joint state message.
         */
        void on_joint_state(
            const sensor_msgs::msg::JointState& msg
        );


        /**
         * @brief Stores the base pose of an odometry message.
         * 
         * @details
         * A stamp before the last stamp (a reset of the simulator) clears the poses and the map.
         * 
         * @param msg Odometry message.
         */
        void on_odometry(
            const nav_msgs::msg::Odometry& msg
        );


        /**
         * @brief Moves the map, fills the unknown cells, and publishes the height map.
         */
        void publish(
        );


        /**
         * @brief Publishes the markers of the last height map.
         */
        void publish_markers(
        );


        /**
         * @brief Returns the base pose at a time.
         * 
         * @param t Time in seconds.
         * @param[out] sample_out Interpolated pose; the variance is the variance of the nearest message.
         * 
         * @return True if a pose is within `odometry_tolerance` of t.
         */
        bool pose_at(
            double t,
            PoseSample& sample_out
        ) const;


        /**
         * @brief Updates the leg capsules of the self-filter using joint states interpolated at time `t`.
         */
        void update_legs_at(
            double t
        );


        /**
         * @brief Returns the stamp of a message in seconds.
         * 
         * @param header Header stamp of the message.
         * 
         * @return The header stamp, or the current time if `use_message_stamps` is false or the header stamp is zero.
         */
        double stamp(
            const builtin_interfaces::msg::Time& header
        ) const;

        Config config_;
        ElevationMap map_;
        std::optional<Pinhole> camera_;
        std::deque<PoseSample> poses_;
        std::deque<JointSample> joints_;
        std::optional<double> last_grow_;
        std::vector<float> depth_;
        std::vector<Point> points_;
        std::vector<Vector3> ranges_;
        SelfFilter self_filter_;
        std::size_t robot_points_ = 0;
        std::size_t cloud_count_ = 0;
        std::vector<float> heights_;
        std::vector<std::uint8_t> filled_;
        float ground_ = 0.0f;
        std::size_t depth_count_ = 0;
        float marker_origin_[2] = {0.0f, 0.0f};
        FuseReport last_report_{};
        std::size_t last_cleared_ = 0;
        double last_integrate_seconds_ = 0.0;
        std::size_t publish_count_ = 0;
        std::size_t fused_total_ = 0;
        std::size_t reset_count_ = 0;

        rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
        rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
        rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
        rclcpp::Publisher<peach_estimators_terrain::msg::Terrain>::SharedPtr terrain_pub_;
        rclcpp::Publisher<peach_estimators_terrain::msg::Diagnostic>::SharedPtr diagnostic_pub_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
        rclcpp::TimerBase::SharedPtr publish_timer_;
        rclcpp::TimerBase::SharedPtr markers_timer_;
        peach_estimators_terrain::msg::Terrain terrain_msg_;
        peach_estimators_terrain::msg::Diagnostic diagnostic_msg_;
    };

} // namespace peach::estimators::terrain
