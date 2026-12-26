// =================================================================================================
// projection.hpp
//
// Date : 2026-12-08
// Created by : Marina NELSON
//
// This file declares rigid poses, camera/range sensor noise models, robot self-filters, and
// projection utilities for converting sensor data into world-frame height measurements.
//
// =================================================================================================

#pragma once

#include <cstddef>
#include <vector>

#include "peach_estimators_terrain/elevation/map.hpp"


namespace peach::estimators::terrain {

    /**
     * @brief Vector in three dimensions.
     */
    struct Vector3 {

        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
    };


    /**
     * @brief Unit quaternion (w, x, y, z) of a rotation.
     */
    struct Quaternion {

        float w = 1.0f;
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
    };


    /**
     * @brief Rigid transform from a child frame to a parent frame.
     */
    struct Pose {

        Vector3 position;
        Quaternion orientation;


        /**
         * @brief Makes a pose from a position and the roll, pitch, and yaw angles.
         * 
         * @details
         * The rotation is Rz(yaw) Ry(pitch) Rx(roll), as in the 'offset' of the newtonian sensors.
         * 
         * @param x Position x in meters.
         * @param y Position y in meters.
         * @param z Position z in meters.
         * @param roll Angle about x in radians.
         * @param pitch Angle about y in radians.
         * @param yaw Angle about z in radians.
         * 
         * @return The pose.
         */
        static Pose from_xyzrpy(
            float x,
            float y,
            float z,
            float roll,
            float pitch,
            float yaw
        );


        /**
         * @brief Applies the pose to a point of the child frame.
         * 
         * @param p Point in the child frame.
         * 
         * @return The point in the parent frame.
         */
        Vector3 apply(
            const Vector3& p
        ) const;


        /**
         * @brief Rotates a vector of the child frame.
         * 
         * @param v Vector in the child frame.
         * 
         * @return The vector in the parent frame.
         */
        Vector3 rotate(
            const Vector3& v
        ) const;


        /**
         * @brief Returns the pose of a frame given in this child frame.
         * 
         * @param child Pose of a frame in the child frame of this pose.
         * 
         * @return The pose of that frame in the parent frame of this pose.
         */
        Pose compose(
            const Pose& child
        ) const;


        /**
         * @brief Returns the yaw angle of the pose.
         * 
         * @return The angle about z in radians.
         */
        float yaw(
        ) const;
    };


    /**
     * @brief Returns the pose between two poses at a fraction of the interval.
     * 
     * @param a Pose at fraction 0.
     * @param b Pose at fraction 1.
     * @param fraction Fraction in [0, 1].
     * 
     * @return The linear interpolation of the positions and the spherical interpolation of the orientations.
     */
    Pose interpolate(
        const Pose& a,
        const Pose& b,
        float fraction
    );


    /**
     * @brief Variances of the base pose that change the height of a point.
     * 
     * @details
     * The variances are in m^2 and rad^2.
     * Roll and pitch are about the x and y axes of the base heading.
     */
    struct PoseVariance {

        float z = 0.0f;
        float roll = 0.0f;
        float pitch = 0.0f;
    };


    /**
     * @brief Pinhole intrinsics of a depth camera.
     * 
     * @details
     * The optical frame has x to the right, y down, and z forward.
     */
    struct Pinhole {

        std::size_t width = 0;
        std::size_t height = 0;
        float fx = 0.0f;
        float fy = 0.0f;
        float cx = 0.0f;
        float cy = 0.0f;


        /**
         * @brief Tells if the intrinsics can project points.
         * 
         * @return True if the image is not empty and the focal lengths are finite and greater than 0.
         */
        bool valid(
        ) const;
    };


    /**
     * @brief Noise model of the depth sensor.
     * 
     * @details
     * The axial standard deviation in meters is `axial_a + axial_b * (d - axial_d0)^2` at depth d, from Nguyen et al. (2012).
     * The lateral standard deviation in meters is `lateral_pixels * d / f`, from the same model with a constant pixel error.
     * The default values are the values that Nguyen et al. fit for the Kinect.
     */
    struct NoiseParameters {

        float axial_a = 0.0012f;
        float axial_b = 0.0019f;
        float axial_d0 = 0.4f;
        float lateral_pixels = 0.8f;
    };


    /**
     * @brief Box in the base frame.
     */
    struct Box {

        bool enabled = false;
        Vector3 min;
        Vector3 max;


        /**
         * @brief Tells if a point is in the box.
         * 
         * @param p Point in the base frame.
         * 
         * @return True if the box is enabled and contains the point.
         */
        bool contains(
            const Vector3& p
        ) const
        {
            return enabled && p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y && p.z >= min.z && p.z <= max.z;
        }
    };


    /**
     * @brief Capsule in the base frame: all points within `radius` of the segment from `a` to `b`.
     */
    struct Capsule {

        Vector3 a;
        Vector3 b;
        float radius = 0.0f;


        /**
         * @brief Tells if a point is in the capsule.
         * 
         * @param p Point in the base frame.
         * 
         * @return True if the distance from the point to the segment is at most the radius.
         */
        bool contains(
            const Vector3& p
        ) const;
    };


    /**
     * @brief Geometry of the legs of a quadruped in the base frame.
     * 
     * @details
     * The legs are in the order FR, FL, RR, RL, and each leg has the joints hip (about x), thigh (about y), and calf (about y).
     * The hip joint of a leg is at (±`hip_x`, ±`hip_y`, 0), the thigh joint at ±`thigh_y` from the hip joint, the knee `thigh` below the thigh joint, and the foot center `calf` below the knee.
     * The default values are the Unitree Go2 of go2.xml.
     */
    struct LegGeometry {

        float hip_x = 0.1934f;
        float hip_y = 0.0465f;
        float thigh_y = 0.0955f;
        float thigh = 0.213f;
        float calf = 0.213f;
    };


    /**
     * @brief Robot parts that a sensor can see: the body box and one capsule per thigh and calf.
     */
    struct SelfFilter {

        Box body;
        std::vector<Capsule> legs;


        /**
         * @brief Tells if a point is on the robot.
         * 
         * @param p Point in the base frame.
         * 
         * @return True if the point is in the body box or in a leg capsule.
         */
        bool contains(
            const Vector3& p
        ) const;
    };


    /**
     * @brief Computes the capsules of the thighs and the calves from the joint positions.
     * 
     * @param geometry Geometry of the legs.
     * @param q Joint positions in radians, FR, FL, RR, RL x (hip, thigh, calf).
     * @param radius Radius of the capsules in meters.
     * @param[out] capsules_out Eight capsules (thigh and calf of each leg); cleared first.
     */
    void leg_capsules(
        const LegGeometry& geometry,
        const float (&q)[4][3],
        float radius,
        std::vector<Capsule>& capsules_out
    );


    /**
     * @brief Parameters of the projection of a depth image to points.
     * 
     * @details
     * The `stride` is the step in pixels along the rows and the columns.
     * A depth that is not finite, or not in [`min_range`, `max_range`], is ignored.
     * A point on the robot (see `SelfFilter`), or more than `max_height` above the base, is ignored.
     */
    struct ProjectionParameters {

        std::size_t stride = 2;
        float min_range = 0.1f;
        float max_range = 3.0f;
        float max_height = 0.3f;
        NoiseParameters noise;
    };


    /**
     * @brief Noise model of a range sensor such as a lidar.
     * 
     * @details
     * The `range` is the standard deviation of the range in meters, the same at all ranges.
     * The `angle` is the standard deviation of the ray direction in radians, so the lateral standard deviation is `angle * d` at range d.
     */
    struct RangeNoise {

        float range = 0.02f;
        float angle = 0.002f;
    };


    /**
     * @brief Parameters of the conversion of range sensor points to height measurements.
     * 
     * @details
     * The `stride` is the step in points.
     * A point with a range that is not in [`min_range`, `max_range`] is ignored.
     * A point on the robot (see `SelfFilter`), or more than `max_height` above the base, is ignored.
     */
    struct RangeParameters {

        std::size_t stride = 1;
        float min_range = 0.05f;
        float max_range = 10.0f;
        float max_height = 0.3f;
        RangeNoise noise;
    };


    /**
     * @brief Converts points of a range sensor to height measurements in the world frame.
     * 
     * @details
     * The variance of each height is the range noise along the ray, the angle noise across the ray, and the base pose noise.
     * 
     * @param points Points in the sensor frame in meters.
     * @param count Number of points.
     * @param base_sensor Pose of the sensor frame in the base frame.
     * @param world_base Pose of the base in the world frame.
     * @param pose_variance Variances of the base pose.
     * @param parameters Parameters of the conversion.
     * @param self Robot parts to ignore.
     * @param[out] points_out Height measurements; cleared first.
     * 
     * @return Number of points on the robot.
     */
    std::size_t measure(
        const Vector3* points,
        std::size_t count,
        const Pose& base_sensor,
        const Pose& world_base,
        const PoseVariance& pose_variance,
        const RangeParameters& parameters,
        const SelfFilter& self,
        std::vector<Point>& points_out
    );


    /**
     * @brief Projects a depth image to height measurements in the world frame.
     * 
     * @details
     * The variance of each height is the noise of the sensor and the base pose, propagated with the Jacobians of the height, as in Fankhauser et al. (2014).
     * The depth error moves the point along its pixel ray ((u - cx) / fx, (v - cy) / fy, 1), so the axial Jacobian is per pixel.
     * 
     * @param depth Depth along the optical axis in meters, width x height values in row order.
     * @param camera Intrinsics of the camera.
     * @param base_camera Pose of the optical frame in the base frame.
     * @param world_base Pose of the base in the world frame.
     * @param pose_variance Variances of the base pose.
     * @param parameters Parameters of the projection.
     * @param self Robot parts to ignore.
     * @param[out] points_out Height measurements; cleared first.
     * 
     * @return Number of points on the robot.
     */
    std::size_t project(
        const float* depth,
        const Pinhole& camera,
        const Pose& base_camera,
        const Pose& world_base,
        const PoseVariance& pose_variance,
        const ProjectionParameters& parameters,
        const SelfFilter& self,
        std::vector<Point>& points_out
    );


    /**
     * @brief Returns the pose of the optical frame in a camera frame with x forward, y left, and z up.
     * 
     * @return The pose with zero position.
     */
    Pose optical_in_camera(
    );

} // namespace peach::estimators::terrain
