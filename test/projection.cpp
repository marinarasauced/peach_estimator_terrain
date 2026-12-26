
// =================================================================================================
// projection.cpp
//
// Date : 2026-12-08
// Created by : Marina NELSON
//
// This file contains unit tests for Pose math, self-filtering, and depth/range projection.
//
// =================================================================================================

#include <cmath>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "peach_estimators_terrain/elevation/projection.hpp"


namespace {

    using peach::estimators::terrain::interpolate;
    using peach::estimators::terrain::optical_in_camera;
    using peach::estimators::terrain::Pinhole;
    using peach::estimators::terrain::Point;
    using peach::estimators::terrain::Pose;
    using peach::estimators::terrain::PoseVariance;
    using peach::estimators::terrain::ProjectionParameters;
    using peach::estimators::terrain::RangeParameters;
    using peach::estimators::terrain::SelfFilter;
    using peach::estimators::terrain::Vector3;


    void expect_near(
        const Vector3& a,
        const Vector3& b
    )
    {
        EXPECT_NEAR(a.x, b.x, 1e-5f);
        EXPECT_NEAR(a.y, b.y, 1e-5f);
        EXPECT_NEAR(a.z, b.z, 1e-5f);
    }

} // namespace


TEST(Pose, PositivePitchTurnsForwardDown)
{
    const Pose p = Pose::from_xyzrpy(0.0f, 0.0f, 0.0f, 0.0f, 0.52f, 0.0f);

    expect_near(p.rotate({1.0f, 0.0f, 0.0f}), {std::cos(0.52f), 0.0f, -std::sin(0.52f)});
}

TEST(Pose, RotationIsYawPitchRoll)
{
    const Pose p = Pose::from_xyzrpy(0.0f, 0.0f, 0.0f, 0.3f, 0.0f, 1.5707963f);

    expect_near(p.rotate({0.0f, 1.0f, 0.0f}), {-std::cos(0.3f), 0.0f, std::sin(0.3f)});
}

TEST(Pose, OpticalFrameLooksForwardWithXRightAndYDown)
{
    const Pose p = optical_in_camera();

    expect_near(p.rotate({0.0f, 0.0f, 1.0f}), {1.0f, 0.0f, 0.0f});
    expect_near(p.rotate({1.0f, 0.0f, 0.0f}), {0.0f, -1.0f, 0.0f});
    expect_near(p.rotate({0.0f, 1.0f, 0.0f}), {0.0f, 0.0f, -1.0f});
}

TEST(Pose, ComposeAppliesTheChildFirst)
{
    const Pose a = Pose::from_xyzrpy(1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.5707963f);
    const Pose b = Pose::from_xyzrpy(1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

    expect_near(a.compose(b).apply({0.0f, 0.0f, 0.0f}), {1.0f, 1.0f, 0.0f});
    EXPECT_NEAR(a.compose(b).yaw(), 1.5707963f, 1e-5f);
}

TEST(Pose, InterpolateGoesHalfWay)
{
    const Pose a = Pose::from_xyzrpy(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    const Pose b = Pose::from_xyzrpy(2.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f);

    const Pose m = interpolate(a, b, 0.5f);

    expect_near(m.position, {1.0f, 0.0f, 0.0f});
    EXPECT_NEAR(m.yaw(), 0.5f, 1e-5f);
}

TEST(Project, LevelCameraOverFlatGroundGivesZeroHeight)
{
    const Pinhole camera{9, 7, 5.0f, 5.0f, 4.0f, 3.0f};
    const Pose base_camera = Pose::from_xyzrpy(0.0f, 0.0f, 0.0f, 0.0f, 1.5707963f, 0.0f).compose(optical_in_camera());
    const Pose world_base = Pose::from_xyzrpy(1.0f, 2.0f, 0.5f, 0.0f, 0.0f, 0.3f);
    ProjectionParameters parameters;
    parameters.stride = 1;
    parameters.max_height = 1.0f;
    std::vector<float> depth(camera.width * camera.height, 0.5f);
    depth[0] = std::numeric_limits<float>::quiet_NaN();
    depth[1] = 10.0f;

    std::vector<Point> points;
    project(depth.data(), camera, base_camera, world_base, PoseVariance{}, parameters, SelfFilter{}, points);

    ASSERT_EQ(points.size(), depth.size() - 2);
    for (const Point& p : points) {
        EXPECT_NEAR(p.z, 0.0f, 1e-5f);
        EXPECT_GT(p.variance, 0.0f);
    }
}

TEST(Project, CenterPixelOfThePitchedCameraHitsTheGroundAhead)
{
    const Pinhole camera{3, 3, 2.0f, 2.0f, 1.0f, 1.0f};
    const float pitch = 0.5f;
    const Pose base_camera = Pose::from_xyzrpy(0.0f, 0.0f, 0.0f, 0.0f, pitch, 0.0f).compose(optical_in_camera());
    const Pose world_base = Pose::from_xyzrpy(0.0f, 0.0f, 0.4f, 0.0f, 0.0f, 0.0f);
    ProjectionParameters parameters;
    parameters.stride = 1;
    const float d = 0.4f / std::sin(pitch);
    std::vector<float> depth(9, std::numeric_limits<float>::quiet_NaN());
    depth[4] = d;

    std::vector<Point> points;
    project(depth.data(), camera, base_camera, world_base, PoseVariance{}, parameters, SelfFilter{}, points);

    ASSERT_EQ(points.size(), 1u);
    EXPECT_NEAR(points[0].x, d * std::cos(pitch), 1e-5f);
    EXPECT_NEAR(points[0].y, 0.0f, 1e-5f);
    EXPECT_NEAR(points[0].z, 0.0f, 1e-5f);
}

TEST(Project, BodyBoxAndHeightLimitRemovePoints)
{
    const Pinhole camera{1, 1, 1.0f, 1.0f, 0.0f, 0.0f};
    const Pose base_camera = optical_in_camera();
    ProjectionParameters parameters;
    SelfFilter self;
    self.body = {true, {0.0f, -1.0f, -1.0f}, {0.4f, 1.0f, 1.0f}};
    std::vector<float> depth{0.3f};
    std::vector<Point> points;

    EXPECT_EQ(project(depth.data(), camera, base_camera, Pose{}, PoseVariance{}, parameters, self, points), 1u);
    EXPECT_TRUE(points.empty());

    depth[0] = 0.5f;
    project(depth.data(), camera, base_camera, Pose{}, PoseVariance{}, parameters, self, points);
    EXPECT_EQ(points.size(), 1u);
}

TEST(Measure, LidarPointGoesToTheWorldFrameWithRangeNoiseOnAVerticalRay)
{
    const Pose base_sensor = Pose::from_xyzrpy(0.3f, 0.0f, 0.0f, 0.0f, 3.1415927f, 0.0f);
    const Pose world_base = Pose::from_xyzrpy(1.0f, 0.0f, 0.4f, 0.0f, 0.0f, 0.0f);
    RangeParameters parameters;
    parameters.noise = {0.02f, 0.002f};
    const std::vector<Vector3> cloud{{0.0f, 0.0f, 0.4f}, {0.0f, 0.0f, 0.01f}};

    std::vector<Point> points;
    peach::estimators::terrain::measure(cloud.data(), cloud.size(), base_sensor, world_base, PoseVariance{}, parameters, SelfFilter{}, points);

    ASSERT_EQ(points.size(), 1u);
    EXPECT_NEAR(points[0].x, 1.3f, 1e-5f);
    EXPECT_NEAR(points[0].z, 0.0f, 1e-5f);
    EXPECT_NEAR(points[0].variance, 0.02f * 0.02f, 1e-7f);
}

TEST(Measure, HorizontalRayHasTheLateralNoise)
{
    RangeParameters parameters;
    parameters.noise = {0.02f, 0.002f};
    parameters.max_height = 1.0f;
    const std::vector<Vector3> cloud{{2.0f, 0.0f, 0.0f}};

    std::vector<Point> points;
    peach::estimators::terrain::measure(cloud.data(), cloud.size(), Pose{}, Pose{}, PoseVariance{}, parameters, SelfFilter{}, points);

    ASSERT_EQ(points.size(), 1u);
    EXPECT_NEAR(points[0].variance, 0.004f * 0.004f, 1e-8f);
}

TEST(Project, AxialNoiseFollowsThePixelRay)
{
    const Pinhole camera{1, 3, 1.0f, 1.0f, 0.0f, 1.0f};
    const Pose base_camera = optical_in_camera();
    ProjectionParameters parameters;
    parameters.stride = 1;
    parameters.max_height = 10.0f;
    parameters.noise = {0.01f, 0.0f, 0.0f, 0.0f};
    std::vector<float> depth{1.0f, 1.0f, 1.0f};

    std::vector<Point> points;
    project(depth.data(), camera, base_camera, Pose{}, PoseVariance{}, parameters, SelfFilter{}, points);

    ASSERT_EQ(points.size(), 3u);
    EXPECT_NEAR(points[0].variance, 1e-4f, 1e-8f);
    EXPECT_NEAR(points[1].variance, 0.0f, 1e-8f);
    EXPECT_NEAR(points[2].variance, 1e-4f, 1e-8f);
}

TEST(LegCapsules, HomePoseFootIsBelowTheHip)
{
    const float q[4][3] = {{0.0f, 0.9f, -1.8f}, {0.0f, 0.9f, -1.8f}, {0.0f, 0.9f, -1.8f}, {0.0f, 0.9f, -1.8f}};
    std::vector<peach::estimators::terrain::Capsule> capsules;

    peach::estimators::terrain::leg_capsules(peach::estimators::terrain::LegGeometry{}, q, 0.03f, capsules);

    ASSERT_EQ(capsules.size(), 8u);
    const Vector3 foot = capsules[1].b;
    EXPECT_NEAR(foot.x, 0.1934f, 1e-4f);
    EXPECT_NEAR(foot.y, -0.142f, 1e-4f);
    EXPECT_NEAR(foot.z, -2.0f * 0.213f * std::cos(0.9f), 1e-4f);
    EXPECT_NEAR(capsules[3].b.y, 0.142f, 1e-4f);
    EXPECT_TRUE(capsules[1].contains({foot.x, foot.y, foot.z - 0.02f}));
    EXPECT_FALSE(capsules[1].contains({foot.x, foot.y, foot.z - 0.05f}));
}

TEST(Project, PoseVarianceGrowsWithTheLeverArm)
{
    const Pinhole camera{1, 1, 1.0f, 1.0f, 0.0f, 0.0f};
    const Pose base_camera = Pose::from_xyzrpy(0.0f, 0.0f, 0.0f, 0.0f, 0.5f, 0.0f).compose(optical_in_camera());
    const Pose world_base = Pose::from_xyzrpy(0.0f, 0.0f, 0.4f, 0.0f, 0.0f, 0.0f);
    ProjectionParameters parameters;
    std::vector<float> depth{1.0f};
    std::vector<Point> without;
    std::vector<Point> with;

    project(depth.data(), camera, base_camera, world_base, PoseVariance{}, parameters, SelfFilter{}, without);
    project(depth.data(), camera, base_camera, world_base, PoseVariance{1e-4f, 0.0f, 1e-3f}, parameters, SelfFilter{}, with);

    ASSERT_EQ(with.size(), 1u);
    const float lever = std::cos(0.5f);
    EXPECT_NEAR(with[0].variance - without[0].variance, 1e-4f + lever * lever * 1e-3f, 1e-7f);
    EXPECT_NEAR(with[0].pose_variance, 1e-4f + lever * lever * 1e-3f, 1e-7f);
}

TEST(Measure, MaxHeightUsesWorldHeightAboveBaseOnPitchedRobot)
{
    const Pose world_base = Pose::from_xyzrpy(0.0f, 0.0f, 0.30f, 0.0f, 0.4363323f, 0.0f); // +25 deg pitch nose-down
    RangeParameters parameters;
    parameters.max_height = 0.30f;

    // World ground point at (1.5, 0, 0): world.z - base.z = -0.30 <= 0.30, whereas base.z = +0.362 > 0.30.
    const Vector3 ground_world{1.5f, 0.0f, 0.0f};
    const float c = std::cos(0.4363323f);
    const float s = std::sin(0.4363323f);
    const Vector3 d{ground_world.x - world_base.position.x, 0.0f, ground_world.z - world_base.position.z};
    const Vector3 ground_in_base{c * d.x - s * d.z, 0.0f, s * d.x + c * d.z};
    ASSERT_GT(ground_in_base.z, parameters.max_height);

    // Real ceiling point at (0.5, 0, 0.80): world.z - base.z = +0.50 > 0.30.
    const Vector3 high_world{0.5f, 0.0f, 0.80f};
    const Vector3 dh{high_world.x - world_base.position.x, 0.0f, high_world.z - world_base.position.z};
    const Vector3 high_in_base{c * dh.x - s * dh.z, 0.0f, s * dh.x + c * dh.z};

    const std::vector<Vector3> cloud{ground_in_base, high_in_base};
    std::vector<Point> points;
    peach::estimators::terrain::measure(cloud.data(), cloud.size(), Pose{}, world_base, PoseVariance{1e-4f, 0.0f, 0.0f}, parameters, SelfFilter{}, points);

    ASSERT_EQ(points.size(), 1u);
    EXPECT_NEAR(points[0].x, 1.5f, 1e-4f);
    EXPECT_NEAR(points[0].z, 0.0f, 1e-4f);
    EXPECT_NEAR(points[0].pose_variance, 1e-4f, 1e-7f);
}

TEST(Project, MaxHeightUsesWorldHeightAboveBaseOnRolledRobot)
{
    const Pose world_base = Pose::from_xyzrpy(0.0f, 0.0f, 0.30f, 0.4363323f, 0.0f, 0.0f); // +25 deg roll
    const Pinhole camera{1, 1, 1.0f, 1.0f, 0.0f, 0.0f};
    const Pose base_camera = optical_in_camera();
    ProjectionParameters parameters;
    parameters.max_height = 0.30f;

    // Ground point at (1.0, -1.5, 0.0): world.z - base.z = -0.30 <= 0.30, while rolled base.z > 0.30.
    const float c = std::cos(0.4363323f);
    const float s = std::sin(0.4363323f);
    const float dy = -1.5f;
    const float dz = -0.30f;
    const Vector3 in_base{1.0f, c * dy + s * dz, -s * dy + c * dz};
    ASSERT_GT(in_base.z, parameters.max_height);

    // Transform back: rotate optical point to base_camera; since cam look is +x_base:
    // base_camera = optical_in_camera => (ray_x*d, ray_y*d, d) = (-in_base.y, -in_base.z, in_base.x).
    const Pinhole custom{1, 1, 1.0f, 1.0f, in_base.y / in_base.x, in_base.z / in_base.x};
    std::vector<float> depth{in_base.x};
    std::vector<Point> points;
    project(depth.data(), custom, base_camera, world_base, PoseVariance{}, parameters, SelfFilter{}, points);

    ASSERT_EQ(points.size(), 1u);
    EXPECT_NEAR(points[0].z, 0.0f, 1e-4f);
}

TEST(Measure, IgnoresZeroRangePointWhenMinRangeIsZero)
{
    RangeParameters parameters;
    parameters.min_range = 0.0f;
    parameters.max_range = 5.0f;
    const std::vector<Vector3> cloud{{0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}};
    std::vector<Point> points;

    peach::estimators::terrain::measure(cloud.data(), cloud.size(), Pose{}, Pose{}, PoseVariance{}, parameters, SelfFilter{}, points);

    ASSERT_EQ(points.size(), 1u);
    EXPECT_TRUE(std::isfinite(points[0].z));
    EXPECT_TRUE(std::isfinite(points[0].variance));
}

TEST(Project, ReturnsZeroForInvalidCamera)
{
    const Pinhole invalid{0, 0, 0.0f, 0.0f, 0.0f, 0.0f};
    std::vector<Point> points{{1.0f, 2.0f, 3.0f, 0.1f, 0.0f}};

    EXPECT_EQ(project(nullptr, invalid, Pose{}, Pose{}, PoseVariance{}, ProjectionParameters{}, SelfFilter{}, points), 0u);
    EXPECT_TRUE(points.empty());
}

TEST(Pose, InterpolateHandlesAntipodalAndZeroQuaternions)
{
    const Pose a{{0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f, 0.0f}};
    const Pose b{{2.0f, 0.0f, 0.0f}, {-1.0f, 0.0f, 0.0f, 0.0f}};
    const Pose m = interpolate(a, b, 0.5f);
    expect_near(m.position, {1.0f, 0.0f, 0.0f});
    EXPECT_TRUE(std::isfinite(m.orientation.w));
    EXPECT_NEAR(std::abs(m.orientation.w), 1.0f, 1e-5f);

    const Pose zero{{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 0.0f}};
    const Pose composed = a.compose(zero);
    EXPECT_FLOAT_EQ(composed.orientation.w, 1.0f);
    EXPECT_FLOAT_EQ(composed.orientation.x, 0.0f);
}
