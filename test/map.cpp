
// =================================================================================================
// map.cpp
//
// Date : 2026-12-08
// Created by : Marina NELSON
//
// This file contains unit tests for ElevationMap fusion, shifting, ray clearing, and hole filling.
//
// =================================================================================================

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "peach_estimators_terrain/elevation/map.hpp"


namespace {

    using peach::estimators::terrain::ElevationMap;
    using peach::estimators::terrain::FuseReport;
    using peach::estimators::terrain::MapParameters;
    using peach::estimators::terrain::Point;


    MapParameters small(
    )
    {
        MapParameters p;
        p.columns = 11;
        p.rows = 11;
        p.spacing = 0.1f;
        p.time_variance = 0.0f;

        return p;
    }


    float at(
        const ElevationMap& map,
        float x,
        float y
    )
    {
        std::size_t i;

        return map.index(x, y, i) ? map.heights()[i] : NAN;
    }

} // namespace


TEST(ElevationMap, RejectsAGridWithFewerThanTwoPoints)
{
    MapParameters p = small();
    p.columns = 1;

    EXPECT_THROW(ElevationMap{p}, std::invalid_argument);
}

TEST(ElevationMap, StartsUnknownAndCenteredOnTheOrigin)
{
    const ElevationMap map(small());

    EXPECT_FLOAT_EQ(map.origin_x(), -0.5f);
    EXPECT_FLOAT_EQ(map.origin_y(), -0.5f);
    EXPECT_TRUE(std::isnan(at(map, 0.0f, 0.0f)));
}

TEST(ElevationMap, FirstMeasurementSetsTheCell)
{
    ElevationMap map(small());
    FuseReport r;

    map.fuse({{0.02f, -0.03f, 0.2f, 1e-4f}}, r);

    EXPECT_FLOAT_EQ(at(map, 0.0f, 0.0f), 0.2f);
    EXPECT_EQ(r.initialized, 1u);
}

TEST(ElevationMap, KalmanUpdateIsTheVarianceWeightedMeanOfTheFrames)
{
    ElevationMap map(small());
    FuseReport r;

    map.fuse({{0.0f, 0.0f, 0.10f, 1e-4f}}, r);
    map.fuse({{0.0f, 0.0f, 0.11f, 3e-4f}}, r);

    std::size_t i;
    ASSERT_TRUE(map.index(0.0f, 0.0f, i));
    EXPECT_NEAR(map.heights()[i], (3e-4f * 0.10f + 1e-4f * 0.11f) / 4e-4f, 1e-6f);
    EXPECT_NEAR(map.variances()[i], 1e-4f * 3e-4f / 4e-4f, 1e-9f);
    EXPECT_EQ(r.fused, 1u);
}

TEST(ElevationMap, OneHigherOutlierFrameDoesNotReplaceTheCell)
{
    ElevationMap map(small());
    FuseReport r;

    map.fuse({{0.0f, 0.0f, 0.0f, 1e-5f}}, r);
    map.fuse({{0.0f, 0.0f, 0.15f, 1e-5f}}, r);
    map.fuse({{0.0f, 0.0f, 0.0f, 1e-5f}}, r);
    map.fuse({{0.0f, 0.0f, 0.15f, 1e-5f}}, r);

    EXPECT_NEAR(at(map, 0.0f, 0.0f), 0.0f, 1e-6f);
    EXPECT_EQ(r.pending, 2u);
    EXPECT_EQ(r.replaced, 0u);
}

TEST(ElevationMap, ConfirmedHigherOutlierReplacesTheCell)
{
    ElevationMap map(small());
    FuseReport r;

    map.fuse({{0.0f, 0.0f, 0.0f, 1e-5f}}, r);
    map.fuse({{0.0f, 0.0f, 0.15f, 1e-5f}}, r);
    map.fuse({{0.0f, 0.0f, 0.15f, 1e-5f}}, r);

    EXPECT_FLOAT_EQ(at(map, 0.0f, 0.0f), 0.15f);
    EXPECT_EQ(r.replaced, 1u);
}

TEST(ElevationMap, MedianOfAFrameIgnoresOneSpike)
{
    ElevationMap map(small());
    FuseReport r;

    map.fuse({{0.0f, 0.0f, 0.10f, 1e-4f}, {0.01f, 0.0f, 0.11f, 1e-4f}, {0.0f, 0.01f, 0.40f, 1e-4f}}, r);

    EXPECT_FLOAT_EQ(at(map, 0.0f, 0.0f), 0.11f);
    EXPECT_EQ(r.initialized, 1u);
}

TEST(ElevationMap, LowerOutliersForgetTheCellAboveMaxVariance)
{
    MapParameters p = small();
    p.multi_height_variance = 4e-3f;
    p.max_variance = 1e-2f;
    ElevationMap map(p);
    FuseReport r;
    map.fuse({{0.0f, 0.0f, 0.3f, 1e-6f}}, r);

    for (int k = 0; k < 3; ++k) {
        map.fuse({{0.0f, 0.0f, 0.0f, 1e-6f}}, r);
    }

    EXPECT_TRUE(std::isnan(at(map, 0.0f, 0.0f)));
    EXPECT_EQ(r.reset, 1u);
}

TEST(ElevationMap, LowerOutlierKeepsTheHeightAndAddsVariance)
{
    MapParameters p = small();
    ElevationMap map(p);
    FuseReport r;

    map.fuse({{0.0f, 0.0f, 0.15f, 1e-5f}}, r);
    map.fuse({{0.0f, 0.0f, 0.0f, 1e-5f}}, r);

    std::size_t i;
    ASSERT_TRUE(map.index(0.0f, 0.0f, i));
    EXPECT_FLOAT_EQ(map.heights()[i], 0.15f);
    EXPECT_NEAR(map.variances()[i], 1e-5f + p.multi_height_variance, 1e-9f);
    EXPECT_EQ(r.rejected, 1u);
}

TEST(ElevationMap, PointOutsideTheMapIsCounted)
{
    ElevationMap map(small());
    FuseReport r;

    map.fuse({{2.0f, 0.0f, 0.1f, 1e-4f}}, r);
    map.fuse({{0.0f, 0.0f, NAN, 1e-4f}}, r);

    EXPECT_EQ(r.outside, 2u);
}

TEST(ElevationMap, MoveKeepsTheWorldCells)
{
    ElevationMap map(small());
    FuseReport r;
    map.fuse({{0.3f, 0.2f, 0.07f, 1e-4f}}, r);

    EXPECT_TRUE(map.move(0.21f, -0.09f));

    EXPECT_FLOAT_EQ(map.origin_x(), -0.3f);
    EXPECT_FLOAT_EQ(map.origin_y(), -0.6f);
    EXPECT_FLOAT_EQ(at(map, 0.3f, 0.2f), 0.07f);
    EXPECT_FALSE(map.move(0.22f, -0.11f));
}

TEST(ElevationMap, MoveFarForgetsAllCells)
{
    ElevationMap map(small());
    FuseReport r;
    map.fuse({{0.0f, 0.0f, 0.07f, 1e-4f}}, r);

    map.move(5.0f, 5.0f);
    map.move(0.0f, 0.0f);

    EXPECT_TRUE(std::isnan(at(map, 0.0f, 0.0f)));
}

TEST(ElevationMap, GrowForgetsUncertainCells)
{
    MapParameters p = small();
    p.time_variance = 1e-3f;
    p.max_variance = 2e-3f;
    ElevationMap map(p);
    FuseReport r;
    map.fuse({{0.0f, 0.0f, 0.07f, 1e-4f}}, r);

    map.grow(1.0);
    EXPECT_FLOAT_EQ(at(map, 0.0f, 0.0f), 0.07f);
    map.grow(1.0);
    EXPECT_TRUE(std::isnan(at(map, 0.0f, 0.0f)));
}

TEST(ElevationMap, RayBelowACellClearsIt)
{
    ElevationMap map(small());
    FuseReport r;
    map.fuse({{0.0f, 0.0f, 0.5f, 1e-6f}}, r);
    map.fuse({{0.2f, 0.0f, 0.0f, 1e-6f}}, r);

    const std::size_t cleared = map.clear_ray(-0.4f, 0.0f, 0.4f, {0.4f, 0.0f, 0.0f, 1e-6f}, 0.02f, 1);

    EXPECT_EQ(cleared, 1u);
    EXPECT_TRUE(std::isnan(at(map, 0.0f, 0.0f)));
    EXPECT_FLOAT_EQ(at(map, 0.2f, 0.0f), 0.0f);
}

TEST(ElevationMap, RayAboveACellKeepsIt)
{
    ElevationMap map(small());
    FuseReport r;
    map.fuse({{0.0f, 0.0f, 0.1f, 1e-6f}}, r);

    EXPECT_EQ(map.clear_ray(-0.4f, 0.0f, 0.5f, {0.4f, 0.0f, 0.0f, 1e-6f}, 0.02f, 1), 0u);
    EXPECT_FLOAT_EQ(at(map, 0.0f, 0.0f), 0.1f);
}

TEST(ElevationMap, InitializeSetsOnlyUnknownCellsInTheDisk)
{
    ElevationMap map(small());
    FuseReport r;
    map.fuse({{0.0f, 0.0f, 0.1f, 1e-6f}}, r);

    const std::size_t set = map.initialize(0.0f, 0.0f, 0.15f, -0.2f, 1e-4f);

    EXPECT_EQ(set, 8u);
    EXPECT_FLOAT_EQ(at(map, 0.0f, 0.0f), 0.1f);
    EXPECT_FLOAT_EQ(at(map, 0.1f, 0.1f), -0.2f);
    EXPECT_TRUE(std::isnan(at(map, 0.2f, 0.0f)));
}

TEST(ElevationMap, PriorCellsFollowTheBaseUntilMeasured)
{
    ElevationMap map(small());
    FuseReport r;
    map.initialize(0.0f, 0.0f, 0.15f, -0.2f, 1e-4f);

    EXPECT_EQ(map.initialize(0.0f, 0.0f, 0.15f, 0.05f, 1e-4f), 9u);
    EXPECT_FLOAT_EQ(at(map, 0.1f, 0.0f), 0.05f);

    map.fuse({{0.0f, 0.0f, 0.0f, 1e-6f}}, r);
    EXPECT_FLOAT_EQ(at(map, 0.0f, 0.0f), 0.0f);
    EXPECT_EQ(map.initialize(0.0f, 0.0f, 0.15f, 0.3f, 1e-4f), 8u);
    EXPECT_FLOAT_EQ(at(map, 0.0f, 0.0f), 0.0f);

    std::vector<float> heights;
    std::vector<std::uint8_t> filled;
    map.fill(peach::estimators::terrain::FillMethod::Mean, 0.0f, heights, filled);
    std::size_t i;
    ASSERT_TRUE(map.index(0.1f, 0.0f, i));
    EXPECT_EQ(filled[i], 1);
    ASSERT_TRUE(map.index(0.0f, 0.0f, i));
    EXPECT_EQ(filled[i], 0);
}

TEST(ElevationMap, FillGivesFiniteHeightsFromTheNeighbors)
{
    ElevationMap map(small());
    FuseReport r;
    map.fuse({{0.0f, 0.0f, 0.2f, 1e-6f}}, r);
    map.fuse({{0.2f, 0.0f, 0.4f, 1e-6f}}, r);

    std::vector<float> heights;
    std::vector<std::uint8_t> filled;
    map.fill(peach::estimators::terrain::FillMethod::Mean, -1.0f, heights, filled);

    std::size_t i;
    ASSERT_TRUE(map.index(0.1f, 0.0f, i));
    EXPECT_NEAR(heights[i], 0.3f, 1e-6f);
    EXPECT_EQ(filled[i], 1);
    ASSERT_TRUE(map.index(0.0f, 0.0f, i));
    EXPECT_EQ(filled[i], 0);
    for (float h : heights) {
        EXPECT_TRUE(std::isfinite(h));
        EXPECT_GE(h, 0.2f - 1e-6f);
        EXPECT_LE(h, 0.4f + 1e-6f);
    }
}

TEST(ElevationMap, MinFillTakesTheLowestNeighbor)
{
    ElevationMap map(small());
    FuseReport r;
    map.fuse({{0.0f, 0.0f, 0.2f, 1e-6f}}, r);
    map.fuse({{0.2f, 0.0f, 0.4f, 1e-6f}}, r);

    std::vector<float> heights;
    std::vector<std::uint8_t> filled;
    map.fill(peach::estimators::terrain::FillMethod::Min, -1.0f, heights, filled);

    for (float h : heights) {
        EXPECT_FLOAT_EQ(h == 0.4f ? 0.2f : h, 0.2f);
    }
}

TEST(ElevationMap, FillDoesNotSpreadThePriorCells)
{
    ElevationMap map(small());
    FuseReport r;
    map.initialize(0.0f, 0.0f, 0.15f, -0.2f, 1e-4f);
    map.fuse({{0.4f, 0.0f, 0.1f, 1e-6f}}, r);

    std::vector<float> heights;
    std::vector<std::uint8_t> filled;
    map.fill(peach::estimators::terrain::FillMethod::Mean, -1.0f, heights, filled);

    std::size_t i;
    ASSERT_TRUE(map.index(-0.3f, 0.0f, i));
    EXPECT_FLOAT_EQ(heights[i], 0.1f);
    ASSERT_TRUE(map.index(0.0f, 0.0f, i));
    EXPECT_FLOAT_EQ(heights[i], -0.2f);
}

TEST(ElevationMap, RayEndsAboveANoisyLowPoint)
{
    ElevationMap map(small());
    FuseReport r;
    map.fuse({{0.3f, 0.0f, 0.03f, 1e-6f}}, r);

    const std::size_t cleared = map.clear_ray(-0.4f, 0.0f, 0.4f, {0.5f, 0.0f, -0.05f, 1e-3f}, 0.0f, 1);

    EXPECT_EQ(cleared, 0u);
    EXPECT_FLOAT_EQ(at(map, 0.3f, 0.0f), 0.03f);
}

TEST(ElevationMap, FillOfAnEmptyMapIsTheFallback)
{
    const ElevationMap map(small());
    std::vector<float> heights;
    std::vector<std::uint8_t> filled;

    map.fill(peach::estimators::terrain::FillMethod::Mean, -0.3f, heights, filled);

    for (float h : heights) {
        EXPECT_FLOAT_EQ(h, -0.3f);
    }
}

TEST(ElevationMap, FuseDoesNotDivideSharedPoseVarianceByPointCount)
{
    ElevationMap map(small());
    FuseReport r;
    const float sensor_v = 1e-4f;
    const float pose_v = 4e-4f;
    std::vector<Point> pts(25, Point{0.0f, 0.0f, 0.1f, sensor_v + pose_v, pose_v});

    map.fuse(pts, r);

    std::size_t i;
    ASSERT_TRUE(map.index(0.0f, 0.0f, i));
    EXPECT_GT(map.variances()[i], pose_v);
    EXPECT_NEAR(map.variances()[i], pose_v + 1.5707963f * sensor_v / 25.0f, 1e-6f);
}

TEST(ElevationMap, InconsistentOrStaleHighOutliersDoNotReplaceCell)
{
    MapParameters p = small();
    p.time_variance = 1e-4f;
    ElevationMap map(p);
    FuseReport r;

    map.fuse({{0.0f, 0.0f, 0.0f, 1e-5f}}, r);
    // Two high hits at mutually inconsistent heights (0.30 then 0.10): must stay pending.
    map.fuse({{0.0f, 0.0f, 0.30f, 1e-5f}}, r);
    map.fuse({{0.0f, 0.0f, 0.10f, 1e-5f}}, r);
    EXPECT_FLOAT_EQ(at(map, 0.0f, 0.0f), 0.0f);
    EXPECT_EQ(r.replaced, 0u);
    EXPECT_EQ(r.pending, 2u);

    // After >0.5s without another hit, the pending candidate expires.
    map.grow(1.0);
    map.fuse({{0.0f, 0.0f, 0.10f, 1e-5f}}, r);
    EXPECT_FLOAT_EQ(at(map, 0.0f, 0.0f), 0.0f);
    EXPECT_EQ(r.replaced, 0u);

    // Consecutive consistent hit still replaces properly.
    map.fuse({{0.0f, 0.0f, 0.10f, 1e-5f}}, r);
    EXPECT_FLOAT_EQ(at(map, 0.0f, 0.0f), 0.10f);
    EXPECT_EQ(r.replaced, 1u);
}

TEST(ElevationMap, InitializeClearsOldPriorCellsLeftBehind)
{
    ElevationMap map(small());
    map.initialize(0.0f, 0.0f, 0.15f, -0.2f, 1e-4f);
    EXPECT_FLOAT_EQ(at(map, -0.1f, 0.0f), -0.2f);

    map.initialize(0.4f, 0.0f, 0.15f, 0.1f, 1e-4f);
    EXPECT_TRUE(std::isnan(at(map, -0.1f, 0.0f)));
    EXPECT_FLOAT_EQ(at(map, 0.4f, 0.0f), 0.1f);
}

TEST(ElevationMap, LocalGroundUsesMedianOfMeasuredNeighbors)
{
    ElevationMap map(small());
    FuseReport r;
    EXPECT_FLOAT_EQ(map.local_ground(0.0f, 0.0f, 0.5f, -0.27f), -0.27f);

    map.initialize(0.0f, 0.0f, 0.15f, -0.27f, 1e-4f);
    map.fuse({
        {0.2f, 0.0f, 0.05f, 1e-5f},
        {-0.2f, 0.0f, 0.06f, 1e-5f},
        {0.0f, 0.2f, 0.05f, 1e-5f},
        {0.0f, -0.2f, 0.07f, 1e-5f}
    }, r);

    EXPECT_NEAR(map.local_ground(0.0f, 0.0f, 0.35f, -0.27f), 0.055f, 1e-6f);
}

TEST(ElevationMap, MoveIgnoresNonFiniteCoordinates)
{
    ElevationMap map(small());
    FuseReport r;
    map.fuse({{0.0f, 0.0f, 0.1f, 1e-4f}}, r);

    EXPECT_FALSE(map.move(NAN, 0.0f));
    EXPECT_FALSE(map.move(0.0f, INFINITY));
    EXPECT_FALSE(map.move(1.0e20f, 0.0f));
    EXPECT_FLOAT_EQ(map.origin_x(), -0.5f);
    EXPECT_FLOAT_EQ(map.origin_y(), -0.5f);
    EXPECT_FLOAT_EQ(at(map, 0.0f, 0.0f), 0.1f);
}

TEST(ElevationMap, ClearRayClipsFarPointsAndHandlesNonFiniteInputs)
{
    ElevationMap map(small());
    FuseReport r;
    map.fuse({{0.0f, 0.0f, 0.5f, 1e-6f}}, r);

    EXPECT_EQ(map.clear_ray(NAN, 0.0f, 0.4f, {0.4f, 0.0f, 0.0f, 1e-6f}, 0.02f, 1), 0u);
    EXPECT_EQ(map.clear_ray(-0.4f, 0.0f, 0.4f, {INFINITY, 0.0f, 0.0f, 1e-6f}, 0.02f, 1), 0u);
    EXPECT_EQ(map.clear_ray(0.0f, 0.0f, 0.4f, {0.0f, 0.0f, 0.0f, 1e-6f}, 0.02f, 1), 0u);
    EXPECT_FLOAT_EQ(at(map, 0.0f, 0.0f), 0.5f);

    // Ray endpoint far outside the map is clipped to the map AABB and still clears the cell inside the map.
    EXPECT_EQ(map.clear_ray(-10.0f, 0.0f, 0.0f, {10.0f, 0.0f, 0.0f, 1e-6f}, 0.02f, 1), 1u);
    EXPECT_TRUE(std::isnan(at(map, 0.0f, 0.0f)));

    // Very large finite coordinates remain safe (no overflow or UB) and still clip to the map AABB.
    map.fuse({{0.0f, 0.0f, 0.5f, 1e-6f}}, r);
    EXPECT_EQ(map.clear_ray(-0.4f, 0.0f, 0.4f, {1.0e20f, 0.0f, 0.0f, 1e-6f}, 0.02f, 1), 1u);
    EXPECT_TRUE(std::isnan(at(map, 0.0f, 0.0f)));
}
