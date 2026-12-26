// =================================================================================================
// projection.cpp
//
// Date : 2026-12-08
// Created by : Marina NELSON
//
// This file implements rigid pose math, leg-capsule self-filtering, and depth/range projection
// with height-variance propagation.
//
// =================================================================================================

#include <algorithm>
#include <cmath>

#include "peach_estimators_terrain/elevation/projection.hpp"


namespace peach::estimators::terrain {

    namespace impl {

        /**
         * @brief Returns the product of two quaternions.
         * 
         * @param a Left quaternion.
         * @param b Right quaternion.
         * 
         * @return The quaternion a b.
         */
        Quaternion multiply(
            const Quaternion& a,
            const Quaternion& b
        )
        {
            return {
                a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
                a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
        }


        /**
         * @brief Returns a quaternion with norm 1.
         * 
         * @param q Quaternion with a norm greater than 0.
         * 
         * @return The normalized quaternion.
         */
        Quaternion normalized(
            const Quaternion& q
        )
        {
            const float n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
            if (!(n > 1.0e-12f) || !std::isfinite(n)) {
                return {1.0f, 0.0f, 0.0f, 0.0f};
            }

            return {q.w / n, q.x / n, q.y / n, q.z / n};
        }



        /**
         * @brief Returns the height variance of a world point from the base pose variances.
         * 
         * @details
         * A small rotation of the base moves a point at lever arm (l_x, l_y) in the base heading frame by l_y droll - l_x dpitch in height.
         * 
         * @param world Point in the world frame.
         * @param world_base Pose of the base in the world frame.
         * @param variance Variances of the base pose.
         * 
         * @return The variance in m^2.
         */
        float pose_variance(
            const Vector3& world,
            const Pose& world_base,
            const PoseVariance& variance
        )
        {
            const float yaw = world_base.yaw();
            const float c = std::cos(yaw);
            const float s = std::sin(yaw);
            const float dx = world.x - world_base.position.x;
            const float dy = world.y - world_base.position.y;
            const float lever_x = c * dx + s * dy;
            const float lever_y = -s * dx + c * dy;

            return variance.z + lever_y * lever_y * variance.roll + lever_x * lever_x * variance.pitch;
        }

    } // namespace impl


    Pose Pose::from_xyzrpy(
        float x,
        float y,
        float z,
        float roll,
        float pitch,
        float yaw
    )
    {
        const Quaternion qx{std::cos(0.5f * roll), std::sin(0.5f * roll), 0.0f, 0.0f};
        const Quaternion qy{std::cos(0.5f * pitch), 0.0f, std::sin(0.5f * pitch), 0.0f};
        const Quaternion qz{std::cos(0.5f * yaw), 0.0f, 0.0f, std::sin(0.5f * yaw)};

        return {{x, y, z}, impl::multiply(qz, impl::multiply(qy, qx))};
    }


    Vector3 Pose::rotate(
        const Vector3& v
    ) const
    {
        const Quaternion& q = orientation;
        const Vector3 t{2.0f * (q.y * v.z - q.z * v.y), 2.0f * (q.z * v.x - q.x * v.z), 2.0f * (q.x * v.y - q.y * v.x)};

        return {
            v.x + q.w * t.x + (q.y * t.z - q.z * t.y),
            v.y + q.w * t.y + (q.z * t.x - q.x * t.z),
            v.z + q.w * t.z + (q.x * t.y - q.y * t.x)};
    }


    Vector3 Pose::apply(
        const Vector3& p
    ) const
    {
        const Vector3 r = rotate(p);

        return {r.x + position.x, r.y + position.y, r.z + position.z};
    }


    Pose Pose::compose(
        const Pose& child
    ) const
    {
        return {apply(child.position), impl::normalized(impl::multiply(orientation, child.orientation))};
    }


    float Pose::yaw(
    ) const
    {
        const Quaternion& q = orientation;

        return std::atan2(2.0f * (q.w * q.z + q.x * q.y), 1.0f - 2.0f * (q.y * q.y + q.z * q.z));
    }


    Pose interpolate(
        const Pose& a,
        const Pose& b,
        float fraction
    )
    {
        const float t = std::clamp(fraction, 0.0f, 1.0f);
        const Vector3 p{a.position.x + t * (b.position.x - a.position.x), a.position.y + t * (b.position.y - a.position.y), a.position.z + t * (b.position.z - a.position.z)};

        Quaternion qb = b.orientation;
        float cosine = a.orientation.w * qb.w + a.orientation.x * qb.x + a.orientation.y * qb.y + a.orientation.z * qb.z;
        if (cosine < 0.0f) {
            qb = {-qb.w, -qb.x, -qb.y, -qb.z};
            cosine = -cosine;
        }
        cosine = std::clamp(cosine, 0.0f, 1.0f);
        float wa = 1.0f - t;
        float wb = t;
        if (cosine < 0.9995f) {
            const float angle = std::acos(cosine);
            const float s = std::sin(angle);
            wa = std::sin((1.0f - t) * angle) / s;
            wb = std::sin(t * angle) / s;
        }
        const Quaternion& qa = a.orientation;

        return {p, impl::normalized({wa * qa.w + wb * qb.w, wa * qa.x + wb * qb.x, wa * qa.y + wb * qb.y, wa * qa.z + wb * qb.z})};
    }


    bool Pinhole::valid(
    ) const
    {
        return width > 0 && height > 0 && std::isfinite(fx) && fx > 0.0f && std::isfinite(fy) && fy > 0.0f && std::isfinite(cx) && std::isfinite(cy);
    }


    bool Capsule::contains(
        const Vector3& p
    ) const
    {
        const Vector3 ab{b.x - a.x, b.y - a.y, b.z - a.z};
        const Vector3 ap{p.x - a.x, p.y - a.y, p.z - a.z};
        const float length2 = ab.x * ab.x + ab.y * ab.y + ab.z * ab.z;
        const float t = length2 > 0.0f ? std::clamp((ap.x * ab.x + ap.y * ab.y + ap.z * ab.z) / length2, 0.0f, 1.0f) : 0.0f;
        const float dx = ap.x - t * ab.x;
        const float dy = ap.y - t * ab.y;
        const float dz = ap.z - t * ab.z;

        return dx * dx + dy * dy + dz * dz <= radius * radius;
    }


    bool SelfFilter::contains(
        const Vector3& p
    ) const
    {
        if (body.contains(p)) {
            return true;
        }

        return std::any_of(legs.begin(), legs.end(), [&](const Capsule& c) { return c.contains(p); });
    }


    void leg_capsules(
        const LegGeometry& geometry,
        const float (&q)[4][3],
        float radius,
        std::vector<Capsule>& capsules_out
    )
    {
        constexpr float SIDE_X[4] = {1.0f, 1.0f, -1.0f, -1.0f};
        constexpr float SIDE_Y[4] = {-1.0f, 1.0f, -1.0f, 1.0f};
        capsules_out.clear();
        for (int l = 0; l < 4; ++l) {
            const Pose hip = Pose::from_xyzrpy(SIDE_X[l] * geometry.hip_x, SIDE_Y[l] * geometry.hip_y, 0.0f, q[l][0], 0.0f, 0.0f);
            const Pose thigh = hip.compose(Pose::from_xyzrpy(0.0f, SIDE_Y[l] * geometry.thigh_y, 0.0f, 0.0f, q[l][1], 0.0f));
            const Pose calf = thigh.compose(Pose::from_xyzrpy(0.0f, 0.0f, -geometry.thigh, 0.0f, q[l][2], 0.0f));
            const Vector3 foot = calf.apply({0.0f, 0.0f, -geometry.calf});
            capsules_out.push_back({thigh.position, calf.position, radius});
            capsules_out.push_back({calf.position, foot, radius});
        }
    }


    std::size_t measure(
        const Vector3* points,
        std::size_t count,
        const Pose& base_sensor,
        const Pose& world_base,
        const PoseVariance& pose_variance,
        const RangeParameters& parameters,
        const SelfFilter& self,
        std::vector<Point>& points_out
    )
    {
        points_out.clear();
        std::size_t robot = 0;
        const std::size_t stride = std::max<std::size_t>(parameters.stride, 1);
        points_out.reserve(count / stride + 1);

        const Pose world_sensor = world_base.compose(base_sensor);
        const RangeNoise& noise = parameters.noise;
        for (std::size_t k = 0; k < count; k += stride) {
            const Vector3& p = points[k];
            const float d = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
            if (!(d > 0.0f && d >= parameters.min_range && d <= parameters.max_range)) {
                continue;
            }
            const Vector3 base = base_sensor.apply(p);
            if (self.contains(base)) {
                ++robot;
                continue;
            }
            const Vector3 world = world_base.apply(base);
            if (world.z - world_base.position.z > parameters.max_height) {
                continue;
            }

            const Vector3 ray = world_sensor.rotate({p.x / d, p.y / d, p.z / d});
            const float lateral = noise.angle * d;
            const float lateral_weight = std::max(1.0f - ray.z * ray.z, 0.0f);
            const float sensor = ray.z * ray.z * noise.range * noise.range + lateral_weight * lateral * lateral;
            const float pv = impl::pose_variance(world, world_base, pose_variance);

            points_out.push_back({world.x, world.y, world.z, sensor + pv, pv});
        }

        return robot;
    }


    Pose optical_in_camera(
    )
    {
        return {{0.0f, 0.0f, 0.0f}, {0.5f, -0.5f, 0.5f, -0.5f}};
    }


    std::size_t project(
        const float* depth,
        const Pinhole& camera,
        const Pose& base_camera,
        const Pose& world_base,
        const PoseVariance& pose_variance,
        const ProjectionParameters& parameters,
        const SelfFilter& self,
        std::vector<Point>& points_out
    )
    {
        points_out.clear();
        if (!camera.valid()) {
            return 0;
        }
        std::size_t robot = 0;
        const std::size_t stride = std::max<std::size_t>(parameters.stride, 1);
        points_out.reserve((camera.width / stride + 1) * (camera.height / stride + 1));

        const Pose world_camera = world_base.compose(base_camera);
        const Vector3 jx = world_camera.rotate({1.0f, 0.0f, 0.0f});
        const Vector3 jy = world_camera.rotate({0.0f, 1.0f, 0.0f});
        const Vector3 jz = world_camera.rotate({0.0f, 0.0f, 1.0f});
        const float lateral_weight = jx.z * jx.z + jy.z * jy.z;
        const NoiseParameters& noise = parameters.noise;
        const float f = 0.5f * (camera.fx + camera.fy);

        for (std::size_t v = 0; v < camera.height; v += stride) {
            for (std::size_t u = 0; u < camera.width; u += stride) {
                const float d = depth[v * camera.width + u];
                if (!(d >= parameters.min_range && d <= parameters.max_range)) {
                    continue;
                }

                const float ray_x = (static_cast<float>(u) - camera.cx) / camera.fx;
                const float ray_y = (static_cast<float>(v) - camera.cy) / camera.fy;
                const Vector3 base = base_camera.apply({ray_x * d, ray_y * d, d});
                if (self.contains(base)) {
                    ++robot;
                    continue;
                }
                const Vector3 world = world_base.apply(base);
                if (world.z - world_base.position.z > parameters.max_height) {
                    continue;
                }

                const float axial = noise.axial_a + noise.axial_b * (d - noise.axial_d0) * (d - noise.axial_d0);
                const float lateral = noise.lateral_pixels * d / f;
                const float dz_dd = jx.z * ray_x + jy.z * ray_y + jz.z;
                const float sensor = lateral_weight * lateral * lateral + dz_dd * dz_dd * axial * axial;
                const float pv = impl::pose_variance(world, world_base, pose_variance);

                points_out.push_back({world.x, world.y, world.z, sensor + pv, pv});
            }
        }

        return robot;
    }

} // namespace peach::estimators::terrain
