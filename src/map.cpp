// =================================================================================================
// map.cpp
//
// Date : 2026-12-08
// Created by : Marina NELSON
//
// This file implements the robot-centric 2.5D elevation map, Kalman fusion, ray clearing, and
// breadth-first hole filling.
//
// =================================================================================================

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "peach_estimators_terrain/elevation/map.hpp"


namespace peach::estimators::terrain {

    namespace impl {

        /// Value of an unknown cell.
        inline constexpr float UNKNOWN = std::numeric_limits<float>::quiet_NaN();


        /**
         * @brief Returns the lattice index of the column or row of the corner of a map centered on a coordinate.
         * 
         * @param coordinate World frame coordinate of the center in meters.
         * @param spacing Distance between neighboring grid points in meters.
         * @param count Number of grid points along the axis.
         * 
         * @return The lattice index of grid point 0.
         */
        std::int64_t corner(
            float coordinate,
            float spacing,
            std::size_t count
        )
        {
            return static_cast<std::int64_t>(std::llround(coordinate / spacing)) - static_cast<std::int64_t>((count - 1) / 2);
        }

    } // namespace impl


    bool MapParameters::valid(
    ) const
    {
        const bool grid = columns >= 2 && rows >= 2 && std::isfinite(spacing) && spacing > 0.0f;
        const bool gate = std::isfinite(mahalanobis_threshold) && mahalanobis_threshold > 0.0f;
        const bool noise = std::isfinite(multi_height_variance) && multi_height_variance >= 0.0f && std::isfinite(time_variance) && time_variance >= 0.0f;
        const bool bounds = std::isfinite(min_variance) && min_variance > 0.0f && std::isfinite(max_variance) && max_variance > min_variance;
        const bool confirmations = replace_confirmations >= 1 && replace_confirmations <= 255;

        return grid && gate && noise && bounds && confirmations;
    }


    ElevationMap::ElevationMap(
        const MapParameters& parameters
    ) :
        parameters_(parameters)
    {
        if (!parameters_.valid()) {
            throw std::invalid_argument("map parameters must have at least 2 x 2 points, a spacing and a gate greater than 0, 0 < min_variance < max_variance, and 1 to 255 replace confirmations");
        }
        heights_.assign(parameters_.columns * parameters_.rows, impl::UNKNOWN);
        variances_.assign(parameters_.columns * parameters_.rows, impl::UNKNOWN);
        priors_.assign(parameters_.columns * parameters_.rows, 0);
        upper_hits_.assign(parameters_.columns * parameters_.rows, 0);
        upper_height_.assign(parameters_.columns * parameters_.rows, impl::UNKNOWN);
        upper_age_.assign(parameters_.columns * parameters_.rows, 0.0f);
        origin_column_ = impl::corner(0.0f, parameters_.spacing, parameters_.columns);
        origin_row_ = impl::corner(0.0f, parameters_.spacing, parameters_.rows);
    }


    bool ElevationMap::move(
        float x,
        float y
    )
    {
        if (!(std::isfinite(x) && std::isfinite(y))) {
            return false;
        }
        const double sx = static_cast<double>(x) / static_cast<double>(parameters_.spacing);
        const double sy = static_cast<double>(y) / static_cast<double>(parameters_.spacing);
        if (std::abs(sx) > 1.0e15 || std::abs(sy) > 1.0e15) {
            return false;
        }

        const std::int64_t column = impl::corner(x, parameters_.spacing, parameters_.columns);
        const std::int64_t row = impl::corner(y, parameters_.spacing, parameters_.rows);
        const std::int64_t dc = column - origin_column_;
        const std::int64_t dr = row - origin_row_;
        if (dc == 0 && dr == 0) {
            return false;
        }

        const auto columns = static_cast<std::int64_t>(parameters_.columns);
        const auto rows = static_cast<std::int64_t>(parameters_.rows);
        std::vector<float> heights(heights_.size(), impl::UNKNOWN);
        std::vector<float> variances(variances_.size(), impl::UNKNOWN);
        std::vector<std::uint8_t> priors(priors_.size(), 0);
        std::vector<std::uint8_t> upper_hits(upper_hits_.size(), 0);
        std::vector<float> upper_height(upper_height_.size(), impl::UNKNOWN);
        std::vector<float> upper_age(upper_age_.size(), 0.0f);
        if (std::abs(dc) < columns && std::abs(dr) < rows) {
            for (std::int64_t r = std::max<std::int64_t>(0, -dr); r < std::min(rows, rows - dr); ++r) {
                for (std::int64_t c = std::max<std::int64_t>(0, -dc); c < std::min(columns, columns - dc); ++c) {
                    const auto to = static_cast<std::size_t>(r * columns + c);
                    const auto from = static_cast<std::size_t>((r + dr) * columns + (c + dc));
                    heights[to] = heights_[from];
                    variances[to] = variances_[from];
                    priors[to] = priors_[from];
                    upper_hits[to] = upper_hits_[from];
                    upper_height[to] = upper_height_[from];
                    upper_age[to] = upper_age_[from];
                }
            }
        }
        heights_ = std::move(heights);
        variances_ = std::move(variances);
        priors_ = std::move(priors);
        upper_hits_ = std::move(upper_hits);
        upper_height_ = std::move(upper_height);
        upper_age_ = std::move(upper_age);
        origin_column_ = column;
        origin_row_ = row;

        return true;
    }


    bool ElevationMap::index(
        float x,
        float y,
        std::size_t& index_out
    ) const
    {
        const float u = std::round((x - origin_x()) / parameters_.spacing);
        const float v = std::round((y - origin_y()) / parameters_.spacing);
        if (!(u >= 0.0f && v >= 0.0f && u < static_cast<float>(parameters_.columns) && v < static_cast<float>(parameters_.rows))) {
            return false;
        }
        index_out = static_cast<std::size_t>(v) * parameters_.columns + static_cast<std::size_t>(u);

        return true;
    }


    void ElevationMap::fuse(
        const std::vector<Point>& points,
        FuseReport& report
    )
    {
        std::vector<std::pair<std::size_t, std::size_t>> cells;
        cells.reserve(points.size());
        for (std::size_t k = 0; k < points.size(); ++k) {
            const Point& p = points[k];
            std::size_t i;
            if (!(std::isfinite(p.z) && std::isfinite(p.variance)) || !index(p.x, p.y, i)) {
                ++report.outside;
                continue;
            }
            cells.emplace_back(i, k);
        }
        std::sort(cells.begin(), cells.end());

        std::vector<float> heights;
        for (std::size_t first = 0; first < cells.size();) {
            std::size_t last = first;
            heights.clear();
            float sensor_sum = 0.0f;
            float pose_sum = 0.0f;
            while (last < cells.size() && cells[last].first == cells[first].first) {
                const Point& p = points[cells[last].second];
                heights.push_back(p.z);
                const float pose_var = (std::isfinite(p.pose_variance) && p.pose_variance > 0.0f) ? std::min(p.pose_variance, p.variance) : 0.0f;
                const float sensor_var = std::max(p.variance - pose_var, 0.0f);
                sensor_sum += sensor_var;
                pose_sum += pose_var;
                ++last;
            }
            const std::size_t n = heights.size();
            std::nth_element(heights.begin(), heights.begin() + n / 2, heights.end());
            float z = heights[n / 2];
            if (n % 2 == 0) {
                z = 0.5f * (z + *std::max_element(heights.begin(), heights.begin() + n / 2));
            }
            const float nf = static_cast<float>(n);
            const float mean_sensor = sensor_sum / nf;
            const float mean_pose = pose_sum / nf;
            const float sensor_cell = n == 1u ? mean_sensor : std::min(mean_sensor, 1.5707963f * mean_sensor / nf);
            update(cells[first].first, z, std::max(sensor_cell + mean_pose, parameters_.min_variance), report);
            first = last;
        }
    }


    void ElevationMap::update(
        std::size_t i,
        float z,
        float pv,
        FuseReport& report
    )
    {
        float& h = heights_[i];
        float& v = variances_[i];
        if (std::isnan(h) || priors_[i]) {
            h = z;
            v = pv;
            priors_[i] = 0;
            upper_hits_[i] = 0;
            upper_height_[i] = impl::UNKNOWN;
            upper_age_[i] = 0.0f;
            ++report.initialized;
            return;
        }

        const float gate = parameters_.mahalanobis_threshold * std::sqrt(v + pv);
        if (z > h + gate) {
            const float cluster_gate = parameters_.mahalanobis_threshold * std::sqrt(2.0f * std::max(pv, parameters_.min_variance));
            if (upper_hits_[i] == 0 || std::isnan(upper_height_[i]) || std::fabs(z - upper_height_[i]) > cluster_gate) {
                upper_height_[i] = z;
                upper_hits_[i] = 1;
                upper_age_[i] = 0.0f;
            } else {
                upper_height_[i] = 0.5f * (upper_height_[i] + z);
                upper_age_[i] = 0.0f;
                ++upper_hits_[i];
            }
            if (upper_hits_[i] >= parameters_.replace_confirmations) {
                h = z;
                v = pv;
                upper_hits_[i] = 0;
                upper_height_[i] = impl::UNKNOWN;
                upper_age_[i] = 0.0f;
                ++report.replaced;
            } else {
                ++report.pending;
            }
            return;
        }
        upper_hits_[i] = 0;
        upper_height_[i] = impl::UNKNOWN;
        upper_age_[i] = 0.0f;
        if (z < h - gate) {
            v += parameters_.multi_height_variance;
            ++report.rejected;
            if (v > parameters_.max_variance) {
                forget(i);
                ++report.reset;
            }
            return;
        }

        const double nu = static_cast<double>(z) - static_cast<double>(h);
        const double s = static_cast<double>(v) + static_cast<double>(pv);
        report.innovation_sum += nu;
        report.innovation_sq_sum += nu * nu;
        report.innovation_variance_sum += s;
        if (s > 0.0) {
            report.normalized_innovation_squared_sum += (nu * nu) / s;
        }

        h = (pv * h + v * z) / (v + pv);
        v = std::max(v * pv / (v + pv), parameters_.min_variance);
        ++report.fused;
    }


    void ElevationMap::forget(
        std::size_t i
    )
    {
        heights_[i] = impl::UNKNOWN;
        variances_[i] = impl::UNKNOWN;
        priors_[i] = 0;
        upper_hits_[i] = 0;
        upper_height_[i] = impl::UNKNOWN;
        upper_age_[i] = 0.0f;
    }


    void ElevationMap::grow(
        double seconds
    )
    {
        if (!(seconds > 0.0)) {
            return;
        }
        const auto dv = static_cast<float>(parameters_.time_variance * seconds);
        const auto dt = static_cast<float>(seconds);
        for (std::size_t i = 0; i < heights_.size(); ++i) {
            if (std::isnan(heights_[i])) {
                continue;
            }
            if (upper_hits_[i] > 0) {
                upper_age_[i] += dt;
                if (upper_age_[i] > 0.5f) {
                    upper_hits_[i] = 0;
                    upper_height_[i] = impl::UNKNOWN;
                    upper_age_[i] = 0.0f;
                }
            }
            variances_[i] += dv;
            if (variances_[i] > parameters_.max_variance) {
                forget(i);
            }
        }
    }


    std::size_t ElevationMap::clear_ray(
        float sx,
        float sy,
        float sz,
        const Point& p,
        float margin,
        std::size_t end_cells
    )
    {
        if (!(std::isfinite(sx) && std::isfinite(sy) && std::isfinite(sz) &&
              std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
              std::isfinite(p.variance) && std::isfinite(margin))) {
            return 0;
        }

        const float dx = p.x - sx;
        const float dy = p.y - sy;
        const float end = p.z + parameters_.mahalanobis_threshold * std::sqrt(std::max(p.variance, 0.0f));
        const float length = std::hypot(dx, dy);
        if (!(length > 0.0f) || !std::isfinite(length)) {
            return 0;
        }

        const double spacing_d = static_cast<double>(parameters_.spacing);
        const double length_d = static_cast<double>(length);
        const double total_steps = std::floor(length_d / spacing_d);
        if (!(total_steps > static_cast<double>(end_cells))) {
            return 0;
        }

        // Clip the 2D ray segment t in [0, 1] to the map AABB so long lidar rays do not march outside the grid.
        const double dx_d = static_cast<double>(dx);
        const double dy_d = static_cast<double>(dy);
        const double x_min = static_cast<double>(origin_x()) - 0.5 * spacing_d;
        const double x_max = static_cast<double>(origin_x()) + (static_cast<double>(parameters_.columns) - 0.5) * spacing_d;
        const double y_min = static_cast<double>(origin_y()) - 0.5 * spacing_d;
        const double y_max = static_cast<double>(origin_y()) + (static_cast<double>(parameters_.rows) - 0.5) * spacing_d;

        double t_enter = 0.0;
        double t_exit = 1.0;
        const auto clip_axis = [&](double origin, double delta, double lo, double hi) {
            if (delta == 0.0) {
                return origin >= lo && origin <= hi;
            }
            double t0 = (lo - origin) / delta;
            double t1 = (hi - origin) / delta;
            if (t0 > t1) {
                std::swap(t0, t1);
            }
            t_enter = std::max(t_enter, t0);
            t_exit = std::min(t_exit, t1);
            return t_enter <= t_exit;
        };
        if (!clip_axis(static_cast<double>(sx), dx_d, x_min, x_max) ||
            !clip_axis(static_cast<double>(sy), dy_d, y_min, y_max) ||
            t_exit <= 0.0 || t_enter >= 1.0) {
            return 0;
        }

        const double k_last_ray = total_steps - static_cast<double>(end_cells);
        const double k_first = std::max(1.0, std::floor(t_enter * length_d / spacing_d));
        const double k_last = std::min(k_last_ray, std::ceil(t_exit * length_d / spacing_d));
        if (!(k_last >= k_first) || k_last > 1.0e12) {
            return 0;
        }

        std::size_t cleared = 0;
        const auto first = static_cast<std::size_t>(k_first);
        const auto last = static_cast<std::size_t>(k_last);
        for (std::size_t k = first; k <= last; ++k) {
            const float t = static_cast<float>(k) * parameters_.spacing / length;
            std::size_t i;
            if (!index(sx + t * dx, sy + t * dy, i) || std::isnan(heights_[i])) {
                continue;
            }
            const float ray = sz + t * (end - sz);
            if (heights_[i] > ray + margin + parameters_.mahalanobis_threshold * std::sqrt(variances_[i])) {
                forget(i);
                ++cleared;
            }
        }

        return cleared;
    }


    std::size_t ElevationMap::initialize(
        float x,
        float y,
        float radius,
        float height,
        float variance
    )
    {
        if (!(std::isfinite(height) && radius > 0.0f)) {
            return 0;
        }

        std::size_t set = 0;
        const float s = parameters_.spacing;
        const float r2 = radius * radius;
        for (std::size_t row = 0; row < parameters_.rows; ++row) {
            const float py = origin_y() + static_cast<float>(row) * s - y;
            for (std::size_t column = 0; column < parameters_.columns; ++column) {
                const float px = origin_x() + static_cast<float>(column) * s - x;
                const std::size_t i = row * parameters_.columns + column;
                if (px * px + py * py > r2) {
                    if (priors_[i]) {
                        forget(i);
                    }
                    continue;
                }
                if (!(std::isnan(heights_[i]) || priors_[i])) {
                    continue;
                }
                heights_[i] = height;
                variances_[i] = std::max(variance, parameters_.min_variance);
                priors_[i] = 1;
                upper_hits_[i] = 0;
                upper_height_[i] = impl::UNKNOWN;
                upper_age_[i] = 0.0f;
                ++set;
            }
        }

        return set;
    }


    void ElevationMap::fill(
        FillMethod method,
        float fallback,
        std::vector<float>& heights_out,
        std::vector<std::uint8_t>& filled_out
    ) const
    {
        const auto columns = static_cast<std::int64_t>(parameters_.columns);
        const auto rows = static_cast<std::int64_t>(parameters_.rows);
        heights_out = heights_;
        filled_out = priors_;

        std::vector<std::uint8_t> source(heights_.size(), 0);
        std::vector<std::uint8_t> queued(heights_.size(), 0);
        std::vector<std::size_t> ring;
        for (std::size_t i = 0; i < heights_.size(); ++i) {
            source[i] = !std::isnan(heights_[i]) && !priors_[i];
        }
        const auto neighbors = [&](std::size_t i, auto&& visit) {
            const auto row = static_cast<std::int64_t>(i) / columns;
            const auto column = static_cast<std::int64_t>(i) % columns;
            for (std::int64_t r = std::max<std::int64_t>(row - 1, 0); r <= std::min(row + 1, rows - 1); ++r) {
                for (std::int64_t c = std::max<std::int64_t>(column - 1, 0); c <= std::min(column + 1, columns - 1); ++c) {
                    if (r != row || c != column) {
                        visit(static_cast<std::size_t>(r * columns + c));
                    }
                }
            }
        };
        const auto target = [&](std::size_t j) { return std::isnan(heights_out[j]) && !queued[j]; };

        for (std::size_t i = 0; i < source.size(); ++i) {
            if (source[i]) {
                neighbors(i, [&](std::size_t j) { if (target(j)) { queued[j] = 1; ring.push_back(j); } });
            }
        }

        std::vector<float> values;
        std::vector<std::size_t> next;
        while (!ring.empty()) {
            values.resize(ring.size());
            for (std::size_t k = 0; k < ring.size(); ++k) {
                float sum = 0.0f;
                float lowest = std::numeric_limits<float>::infinity();
                int count = 0;
                neighbors(ring[k], [&](std::size_t j) {
                    if (source[j]) {
                        sum += heights_out[j];
                        lowest = std::min(lowest, heights_out[j]);
                        ++count;
                    }
                });
                values[k] = method == FillMethod::Min ? lowest : sum / static_cast<float>(count);
            }
            next.clear();
            for (std::size_t k = 0; k < ring.size(); ++k) {
                heights_out[ring[k]] = values[k];
                filled_out[ring[k]] = 1;
                source[ring[k]] = 1;
            }
            for (std::size_t i : ring) {
                neighbors(i, [&](std::size_t j) { if (target(j)) { queued[j] = 1; next.push_back(j); } });
            }
            ring.swap(next);
        }

        for (std::size_t i = 0; i < heights_out.size(); ++i) {
            if (std::isnan(heights_out[i])) {
                heights_out[i] = fallback;
                filled_out[i] = 1;
            }
        }
    }


    void ElevationMap::clear(
    )
    {
        std::fill(heights_.begin(), heights_.end(), impl::UNKNOWN);
        std::fill(variances_.begin(), variances_.end(), impl::UNKNOWN);
        std::fill(priors_.begin(), priors_.end(), 0);
        std::fill(upper_hits_.begin(), upper_hits_.end(), 0);
        std::fill(upper_height_.begin(), upper_height_.end(), impl::UNKNOWN);
        std::fill(upper_age_.begin(), upper_age_.end(), 0.0f);
    }


    float ElevationMap::local_ground(
        float x,
        float y,
        float radius,
        float fallback,
        std::size_t min_cells
    ) const
    {
        if (!(std::isfinite(x) && std::isfinite(y) && radius > 0.0f)) {
            return fallback;
        }
        const float s = parameters_.spacing;
        const float r2 = radius * radius;
        std::vector<float> measured;
        for (std::size_t row = 0; row < parameters_.rows; ++row) {
            const float py = origin_y() + static_cast<float>(row) * s - y;
            for (std::size_t column = 0; column < parameters_.columns; ++column) {
                const float px = origin_x() + static_cast<float>(column) * s - x;
                const std::size_t i = row * parameters_.columns + column;
                if (px * px + py * py <= r2 && !std::isnan(heights_[i]) && !priors_[i]) {
                    measured.push_back(heights_[i]);
                }
            }
        }
        if (measured.size() < std::max<std::size_t>(min_cells, 1)) {
            return fallback;
        }
        const std::size_t n = measured.size();
        std::nth_element(measured.begin(), measured.begin() + n / 2, measured.end());
        float med = measured[n / 2];
        if (n % 2 == 0) {
            med = 0.5f * (med + *std::max_element(measured.begin(), measured.begin() + n / 2));
        }

        return med;
    }

} // namespace peach::estimators::terrain
