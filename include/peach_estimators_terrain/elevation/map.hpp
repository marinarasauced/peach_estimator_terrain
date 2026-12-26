// =================================================================================================
// map.hpp
//
// Date : 2026-12-08
// Created by : Marina NELSON
//
// This file declares the robot-centric 2.5D elevation map, its parameters, and fusion report.
//
// =================================================================================================

#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>


namespace peach::estimators::terrain {

    /**
     * @brief Value that a ring of unknown cells takes from its known neighbors.
     * 
     * @details
     * `Mean` is the mean of the neighbors.
     * `Min` is the lowest neighbor, as the minimum filter of Jenelten et al. that Miki et al. (2022) use; it does not make an edge higher.
     */
    enum class FillMethod : std::uint8_t {
        Mean,
        Min
    };


    /**
     * @brief Parameters of the robot-centric elevation map.
     * 
     * @details
     * The grid is aligned with the world x and y axes, and its points are on a world-fixed lattice of step `spacing`.
     * So a cell keeps its value when the map moves with the robot.
     * The `mahalanobis_threshold` is the gate of the Kalman update, in standard deviations of the cell.
     * The `multi_height_variance` is added to a cell when a measurement is lower than the gate, so that old obstacles fade; a cell above `max_variance` is unknown again.
     * The `replace_confirmations` is the number of frames in a row with a measurement above the gate before the measurement replaces the cell.
     * The `time_variance` is the variance in m^2 that each cell gets per second, so that old cells become uncertain.
     * A cell is unknown again when its variance is more than `max_variance`.
     * The variance of a measurement is at least `min_variance`.
     */
    struct MapParameters {

        std::size_t columns = 101;
        std::size_t rows = 101;
        float spacing = 0.04f;
        float mahalanobis_threshold = 3.0f;
        float multi_height_variance = 5.0e-4f;
        std::uint32_t replace_confirmations = 2;
        float time_variance = 1.0e-6f;
        float min_variance = 1.0e-6f;
        float max_variance = 0.01f;


        /**
         * @brief Tells if the parameters are valid.
         * 
         * @return True if the grid has at least 2 x 2 points, and all values are finite and in range.
         */
        bool valid(
        ) const;
    };


    /**
     * @brief Height measurement of one point in the world frame.
     * 
     * @details
     * The variance is the variance of `z` in m^2.
     */
    struct Point {

        float x;
        float y;
        float z;
        float variance;
        float pose_variance = 0.0f;
    };


    /**
     * @brief Counters and innovation sums of one update of the map.
     */
    struct FuseReport {

        std::size_t fused = 0;
        std::size_t initialized = 0;
        std::size_t replaced = 0;
        std::size_t pending = 0;
        std::size_t rejected = 0;
        std::size_t reset = 0;
        std::size_t outside = 0;
        double innovation_sum = 0.0;
        double innovation_sq_sum = 0.0;
        double innovation_variance_sum = 0.0;
        double normalized_innovation_squared_sum = 0.0;
    };


    /**
     * @brief Elevation map with one height and one variance per cell.
     * 
     * @details
     * The map is the 2.5D robot-centric elevation map of Fankhauser et al. (2014, 2018).
     * The points of one frame are first reduced to one measurement per cell: the median height, with the mean variance divided by the number of points.
     * Each cell fuses these measurements with a one-dimensional Kalman filter, which is the variance-weighted mean.
     * A measurement that is more than `mahalanobis_threshold` standard deviations above the cell in `replace_confirmations` frames in a row replaces the cell, because the top surface hides the lower points; one noisy frame does not.
     * A measurement that is more than `mahalanobis_threshold` standard deviations below the cell adds `multi_height_variance` to the cell, and the cell is unknown again when its variance is more than `max_variance`.
     * The cell (column, row) is at the world point (origin_x() + column * spacing, origin_y() + row * spacing).
     * The values are stored in row order, so the index of a cell is row * columns + column.
     * A cell is unknown if its height is NaN.
     * A prior cell has a height from `initialize`, not from a measurement; the first measurement replaces it, and `initialize` can set it again.
     */
    class ElevationMap {
    public:

        /**
         * @brief Makes an empty map centered on (0, 0).
         * 
         * @param parameters Parameters of the map, which must be valid.
         * 
         * @note Throws `std::invalid_argument` if the parameters are not valid.
         */
        explicit ElevationMap(
            const MapParameters& parameters
        );


        /**
         * @brief Moves the center of the map to the lattice point nearest to (x, y).
         * 
         * @details
         * The cells that stay in the map keep their values.
         * The cells that come into the map are unknown.
         * 
         * @param x World frame x of the new center in meters.
         * @param y World frame y of the new center in meters.
         * 
         * @return True if the map moved.
         */
        bool move(
            float x,
            float y
        );


        /**
         * @brief Fuses the height measurements of one frame into their cells.
         * 
         * @param points Measurements of one frame.
         * @param[out] report Counters, incremented by the result of each cell.
         */
        void fuse(
            const std::vector<Point>& points,
            FuseReport& report
        );


        /**
         * @brief Adds the time variance of a duration to the known cells, and forgets the cells that become too uncertain.
         * 
         * @param seconds Duration since the last call in seconds.
         */
        void grow(
            double seconds
        );


        /**
         * @brief Clears the cells that a ray passes below.
         * 
         * @details
         * The ray goes from the sensor to the measured point, so no surface can be above the ray between the two.
         * The ray ends `mahalanobis_threshold` standard deviations of the point above the point, so a point with negative noise does not cut the cells next to it (Fankhauser et al. 2018).
         * A known cell on the ray that is more than `margin` plus `mahalanobis_threshold` standard deviations above the ray is an old obstacle, and becomes unknown.
         * The cells within `end_cells` cells of the measured point are not checked, because the ray ends on their surface.
         * This is the visibility clean-up of Fankhauser et al. (2018) and Miki et al. (2022).
         * 
         * @param sx World frame x of the sensor in meters.
         * @param sy World frame y of the sensor in meters.
         * @param sz World frame z of the sensor in meters.
         * @param p Measured point.
         * @param margin Height margin in meters.
         * @param end_cells Number of cells at the end of the ray that are not checked.
         * 
         * @return Number of cleared cells.
         */
        std::size_t clear_ray(
            float sx,
            float sy,
            float sz,
            const Point& p,
            float margin,
            std::size_t end_cells
        );


        /**
         * @brief Sets the unknown and prior cells in a disk to one height.
         * 
         * @details
         * The body of the robot hides the ground below it from the depth sensor.
         * The cells become prior cells, so a measurement replaces them, and a later call with a new base height moves them.
         * The ground below the base is the base height minus the standing height, as in the initialization of Miki et al. (2022).
         * 
         * @param x World frame x of the center of the disk in meters.
         * @param y World frame y of the center of the disk in meters.
         * @param radius Radius of the disk in meters.
         * @param height Height in meters.
         * @param variance Variance of the height in m^2.
         * 
         * @return Number of cells that were set.
         */
        std::size_t initialize(
            float x,
            float y,
            float radius,
            float height,
            float variance
        );


        /**
         * @brief Writes the heights with values in the unknown cells.
         * 
         * @details
         * The unknown cells get the mean or the minimum of their measured or filled neighbors, one ring at a time from the measured cells (breadth-first).
         * This is the order of the fast marching inpainting of Telea (2004), without its gradient term.
         * The prior cells keep their height and are flagged as filled, but they are not a source of the rings, so the guess below the base does not spread.
         * The cells that no ring reaches get `fallback`.
         * 
         * @param method Value of a ring from its neighbors.
         * @param fallback Height of a cell that no ring reaches in meters.
         * @param[out] heights_out columns x rows heights in row order, all finite.
         * @param[out] filled_out columns x rows flags in row order, 1 for a filled cell.
         */
        void fill(
            FillMethod method,
            float fallback,
            std::vector<float>& heights_out,
            std::vector<std::uint8_t>& filled_out
        ) const;


        /**
         * @brief Returns the index of the cell that contains (x, y).
         * 
         * @param x World frame x in meters.
         * @param y World frame y in meters.
         * @param[out] index_out Index of the cell.
         * 
         * @return True if the point is in the map.
         */
        bool index(
            float x,
            float y,
            std::size_t& index_out
        ) const;


        /// World frame x of the cell (0, 0) in meters.
        float origin_x() const { return static_cast<float>(origin_column_) * parameters_.spacing; }

        /// World frame y of the cell (0, 0) in meters.
        float origin_y() const { return static_cast<float>(origin_row_) * parameters_.spacing; }

        /// Parameters of the map.
        const MapParameters& parameters() const { return parameters_; }

        /// Heights in row order in meters; NaN is unknown.
        const std::vector<float>& heights() const { return heights_; }

        /// Variances in row order in m^2; NaN is unknown.
        const std::vector<float>& variances() const { return variances_; }

        /// Prior flags in row order; 1 for a prior cell.
        const std::vector<std::uint8_t>& priors() const { return priors_; }


        /**
         * @brief Forgets all the cells.
         */
        void clear(
        );


        /**
         * @brief Returns the median height of measured (non-prior) cells within `radius` of `(x, y)`, or `fallback` if fewer than `min_cells` exist.
         * 
         * @param x World frame x of the center in meters.
         * @param y World frame y of the center in meters.
         * @param radius Search radius in meters.
         * @param fallback Value returned when fewer than `min_cells` measured cells exist in the disk.
         * @param min_cells Minimum number of measured cells required to trust the local median.
         * 
         * @return Estimated local ground height in meters.
         */
        float local_ground(
            float x,
            float y,
            float radius,
            float fallback,
            std::size_t min_cells = 4
        ) const;

    private:

        MapParameters parameters_;
        std::int64_t origin_column_ = 0;
        std::int64_t origin_row_ = 0;
        std::vector<float> heights_;
        std::vector<float> variances_;
        std::vector<std::uint8_t> priors_;
        std::vector<std::uint8_t> upper_hits_;
        std::vector<float> upper_height_;
        std::vector<float> upper_age_;

        /**
         * @brief Fuses one per-cell measurement into its cell.
         * 
         * @param i Index of the cell.
         * @param z Height in meters.
         * @param pv Variance in m^2.
         * @param[out] report Counters, incremented by the result.
         */
        void update(
            std::size_t i,
            float z,
            float pv,
            FuseReport& report
        );

        /**
         * @brief Makes a cell unknown.
         * 
         * @param i Index of the cell.
         */
        void forget(
            std::size_t i
        );
    };

} // namespace peach::estimators::terrain
