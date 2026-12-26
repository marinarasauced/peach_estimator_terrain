// =================================================================================================
// main.cpp
//
// Date : 2026-12-08
// Created by : Marina NELSON
//
// This file contains the entry point for the peach_estimators_terrain ROS 2 node.
//
// =================================================================================================

#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "peach_estimators_terrain/node.hpp"


int main(
    int argc,
    char** argv
)
{
    rclcpp::init(argc, argv);

    std::shared_ptr<peach::estimators::terrain::Node> node;
    try {
        node = std::make_shared<peach::estimators::terrain::Node>();
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("peach_estimators_terrain"), "%s", e.what());
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}
