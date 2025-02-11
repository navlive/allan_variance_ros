/**
 * @file   allan_variance.cpp
 * @brief  Tool to compute Allan Variance and Deviation from rosbag.
 * @author Russell Buchanan
 */

#include <rclcpp/rclcpp.hpp>
#include <filesystem>
#include <ctime>
#include <fstream>
#include <set>
#include <iostream>

// allan_variance_ros
#include "allan_variance_ros/AllanVarianceComputor.hpp"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("allan_variance_ros");
    
    std::string bags_folder = ".";
    std::string config_file;

    // Parse command-line arguments
    if (argc >= 3) {
        bags_folder = argv[1];
        config_file = argv[2];
        RCLCPP_INFO(node->get_logger(), "Bag Folder = %s", bags_folder.c_str());
        RCLCPP_INFO(node->get_logger(), "Config File = %s", config_file.c_str());
    } else {
        RCLCPP_ERROR(node->get_logger(), "Rosbag folder and/or config file not provided!");
        RCLCPP_ERROR(node->get_logger(), "Usage: allan_variance_ros <bags_folder> <config_file>");
        rclcpp::shutdown();
        return 1;
    }

    namespace fs = std::filesystem;
    fs::path path = fs::absolute(fs::path(bags_folder));

    // Check if the folder exists
    if (!fs::exists(path)) {
        RCLCPP_ERROR(node->get_logger(), "Folder does not exist: %s", bags_folder.c_str());
        rclcpp::shutdown();
        return 1;
    }

    // Find all .db3 files in the specified folder
    std::set<std::string> bag_filenames_sorted;
    for (const auto& entry : fs::directory_iterator(path)) {
        if (entry.path().extension() == ".db3") {  // ROS 2 uses .db3 for bag files
            bag_filenames_sorted.insert(entry.path().string());
            RCLCPP_INFO(node->get_logger(), "Found bag file: %s", entry.path().string().c_str());
        }
    }

    if (bag_filenames_sorted.empty()) {
        RCLCPP_ERROR(node->get_logger(), "No .db3 files found in folder: %s", bags_folder.c_str());
        rclcpp::shutdown();
        return 1;
    }

    RCLCPP_INFO(node->get_logger(), "Found %zu bag files in folder: %s", bag_filenames_sorted.size(), bags_folder.c_str());

    // Initialize the Allan Variance computor
    std::clock_t start = std::clock();
    allan_variance_ros::AllanVarianceComputor computor(node, config_file, bags_folder);
    RCLCPP_INFO(node->get_logger(), "AllanVarianceComputor initialized");

    // Process each bag file
    for (const auto& bag_file : bag_filenames_sorted) {
        RCLCPP_INFO(node->get_logger(), "Processing rosbag: %s", bag_file.c_str());
        try {
            computor.run(bag_file);
        } catch (const std::exception& e) {
            RCLCPP_ERROR(node->get_logger(), "Error processing bag file %s: %s", bag_file.c_str(), e.what());
        }
        if (!rclcpp::ok()) {
            break;
        }
        // For now, just process one rosbag
        break;
    }

    // Log total computation time
    double durationTime = (std::clock() - start) / static_cast<double>(CLOCKS_PER_SEC);
    RCLCPP_INFO(node->get_logger(), "Total computation time: %f seconds", durationTime);
    RCLCPP_INFO(node->get_logger(), "Data written to allan_variance.csv");

    rclcpp::shutdown();
    return 0;
}