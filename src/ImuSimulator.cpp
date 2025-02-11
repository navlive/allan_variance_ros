/**
 * @file   ImuSimulator.cpp
 * @brief  Tool to simulate IMU data, ref:
 * https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model.
 * @author Rick Liu
 */

// std, eigen and boost
#include <boost/random.hpp>
#include <boost/random/normal_distribution.hpp>
#include <ctime>
#include <fstream>
#include <set>
#include <filesystem>

// ROS 2
#include <rclcpp/rclcpp.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "allan_variance_ros/yaml_parsers.hpp"

using Vec3d = Eigen::Vector3d;

Vec3d RandomNormalDistributionVector(double sigma) {
    static boost::mt19937 rng;
    static boost::normal_distribution<> nd(0, 1);
    return {sigma * nd(rng), sigma * nd(rng), sigma * nd(rng)};
}

template <typename S, typename T>
void FillROSVector3d(const S &from, T &to) {
    to.x = from.x();
    to.y = from.y();
    to.z = from.z();
}

class ImuSimulator : public rclcpp::Node {
public:
    ImuSimulator(std::string config_file, std::string output_path)
        : Node("imu_simulator"), bag_output_() {
        bag_output_.open(output_path);

        auto yaml_config = loadYamlFile(config_file);

        get(yaml_config, "accelerometer_noise_density", accelerometer_noise_density_);
        get(yaml_config, "accelerometer_random_walk", accelerometer_random_walk_);
        get(yaml_config, "accelerometer_bias_init", accelerometer_bias_init_);

        get(yaml_config, "gyroscope_noise_density", gyroscope_noise_density_);
        get(yaml_config, "gyroscope_random_walk", gyroscope_random_walk_);
        get(yaml_config, "gyroscope_bias_init", gyroscope_bias_init_);

        get(yaml_config, "rostopic", rostopic_);
        RCLCPP_INFO(this->get_logger(), "rostopic: %s", rostopic_.c_str());

        get(yaml_config, "update_rate", update_rate_);
        RCLCPP_INFO(this->get_logger(), "update_rate: %f", update_rate_);

        get(yaml_config, "sequence_time", sequence_time_);
        RCLCPP_INFO(this->get_logger(), "sequence_time: %f", sequence_time_);
    }

    virtual ~ImuSimulator() {
        bag_output_.close();
    }

    void run() {
        RCLCPP_INFO(this->get_logger(), "Generating IMU data ...");

        double dt = 1.0 / update_rate_;

        rclcpp::Time start_time(1, 0, RCL_ROS_TIME);
        Vec3d accelerometer_bias = Vec3d::Constant(accelerometer_bias_init_);
        Vec3d gyroscope_bias = Vec3d::Constant(gyroscope_bias_init_);
        Vec3d accelerometer_real = Vec3d::Zero();
        Vec3d gyroscope_real = Vec3d::Zero();

        for (int64_t i = 0; i < sequence_time_ * update_rate_; ++i) {
            if (!rclcpp::ok()) {
                break;
            }

            accelerometer_bias += RandomNormalDistributionVector(accelerometer_random_walk_) * sqrt(dt);
            gyroscope_bias += RandomNormalDistributionVector(gyroscope_random_walk_) * sqrt(dt);

            Vec3d acc_measure = accelerometer_real + accelerometer_bias + 
                                RandomNormalDistributionVector(accelerometer_noise_density_) / sqrt(dt);
            Vec3d gyro_measure = gyroscope_real + gyroscope_bias + 
                                 RandomNormalDistributionVector(gyroscope_noise_density_) / sqrt(dt);

            sensor_msgs::msg::Imu msg;
            msg.header.stamp = start_time + rclcpp::Duration::from_seconds(i / update_rate_);
            msg.header.frame_id = "imu_link";  // Change if needed
            msg.header.stamp = this->now();

            FillROSVector3d(acc_measure, msg.linear_acceleration);
            FillROSVector3d(gyro_measure, msg.angular_velocity);

            bag_output_.write(msg, rostopic_, msg.header.stamp);
        }

        RCLCPP_INFO(this->get_logger(), "Finished generating data.");
    }

private:
    rosbag2_cpp::Writer bag_output_;

    double accelerometer_noise_density_;
    double accelerometer_random_walk_;
    double accelerometer_bias_init_;

    double gyroscope_noise_density_;
    double gyroscope_random_walk_;
    double gyroscope_bias_init_;

    std::string rostopic_;
    double update_rate_;
    double sequence_time_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);

    if (argc < 3) {
        RCLCPP_ERROR(rclcpp::get_logger("imu_simulator"), 
                     "Usage: ./imu_simulator /path/to/output/bag_filename /path/to/simulation/config_filename");
        return 1;
    }

    std::string rosbag_filename = argv[1];
    std::string config_file = argv[2];

    RCLCPP_INFO(rclcpp::get_logger("imu_simulator"), "Bag filename = %s", rosbag_filename.c_str());
    RCLCPP_INFO(rclcpp::get_logger("imu_simulator"), "Config File = %s", config_file.c_str());

    auto start = std::clock();

    auto node = std::make_shared<ImuSimulator>(config_file, rosbag_filename);
    RCLCPP_INFO(node->get_logger(), "IMU simulator constructed");
    node->run();

    double durationTime = (std::clock() - start) / static_cast<double>(CLOCKS_PER_SEC);
    RCLCPP_INFO(node->get_logger(), "Total computation time: %f s", durationTime);

    rclcpp::shutdown();
    return 0;
}
