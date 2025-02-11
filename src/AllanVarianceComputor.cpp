
/**
 * @file   AllanVarianceComputor.cpp
 * @brief  Implementation of the AllanVarianceComputor class.
 * @author Russell Buchanan
 */

#include "allan_variance_ros/AllanVarianceComputor.hpp"

namespace allan_variance_ros {


AllanVarianceComputor::AllanVarianceComputor(rclcpp::Node::SharedPtr node, std::string config_file, std::string output_path)
    : node_(node), firstMsg_(true), overlap_(0.0) {
  // Load YAML configuration file
  YAML::Node yaml_node = loadYamlFile(config_file);

  std::string imu_topic;

  // Parse YAML parameters
  get(yaml_node, "imu_topic", imu_topic);
  RCLCPP_INFO(node_->get_logger(), "imu_topic: %s", imu_topic.c_str());
  get(yaml_node, "imu_rate", imu_rate_);
  RCLCPP_INFO(node_->get_logger(), "imu_rate: %f", imu_rate_);
  get(yaml_node, "measure_rate", measure_rate_);
  RCLCPP_INFO(node_->get_logger(), "measure_rate: %d", measure_rate_);
  get(yaml_node, "sequence_time", sequence_time_);
  RCLCPP_INFO(node_->get_logger(), "sequence_time: %d", sequence_time_);

  // Store the IMU topic
  input_topics_.push_back(imu_topic);

  imu_skip_ = int(imu_rate_ / measure_rate_);

  // Set output file path
  imu_output_file_ = output_path + "/" + "allan_variance" + ".csv";
}

// write_imu_only assumes batch optimization and that an optimization run had already happened
void AllanVarianceComputor::run(std::string bag_path) {
  RCLCPP_INFO(node_->get_logger(), "Processing %s ...", bag_path.c_str());

  // Open output file and check if successful
  av_output_.open(imu_output_file_, std::ofstream::out);
  if (!av_output_.is_open()) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to open output file: %s", imu_output_file_.c_str());
    return;
  }

  // Validate input topics
  if (input_topics_.empty()) {
    RCLCPP_ERROR(node_->get_logger(), "No input topics specified.");
    return;
  }

  int imu_counter = 0;
  rosbag2_cpp::Reader reader;

  try {
    reader.open(bag_path);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to open bag file: %s", e.what());
    return;
  }

  // Ensure the bag has messages
  if (!reader.has_next()) {
    RCLCPP_ERROR(node_->get_logger(), "No messages found in the bag file.");
    return;
  }

  auto start_time = std::chrono::steady_clock::now();
  
  // Process messages
  while (reader.has_next()) {
    auto bag_message = reader.read_next();

    // Validate topic name
    if (bag_message->topic_name != input_topics_[0]) {
      continue;
    }

    // Deserialize IMU message
    auto imu_msg = std::make_shared<sensor_msgs::msg::Imu>();
    rclcpp::SerializedMessage serialized_msg(*bag_message->serialized_data);
    rclcpp::Serialization<sensor_msgs::msg::Imu> serialization;
    serialization.deserialize_message(&serialized_msg, imu_msg.get());

    // Convert timestamp to nanoseconds
    tCurrNanoSeconds_ = static_cast<int64_t>(imu_msg->header.stamp.sec) * 1e9 + imu_msg->header.stamp.nanosec;

    imu_counter++;

    // Skip unnecessary IMU data
    if (imu_counter % imu_skip_ != 0 || (static_cast<double>(imu_counter) / imu_rate_) > sequence_time_) {
      continue;
    }

    // Print progress every 2 seconds
    auto current_time = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(current_time - start_time).count() >= 2.0) {
      RCLCPP_INFO(node_->get_logger(), "%d / %f seconds loaded", imu_counter / imu_rate_, sequence_time_);
      start_time = current_time;
    }

    // Handle first message
    if (firstMsg_) {
      firstMsg_ = false;
      firstTime_ = tCurrNanoSeconds_;
      lastImuTime_ = tCurrNanoSeconds_;
    }

    // Handle out-of-order IMU messages
    if (tCurrNanoSeconds_ < lastImuTime_) {
      skipped_imu_++;
      RCLCPP_WARN(node_->get_logger(),
                  "IMU out of order. Current(ns): %ld Last(ns): %ld (%d dropped)",
                  tCurrNanoSeconds_ - firstTime_, lastImuTime_ - firstTime_, skipped_imu_);
      continue;
    }
    lastImuTime_ = tCurrNanoSeconds_;

    // Store IMU data
    ImuMeasurement input;
    input.t = tCurrNanoSeconds_;
    input.I_a_WI = Eigen::Vector3d(imu_msg->linear_acceleration.x,
                                   imu_msg->linear_acceleration.y,
                                   imu_msg->linear_acceleration.z);
    input.I_w_WI = Eigen::Vector3d(imu_msg->angular_velocity.x,
                                   imu_msg->angular_velocity.y,
                                   imu_msg->angular_velocity.z);

    imuBuffer_.push_back(input);

    // Stop processing if ROS shutdown is requested
    if (!rclcpp::ok()) {
      RCLCPP_WARN(node_->get_logger(), "Shutdown requested, closing bag.");
      break;
    }
  }

  // Close the bag safely
  try {
    reader.close();
  } catch (const std::exception& e) {
    RCLCPP_WARN(node_->get_logger(), "Error closing bag file: %s", e.what());
  }

  RCLCPP_INFO(node_->get_logger(), "Finished collecting data. %zu IMU measurements processed.", imuBuffer_.size());

  // Compute Allan Variance if data is available
  if (!imuBuffer_.empty()) {
    allanVariance();
  } else {
    RCLCPP_ERROR(node_->get_logger(), "No IMU messages to process. Check your topic.");
  }
}



void AllanVarianceComputor::closeOutputs() { av_output_.close(); }

void AllanVarianceComputor::allanVariance() {

  std::mutex mtx;
  bool stop_early = false;
  std::map<int,std::vector<std::vector<double>>> averages_map;

  // Range we will sample from (0.1s to 1000s)
  int period_min = 1;
  int period_max = 10000;

  // Overlapping method
  #pragma omp parallel for
  for (int period = period_min; period < period_max; period++) {

    if (!rclcpp::ok() || stop_early) {
      stop_early = true;
      continue;
    }

    std::vector<std::vector<double>> averages;
    double period_time = period * 0.1; // Sampling periods from 0.1s to 1000s

    int max_bin_size = period_time * measure_rate_;
    int overlap = floor(max_bin_size * overlap_);

    std::vector<double> current_average = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

    // Compute Averages
    for (int j = 0; j < ((int)imuBuffer_.size() - max_bin_size); j += (max_bin_size - overlap)) {
      // get average for current bin
      for (int m = 0; m < max_bin_size; m++) {
        // ROS_INFO_STREAM("j + m: " << j + m);
        // // Acceleration
        current_average[0] += imuBuffer_[j + m].I_a_WI[0];
        current_average[1] += imuBuffer_[j + m].I_a_WI[1];
        current_average[2] += imuBuffer_[j + m].I_a_WI[2];

        // Gyro - assumes measurements in radians and convert to degrees
        current_average[3] += imuBuffer_[j + m].I_w_WI[0] * 180 / M_PI;
        current_average[4] += imuBuffer_[j + m].I_w_WI[1] * 180 / M_PI;
        current_average[5] += imuBuffer_[j + m].I_w_WI[2] * 180 / M_PI;
      }

      current_average[0] /= max_bin_size;
      current_average[1] /= max_bin_size;
      current_average[2] /= max_bin_size;
      current_average[3] /= max_bin_size;
      current_average[4] /= max_bin_size;
      current_average[5] /= max_bin_size;

      averages.push_back(current_average);
      current_average = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    }


    {
      std::lock_guard<std::mutex> lck(mtx);
      int num_averages = averages.size();
      RCLCPP_INFO(node_->get_logger(), "Computed %d averages for period %f (%d left)", num_averages, period_time, (10000 - averages_map.size()));
      averages_map.insert({period, averages});
    }
  }

  if (!rclcpp::ok() || stop_early) {
    RCLCPP_ERROR(node_->get_logger(), "Stop requested, stopping calculation!");
    return;
  }


  std::vector<std::vector<double>> allan_variances;
  for (int period = period_min; period < period_max; period++) {

    std::vector<std::vector<double>> averages = averages_map.at(period);
    double period_time = period * 0.1; // Sampling periods from 0.1s to 1000s
    int num_averages = averages.size();
    RCLCPP_INFO(node_->get_logger(), "Computed %d bins for sampling period %f out of %d measurements.", num_averages, period_time, imuBuffer_.size());

    // Compute Allan Variance
    std::vector<double> allan_variance = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    for (int k = 0; k < num_averages - 1; k++) {
      allan_variance[0] += std::pow(averages[k + 1][0] - averages[k][0], 2);
      allan_variance[1] += std::pow(averages[k + 1][1] - averages[k][1], 2);
      allan_variance[2] += std::pow(averages[k + 1][2] - averages[k][2], 2);
      allan_variance[3] += std::pow(averages[k + 1][3] - averages[k][3], 2);
      allan_variance[4] += std::pow(averages[k + 1][4] - averages[k][4], 2);
      allan_variance[5] += std::pow(averages[k + 1][5] - averages[k][5], 2);
    }
    std::vector<double> avar = {
        allan_variance[0] / (2 * (num_averages - 1)),
        allan_variance[1] / (2 * (num_averages - 1)),
        allan_variance[2] / (2 * (num_averages - 1)),
        allan_variance[3] / (2 * (num_averages - 1)),
        allan_variance[4] / (2 * (num_averages - 1)),
        allan_variance[5] / (2 * (num_averages - 1))};

    std::vector<double> allan_deviation = {std::sqrt(avar[0]), std::sqrt(avar[1]), std::sqrt(avar[2]),
                                           std::sqrt(avar[3]), std::sqrt(avar[4]), std::sqrt(avar[5])};

    writeAllanDeviation(allan_deviation, period_time);

    allan_variances.push_back(avar);

  }


}

void AllanVarianceComputor::writeAllanDeviation(std::vector<double> variance, double period) {
  aVRecorder_.period = period;
  aVRecorder_.accX = variance[0];
  aVRecorder_.accY = variance[1];
  aVRecorder_.accZ = variance[2];
  aVRecorder_.gyroX = variance[3];
  aVRecorder_.gyroY = variance[4];
  aVRecorder_.gyroZ = variance[5];
  aVRecorder_.writeOnFile(av_output_);
}

}  // namespace allan_variance_ros
