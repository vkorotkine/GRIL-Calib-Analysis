// ImuProcessor.hpp
//
// Owns the raw IMU buffer and the AHRS filter.
// Per message:  Ingest() buffers the sample and updates warmup stats.
// Per scan:     PopWindow() pulls samples up to a lidar end-time,
//               RunAhrs() advances the filter over that window and returns
//               the IMU orientation wrt gravity.
//
// Explicitly NOT included: time-compensation, time-lag estimation — those
// numbers are handled by Gril_Calib after calibration, and are not applied
// to the IMU stream here.

#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <deque>

#include <sensor_msgs/Imu.h>

#include "Fusion/Fusion.h"
#include "common_lib.h"
#include "gril_calib/Config.hpp"

class ImuProcessor
{
public:
  struct AhrsResult
  {
    Eigen::Quaterniond imu_q{1, 0, 0, 0}; // world-gravity → IMU
    bool valid = false;                   // false while AHRS is still initializing
  };

  explicit ImuProcessor(const GrilCalibConfig &cfg);

  // Ingest a raw ROS IMU message. Appends to the internal buffer, updates
  // warmup stats, handles loopback detection. Returns the stored Ptr so the
  // caller can fan it out (e.g. Gril_Calib's per-sample push).
  sensor_msgs::Imu::ConstPtr Ingest(const sensor_msgs::Imu::ConstPtr &raw);

  // Pop all buffered samples with stamp < t_end into `out` (chronological
  // order). Samples with stamp > t_end stay in the buffer for next scan.
  // Returns true if at least one sample was popped.
  bool PopWindow(double t_end,
                 std::deque<sensor_msgs::Imu::ConstPtr> &out);

  // Advance the AHRS filter over a window of samples and return the
  // orientation at the last sample. Window must be chronological.
  AhrsResult RunAhrs(const std::deque<sensor_msgs::Imu::ConstPtr> &window);

  // Force-clear the buffer (used on IMU loopback).
  void Clear();

  // --- accessors ---
  bool buffer_empty() const { return buffer_.empty(); }
  double last_timestamp() const { return last_timestamp_; }
  double mean_acc_norm() const { return mean_acc_.norm(); }
  const Eigen::Vector3d &mean_acc() const { return mean_acc_; }

  // Peek front-sample timestamp without popping.
  double front_timestamp() const
  {
    return buffer_.empty() ? 0.0 : buffer_.front()->header.stamp.toSec();
  }

private:
  void UpdateWarmup(const sensor_msgs::Imu &msg);

  const GrilCalibConfig &cfg_;

  // Buffer
  std::deque<sensor_msgs::Imu::ConstPtr> buffer_;
  double last_timestamp_ = 0.0;

  // Warmup stats (first 100 samples)
  Eigen::Vector3d mean_acc_ = Eigen::Vector3d::Zero();
  int warmup_count_ = 0;
  double warmup_period_ = 0.0;
  double warmup_last_t_ = 0.0;
  bool warmup_logged_ = false;

  // AHRS
  // static constexpr int IMU_Hz = 100;
  int IMU_Hz = cfg_.common.imu_freq;
  FusionOffset ahrs_offset_{};
  FusionAhrs ahrs_{};
  ros::Time ahrs_last_stamp_;
  bool ahrs_initialized_ = false;

  // AHRS calibration matrices (currently identity — promote to config later).
  FusionMatrix gyro_misalign_ = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  FusionVector gyro_sens_ = {1, 1, 1};
  FusionVector gyro_offset_ = {0, 0, 0};
  FusionMatrix acc_misalign_ = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  FusionVector acc_sens_ = {1, 1, 1};
  FusionVector acc_offset_ = {0, 0, 0};
};