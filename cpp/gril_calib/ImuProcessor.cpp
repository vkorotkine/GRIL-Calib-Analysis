// ImuProcessor.cpp

#include <gril_calib/ImuProcessor.hpp>

#include <iostream>
#include <ros/console.h>

ImuProcessor::ImuProcessor(const GrilCalibConfig &cfg)
    : cfg_(cfg)
{
  FusionOffsetInitialise(&ahrs_offset_, IMU_Hz);
  FusionAhrsInitialise(&ahrs_);

  const FusionAhrsSettings settings = {
      .gain = 0.5f,
      .accelerationRejection = 10.0f,
      .magneticRejection = 0.0f,
      .rejectionTimeout = 5 * IMU_Hz,
  };
  FusionAhrsSetSettings(&ahrs_, &settings);
}

sensor_msgs::Imu::ConstPtr
ImuProcessor::Ingest(const sensor_msgs::Imu::ConstPtr &raw)
{
  UpdateWarmup(*raw);

  const double ts = raw->header.stamp.toSec();

  if (ts < last_timestamp_)
  {
    ROS_WARN("IMU loop back, clear IMU buffer.");
    buffer_.clear();
  }
  last_timestamp_ = ts;

  buffer_.push_back(raw);
  return raw;
}

void ImuProcessor::UpdateWarmup(const sensor_msgs::Imu &msg)
{
  if (warmup_count_ >= 100)
    return;

  ++warmup_count_;
  const double t = msg.header.stamp.toSec();
  const Eigen::Vector3d a(msg.linear_acceleration.x,
                          msg.linear_acceleration.y,
                          msg.linear_acceleration.z);

  mean_acc_ += (a - mean_acc_) / warmup_count_;
  if (warmup_count_ > 1)
    warmup_period_ += (t - warmup_last_t_ - warmup_period_) / (warmup_count_ - 1);
  warmup_last_t_ = t;

  if (warmup_count_ == 99 && !warmup_logged_)
  {
    std::cout << "\nAcceleration norm  : " << mean_acc_.norm() << "\n";
    if (warmup_period_ > 0.01)
    {
      std::cout << "IMU data frequency : " << 1.0 / warmup_period_ << " Hz\n";
      ROS_WARN("IMU data frequency too low. Higher than 150 Hz is recommended.");
    }
    warmup_logged_ = true;
  }
}

bool ImuProcessor::PopWindow(double t_end,
                             std::deque<sensor_msgs::Imu::ConstPtr> &out)
{
  out.clear();
  while (!buffer_.empty())
  {
    const double ts = buffer_.front()->header.stamp.toSec();
    if (ts > t_end)
      break;
    out.push_back(buffer_.front());
    buffer_.pop_front();
  }
  return !out.empty();
}

ImuProcessor::AhrsResult
ImuProcessor::RunAhrs(const std::deque<sensor_msgs::Imu::ConstPtr> &window)
{
  AhrsResult r;
  if (window.empty())
    return r;

  if (!ahrs_initialized_)
  {
    ahrs_last_stamp_ = window.front()->header.stamp;
    ahrs_initialized_ = true;
  }

  for (const auto &msg_ptr : window)
  {
    const sensor_msgs::Imu &m = *msg_ptr;
    const float dt = (m.header.stamp - ahrs_last_stamp_).toSec();

    FusionVector gyro = {float(rad2deg(m.angular_velocity.x)),
                         float(rad2deg(m.angular_velocity.y)),
                         float(rad2deg(m.angular_velocity.z))};
    gyro = FusionCalibrationInertial(gyro, gyro_misalign_, gyro_sens_, gyro_offset_);
    gyro = FusionOffsetUpdate(&ahrs_offset_, gyro);

    FusionVector acc = {float(SI2g(m.linear_acceleration.x)),
                        float(SI2g(m.linear_acceleration.y)),
                        float(SI2g(m.linear_acceleration.z))};
    acc = FusionCalibrationInertial(acc, acc_misalign_, acc_sens_, acc_offset_);

    FusionAhrsUpdateNoMagnetometer(&ahrs_, gyro, acc, dt);
    ahrs_last_stamp_ = m.header.stamp;
  }

  if (!FusionAhrsGetFlags(&ahrs_).initialising)
  {
    const FusionQuaternion q = FusionAhrsGetQuaternion(&ahrs_);
    r.imu_q = Eigen::Quaterniond(q.element.w, q.element.x, q.element.y, q.element.z);
    r.valid = true;
  }
  return r;
}

void ImuProcessor::Clear()
{
  buffer_.clear();
  last_timestamp_ = 0.0;
}