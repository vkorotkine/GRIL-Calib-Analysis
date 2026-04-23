#include "gril_calib/CalibratorDriver.hpp"
#include "gril_calib/Gril_Calib.h"
#include <deque>
#include <nav_msgs/Odometry.h>

CalibratorDriver::CalibratorDriver(const GrilCalibConfig &cfg,
                                   std::filesystem::path out_dir)
    : cfg_(cfg), out_dir_(out_dir), Jaco_rot_(30000, 3)
{
  calib_ = std::make_shared<Gril_Calib>(out_dir_, cfg);
  imu_proc_ = std::make_shared<ImuProcessor>(cfg_);
  Jaco_rot_.setZero();
}

void CalibratorDriver::PushImu(sensor_msgs::Imu::ConstPtr imu, double mean_acc_norm)
{
  auto stored = imu_proc_->Ingest(imu);
  if (!data_accum_finished_)
    calib_->push_ALL_IMU_CalibState(stored, cfg_.calibration.mean_acc_norm);
}

bool CalibratorDriver::pushScan(const SensorScanSample &s)
{

  std::deque<sensor_msgs::Imu::ConstPtr> imu_window;
  bool success = imu_proc_->PopWindow(s.timestamp, imu_window);

  ImuProcessor::AhrsResult ahrs_result;
  Eigen::Quaterniond imu_q_;
  if (success)
  {
    auto ahrs_result = imu_proc_->RunAhrs(imu_window);
    if (ahrs_result.valid)
      imu_q_ = ahrs_result.imu_q;
  }

  if (!data_accum_start_ && s.pose.translation().norm() > 0.05)
  {
    printf(BOLDCYAN "[Initialization] Movement detected, data accumulation starts.\n\n\n\n\n" RESET);
    data_accum_start_ = true;
    move_start_time_ = s.timestamp;
  }
  frame_num_++;
  if (!cfg_.imu_en && !data_accum_finished_ && data_accum_start_)
  {

    calib_->push_Lidar_CalibState(s.pose.rotationMatrix(),
                                  s.pose.translation(),
                                  s.ang_vel,
                                  s.lin_vel,
                                  s.timestamp);

    calib_->push_Plane_Constraint(s.sensor_q,
                                  imu_q_,
                                  s.ground_normal,
                                  s.ground_height);

    data_accum_finished_ = calib_->data_sufficiency_assess(
        Jaco_rot_, frame_num_, s.ang_vel,
        cfg_.calibration.orig_odom_freq, cfg_.calibration.cut_frame_num,
        s.sensor_q, imu_q_, s.ground_height);

    if (data_accum_finished_)
    {
      double timediff_imu_wrt_lidar = 0.0;
      calib_->LI_Calibration(cfg_.calibration.orig_odom_freq, cfg_.calibration.cut_frame_num,
                             timediff_imu_wrt_lidar, move_start_time_);

      time_result_ = calib_->get_time_result();
      return true;
    }
  }
  return false;
}