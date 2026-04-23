// Class that owns Gril Calib.
// Agnostic of exact sensor type.
#include "Config.hpp"
#include <filesystem>
#include <nav_msgs/Odometry.h>
#include <sophus/se3.hpp>
#include <Eigen/Core>
#include "Gril_Calib.h"
#include "ImuProcessor.hpp"

struct SensorScanSample
{
  double timestamp;
  Sophus::SE3d pose;       // global frame
  Eigen::Vector3d lin_vel; // global frame
  Eigen::Vector3d ang_vel; // sensor frame
  Eigen::Quaterniond sensor_q;
  Eigen::Vector3d ground_normal;
  double ground_height;

  SensorScanSample(
      double timestamp_,
      Sophus::SE3d pose_,
      Eigen::Vector3d lin_vel_,
      Eigen::Vector3d ang_vel_,
      Eigen::Quaterniond sensor_q_,
      Eigen::Vector3d ground_normal_,
      double ground_height_)
      : timestamp(timestamp_),
        pose(pose_),
        lin_vel(lin_vel_),
        ang_vel(ang_vel_),
        sensor_q(sensor_q_),
        ground_normal(ground_normal_),
        ground_height(ground_height_)
  {
  }
};

class CalibratorDriver
{
public:
  explicit CalibratorDriver(const GrilCalibConfig &cfg,
                            std::filesystem::path out_dir);
  void PushImu(sensor_msgs::Imu::ConstPtr imu, double mean_acc_norm);
  bool pushScan(const SensorScanSample &s);

  struct Result
  {
    Eigen::Matrix3d R_SI; // sensor to IMU, C_IS
    Eigen::Vector3d T_SI; // sensor to IMU, r_i_is
    Eigen::Vector3d gravity;
    Eigen::Vector3d bias_g;
    Eigen::Vector3d bias_a;
    double time_lag;
  };
  Result GetResult() const;
  bool HasStartedAccumulation() const { return data_accum_start_; };
  bool HasFinishedAccumulation() const { return data_accum_finished_; };

  void SaveResult(std::ofstream &out) const;
  std::shared_ptr<ImuProcessor> imu_proc_;
  std::shared_ptr<Gril_Calib> calib_;

private:
  const GrilCalibConfig &cfg_;
  bool data_accum_start_ = false;
  bool data_accum_finished_ = false;
  int frame_num_ = 0;
  double move_start_time_ = 0.0;
  double time_result_ = 0.0;
  Eigen::MatrixXd Jaco_rot_;
  std::filesystem::path out_dir_;
};