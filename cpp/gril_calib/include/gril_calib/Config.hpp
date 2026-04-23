#pragma once

#include <string>
#include <vector>
#include <ros/ros.h>
#include "common_lib.h"

/**
 * GrilCalibConfig – all ROS parameters in one place.
 *
 * Call cfg.load(nh) once in main() to populate every field from the
 * parameter server.  Afterwards assign to sub-objects (Preprocess,
 * Gril_Calib, ImuProcess) as needed.
 */
struct GrilCalibConfig
{
  // ------------------------------------------------------------------ //
  //  common
  // ------------------------------------------------------------------ //
  struct Common
  {
    std::string lid_topic = "/livox/lidar";
    std::string imu_topic = "/livox/imu";
    double imu_freq = 100;
  } common;

  // ------------------------------------------------------------------ //
  //  mapping / EKF
  // ------------------------------------------------------------------ //
  struct Mapping
  {
    double filter_size_surf = 0.5;
    double filter_size_map = 0.5;
    double cube_side_length = 200.0;
    float det_range = 300.f;
    double gyr_cov = 0.1;
    double acc_cov = 0.1;
    double grav_cov = 0.001;
    double b_gyr_cov = 0.0001;
    double b_acc_cov = 0.0001;
    double ground_cov = 1000.0;
    int max_iteration = 4;
    int point_filter_num = 2;
    std::string map_file_path = "";
  } mapping;

  // ------------------------------------------------------------------ //
  //  preprocess
  // ------------------------------------------------------------------ //
  struct Preprocess
  {
    double blind = 1.0;
    int lidar_type = AVIA;
    int scan_line = 16;
    bool feature_extract_en = false;
    bool deskew_en = true;
  } preprocess;

  // ------------------------------------------------------------------ //
  //  calibration
  // ------------------------------------------------------------------ //
  struct Calibration
  {
    bool cut_frame = true;
    int cut_frame_num = 1;
    int orig_odom_freq = 10;
    double mean_acc_norm = 9.81;
    double data_accum_length = 300.0;
    double x_accumulate = 0.1;
    double y_accumulate = 0.1;
    double z_accumulate = 0.1;
    double imu_sensor_height = 0.1;
    bool verbose = false;
    double trans_IL_x = 0.0;
    double trans_IL_y = 0.0;
    double trans_IL_z = 0.0;
    double bound_th = 0.1;
    bool set_boundary = false;
    double gyro_factor = 1.0;
    double acc_factor = 1.0;
    double ground_factor = 1.0;
    double online_refine_time = 20.0; // currently unused – kept for future use
  } calibration;

  // ------------------------------------------------------------------ //
  //  publish
  // ------------------------------------------------------------------ //
  struct Publish
  {
    bool path_en = true;
    bool scan_publish_en = true;
    bool dense_publish_en = true;
    bool scan_bodyframe_pub_en = true;
  } publish;

  // ------------------------------------------------------------------ //
  //  pcd_save
  // ------------------------------------------------------------------ //
  struct PcdSave
  {
    bool pcd_save_en = false;
    int interval = -1;
  } pcd_save;

  // ------------------------------------------------------------------ //
  //  trajectory_save
  // ------------------------------------------------------------------ //
  struct TrajectorySave
  {
    bool traj_save_en = false;
    std::string traj_file_path = "/home/catkin_ws/src/result/traj.txt";
  } trajectory_save;

  // ------------------------------------------------------------------ //
  //  bag / playback
  // ------------------------------------------------------------------ //
  struct Bag
  {
    std::string bag_path = "";
    std::string serial_vs_subscribe = "serial";
    std::string config_path = "";
    double bag_start = 0.0;
    double bag_duration = -1.0;
  } bag;

  // ------------------------------------------------------------------ //
  //  top-level flags / covariances
  // ------------------------------------------------------------------ //
  bool imu_en = false;
  bool runtime_pos_log = false;
  bool extrinsic_est_en = true;

  std::vector<double> Trans_LI_cov = {0.0005, 0.0005, 0.0005};
  std::vector<double> Rot_LI_cov = {0.00005, 0.00005, 0.00005};

  // ------------------------------------------------------------------ //
  //  load all parameters from the ROS parameter server
  // ------------------------------------------------------------------ //
  void load(ros::NodeHandle &nh)
  {
    // mapping / EKF
    nh.param<int>("max_iteration", mapping.max_iteration, 4);
    nh.param<int>("point_filter_num", mapping.point_filter_num, 2);
    nh.param<std::string>("map_file_path", mapping.map_file_path, "");

    // common
    nh.param<std::string>("common/lid_topic", common.lid_topic, "/livox/lidar");
    nh.param<std::string>("common/imu_topic", common.imu_topic, "/livox/imu");
    nh.param<double>("common/imu_freq", common.imu_freq, 100);

    // mapping
    nh.param<double>("mapping/filter_size_surf", mapping.filter_size_surf, 0.5);
    nh.param<double>("mapping/filter_size_map", mapping.filter_size_map, 0.5);
    nh.param<double>("cube_side_length", mapping.cube_side_length, 200.0);
    nh.param<float>("mapping/det_range", mapping.det_range, 300.f);
    nh.param<double>("mapping/gyr_cov", mapping.gyr_cov, 0.1);
    nh.param<double>("mapping/acc_cov", mapping.acc_cov, 0.1);
    nh.param<double>("mapping/grav_cov", mapping.grav_cov, 0.001);
    nh.param<double>("mapping/b_gyr_cov", mapping.b_gyr_cov, 0.0001);
    nh.param<double>("mapping/b_acc_cov", mapping.b_acc_cov, 0.0001);
    nh.param<double>("mapping/ground_cov", mapping.ground_cov, 1000.0);

    // preprocess
    nh.param<double>("preprocess/blind", preprocess.blind, 1.0);
    nh.param<int>("preprocess/lidar_type", preprocess.lidar_type, AVIA);
    nh.param<int>("preprocess/scan_line", preprocess.scan_line, 16);
    nh.param<bool>("preprocess/feature_extract_en", preprocess.feature_extract_en, false);
    nh.param<bool>("preprocess/deskew_en", preprocess.deskew_en, true);

    // calibration
    nh.param<bool>("calibration/cut_frame", calibration.cut_frame, true);
    nh.param<int>("calibration/cut_frame_num", calibration.cut_frame_num, 1);
    nh.param<int>("calibration/orig_odom_freq", calibration.orig_odom_freq, 10);
    nh.param<double>("calibration/mean_acc_norm", calibration.mean_acc_norm, 9.81);
    nh.param<double>("calibration/data_accum_length", calibration.data_accum_length, 300.0);
    nh.param<double>("calibration/x_accumulate", calibration.x_accumulate, 0.1);
    nh.param<double>("calibration/y_accumulate", calibration.y_accumulate, 0.1);
    nh.param<double>("calibration/z_accumulate", calibration.z_accumulate, 0.1);
    nh.param<double>("calibration/imu_sensor_height", calibration.imu_sensor_height, 0.1);
    nh.param<bool>("calibration/verbose", calibration.verbose, false);
    nh.param<double>("calibration/trans_IL_x", calibration.trans_IL_x, 0.0);
    nh.param<double>("calibration/trans_IL_y", calibration.trans_IL_y, 0.0);
    nh.param<double>("calibration/trans_IL_z", calibration.trans_IL_z, 0.0);
    nh.param<double>("calibration/bound_th", calibration.bound_th, 0.1);
    nh.param<bool>("calibration/set_boundary", calibration.set_boundary, false);
    nh.param<double>("calibration/gyro_factor", calibration.gyro_factor, 1.0);
    nh.param<double>("calibration/acc_factor", calibration.acc_factor, 1.0);
    nh.param<double>("calibration/ground_factor", calibration.ground_factor, 1.0);

    // publish
    nh.param<bool>("publish/path_en", publish.path_en, true);
    nh.param<bool>("publish/scan_publish_en", publish.scan_publish_en, true);
    nh.param<bool>("publish/dense_publish_en", publish.dense_publish_en, true);
    nh.param<bool>("publish/scan_bodyframe_pub_en", publish.scan_bodyframe_pub_en, true);

    // misc
    nh.param<bool>("runtime_pos_log_enable", runtime_pos_log, false);

    // pcd_save
    nh.param<bool>("pcd_save/pcd_save_en", pcd_save.pcd_save_en, false);
    nh.param<int>("pcd_save/interval", pcd_save.interval, -1);

    // trajectory_save
    nh.param<bool>("trajectory_save/traj_save_en", trajectory_save.traj_save_en, false);
    nh.param<std::string>("trajectory_save/traj_file_path", trajectory_save.traj_file_path,
                          "/home/catkin_ws/src/result/traj.txt");

    // bag / playback
    nh.param<std::string>("bag_path", bag.bag_path, "");
    nh.param<std::string>("serial_vs_subscribe", bag.serial_vs_subscribe, "serial");
    nh.param<std::string>("config_path", bag.config_path, "");
    nh.param<double>("bag_start", bag.bag_start, 0.0);
    nh.param<double>("bag_duration", bag.bag_duration, -1.0);
  }
};
