// LidarOdometry.hpp
//
// Self-contained LOAM-style LiDAR-only odometry.
// Owns its EKF state, kdtree map, per-scan buffers, and pose history.
// Inputs: cloud + stamp + optional ground-plane constraint (in lidar frame).
// Outputs: appends a PoseStamped to poses(); state() reflects the updated EKF.
//
// Explicitly NOT included: preprocessing, ground segmentation, IMU fusion,
// AHRS, ROS publishing. Caller glues those together.

#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <vector>

#include <pcl/filters/voxel_grid.h>
#include <sophus/se3.hpp>

#include "common_lib.h"
#include "gril_calib/Config.hpp"
#include <ikd-Tree/ikd_Tree.h>
#include <vector>

struct PoseStamped
{
  Sophus::SE3d pose;
  double stamp = 0.0;
  Eigen::Vector3d lin_vel = Eigen::Vector3d::Zero();
  Eigen::Vector3d ang_vel = Eigen::Vector3d::Zero();

  PoseStamped() = default;
  PoseStamped(const Sophus::SE3d &p, double t,
              const Eigen::Vector3d &v, const Eigen::Vector3d &w)
      : pose(p), stamp(t), lin_vel(v), ang_vel(w) {}
};

// Ground plane in the LiDAR frame. When .valid is false the odometry skips
// the 3 ground residual rows in the EKF update.
struct GroundConstraint
{
  Eigen::Vector3d normal = Eigen::Vector3d(0, 0, 1);
  double estimate_height = 0.0;
  bool valid = false;
  GroundConstraint(Eigen::Vector3d normal_, double estimate_height_, bool valid_) : normal(normal_), estimate_height(estimate_height_), valid(valid_) {};
};

class LidarOdometry
{
public:
  virtual ~LidarOdometry() = default;

  virtual void RegisterScan(PointCloudXYZI::Ptr cloud,
                            double stamp,
                            const GroundConstraint &ground) = 0;

  virtual const std::vector<PoseStamped> &poses() const = 0;
};

class LidarOdometryLOAM : public LidarOdometry
{
public:
  explicit LidarOdometryLOAM(const GrilCalibConfig &cfg);

  // Register a new scan. `cloud` may be modified in place (deskew).
  // `stamp` is the scan *beginning* time in seconds.
  void RegisterScan(PointCloudXYZI::Ptr cloud,
                    double stamp,
                    const GroundConstraint &ground) override;

  const std::vector<PoseStamped> &poses() const override { return poses_; }

  const StatesGroup &state() const { return state_; }
  const KD_TREE &map() const { return ikdtree_; }

  // Apply the result of LiDAR–IMU calibration back into the EKF state.
  void ApplyCalibrationResult(const Eigen::Matrix3d &R_LI,
                              const Eigen::Vector3d &T_LI,
                              const Eigen::Vector3d &gravity,
                              const Eigen::Vector3d &bias_g,
                              const Eigen::Vector3d &bias_a,
                              double time_lag);

  double last_increment_time() const { return kdtree_incremental_time_; }

private:
  // --- internal helpers (formerly free functions using globals) ---
  static constexpr float MOV_THRESHOLD = 1.5f;
  void propagate_cv(double stamp);
  void deskew(PointCloudXYZI &cloud) const;
  void lasermap_fov_segment();
  void map_incremental();
  void points_cache_collect();
  void point_body_to_world(const PointType &pi, PointType &po) const;

  static void calc_body_var(Eigen::Vector3d &pb,
                            float range_inc, float degree_inc,
                            Eigen::Matrix3d &var);
  static float calc_dist(const PointType &a, const PointType &b);
  static Sophus::SE3d current_pose(const StatesGroup &s)
  {
    return Sophus::SE3d(s.rot_end, s.pos_end);
  }

  // --- config ---
  const GrilCalibConfig &cfg_;

  // --- EKF state ---
  StatesGroup state_;
  StatesGroup state_propagat_;
  double last_stamp_ = 0.0;
  bool first_frame_ = true;
  bool flg_EKF_inited_ = true; // matches CalibNode.cpp default

  // --- map / kdtree ---
  KD_TREE ikdtree_;
  BoxPointType LocalMap_Points_{};
  bool Localmap_Initialized_ = false;
  PointCloudXYZI::Ptr featsArray_;

  // --- per-scan buffers ---
  PointCloudXYZI::Ptr feats_down_body_;
  PointCloudXYZI::Ptr feats_down_world_;
  PointCloudXYZI::Ptr normvec_;
  PointCloudXYZI::Ptr laserCloudOri_;
  PointCloudXYZI::Ptr corr_normvect_;

  int feats_down_size_ = 0;
  int effect_feat_num_ = 0;
  double total_distance_ = 0.0;
  double kdtree_incremental_time_ = 0.0;

  std::vector<PointVector> Nearest_Points_;

  static constexpr int kMaxPoints = 100000;
  std::vector<bool> point_selected_surf_;
  std::vector<float> res_last_;

  Eigen::Vector3d position_last_ = Eigen::Vector3d::Zero();

  // --- downsamplers ---
  pcl::VoxelGrid<PointType> downSizeFilterSurf_;
  pcl::VoxelGrid<PointType> downSizeFilterMap_;

  // --- output ---
  std::vector<PoseStamped> poses_;
};