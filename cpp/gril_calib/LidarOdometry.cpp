// LidarOdometry.cpp
//
// LOAM-style LiDAR-only odometry. See header for scope.

#include <gril_calib/LidarOdometry.hpp>

#include <omp.h>
#include <algorithm>
#include <cmath>

#include <ros/console.h>

// ---------------------------------------------------------------------------
// ctor
// ---------------------------------------------------------------------------
LidarOdometryLOAM::LidarOdometryLOAM(const GrilCalibConfig &cfg)
    : cfg_(cfg)
{
  featsArray_ = boost::make_shared<PointCloudXYZI>();
  feats_down_body_ = boost::make_shared<PointCloudXYZI>();
  feats_down_world_ = boost::make_shared<PointCloudXYZI>();
  normvec_ = boost::make_shared<PointCloudXYZI>(kMaxPoints, 1);
  laserCloudOri_ = boost::make_shared<PointCloudXYZI>(kMaxPoints, 1);
  corr_normvect_ = boost::make_shared<PointCloudXYZI>(kMaxPoints, 1);
  point_selected_surf_.assign(kMaxPoints, false);
  res_last_.assign(kMaxPoints, 0.0f);

  downSizeFilterSurf_.setLeafSize(cfg_.mapping.filter_size_surf,
                                  cfg_.mapping.filter_size_surf,
                                  cfg_.mapping.filter_size_surf);
  downSizeFilterMap_.setLeafSize(cfg_.mapping.filter_size_map,
                                 cfg_.mapping.filter_size_map,
                                 cfg_.mapping.filter_size_map);

  // std::fill(std::begin(point_selected_surf_), std::end(point_selected_surf_), true);
  // std::fill(std::begin(res_last_), std::end(res_last_), -1000.0f);
}

// ---------------------------------------------------------------------------
// static helpers
// ---------------------------------------------------------------------------
float LidarOdometryLOAM::calc_dist(const PointType &a, const PointType &b)
{
  return (a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z);
}

void LidarOdometryLOAM::calc_body_var(Eigen::Vector3d &pb,
                                      float range_inc, float degree_inc,
                                      Eigen::Matrix3d &var)
{
  float range = std::sqrt(pb[0] * pb[0] + pb[1] * pb[1] + pb[2] * pb[2]);
  float range_var = range_inc * range_inc;
  Eigen::Matrix2d direction_var;
  direction_var << std::pow(std::sin(DEG2RAD(degree_inc)), 2), 0,
      0, std::pow(std::sin(DEG2RAD(degree_inc)), 2);

  Eigen::Vector3d direction = pb.normalized();
  Eigen::Matrix3d direction_hat;
  direction_hat << 0, -direction(2), direction(1),
      direction(2), 0, -direction(0),
      -direction(1), direction(0), 0;

  Eigen::Vector3d base1(1, 1, -(direction(0) + direction(1)) / direction(2));
  base1.normalize();
  Eigen::Vector3d base2 = base1.cross(direction).normalized();

  Eigen::Matrix<double, 3, 2> N;
  N << base1(0), base2(0),
      base1(1), base2(1),
      base1(2), base2(2);
  Eigen::Matrix<double, 3, 2> A = range * direction_hat * N;
  var = direction * range_var * direction.transpose() + A * direction_var * A.transpose();
}

void LidarOdometryLOAM::point_body_to_world(const PointType &pi,
                                            PointType &po) const
{
  V3D p_body(pi.x, pi.y, pi.z);
  V3D p_global = state_.rot_end * (state_.offset_R_L_I * p_body + state_.offset_T_L_I) + state_.pos_end;
  po.x = p_global(0);
  po.y = p_global(1);
  po.z = p_global(2);
  po.normal_x = pi.normal_x;
  po.normal_y = pi.normal_y;
  po.normal_z = pi.normal_z;
  po.intensity = pi.intensity;
}

// ---------------------------------------------------------------------------
// CV motion model
//
// Mirrors IMU_Processing.hpp::Forward_propagation_without_imu:
//   * bias_g is used as angular velocity estimate
//   * vel_end is used as linear velocity estimate
//   * process noise uses gyr_cov / acc_cov from mapping config
// ---------------------------------------------------------------------------
void LidarOdometryLOAM::propagate_cv(double stamp)
{
  double dt;
  if (first_frame_)
  {
    dt = 0.1;
    first_frame_ = false;
  }
  else
  {
    dt = stamp - last_stamp_;
  }
  last_stamp_ = stamp;

  MD(DIM_STATE, DIM_STATE)
  F_x, cov_w;
  F_x.setIdentity();
  cov_w.setZero();

  // error-state rotation dynamics: δθ_{k+1} = Exp(-ω·dt) · δθ_k  (+ noise)
  F_x.block<3, 3>(0, 0) = Exp(state_.bias_g, -dt);
  F_x.block<3, 3>(0, 15) = Eye3d * dt;
  F_x.block<3, 3>(3, 12) = Eye3d * dt;

  cov_w.block<3, 3>(15, 15).diagonal() =
      V3D(cfg_.mapping.gyr_cov, cfg_.mapping.gyr_cov, cfg_.mapping.gyr_cov) * dt * dt;
  cov_w.block<3, 3>(12, 12).diagonal() =
      V3D(cfg_.mapping.acc_cov, cfg_.mapping.acc_cov, cfg_.mapping.acc_cov) * dt * dt;

  state_.cov = F_x * state_.cov * F_x.transpose() + cov_w;
  state_.rot_end = state_.rot_end * Exp(state_.bias_g, dt);
  state_.pos_end += state_.vel_end * dt;
}

// ---------------------------------------------------------------------------
// Deskew — CV-model linear interpolation, same math as
// IMU_Processing.hpp::Forward_propagation_without_imu's deskew tail.
// Requires points sorted by curvature (==per-point offset time in ms).
// ---------------------------------------------------------------------------
static bool curvature_time_less(const PointType &x, const PointType &y)
{
  return x.curvature < y.curvature;
}

void LidarOdometryLOAM::deskew(PointCloudXYZI &cloud) const
{
  if (cloud.points.empty())
    return;
  if (cfg_.preprocess.lidar_type == L515)
    return;

  std::sort(cloud.points.begin(), cloud.points.end(), curvature_time_less);
  const double end_offset = cloud.points.back().curvature / 1000.0;

  for (auto it = cloud.points.end() - 1; it != cloud.points.begin(); --it)
  {
    double dt_j = end_offset - it->curvature / 1000.0;
    M3D R_jk = Exp(state_.bias_g, -dt_j);
    V3D P_j(it->x, it->y, it->z);
    V3D p_jk = -state_.rot_end.transpose() * state_.vel_end * dt_j;
    V3D P_compensated = R_jk * P_j + p_jk;
    it->x = P_compensated(0);
    it->y = P_compensated(1);
    it->z = P_compensated(2);
  }
}

// ---------------------------------------------------------------------------
// Map maintenance
// ---------------------------------------------------------------------------
void LidarOdometryLOAM::points_cache_collect()
{
  PointVector history;
  ikdtree_.acquire_removed_points(history);
  for (const auto &p : history)
    featsArray_->push_back(p);
}

void LidarOdometryLOAM::lasermap_fov_segment()
{
  std::vector<BoxPointType> cub_needrm;
  V3D pos_LiD = state_.pos_end;

  if (!Localmap_Initialized_)
  {
    for (int i = 0; i < 3; ++i)
    {
      LocalMap_Points_.vertex_min[i] = pos_LiD(i) - cfg_.mapping.cube_side_length / 2.0;
      LocalMap_Points_.vertex_max[i] = pos_LiD(i) + cfg_.mapping.cube_side_length / 2.0;
    }
    Localmap_Initialized_ = true;
    return;
  }

  float dist_to_edge[3][2];
  bool need_move = false;
  for (int i = 0; i < 3; ++i)
  {
    dist_to_edge[i][0] = std::fabs(pos_LiD(i) - LocalMap_Points_.vertex_min[i]);
    dist_to_edge[i][1] = std::fabs(pos_LiD(i) - LocalMap_Points_.vertex_max[i]);
    if (dist_to_edge[i][0] <= MOV_THRESHOLD * cfg_.mapping.det_range ||
        dist_to_edge[i][1] <= MOV_THRESHOLD * cfg_.mapping.det_range)
      need_move = true;
  }
  if (!need_move)
    return;

  BoxPointType new_local = LocalMap_Points_;
  BoxPointType tmp;
  float mov_dist = std::max(
      (cfg_.mapping.cube_side_length - 2.0 * MOV_THRESHOLD * cfg_.mapping.det_range) * 0.5 * 0.9,
      double(cfg_.mapping.det_range * (MOV_THRESHOLD - 1)));

  for (int i = 0; i < 3; ++i)
  {
    tmp = LocalMap_Points_;
    if (dist_to_edge[i][0] <= MOV_THRESHOLD * cfg_.mapping.det_range)
    {
      new_local.vertex_max[i] -= mov_dist;
      new_local.vertex_min[i] -= mov_dist;
      tmp.vertex_min[i] = LocalMap_Points_.vertex_max[i] - mov_dist;
      cub_needrm.push_back(tmp);
    }
    else if (dist_to_edge[i][1] <= MOV_THRESHOLD * cfg_.mapping.det_range)
    {
      new_local.vertex_max[i] += mov_dist;
      new_local.vertex_min[i] += mov_dist;
      tmp.vertex_max[i] = LocalMap_Points_.vertex_min[i] + mov_dist;
      cub_needrm.push_back(tmp);
    }
  }
  LocalMap_Points_ = new_local;

  points_cache_collect();
  double t0 = omp_get_wtime();
  int deleted = 0;
  if (!cub_needrm.empty())
    deleted = ikdtree_.Delete_Point_Boxes(cub_needrm);
  double delete_time = omp_get_wtime() - t0;
  ROS_DEBUG("kdtree delete: %.6fs, %d boxes", delete_time, deleted);
}

void LidarOdometryLOAM::map_incremental()
{
  PointVector to_add;
  PointVector to_add_no_ds;
  to_add.reserve(feats_down_size_);
  to_add_no_ds.reserve(feats_down_size_);

  const float fs = cfg_.mapping.filter_size_map;

  for (int i = 0; i < feats_down_size_; ++i)
  {
    point_body_to_world(feats_down_body_->points[i],
                        feats_down_world_->points[i]);

    if (!Nearest_Points_[i].empty() && flg_EKF_inited_)
    {
      const PointVector &near = Nearest_Points_[i];
      PointType mid;
      mid.x = std::floor(feats_down_world_->points[i].x / fs) * fs + 0.5f * fs;
      mid.y = std::floor(feats_down_world_->points[i].y / fs) * fs + 0.5f * fs;
      mid.z = std::floor(feats_down_world_->points[i].z / fs) * fs + 0.5f * fs;
      float d = calc_dist(feats_down_world_->points[i], mid);

      if (std::fabs(near[0].x - mid.x) > 0.5f * fs &&
          std::fabs(near[0].y - mid.y) > 0.5f * fs &&
          std::fabs(near[0].z - mid.z) > 0.5f * fs)
      {
        to_add_no_ds.push_back(feats_down_world_->points[i]);
        continue;
      }
      bool need_add = true;
      for (int j = 0; j < NUM_MATCH_POINTS; ++j)
      {
        if (near.size() < NUM_MATCH_POINTS)
          break;
        if (calc_dist(near[j], mid) < d)
        {
          need_add = false;
          break;
        }
      }
      if (need_add)
        to_add.push_back(feats_down_world_->points[i]);
    }
    else
    {
      to_add.push_back(feats_down_world_->points[i]);
    }
  }

  double t0 = omp_get_wtime();
  ikdtree_.Add_Points(to_add, true);
  ikdtree_.Add_Points(to_add_no_ds, false);
  kdtree_incremental_time_ = omp_get_wtime() - t0;
}

// ---------------------------------------------------------------------------
// Calibration result handoff
// ---------------------------------------------------------------------------
void LidarOdometryLOAM::ApplyCalibrationResult(const Eigen::Matrix3d &R_LI,
                                               const Eigen::Vector3d &T_LI,
                                               const Eigen::Vector3d &gravity,
                                               const Eigen::Vector3d &bias_g,
                                               const Eigen::Vector3d &bias_a,
                                               double /*time_lag*/)
{
  state_.offset_R_L_I = R_LI;
  state_.offset_T_L_I = T_LI;
  state_.pos_end = -state_.rot_end * R_LI.transpose() * T_LI + state_.pos_end;
  state_.rot_end = state_.rot_end * R_LI.transpose();
  state_.gravity = gravity;
  state_.bias_g = bias_g;
  state_.bias_a = bias_a;
}

// ---------------------------------------------------------------------------
// RegisterScan — the one public entry point
// ---------------------------------------------------------------------------
void LidarOdometryLOAM::RegisterScan(PointCloudXYZI::Ptr cloud,
                                     double stamp,
                                     const GroundConstraint &ground)
{
  if (!cloud || cloud->points.empty())
  {
    ROS_WARN("LidarOdometry: empty cloud, skipping.");
    return;
  }

  // 1. CV propagation.
  propagate_cv(stamp);

  // 2. Deskew (gated on config + lidar type).
  if (cfg_.preprocess.deskew_en)
  {
    deskew(*cloud);
  }

  state_propagat_ = state_;

  // 3. FOV segment.
  lasermap_fov_segment();

  // 4. Downsample.
  downSizeFilterSurf_.setInputCloud(cloud);
  downSizeFilterSurf_.filter(*feats_down_body_);
  feats_down_size_ = feats_down_body_->points.size();

  // 5. First-scan map build.
  if (ikdtree_.Root_Node == nullptr)
  {
    if (feats_down_size_ > 5)
    {
      ikdtree_.set_downsample_param(cfg_.mapping.filter_size_map);
      feats_down_world_->resize(feats_down_size_);
      for (int i = 0; i < feats_down_size_; ++i)
        point_body_to_world(feats_down_body_->points[i],
                            feats_down_world_->points[i]);
      ikdtree_.Build(feats_down_world_->points);
    }
    poses_.emplace_back(current_pose(state_), stamp,
                        state_.vel_end, state_.bias_g);
    return;
  }

  // 6. Iterated EKF update.
  normvec_->resize(feats_down_size_);
  feats_down_world_->resize(feats_down_size_);
  Nearest_Points_.resize(feats_down_size_);

  int rematch_num = 0;
  bool nearest_search_en = true;

  for (int iter = 0; iter < cfg_.mapping.max_iteration; ++iter)
  {
    laserCloudOri_->clear();
    corr_normvect_->clear();

#ifdef MP_EN
    omp_set_num_threads(MP_PROC_NUM);
#pragma omp parallel for
#endif
    for (int i = 0; i < feats_down_size_; ++i)
    {
      PointType &pb = feats_down_body_->points[i];
      PointType &pw = feats_down_world_->points[i];
      V3D p_body(pb.x, pb.y, pb.z);
      point_body_to_world(pb, pw);

      std::vector<float> sq_dist(NUM_MATCH_POINTS);
      auto &near = Nearest_Points_[i];
      if (nearest_search_en)
      {
        ikdtree_.Nearest_Search(pw, NUM_MATCH_POINTS, near, sq_dist, 5);
        point_selected_surf_[i] = (near.size() >= NUM_MATCH_POINTS) &&
                                  !(sq_dist[NUM_MATCH_POINTS - 1] > 5);
      }
      res_last_[i] = -1000.0f;
      if (!point_selected_surf_[i] || near.size() < NUM_MATCH_POINTS)
      {
        point_selected_surf_[i] = false;
        continue;
      }
      point_selected_surf_[i] = false;
      VD(4)
      pabcd;
      pabcd.setZero();
      if (esti_plane(pabcd, near, 0.1))
      {
        float pd2 = pabcd(0) * pw.x + pabcd(1) * pw.y + pabcd(2) * pw.z + pabcd(3);
        float s = 1 - 0.9f * std::fabs(pd2) / std::sqrt(p_body.norm());
        if (s > 0.9f)
        {
          point_selected_surf_[i] = true;
          normvec_->points[i].x = pabcd(0);
          normvec_->points[i].y = pabcd(1);
          normvec_->points[i].z = pabcd(2);
          normvec_->points[i].intensity = pd2;
          res_last_[i] = std::abs(pd2);
        }
      }
    }

    effect_feat_num_ = 0;
    for (int i = 0; i < feats_down_size_; ++i)
    {
      if (point_selected_surf_[i])
      {
        laserCloudOri_->points[effect_feat_num_] = feats_down_body_->points[i];
        corr_normvect_->points[effect_feat_num_] = normvec_->points[i];
        ++effect_feat_num_;
      }
    }

    const bool use_ground = ground.valid;
    const int ground_rows = use_ground ? 3 : 0;
    const int R_dim = effect_feat_num_ + ground_rows;

    MatrixXd Hsub(R_dim, 12);
    MatrixXd Hsub_T_R_inv(12, R_dim);
    VectorXd R_inv(R_dim);
    VectorXd meas(R_dim);
    Hsub.setZero();
    Hsub_T_R_inv.setZero();
    meas.setZero();

    for (int i = 0; i < effect_feat_num_; ++i)
    {
      const PointType &lp = laserCloudOri_->points[i];
      V3D point_L(lp.x, lp.y, lp.z);
      V3D point_I = state_.offset_R_L_I * point_L + state_.offset_T_L_I;
      M3D crossmat;
      crossmat << SKEW_SYM_MATRX(point_I);
      const PointType &np = corr_normvect_->points[i];
      V3D n(np.x, np.y, np.z);
      R_inv(i) = 1000;
      laserCloudOri_->points[i].intensity = std::sqrt(R_inv(i));

      if (cfg_.imu_en)
      {
        M3D L_cross;
        L_cross << SKEW_SYM_MATRX(point_L);
        V3D H_R_LI = L_cross * state_.offset_R_L_I.transpose() * state_.rot_end.transpose() * n;
        V3D H_T_LI = state_.rot_end.transpose() * n;
        V3D A(crossmat * state_.rot_end.transpose() * n);
        Hsub.row(i) << VEC_FROM_ARRAY(A), np.x, np.y, np.z,
            VEC_FROM_ARRAY(H_R_LI), VEC_FROM_ARRAY(H_T_LI);
      }
      else
      {
        V3D A(crossmat * state_.rot_end.transpose() * n);
        Hsub.row(i) << VEC_FROM_ARRAY(A), np.x, np.y, np.z,
            0, 0, 0, 0, 0, 0;
      }
      Hsub_T_R_inv.col(i) = Hsub.row(i).transpose() * 1000;
      meas(i) = -np.intensity;
    }

    if (use_ground)
    {
      V3D gravity(0, 0, 1);
      Eigen::Vector3d n_plane = ground.normal.normalized();
      Eigen::Quaterniond q_GL =
          Eigen::Quaterniond::FromTwoVectors(gravity, n_plane);
      M3D R_GL = q_GL.toRotationMatrix();
      M3D R_LG = R_GL.transpose();
      V3D e1(1, 0, 0), e2(0, 1, 0), e3(0, 0, 1);
      M3D skew_n;
      skew_n << SKEW_SYM_MATRX(n_plane);

      V3D J1 = skew_n * R_LG * state_.rot_end * e1;
      V3D J2 = skew_n * R_LG * state_.rot_end * e2;
      V3D J3 = R_LG * e3;

      Hsub.row(effect_feat_num_) << VEC_FROM_ARRAY(J1), 0, 0, 0, 0, 0, 0, 0, 0, 0;
      Hsub.row(effect_feat_num_ + 1) << VEC_FROM_ARRAY(J2), 0, 0, 0, 0, 0, 0, 0, 0, 0;
      Hsub.row(effect_feat_num_ + 2) << 0, 0, 0, VEC_FROM_ARRAY(J3), 0, 0, 0, 0, 0, 0;

      for (int k = 0; k < 3; ++k)
      {
        Hsub_T_R_inv.col(effect_feat_num_ + k) =
            Hsub.row(effect_feat_num_ + k).transpose() * cfg_.mapping.ground_cov;
        R_inv(effect_feat_num_ + k) = cfg_.mapping.ground_cov;
      }

      V3D m = R_LG * state_.rot_end * n_plane;
      V3D mp = R_LG * state_.pos_end;
      meas(effect_feat_num_) = e1.transpose() * m;
      meas(effect_feat_num_ + 1) = e2.transpose() * m;
      meas(effect_feat_num_ + 2) = e3.transpose() * mp - 1.0;
    }

    // Kalman gain.
    MD(DIM_STATE, DIM_STATE)
    H_T_H, I_state;
    H_T_H.setZero();
    I_state.setIdentity();
    H_T_H.block<12, 12>(0, 0) = Hsub_T_R_inv * Hsub;
    MD(DIM_STATE, DIM_STATE) &&K_1 = (H_T_H + state_.cov.inverse()).inverse();
    MatrixXd K = K_1.block<DIM_STATE, 12>(0, 0) * Hsub_T_R_inv;

    auto delta = state_propagat_ - state_;
    VD(DIM_STATE)
    solution = K * meas + delta - K * Hsub * delta.block<12, 1>(0, 0);
    state_ += solution;

    V3D rot_add = solution.block<3, 1>(0, 0);
    V3D T_add = solution.block<3, 1>(3, 0);
    bool converged = (rot_add.norm() * 57.3 < 0.01) &&
                     (T_add.norm() * 100 < 0.015);

    bool do_rematch = false;
    if (converged ||
        ((rematch_num == 0) && (iter == cfg_.mapping.max_iteration - 2)))
    {
      do_rematch = true;
      ++rematch_num;
    }
    nearest_search_en = do_rematch;

    bool stop = (rematch_num >= 2) || (iter == cfg_.mapping.max_iteration - 1);
    if (stop)
    {
      if (flg_EKF_inited_)
      {
        MD(DIM_STATE, DIM_STATE)
        G;
        G.setZero();
        G.block<DIM_STATE, 12>(0, 0) = K * Hsub;
        state_.cov = (I_state - G) * state_.cov;
        total_distance_ += (state_.pos_end - position_last_).norm();
        position_last_ = state_.pos_end;
      }
      break;
    }
  }

  // 7. Map update.
  map_incremental();

  // 8. Record pose.
  poses_.emplace_back(current_pose(state_), stamp,
                      state_.vel_end, state_.bias_g);
}