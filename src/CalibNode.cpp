// CalibNode.cpp
//
// Thin orchestrator: ingests ROS messages, runs AHRS + ground segmentation,
// drives LidarOdometryLOAM, feeds Gril_Calib.

#include <omp.h>
#include "ros/package.h"
#include <unistd.h>
#include <Python.h>
#include <Eigen/Core>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <algorithm>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/io/pcd_io.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>
#include <livox_ros_driver/CustomMsg.h>
#include "gril_calib/preprocess.h"
#include <gril_calib/Gril_Calib.h>
#include <filesystem>
#include "gril_calib/Config.hpp"
#include "gril_calib/LidarOdometry.hpp"
#include "gril_calib/ImuProcessor.hpp"
#include "gril_calib/CalibratorDriver.hpp"
#ifndef DEPLOY
#include "gril_calib/matplotlibcpp.h"
namespace plt = matplotlibcpp;
#endif

#include <rosbag/bag.h>
#include <rosbag/view.h>

#include "GroundSegmentation/patchworkpp.hpp"

#include <pcl/features/normal_3d.h>
#include <pcl/common/centroid.h>
// todo: its a bit meh that calibratordriver has imupricssor and gril_calib as public members
// add helper methods and move them to private..

double GYRO_FACTOR_;
double ACC_FACTOR_;
double GROUND_FACTOR_;

namespace
{

    template <typename T>
    sensor_msgs::PointCloud2 cloud2msg(pcl::PointCloud<T> cloud,
                                       std::string frame_id = "aft_mapped")
    {
        sensor_msgs::PointCloud2 out;
        pcl::toROSMsg(cloud, out);
        out.header.frame_id = frame_id;
        return out;
    }

} // namespace

// ===========================================================================
// CalibNode
// ===========================================================================
class CalibNode
{
public:
    explicit CalibNode(ros::NodeHandle &nh);
    int Run();

private:
    // ---- ROS callbacks ----
    void ImuCb(const sensor_msgs::Imu::ConstPtr &m);
    void StandardPclCb(const sensor_msgs::PointCloud2::ConstPtr &m);
    void LivoxPclCb(const livox_ros_driver::CustomMsg::ConstPtr &m);

    // ---- Ingestion (called from callbacks or rosbag loop) ----
    void IngestImu(const sensor_msgs::Imu::ConstPtr &msg);
    void IngestLidarPcl2(const sensor_msgs::PointCloud2::ConstPtr &msg);
    void IngestLidarLivox(const livox_ros_driver::CustomMsg::ConstPtr &msg);

    // ---- Per-scan flow ----
    bool SyncPackages(MeasureGroup &meas);
    bool ProcessOneSync(bool do_publish);

    // ---- Output helpers ----
    void UpdateGeoQuat(const StatesGroup &s);
    template <typename T>
    void SetPoseStamp(T &out, const StatesGroup &s);
    void PublishOdometry(const StatesGroup &s);
    void PublishPath(const StatesGroup &s);
    void SaveTrajectory(const std::string &traj_file);

    // ---- AHRS-coupled ground extraction (moves to GroundProcessor later) ----
    void GetQuatLidarPlaneToGravity(Eigen::Quaterniond &lidar_q,
                                    V3D &normal_vector,
                                    double &lidar_estimate_height);

    // ---- Modes ----
    int RunSerial();
    int RunSubscribe();

    // ---- Signal handling ----
    static CalibNode *instance_;
    static void SigHandleStatic(int sig);
    void SigHandle(int sig);

    // ===== members =====
    ros::NodeHandle &nh_;
    GrilCalibConfig cfg_;

    std::filesystem::path out_dir_;
    // Modules
    // std::unique_ptr<ImuProcessor> imu_proc_;
    std::unique_ptr<LidarOdometryLOAM> odom_;
    std::shared_ptr<Preprocess> p_pre_;
    // std::shared_ptr<Gril_Calib> calib_;
    std::shared_ptr<CalibratorDriver> calib_driver_;
    boost::shared_ptr<PatchWorkpp<pcl::PointXYZI>> patchwork_;

    // Ground seg publishers + scratch (moves to GroundProcessor later)
    ros::Publisher pub_cloud_, pub_ground_, pub_non_ground_;
    pcl::PointCloud<pcl::PointXYZI> curr_points_, ground_points_, non_ground_points_;
    double time_taken_ = 0.0;

    // LiDAR ingestion state
    std::mutex mtx_buffer_;
    std::condition_variable sig_buffer_;
    std::deque<PointCloudXYZI::Ptr> lidar_buffer_;
    std::deque<double> time_buffer_;
    double last_timestamp_lidar_ = 0.0;
    double lidar_end_time_ = 0.0;
    double first_lidar_time_ = 0.0;
    int scan_count_ = 0;
    bool lidar_pushed_ = false;

    // Calibration runtime
    bool data_accum_start_ = false;
    bool data_accum_finished_ = false;
    int frame_num_ = 0;
    double move_start_time_ = 0.0;
    double online_calib_starts_time_ = 0.0;
    double time_result_ = 0.0;

    // Flow control
    bool flg_reset_ = false;
    bool flg_exit_ = false;

    // ROS outputs
    ros::Publisher pubOdomAftMapped_, pubPath_, pubLaserCloudFullRes_;
    nav_msgs::Path path_;
    nav_msgs::Odometry odomAftMapped_;
    geometry_msgs::Quaternion geoQuat_;
    geometry_msgs::PoseStamped msg_body_pose_;
    std::ofstream fout_out_;
    std::ofstream fout_result_;

    // Per-scan AHRS outputs (reused across calls)
    Eigen::Quaterniond imu_q_eigen_{1, 0, 0, 0};
    Eigen::Quaterniond lidar_q_{1, 0, 0, 0};
    V3D normal_lidar_{0, 0, 1};
    double lidar_estimate_height_ = 0.0;

    // Current measurement packet
    MeasureGroup Measures_;

    // For Gril_Calib
    MatrixXd Jaco_rot_;

    // Subscribers (subscribe mode only)
    ros::Subscriber sub_imu_, sub_pcl_;
};

CalibNode *CalibNode::instance_ = nullptr;

// ---------------------------------------------------------------------------
// ctor
// ---------------------------------------------------------------------------
CalibNode::CalibNode(ros::NodeHandle &nh)
    : nh_(nh),
      p_pre_(std::make_shared<Preprocess>()),
      Jaco_rot_(30000, 3)
{
    instance_ = this;
    cfg_.load(nh_);
    out_dir_ = std::filesystem::path(cfg_.bag.config_path).parent_path();
    std::error_code ec;
    std::filesystem::create_directories(out_dir_, ec);
    ROS_INFO_STREAM("Output directory: " << out_dir_);
    calib_driver_ = std::make_shared<CalibratorDriver>(cfg_, out_dir_);

    // Factor weights (read by Gril_Calib externs)
    GYRO_FACTOR_ = cfg_.calibration.gyro_factor;
    ACC_FACTOR_ = cfg_.calibration.acc_factor;
    GROUND_FACTOR_ = cfg_.calibration.ground_factor;

    // Preprocess
    p_pre_->point_filter_num = cfg_.mapping.point_filter_num;
    p_pre_->blind = cfg_.preprocess.blind;
    p_pre_->N_SCANS = cfg_.preprocess.scan_line;
    p_pre_->feature_enabled = cfg_.preprocess.feature_extract_en;
    p_pre_->lidar_type = cfg_.preprocess.lidar_type;

    // Gril_Calib
    std::cout << "lidar_type: " << cfg_.preprocess.lidar_type << "\n";
    std::cout << "LiDAR-only odometry starts.\n";

    path_.header.stamp = ros::Time().fromSec(lidar_end_time_);
    path_.header.frame_id = "LiDAR";

    // Modules that need cfg
    odom_ = std::make_unique<LidarOdometryLOAM>(cfg_);

    // Patchwork++
    std::cout << "Operating patchwork++...\n";
    patchwork_.reset(new PatchWorkpp<pcl::PointXYZI>(&nh_));

    Jaco_rot_.setZero();

    // Publishers (advertised unconditionally, used by do_publish branches)
    pubLaserCloudFullRes_ = nh_.advertise<sensor_msgs::PointCloud2>("/cloud_registered", 100000);
    pubOdomAftMapped_ = nh_.advertise<nav_msgs::Odometry>("/aft_mapped_to_init", 100000);
    pubPath_ = nh_.advertise<nav_msgs::Path>("/path", 100000);

    pub_cloud_ = nh_.advertise<sensor_msgs::PointCloud2>("/patchworkpp/cloud", 100, true);
    pub_ground_ = nh_.advertise<sensor_msgs::PointCloud2>("/patchworkpp/ground", 100, true);
    pub_non_ground_ = nh_.advertise<sensor_msgs::PointCloud2>("/patchworkpp/nonground", 100, true);

    std::signal(SIGINT, &CalibNode::SigHandleStatic);
}

// ---------------------------------------------------------------------------
// Signal handling
// ---------------------------------------------------------------------------
void CalibNode::SigHandleStatic(int sig)
{
    if (instance_)
        instance_->SigHandle(sig);
}

void CalibNode::SigHandle(int sig)
{
    flg_exit_ = true;
    ROS_WARN("catch sig %d", sig);
    sig_buffer_.notify_all();
}

// ---------------------------------------------------------------------------
// IMU / LiDAR ingestion
// ---------------------------------------------------------------------------
void CalibNode::IngestImu(const sensor_msgs::Imu::ConstPtr &msg_in)
{
    auto stored = calib_driver_->imu_proc_->Ingest(msg_in);
    if (!cfg_.imu_en && !data_accum_finished_)
        calib_driver_->calib_->push_ALL_IMU_CalibState(stored, cfg_.calibration.mean_acc_norm);
}

void CalibNode::IngestLidarPcl2(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
    scan_count_++;
    if (msg->header.stamp.toSec() < last_timestamp_lidar_)
    {
        ROS_ERROR("lidar loop back, clear Lidar buffer.");
        lidar_buffer_.clear();
        time_buffer_.clear();
    }
    last_timestamp_lidar_ = msg->header.stamp.toSec();

    if ((cfg_.preprocess.lidar_type == VELO ||
         cfg_.preprocess.lidar_type == OUSTER ||
         cfg_.preprocess.lidar_type == PANDAR ||
         cfg_.preprocess.lidar_type == VELO_without_Time ||
         cfg_.preprocess.lidar_type == OUSTER_ROW_COL ||
         cfg_.preprocess.lidar_type == GAZEBO) &&
        cfg_.calibration.cut_frame)
    {
        std::deque<PointCloudXYZI::Ptr> ptr;
        std::deque<double> ts;
        p_pre_->process_cut_frame_pcl2(msg, ptr, ts,
                                       cfg_.calibration.cut_frame_num, scan_count_);
        while (!ptr.empty() && !ts.empty())
        {
            lidar_buffer_.push_back(ptr.front());
            ptr.pop_front();
            time_buffer_.push_back(ts.front() / 1000.0);
            ts.pop_front();
        }
    }
    else
    {
        PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
        p_pre_->process(msg, ptr);
        lidar_buffer_.push_back(ptr);
        time_buffer_.push_back(msg->header.stamp.toSec());
    }

    if (cfg_.preprocess.lidar_type == VELO ||
        cfg_.preprocess.lidar_type == VELO_NCLT ||
        cfg_.preprocess.lidar_type == OUSTER ||
        cfg_.preprocess.lidar_type == OUSTER_ROW_COL ||
        cfg_.preprocess.lidar_type == PANDAR ||
        cfg_.preprocess.lidar_type == VELO_without_Time ||
        cfg_.preprocess.lidar_type == GAZEBO)
    {
        pcl::fromROSMsg(*msg, curr_points_);
        patchwork_->estimate_ground(curr_points_, ground_points_,
                                    non_ground_points_, time_taken_);
    }
}

void CalibNode::IngestLidarLivox(const livox_ros_driver::CustomMsg::ConstPtr &msg)
{
    scan_count_++;
    if (msg->header.stamp.toSec() < last_timestamp_lidar_)
    {
        ROS_WARN("lidar loop back, clear buffer");
        lidar_buffer_.clear();
        time_buffer_.clear();
    }
    last_timestamp_lidar_ = msg->header.stamp.toSec();

    if (cfg_.calibration.cut_frame)
    {
        std::deque<PointCloudXYZI::Ptr> ptr;
        std::deque<double> ts;
        p_pre_->process_cut_frame_livox(msg, ptr, ts,
                                        cfg_.calibration.cut_frame_num, scan_count_);
        while (!ptr.empty() && !ts.empty())
        {
            lidar_buffer_.push_back(ptr.front());
            ptr.pop_front();
            time_buffer_.push_back(ts.front() / 1000.0);
            ts.pop_front();
        }
    }
    else
    {
        PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
        p_pre_->process(msg, ptr);
        lidar_buffer_.push_back(ptr);
        time_buffer_.push_back(last_timestamp_lidar_);
    }
}

// ---------------------------------------------------------------------------
// ROS callbacks — lock + ingest + notify
// ---------------------------------------------------------------------------
void CalibNode::ImuCb(const sensor_msgs::Imu::ConstPtr &m)
{
    std::lock_guard<std::mutex> lk(mtx_buffer_);
    IngestImu(m);
    sig_buffer_.notify_all();
}
void CalibNode::StandardPclCb(const sensor_msgs::PointCloud2::ConstPtr &m)
{
    std::lock_guard<std::mutex> lk(mtx_buffer_);
    IngestLidarPcl2(m);
    sig_buffer_.notify_all();
}
void CalibNode::LivoxPclCb(const livox_ros_driver::CustomMsg::ConstPtr &m)
{
    std::lock_guard<std::mutex> lk(mtx_buffer_);
    IngestLidarLivox(m);
    sig_buffer_.notify_all();
}

// ---------------------------------------------------------------------------
// Sync
// ---------------------------------------------------------------------------
bool CalibNode::SyncPackages(MeasureGroup &meas)
{
    if (lidar_buffer_.empty() || calib_driver_->imu_proc_->buffer_empty())
        return false;

    if (!lidar_pushed_)
    {
        meas.lidar = lidar_buffer_.front();
        if (meas.lidar->points.size() <= 1)
        {
            ROS_WARN("Too few input point cloud!\n");
            lidar_buffer_.pop_front();
            time_buffer_.pop_front();
            return false;
        }
        meas.lidar_beg_time = time_buffer_.front();
        if (cfg_.preprocess.lidar_type == L515)
            lidar_end_time_ = meas.lidar_beg_time;
        else
            lidar_end_time_ = meas.lidar_beg_time +
                              meas.lidar->points.back().curvature / 1000.0;
        lidar_pushed_ = true;
    }

    if (calib_driver_->imu_proc_->last_timestamp() < lidar_end_time_)
        return false;

    lidar_buffer_.pop_front();
    time_buffer_.pop_front();
    lidar_pushed_ = false;
    return true;
}

void CalibNode::GetQuatLidarPlaneToGravity(Eigen::Quaterniond &lidar_q,
                                           V3D &normal_vector,
                                           double &lidar_estimate_height)
{
    Eigen::Vector4f plane_params;
    float curvature;
    computePointNormal(ground_points_, plane_params, curvature);

    V3D normal_plane = {plane_params[0], plane_params[1], plane_params[2]};
    normal_plane.normalize();
    V3D normal_gravity{0, 0, 1.0};
    lidar_q = Eigen::Quaterniond::FromTwoVectors(normal_gravity, normal_plane);
    lidar_estimate_height = plane_params[3];
    normal_vector = normal_plane;
}

// ---------------------------------------------------------------------------
// Publish helpers
// ---------------------------------------------------------------------------
template <typename T>
void CalibNode::SetPoseStamp(T &out, const StatesGroup &s)
{
    if (!cfg_.imu_en)
    {
        out.position.x = s.pos_end(0);
        out.position.y = s.pos_end(1);
        out.position.z = s.pos_end(2);
    }
    else
    {
        V3D p = s.rot_end * s.offset_T_L_I + s.pos_end;
        out.position.x = p(0);
        out.position.y = p(1);
        out.position.z = p(2);
    }
    out.orientation.x = geoQuat_.x;
    out.orientation.y = geoQuat_.y;
    out.orientation.z = geoQuat_.z;
    out.orientation.w = geoQuat_.w;
}

void CalibNode::UpdateGeoQuat(const StatesGroup &s)
{
    V3D e;
    if (!cfg_.imu_en)
    {
        e = RotMtoEuler(s.rot_end);
    }
    else
    {
        M3D R = s.rot_end * s.offset_R_L_I;
        e = RotMtoEuler(R);
    }
    geoQuat_ = tf::createQuaternionMsgFromRollPitchYaw(e(0), e(1), e(2));
}

void CalibNode::PublishOdometry(const StatesGroup &s)
{
    odomAftMapped_.header.frame_id = "LiDAR";
    odomAftMapped_.child_frame_id = "aft_mapped";
    odomAftMapped_.header.stamp = ros::Time().fromSec(lidar_end_time_);
    SetPoseStamp(odomAftMapped_.pose.pose, s);
    pubOdomAftMapped_.publish(odomAftMapped_);

    static tf::TransformBroadcaster br;
    tf::Transform tr;
    tr.setOrigin(tf::Vector3(odomAftMapped_.pose.pose.position.x,
                             odomAftMapped_.pose.pose.position.y,
                             odomAftMapped_.pose.pose.position.z));
    tf::Quaternion q;
    q.setW(odomAftMapped_.pose.pose.orientation.w);
    q.setX(odomAftMapped_.pose.pose.orientation.x);
    q.setY(odomAftMapped_.pose.pose.orientation.y);
    q.setZ(odomAftMapped_.pose.pose.orientation.z);
    tr.setRotation(q);
    br.sendTransform(tf::StampedTransform(tr, odomAftMapped_.header.stamp,
                                          "LiDAR", "aft_mapped"));
}

void CalibNode::PublishPath(const StatesGroup &s)
{
    SetPoseStamp(msg_body_pose_.pose, s);
    msg_body_pose_.header.stamp = ros::Time().fromSec(lidar_end_time_);
    msg_body_pose_.header.frame_id = "LiDAR";
    static int k = 0;
    if (++k % 5 == 0)
    {
        path_.poses.push_back(msg_body_pose_);
        pubPath_.publish(path_);
    }
}

void CalibNode::SaveTrajectory(const std::string &traj_file)
{
    std::fstream out;
    out.open(traj_file, std::ios_base::out);
    if (!out.is_open())
    {
        std::cerr << "Failed to open " << traj_file << '\n';
        return;
    }
    out << "#timestamp x y z q_x q_y q_z q_w\n";
    for (const auto &p : path_.poses)
    {
        out << std::setprecision(15)
            << p.header.stamp.toSec() << " "
            << p.pose.position.x << " "
            << p.pose.position.y << " "
            << p.pose.position.z << " "
            << p.pose.orientation.x << " "
            << p.pose.orientation.y << " "
            << p.pose.orientation.z << " "
            << p.pose.orientation.w << "\n";
    }
}

// ---------------------------------------------------------------------------
// ProcessOneSync
// ---------------------------------------------------------------------------
bool CalibNode::ProcessOneSync(bool do_publish)
{
    if (flg_reset_)
    {
        ROS_WARN("reset when rosbag play back.");
        flg_reset_ = false;
        return false;
    }

    if (!Measures_.lidar || Measures_.lidar->points.empty())
    {
        first_lidar_time_ = Measures_.lidar_beg_time;
        ROS_WARN("LidarOdometry not ready, no points stored.");
        online_calib_starts_time_ = first_lidar_time_;
        return false;
    }

    GetQuatLidarPlaneToGravity(lidar_q_, normal_lidar_, lidar_estimate_height_);

    // Build ground constraint and call odometry.
    GroundConstraint gc = GroundConstraint(normal_lidar_, lidar_estimate_height_, true);

    odom_->RegisterScan(Measures_.lidar, Measures_.lidar_beg_time, gc);

    SensorScanSample s(
        lidar_end_time_, Sophus::SE3d(odom_->state().rot_end, odom_->state().pos_end),
        odom_->state().vel_end,
        odom_->state().bias_g, // because yes thats where we store angular vel for some reason
        lidar_q_,              // ground to imu quatenrion
        normal_lidar_,
        lidar_estimate_height_);

    const StatesGroup &s_ro = odom_->state();
    UpdateGeoQuat(s_ro);

    if (do_publish)
    {
        PublishOdometry(s_ro);
        if (cfg_.publish.path_en)
            PublishPath(s_ro);
    }

    // Record for trajectory saving.
    msg_body_pose_.header.stamp = ros::Time().fromSec(lidar_end_time_);
    msg_body_pose_.header.frame_id = "LiDAR";
    msg_body_pose_.pose.position.x = s_ro.pos_end(0);
    msg_body_pose_.pose.position.y = s_ro.pos_end(1);
    msg_body_pose_.pose.position.z = s_ro.pos_end(2);
    msg_body_pose_.pose.orientation = geoQuat_;
    path_.poses.push_back(msg_body_pose_);

    return calib_driver_->pushScan(s);
}

// ---------------------------------------------------------------------------
// Run modes
// ---------------------------------------------------------------------------
int CalibNode::RunSerial()
{
    if (cfg_.bag.bag_path.empty())
    {
        ROS_ERROR("Require bag path for serial mode.");
        return 1;
    }

    ROS_INFO_STREAM("===SERIAL MODE====");
    ROS_INFO_STREAM("Bag path " << cfg_.bag.bag_path);
    ROS_INFO_STREAM("LiDAR Topic " << cfg_.common.lid_topic);
    ROS_INFO_STREAM("IMU Topic " << cfg_.common.imu_topic);
    ROS_INFO_STREAM("Outputting to " << out_dir_);

    rosbag::Bag bag;
    bag.open(cfg_.bag.bag_path, rosbag::bagmode::Read);
    rosbag::View view_full;
    view_full.addQuery(bag);
    ros::Time time_init = view_full.getBeginTime() + ros::Duration(cfg_.bag.bag_start);
    ros::Time time_finish = (cfg_.bag.bag_duration < 0)
                                ? view_full.getEndTime()
                                : time_init + ros::Duration(cfg_.bag.bag_duration);
    rosbag::View view;
    view.addQuery(bag, time_init, time_finish);
    if (view.size() == 0)
        ROS_ERROR_STREAM("Rosbag empty for specified topics.");

    int msg_count = 0;
    for (const rosbag::MessageInstance &m : view)
    {
        if (flg_exit_ || !ros::ok())
            break;

        if (m.getTopic() == cfg_.common.imu_topic)
        {
            auto imu_msg = m.instantiate<sensor_msgs::Imu>();
            IngestImu(imu_msg);
        }
        if (m.getTopic() == cfg_.common.lid_topic)
        {
            if (cfg_.preprocess.lidar_type == AVIA)
            {
                auto lmsg = m.instantiate<livox_ros_driver::CustomMsg>();
                if (lmsg)
                    IngestLidarLivox(lmsg);
            }
            else
            {
                auto lmsg = m.instantiate<sensor_msgs::PointCloud2>();
                IngestLidarPcl2(lmsg);
            }
        }

        while (SyncPackages(Measures_))
        {
            bool done = ProcessOneSync(/*do_publish=*/false);
            if (done)
            {
                ROS_INFO("==Calibration done==");
                const auto traj = out_dir_ / "traj.txt";
                ROS_INFO_STREAM("Saving trajectory to " << traj);
                SaveTrajectory(traj.string());
                return 0;
            }
            if (++msg_count % 5000 == 0)
                ROS_INFO("Processed %d messages, frame %d.", msg_count, frame_num_);
        }
    }
    const auto traj = out_dir_ / "traj.txt";
    ROS_INFO_STREAM("Saving trajectory to " << traj);
    SaveTrajectory(traj.string());
    return 0;
    bag.close();
    ROS_WARN("Finished bag without calib completing. Not enough data.");
    fout_result_ << "Calib did not complete, insufficient data\n";
    fout_result_.close();
    return 1;
}

int CalibNode::RunSubscribe()
{

    sub_imu_ = nh_.subscribe(cfg_.common.imu_topic, 200000,
                             &CalibNode::ImuCb, this);
    sub_pcl_ = (p_pre_->lidar_type == AVIA)
                   ? nh_.subscribe(cfg_.common.lid_topic, 200000,
                                   &CalibNode::LivoxPclCb, this)
                   : nh_.subscribe(cfg_.common.lid_topic, 200000,
                                   &CalibNode::StandardPclCb, this);

    ros::Rate rate(5000);
    while (ros::ok() && !flg_exit_)
    {
        ros::spinOnce();

        bool have_data;
        {
            std::lock_guard<std::mutex> lk(mtx_buffer_);
            have_data = SyncPackages(Measures_);
        }

        if (!have_data)
        {
            rate.sleep();
            continue;
        }

        bool done = ProcessOneSync(/*do_publish=*/true);
        if (done)
        {
            fout_result_ << "LiDAR-IMU calibration result:\n";
            SaveTrajectory((out_dir_ / "traj.txt").string());
            fout_result_.close();
            ros::shutdown();
            return 0;
        }
        rate.sleep();
    }
    fout_result_.close();
    return 0;
}

int CalibNode::Run()
{
    const std::string &mode = cfg_.bag.serial_vs_subscribe;
    if (mode == "serial")
        return RunSerial();
    if (mode == "subscribe")
        return RunSubscribe();
    ROS_ERROR_STREAM("serial_vs_subscribe must be 'serial' or 'subscribe'. Got: " << mode);
    return 1;
}

// ===========================================================================
// main
// ===========================================================================
int main(int argc, char **argv)
{
    ros::init(argc, argv, "CalibNode");
    ros::NodeHandle nh;

    auto node = std::make_unique<CalibNode>(nh);
    return node->Run();
}