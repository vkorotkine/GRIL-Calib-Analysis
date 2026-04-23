#!/usr/bin/env python3
from pathlib import Path
from evo.core.sync import matching_time_indices
from pymlg import SO3
import estimation_evaluation_toolbox.utils.misc as pika_utils_misc
import yaml
from estimation_evaluation_toolbox.io.save_yaml import (
    save_to_yaml,
    ikalibr_config_style_yaml,
)
from estimation_evaluation_toolbox.utils.misc import run_terminal_command
import pygril.dataset
from estimation_evaluation_toolbox import override_config
from typing import List
import estimation_evaluation_toolbox.orchestration as abc_orchestration
import estimation_evaluation_toolbox.datasets as datasets
from pygril.calib_result import CalibResult
from scipy.spatial.transform import Rotation
import numpy as np

from matplotlib import pyplot as plt
import navlie.utils as nv_utils
from estimation_evaluation_toolbox.io.text_files import load_from_tum_format
import pymlg
from estimation_evaluation_toolbox.alignment import align_sensor_traj_to_gt
from estimation_evaluation_toolbox.datasets import TopicConfig
from estimation_evaluation_toolbox.utils.lie import se23_to_se3
from pymlg import SE3
from dataclasses import dataclass
import navlie.lib.states as nv_states
from typing import Dict
from evo.core.geometry import umeyama_alignment
import estimation_evaluation_toolbox.metrics as eet_metrics
from estimation_evaluation_toolbox.metrics import (
    nv_states2pose_traj,
)
from estimation_evaluation_toolbox.metrics import compute_ape

from estimation_evaluation_toolbox import hand_eye as hand_eye
from estimation_evaluation_toolbox.trajectory_analyzer import TrajectoryAnalyzer


@dataclass
class AlignedTrajectories:
    GroundTruth: List[nv_states.SE3State]
    LiDAROdometry: List[nv_states.SE3State]
    LiDARInertialOdometry: List[nv_states.SE3State]
    LiDARInertialOdometryTrueCalib: List[nv_states.SE3State] = None


class GrilOrchestrator(abc_orchestration.Orchestrator):
    def __init__(
        self,
        run_id: str,
        metadata: dict = None,
        dataset: pygril.dataset.BagDataset = None,
        overrider: override_config.OverrideConfig = None,
        output_dir_top: str = "/home/radar_ws/src/radar_mapping/python/tests/integration_test_output",
        lidar_topics: List[str] = None,
        imu_topic: str = None,
        imu_rot_given=True,
        ground_truth_calibration_alignment="vehicle",  # [vehicle, hand-eye]
        unknown_gt_orientation=False,
    ):
        super().__init__(run_id, dataset, output_dir_top, overrider, metadata)

        self.lidar_topics = dataset.topics_by_type(datasets.SensorType.LIDAR)
        if lidar_topics is not None:
            self.lidar_topics = [t for t in self.lidar_topics if t.name in lidar_topics]
        self.imu_topic = imu_topic
        self.imu_rot_given = imu_rot_given

        # There are three cases for the ground truth calibration alignment.
        # TODO: Have to move to top level.
        # 1. Ground truth is in the vehicle frame.
        # 2. Ground truth is in a sensor frame
        # 3. Neither. We have to use hand-eye calibration.
        self.ground_truth_calibration_alignment = ground_truth_calibration_alignment
        self.unknown_gt_orientation = unknown_gt_orientation
        self.aligned: Dict[str, AlignedTrajectories] = None
        self.calib_success = True

    def config_path_from_topic(self, topic: str):
        config_path = self.run_folder / topic[1:] / "config.yaml"
        return config_path

    def execute(self, rerun: List[bool] = [True, True, True]):

        self.setup_config()
        if rerun[0]:
            for lidar_topic in self.lidar_topics:
                cmd = f"source /home/catkin_ws/devel/setup.bash && roslaunch gril_calib gril_calibration.launch serial_vs_subscribe:=serial rviz:=false config_path:={self.config_path_from_topic(lidar_topic.name)}"
                print("Running GRIL-CALIB command: " + cmd)
                run_terminal_command(Path(self.config_path).parent, cmd, True)
        if rerun[1] or rerun[2]:
            for lidar_topic in self.lidar_topics:
                calib_res_path = (
                    self.config_path_from_topic(lidar_topic.name)
                ).parent / "calib_result.txt"

                if calib_res_path.exists():
                    if rerun[1]:
                        self.setup_fast_lio_config(true_extrinsics=False)
                    if rerun[2]:
                        self.setup_fast_lio_config(true_extrinsics=True)
                else:
                    print("No calib result found for Fast-LIO to run with.")

                # except:
                #     print("Fast LIO config setup failed")

            for lidar_topic in self.lidar_topics:
                if rerun[1]:
                    for lidar_topic in self.lidar_topics:
                        config_lio = self.config_lio_path(lidar_topic.name, False)
                        cmd = f"source /home/catkin_ws/devel/setup.bash && roslaunch fast_lio mapping_ouster32_row_col.launch serial_vs_subscribe:=serial rviz:=false config_path:={config_lio}"
                        print("Running FAST-LIO command estimated extrisnics: " + cmd)
                        run_terminal_command(
                            Path(self.config_path).parent,
                            cmd,
                            True,
                            command_fname="command_lio.txt",
                        )

                if rerun[2]:
                    for lidar_topic in self.lidar_topics:
                        config_lio = self.config_lio_path(lidar_topic.name, True)

                        cmd = f"source /home/catkin_ws/devel/setup.bash && roslaunch fast_lio mapping_ouster32_row_col.launch serial_vs_subscribe:=serial rviz:=false config_path:={config_lio}"
                        print("Running FAST-LIO command true extrinsics: " + cmd)
                        run_terminal_command(
                            Path(self.config_path).parent,
                            cmd,
                            True,
                            command_fname="command_lio.txt",
                        )

    def setup_config(self):
        with open(
            self.dataset.pipeline_specific_data()["default_config_gril"], "r"
        ) as f:
            config_dict = yaml.safe_load(f)
        override_dict_default = {}
        override_dict_default["bag_path"] = str(self.dataset.bag_path())

        for lidar_topic in self.lidar_topics:
            if self.overrider is not None:
                override_dict = self.overrider.build()
            else:
                override_dict = {}
            override_dict_default["common"] = {}
            override_dict_default["common"]["lid_topic"] = lidar_topic.name
            save_to_yaml(self.run_folder / "param_study_overrides.yaml", override_dict)
            config_dict = pika_utils_misc.merge_dicts(
                config_dict,
                override_dict_default,
            )
            config_dict = pika_utils_misc.merge_dicts(
                config_dict,
                override_dict,
            )
            # we save it a few times. Once for each radar. Once for the high level. The only thing that changes is topic name.
            (self.run_folder / lidar_topic.name[1:]).mkdir(exist_ok=True, parents=True)
            ikalibr_config_style_yaml(
                self.run_folder / lidar_topic.name[1:] / "config.yaml", config_dict
            )
        ikalibr_config_style_yaml(self.config_path, config_dict)

    def config_lio_path(self, topic_name: str, true_extrinsics: bool):
        config_lio = (
            self.run_folder
            / topic_name[1:]
            / self.true_vs_est_suffixes(true_extrinsics)
            / f"lio_config.yaml"
        )
        config_lio.parent.mkdir(parents=True, exist_ok=True)
        return config_lio

    def traj_lio_path(self, topic_name: str, true_extrinsics: bool):
        return (
            self.run_folder
            / topic_name[1:]
            / self.true_vs_est_suffixes(true_extrinsics)
            / f"traj_lio.txt"
        )

    @staticmethod
    def true_vs_est_suffixes(true_extrinsics: bool = False):
        if true_extrinsics:
            suffix = "true_calib"
        else:
            suffix = "est_calib"
        return suffix

    def setup_fast_lio_config(self, true_extrinsics=False):

        for topic in self.lidar_topics:
            lidar_odom_states = load_from_tum_format(
                self.run_folder / topic.name[1:] / "traj.txt", jpl=False, C_ba=False
            )
            gt_states = self.dataset.gt_states()
            t0_gt = gt_states[0].stamp
            t0_odom = lidar_odom_states[0].stamp
            t_end_odom = lidar_odom_states[-1].stamp
            with open(self.run_folder / topic.name[1:] / "config.yaml") as f:
                gril_config_dict = yaml.safe_load(f)

            with open(
                self.dataset.pipeline_specific_data()["config_fast_lio"], "r"
            ) as f:
                fast_lio_config_dict = yaml.safe_load(f)
                lio_override_dict = {}
                lio_override_dict["bag_path"] = str(self.dataset.bag_path())
                lio_override_dict["bag_start"] = t0_odom - t0_gt
                lio_override_dict["bag_duration"] = t_end_odom - t0_odom
                lio_override_dict["common"] = {}
                lio_override_dict["common"]["lid_topic"] = topic.name
                lio_override_dict["common"]["imu_topic"] = self.imu_topic
                lio_override_dict["mapping"] = {}
                lio_override_dict["mapping"]["acc_cov"] = gril_config_dict["mapping"][
                    "acc_cov"
                ]
                lio_override_dict["mapping"]["gyr_cov"] = gril_config_dict["mapping"][
                    "gyr_cov"
                ]

                lidar_gril_to_lio_type_mapping = {1: 1, 2: 2, 3: 3, 8: 5, 9: 5}
                lio_override_dict["mapping"]["lidar_type"] = (
                    lidar_gril_to_lio_type_mapping[
                        gril_config_dict["preprocess"]["lidar_type"]
                    ]
                )
                lio_override_dict["preprocess"] = {}
                lio_override_dict["preprocess"]["blind"] = gril_config_dict[
                    "preprocess"
                ]["min_range"]
                # We should actually override the values here.
                topic_run_folder = self.config_path_from_topic(topic.name).parent
                if not true_extrinsics:
                    calib_result = CalibResult.from_calib_output_file(
                        topic_run_folder / "calib_result.txt"
                    )
                    # We will need to check all these reference frames.
                    q_bl = calib_result.quaternion()
                    r_b_lb = calib_result.translation()

                    C_bl: np.ndarray = Rotation.from_quat(
                        q_bl, scalar_first=True
                    ).as_matrix()
                else:
                    imu_topic_cfg: TopicConfig = [
                        t
                        for t in self.dataset.topic_configs_
                        if t.name == self.imu_topic
                    ][0]
                    T_lv = topic.calib
                    T_bv = imu_topic_cfg.calib
                    T_bl = T_bv @ pymlg.SE3.inverse(T_lv)
                    C_bl, r_b_lb = pymlg.SE3.to_components(T_bl)

                C_list = [inner for outer in C_bl.tolist() for inner in outer]
                lio_override_dict["mapping"] = {}
                lio_override_dict["mapping"]["extrinsic_R"] = C_list
                lio_override_dict["mapping"]["extrinsic_T"] = r_b_lb.tolist()

                config_dict = pika_utils_misc.merge_dicts(
                    fast_lio_config_dict,
                    lio_override_dict,
                )
                config_path = self.config_lio_path(topic.name, true_extrinsics)
                ikalibr_config_style_yaml(config_path, config_dict)
                print(
                    f"Saved LIO config ({self.true_vs_est_suffixes(true_extrinsics)}) to {config_path}"
                )

    def set_metrics(self):
        pass

    def extrinsic_calibration_from_vehicle_data(self):

        extrinsic_dict = {}
        for topic in self.lidar_topics:
            topic_run_folder = self.config_path_from_topic(topic.name).parent

            self.dataset: datasets.BagDataset
            topic_ds = [t for t in self.dataset.topic_configs_ if t.name == topic.name][
                0
            ]
            topic_imu = [
                t for t in self.dataset.topic_configs_ if t.name == self.imu_topic
            ][0]

            T_lv = topic_ds.calib
            T_bv = topic_imu.calib

            T_bl = T_bv @ pymlg.SE3.inverse(T_lv)

            extrinsic_dict[topic.name] = T_bl
        return extrinsic_dict

    def align(self, rerun=[True, True, True]):

        self.aligned = {}
        for topic in self.lidar_topics:
            topic: TopicConfig

            lidar_odom_states = load_from_tum_format(
                self.run_folder / topic.name[1:] / "traj.txt", jpl=False, C_ba=False
            )

            lio_states = None
            lio_true_states = None
            if rerun[1]:
                lio_states = load_from_tum_format(
                    self.traj_lio_path(topic.name, False), jpl=False, C_ba=False
                )
            if rerun[2]:
                lio_true_states = load_from_tum_format(
                    self.traj_lio_path(topic.name, True), jpl=False, C_ba=False
                )
            gt_se3 = [se23_to_se3(s) for s in self.dataset.gt_states()]

            lio_states_aligned = None
            lio_true_states_aligned = None
            if self.ground_truth_calibration_alignment == "vehicle":
                lidar_odom_states_aligned = align_sensor_traj_to_gt(
                    gt_se3, lidar_odom_states, topic.calib, method="umeyama"
                )

                if rerun[1]:
                    extrinsic_dict = self.extrinsic_calibration_from_vehicle_data()
                    T_bl = extrinsic_dict[topic.name]
                    lio_states_aligned = align_sensor_traj_to_gt(
                        gt_se3,
                        lio_states,
                        T_bl
                        @ topic.calib,  # LIO provides IMU frame measurements, so target frame needs to be IMU.
                        method="umeyama",
                    )
                if rerun[2]:
                    imu_topic_cfg: TopicConfig = [
                        t
                        for t in self.dataset.topic_configs_
                        if t.name == self.imu_topic
                    ][0]
                    T_bl_true = imu_topic_cfg.calib @ pymlg.SE3.inverse(topic.calib)
                    lio_true_states_aligned = align_sensor_traj_to_gt(
                        gt_se3,
                        lio_true_states,
                        T_bl_true @ topic.calib,
                    )
            if self.ground_truth_calibration_alignment == "hand-eye":
                states1_odom, states2_odom = eet_metrics.sync_nv_states_timestamps(
                    gt_se3, lidar_odom_states
                )

                if rerun[1]:
                    states1_lio, states2_lio = eet_metrics.sync_nv_states_timestamps(
                        gt_se3, lio_states
                    )
                if rerun[2]:
                    states1_lio_true, states2_lio_true = (
                        eet_metrics.sync_nv_states_timestamps(gt_se3, lio_true_states)
                    )

                if self.unknown_gt_orientation:
                    # computes T_{states2, states1}, so from states 1 to states2.
                    C_sv, r_s_vs, _ = umeyama_alignment(
                        nv_states2pose_traj(states1_odom).positions_xyz.T,
                        nv_states2pose_traj(states2_odom).positions_xyz.T,
                        with_scale=False,
                    )
                    T_sv = SE3.from_components(C_sv, r_s_vs)
                    T_vs = SE3.inverse(T_sv)
                    lidar_odom_states_aligned = [
                        nv_states.SE3State(value=T_vs @ state.value, stamp=state.stamp)
                        for state in lidar_odom_states
                    ]
                    if rerun[1]:
                        C_sv, r_s_vs, _ = umeyama_alignment(
                            nv_states2pose_traj(states1_lio).positions_xyz.T,
                            nv_states2pose_traj(states2_lio).positions_xyz.T,
                            with_scale=False,
                        )
                        T_sv = SE3.from_components(C_sv, r_s_vs)
                        T_vs = SE3.inverse(T_sv)
                        lio_states_aligned = [
                            nv_states.SE3State(
                                value=T_vs @ state.value, stamp=state.stamp
                            )
                            for state in lio_states
                        ]
                    if rerun[2]:
                        C_sv, r_s_vs, _ = umeyama_alignment(
                            nv_states2pose_traj(states1_lio_true).positions_xyz.T,
                            nv_states2pose_traj(states2_lio_true).positions_xyz.T,
                            with_scale=False,
                        )
                        T_sv = SE3.from_components(C_sv, r_s_vs)
                        T_vs = SE3.inverse(T_sv)
                        lio_true_states_aligned = [
                            nv_states.SE3State(
                                value=T_vs @ state.value, stamp=state.stamp
                            )
                            for state in lio_true_states
                        ]
                if not self.unknown_gt_orientation:
                    pass

            self.aligned[topic.name] = AlignedTrajectories(
                gt_se3,
                lidar_odom_states_aligned,
                lio_states_aligned,
                lio_true_states_aligned,
            )

    def plot(self, rerun=[True, True, True]):

        for topic in self.lidar_topics:
            topic: TopicConfig
            trajs: AlignedTrajectories = self.aligned[topic.name]
            plt.figure()
            ax: plt.Axes = plt.gca()
            nv_utils.plot_poses(
                trajs.GroundTruth,
                ax,
                plot_2d=True,
                label="GT",
                step=100,
            )
            plt.savefig(self.plot_dir / f"poses_gt_{topic.name[1:]}.pdf")
            plt.close()

            plt.figure()
            ax: plt.Axes = plt.gca()
            nv_utils.plot_poses(
                trajs.LiDAROdometry,
                ax,
                plot_2d=True,
                label="LiDAR Odom",
                step=100,
            )
            plt.legend()
            plt.savefig(self.plot_dir / f"poses_odom_{topic.name[1:]}.pdf")
            plt.close()

            if rerun[1]:
                plt.figure()
                ax: plt.Axes = plt.gca()
                nv_utils.plot_poses(
                    trajs.LiDARInertialOdometry,
                    ax,
                    plot_2d=True,
                    label="LIO with Result Calib",
                )
                plt.legend()
                plt.savefig(
                    self.plot_dir
                    / f"poses_{topic.name[1:]}_lio_{self.true_vs_est_suffixes(False)}.pdf"
                )
                plt.close()

            if rerun[2]:
                plt.figure()
                ax: plt.Axes = plt.gca()
                nv_utils.plot_poses(
                    trajs.LiDARInertialOdometryTrueCalib,
                    ax,
                    plot_2d=True,
                    label="LIO with True Calib",
                )
                plt.legend()
                plt.savefig(
                    self.plot_dir
                    / f"poses_{topic.name[1:]}_lio_{self.true_vs_est_suffixes(True)}.pdf"
                )
                plt.close()

    def to_rows(self, rerun=[True, True, True]):

        self.calib_success = True
        try:
            extr_translation_dict = self.extrinsic_calibration_from_vehicle_data()
        except:
            self.calib_success = False
            print("Extrisnic calib lodaing failed")
        rows = []
        for topic in self.lidar_topics:
            topic_run_folder = self.config_path_from_topic(topic.name).parent

            try:
                # Well hold on here.
                # What convention does
                calib_result = CalibResult.from_calib_output_file(
                    topic_run_folder / "calib_result.txt"
                )
                q_bl = calib_result.quaternion()
                r_b_lb = calib_result.translation()
                T_bl_hat = extr_translation_dict[topic.name]

                C_bl_hat, r_b_lb_hat = pymlg.SE3.to_components(T_bl_hat)
                C_bl = calib_result.dcm()

                q_bl_hat = Rotation.from_matrix(C_bl_hat).as_quat(scalar_first=True)

                euler_bl = Rotation.from_matrix(C_bl).as_euler(seq="XYZ", degrees=True)
                euler_bl_hat = Rotation.from_matrix(C_bl_hat).as_euler(
                    seq="XYZ", degrees=True
                )
                dxi = pymlg.SO3.Log(C_bl_hat.T @ C_bl).reshape(-1)
            except:
                print("Loading calib results failed.")

            trajs: AlignedTrajectories = self.aligned[topic.name]
            ape_rot_odom, ape_pos_odom = compute_ape(
                trajs.GroundTruth, trajs.LiDAROdometry
            )
            if rerun[1]:
                ape_rot_lio, ape_pos_lio = compute_ape(
                    trajs.GroundTruth, trajs.LiDARInertialOdometry
                )
            else:
                ape_rot_lio, ape_pos_lio = -1, -1
            if rerun[2]:
                ape_rot_lio_true, ape_pos_lio_true = compute_ape(
                    trajs.GroundTruth, trajs.LiDARInertialOdometryTrueCalib
                )
            else:
                ape_rot_lio_true, ape_pos_lio_true = -1, -1
            if self.calib_success:
                row = {
                    "run_id": self.run_id,
                    "topic": topic.name,
                    "dataset": self.dataset.dataset_id(),
                    "est q_bl": q_bl,
                    "est euler (rpy, deg)": euler_bl,
                    "est r_b_lb (m)": r_b_lb,
                    "tau_lb": calib_result.tau_lb,
                    "true q_bl": q_bl_hat,
                    "true euler (rpy, deg)": euler_bl_hat,
                    "true r_b_lb (m)": r_b_lb_hat,
                    "dxi (lie) (deg)": dxi * 180 / np.pi,
                    "ape_rot_odom (deg)": ape_rot_odom,
                    "ape_pos_odom (m)": ape_pos_odom,
                    "ape_rot_lio (deg)": ape_rot_lio,
                    "ape_pos_lio (m)": ape_pos_lio,
                    "ape_rot_lio_true (deg)": ape_rot_lio_true,
                    "ape_pos_lio_true (m)": ape_pos_lio_true,
                }
            else:
                row = {
                    "run_id": self.run_id,
                    "topic": topic.name,
                    "ape_rot_odom (deg)": ape_rot_odom,
                    "ape_pos_odom (m)": ape_pos_odom,
                }

            for key, val in self.overrider.get_params().items():
                row[key] = val
            rows.append(row)
        return rows
