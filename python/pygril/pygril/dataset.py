from abc import ABC, abstractmethod
from typing import List, Dict
import navlie.lib.states as nv_states
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import pymlg
import numpy as np
from estimation_evaluation_toolbox.datasets import BagDataset, TopicConfig, SensorType
from typing import Any
from estimation_evaluation_toolbox.io.text_files import load_from_tum_format
import navlie.lib.states as nv_states
import pymlg
from estimation_evaluation_toolbox.ecef_to_enu import ecef_to_enu

# import __editable___estimation_evaluation_toolbox_0_0_1_finder


class M2DGRDataset(BagDataset):
    def __init__(
        self,
        dataset_id: str,
        bag_path: Path,
        gt_text_file_path: Path,
        pipeline_specific_data: Dict[str, Any],
        topic_configs: List[TopicConfig],
        ecef=False,  # Positions provided as ECEF or ENU
    ):
        self.dataset_id_ = dataset_id
        self.bag_path_ = bag_path
        self.gt_text_file_path = gt_text_file_path
        self.pipeline_specific_data_ = pipeline_specific_data
        self.topic_configs_: List[TopicConfig] = topic_configs
        self._gt_states: List[nv_states.SE23State] = None
        self.ecef = ecef

    def gt_states(self) -> List[nv_states.SE23State]:
        if self._gt_states is None:
            self._gt_states = []
            gt_se3 = load_from_tum_format(self.gt_text_file_path, jpl=False, C_ba=False)

            for s in gt_se3:
                C = s.attitude
                r = s.position
                if self.ecef:
                    r0_ecef = gt_se3[0].position
                    r = ecef_to_enu(s.position, r0_ecef)

                v = np.zeros(
                    3,
                )
                T = pymlg.SE23.from_components(C, v, r)
                self._gt_states.append(nv_states.SE23State(T, s.stamp))

        return self._gt_states


def datasets_gril(
    dataset_dirs: Dict[str, Path],
) -> Dict[str, Dict[str, BagDataset]]:
    # dataset_dirs: The location of each set of
    # Each run corresponding to the dataset is in its own folder under corresponding dataset_dir.

    ds_dict = {}

    ds_dict["gazebo"] = {}
    dataset_ids = [
        "gazebo_full_calib",
    ]
    for ds_id in dataset_ids:
        if ds_id in ["gazebo_full_calib"]:
            r_urdf = np.array([0.1, 0.1, 0.16])
            C_urdf = Rotation.from_euler("XYZ", [0, 0, 0.7854]).as_matrix()
            # C_calib = pymlg.SO3.inverse(
            #     Rotation.from_euler("XYZ", [0, 0, 0.7854]).as_matrix()
            # )
        r_b_lb = r_urdf
        C_bl = C_urdf
        # Then this doesnt make sense..
        T_lb = pymlg.SE3.inverse(pymlg.SE3.from_components(C_bl, r_b_lb))
        # T_lb = pymlg.SE3.from_components(C_calib, C_calib @ r_calib)
        # T_lb = pymlg.SE3.from_components(C_calib, r_calib)
        # T_lb = pymlg.SE3.from_components(C_calib, r_calib)

        default_config_gril = (
            "/home/catkin_ws/src/gril-calib/config/gazebo/full_calib.yaml"
        )
        config_fast_lio = "/home/catkin_ws/src/fast-lio/config/velodyne_gazebo.yaml"

        ds_dict["gazebo"][ds_id] = BagDataset(
            dataset_id=ds_id,
            bag_path=dataset_dirs["gazebo"] / f"{ds_id}.bag",
            gt_topic="/odom",
            pipeline_specific_data={
                "default_config_gril": default_config_gril,
                "config_fast_lio": config_fast_lio,
            },
            topic_configs=[
                TopicConfig(
                    "/imu/data",
                    SensorType.IMU,
                    calib=pymlg.SE3.from_components(
                        C=Rotation.from_euler("XYZ", [0, 0.0, 0]).as_matrix(),
                        r=np.array([0, 0, 0]),
                    ),
                ),
                TopicConfig(
                    "/velodyne_points",
                    SensorType.LIDAR,
                    calib=T_lb,
                ),
            ],  # T_rb: from vehicle, to radar sensor
        )

    ds_dict["m2dgr"] = {}
    dataset_ids = ["gate_01", "hall_04"]
    ecefs = [True, False]
    gril_configs = [
        "/home/catkin_ws/src/gril-calib/config/m2dgr/velodyne_m2dgr_gate01.yaml",
        "/home/catkin_ws/src/gril-calib/config/m2dgr/velodyne_m2dgr_hall04.yaml",
    ]

    # GT provided by XSens.
    # This is XSens to LiDAR extrinsic.
    # https://github.com/SJTU-ViSYS/M2DGR/blob/main/calibration_results.txt
    # XSens is used as ground truth frame, v.
    # Each sensor in their calib file provides from sensor to lidar (T_ls).
    # So we need to do T_sv = T_ls.inv() @ T_lv

    T_lv = pymlg.SE3.from_components(
        C=np.eye(3),
        r=np.array([-0.09825, 0.00582, 0.72673]),
    )

    for ds_id, default_config_gril, ecef in zip(dataset_ids, gril_configs, ecefs):
        config_fast_lio = (
            "/home/catkin_ws/src/fast-lio/config/gril/velodyne_m2dgr_gate01.yaml"
        )
        ds_dict["m2dgr"][ds_id] = M2DGRDataset(
            dataset_id=ds_id,
            bag_path=dataset_dirs["m2dgr"] / f"{ds_id}.bag",
            gt_text_file_path=dataset_dirs["m2dgr"] / f"{ds_id}.txt",
            pipeline_specific_data={
                "default_config_gril": default_config_gril,
                "config_fast_lio": config_fast_lio,
            },
            topic_configs=[
                # Velodyne VLP-32C — Choose as vehicle rame
                TopicConfig(
                    "/velodyne_points",
                    SensorType.LIDAR,
                    calib=pymlg.SE3.from_components(
                        C=np.eye(3),
                        r=np.array([0.0, 0.0, 0.0]),
                    )
                    @ T_lv,
                ),
                TopicConfig(
                    "/handsfree/imu",
                    SensorType.IMU,
                    calib=pymlg.SE3.inverse(
                        pymlg.SE3.from_components(
                            C=np.eye(3),
                            r=np.array([-0.27255, 0.00053, -0.17954]),
                        )
                    )
                    @ T_lv,
                ),
            ],  # extrinsics: from vehicle frame to sensor. T_sv.,
            ecef=ecef,
        )

    return ds_dict
