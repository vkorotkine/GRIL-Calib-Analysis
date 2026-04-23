from dataclasses import dataclass
import numpy as np
from pathlib import Path
from scipy.spatial.transform import Rotation
import pymlg


@dataclass
class CalibResult:
    T_bl: np.ndarray  # Transformation from LiDAR to IMU (homogeneous transformation)
    tau_lb: float  # time offset
    bg: np.ndarray
    ba: np.ndarray

    @staticmethod
    def from_calib_output_file(fpath: Path):
        T_bl = None
        tau_lb = None
        bg = None
        ba = None

        lines = Path(fpath).read_text().splitlines()
        matrix_rows = []

        for line in lines:
            stripped = line.strip()
            if stripped.startswith("Time Lag"):
                tau_lb = float(stripped.split("=")[1].strip())
            elif stripped.startswith("Bias of Gyroscope"):
                bg = np.array([float(v) for v in stripped.split("=")[1].split()])
            elif stripped.startswith("Bias of Accelerometer"):
                ba = np.array([float(v) for v in stripped.split("=")[1].split()])
            else:
                parts = stripped.split()
                if len(parts) == 4:
                    try:
                        row = [float(v) for v in parts]
                        matrix_rows.append(row)
                    except ValueError:
                        pass

        if len(matrix_rows) == 4:
            T_bl = np.array(matrix_rows)

        return CalibResult(T_bl, tau_lb, bg, ba)

    def dcm(self) -> np.ndarray:
        C_bl, _ = pymlg.SE3.to_components(self.T_bl)
        return C_bl  # q_bl

    def quaternion(self) -> np.ndarray:
        C_bl, _ = pymlg.SE3.to_components(self.T_bl)
        q_bl = Rotation.from_matrix(C_bl).as_quat(scalar_first=True)
        return q_bl  # q_bl

    def translation(self) -> np.ndarray:
        _, r_b_lb = pymlg.SE3.to_components(self.T_bl)
        return r_b_lb  # q_bl

    def pose(self) -> np.ndarray:
        return self.T_bl
