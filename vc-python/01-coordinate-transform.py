"""
Visual Components × Python: 座標系変換の基礎
DH パラメータを使った順運動学計算

学習目標: 3D 座標系・回転表現の実装的理解
参考: Industrial Robotics - Kinematics and Dynamics (Craig)
"""

import numpy as np
import math
from typing import List, Tuple


class RobotKinematics:
    """6軸ロボットの順運動学計算"""

    def __init__(self, dh_params: List[Tuple[float, float, float, float]]):
        """
        DH (Denavit-Hartenberg) パラメータから初期化

        Args:
            dh_params: list of (a, alpha, d, theta)
                - a: Link length (link offset along x_i-1)
                - alpha: Link twist (rotation around x_i-1)
                - d: Link offset (along z_{i-1})
                - theta: Joint angle (rotation around z_{i-1})
        """
        self.dh_params = dh_params
        self.num_joints = len(dh_params)

    def dh_matrix(self, a: float, alpha: float, d: float, theta: float) -> np.ndarray:
        """
        DH パラメータから同次変換行列を計算

        Returns:
            T: 4×4 同次変換行列
        """
        c_theta = math.cos(theta)
        s_theta = math.sin(theta)
        c_alpha = math.cos(alpha)
        s_alpha = math.sin(alpha)

        T = np.array([
            [c_theta, -s_theta * c_alpha, s_theta * s_alpha, a * c_theta],
            [s_theta, c_theta * c_alpha, -c_theta * s_alpha, a * s_theta],
            [0, s_alpha, c_alpha, d],
            [0, 0, 0, 1]
        ], dtype=float)
        return T

    def forward_kinematics(self, joint_angles: List[float]) -> np.ndarray:
        """
        関節角度からエンドエフェクタ位置を計算（順運動学）

        Args:
            joint_angles: list of 6 joint angles (radians)

        Returns:
            T: 4×4 同次変換行列（エンドエフェクタ位置・姿勢）
        """
        if len(joint_angles) != self.num_joints:
            raise ValueError(f"Expected {self.num_joints} joint angles, got {len(joint_angles)}")

        T = np.eye(4)

        for i, theta in enumerate(joint_angles):
            a, alpha, d = self.dh_params[i][:3]
            T_i = self.dh_matrix(a, alpha, d, theta)
            T = T @ T_i

        return T

    def end_effector_position(self, joint_angles: List[float]) -> np.ndarray:
        """
        エンドエフェクタの xyz 座標を取得

        Args:
            joint_angles: list of joint angles (radians)

        Returns:
            position: [x, y, z] 座標
        """
        T = self.forward_kinematics(joint_angles)
        return T[:3, 3]  # 位置ベクトル

    def end_effector_orientation(self, joint_angles: List[float]) -> np.ndarray:
        """
        エンドエフェクタの向き（回転行列）を取得

        Args:
            joint_angles: list of joint angles (radians)

        Returns:
            R: 3×3 回転行列
        """
        T = self.forward_kinematics(joint_angles)
        return T[:3, :3]  # 回転行列

    def print_transformation_matrix(self, T: np.ndarray, label: str = "Transformation Matrix") -> None:
        """同次変換行列をフォーマットして出力"""
        print(f"\n{label}:")
        print(T)
        print(f"\nPosition: {T[:3, 3]}")
        print(f"Orientation (rotation matrix):\n{T[:3, :3]}")


def main():
    """メイン実行：KUKA KR10 風の 6軸ロボット"""

    # DH パラメータ（簡略化した例）
    # 実際のロボットパラメータは製造元のカタログから取得
    dh_params = [
        (0, 0, 0, 0),               # Joint 1: Base rotation
        (0, -math.pi/2, 0, 0),      # Joint 2: Shoulder
        (600, 0, 0, 0),             # Joint 3: Upper arm (600mm)
        (500, -math.pi/2, 0, 0),    # Joint 4: Forearm (500mm)
        (0, math.pi/2, 0, 0),       # Joint 5: Wrist 2
        (0, -math.pi/2, 0, 0),      # Joint 6: Tool rotation
    ]

    robot = RobotKinematics(dh_params)

    # Test Case 1: Home position (all angles = 0)
    print("=" * 60)
    print("Test Case 1: Home Position (All joints at 0°)")
    print("=" * 60)
    joint_angles = [0, 0, 0, 0, 0, 0]
    T = robot.forward_kinematics(joint_angles)
    pos = robot.end_effector_position(joint_angles)
    robot.print_transformation_matrix(T, "Home Position Matrix")
    print(f"End Effector Position: [{pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f}] mm")

    # Test Case 2: Intermediate position
    print("\n" + "=" * 60)
    print("Test Case 2: Intermediate Position")
    print("=" * 60)
    joint_angles = [0, math.pi/4, -math.pi/6, 0, math.pi/2, 0]
    T = robot.forward_kinematics(joint_angles)
    pos = robot.end_effector_position(joint_angles)
    robot.print_transformation_matrix(T, "Intermediate Position Matrix")
    print(f"End Effector Position: [{pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f}] mm")

    # Test Case 3: Fully extended position
    print("\n" + "=" * 60)
    print("Test Case 3: Fully Extended Position")
    print("=" * 60)
    joint_angles = [0, -math.pi/6, -math.pi/3, math.pi/4, 0, 0]
    T = robot.forward_kinematics(joint_angles)
    pos = robot.end_effector_position(joint_angles)
    robot.print_transformation_matrix(T, "Extended Position Matrix")
    print(f"End Effector Position: [{pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f}] mm")

    # Test Case 4: Verification - small angle perturbation
    print("\n" + "=" * 60)
    print("Test Case 4: Joint 3 Angle Perturbation")
    print("=" * 60)
    base_angles = [0, math.pi/4, -math.pi/6, 0, math.pi/2, 0]
    delta = 0.05  # radians ≈ 2.9°

    pos_base = robot.end_effector_position(base_angles)

    angles_perturbed = base_angles.copy()
    angles_perturbed[2] += delta
    pos_perturbed = robot.end_effector_position(angles_perturbed)

    delta_pos = pos_perturbed - pos_base
    print(f"Base Position:       [{pos_base[0]:.2f}, {pos_base[1]:.2f}, {pos_base[2]:.2f}] mm")
    print(f"Perturbed Position:  [{pos_perturbed[0]:.2f}, {pos_perturbed[1]:.2f}, {pos_perturbed[2]:.2f}] mm")
    print(f"Position Change:     [{delta_pos[0]:.2f}, {delta_pos[1]:.2f}, {delta_pos[2]:.2f}] mm")
    print(f"Distance Change:     {np.linalg.norm(delta_pos):.4f} mm")

    print("\n" + "=" * 60)
    print("Learning Insights:")
    print("=" * 60)
    print("""
    1. DH Matrix Multiplication:
       - Each T_i transforms from frame i-1 to frame i
       - T_total = T_0*T_1*T_2*...*T_n gives end-effector pose

    2. Position Accuracy:
       - Small joint angle errors → Position error at end-effector
       - Test Case 4 shows sensitivity analysis
       - This is why VC simulation must match real joint mechanics

    3. Reality Gap Implications:
       - VC: Perfect DH parameters → Theoretical position
       - Real Robot: Backlash, elasticity, temperature drift → Actual position
       - Newton Physics Simulator will help calibrate these parameters
    """)


if __name__ == "__main__":
    main()
