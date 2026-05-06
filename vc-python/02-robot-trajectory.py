"""
Visual Components × Python: ロボット軌跡計画
直線補間・円弧補間・速度プロフィール

学習目標: 空間経路計画（Path Planning）と時間軸プロファイリング
参考: Trajectory Planning for Automatic Machines and Robots (Biagiotti & Melchiorri)
"""

import numpy as np
import math
from typing import List, Tuple, Optional
from dataclasses import dataclass


@dataclass
class TrajectoryPoint:
    """軌跡上の1点を表現"""
    position: np.ndarray  # [x, y, z] mm
    velocity: float       # mm/s
    time: float          # second
    segment_idx: int     # 軌跡内のセグメント番号


class RobotTrajectoryPlanner:
    """ロボット軌跡計画クラス"""

    def __init__(self):
        """初期化"""
        self.tolerance = 1e-6  # 数値精度

    def linear_interpolation(
        self,
        start_pos: np.ndarray,
        end_pos: np.ndarray,
        num_points: int
    ) -> List[np.ndarray]:
        """
        直線補間：開始位置から終了位置への直線パス

        Args:
            start_pos: 開始位置 [x, y, z]
            end_pos: 終了位置 [x, y, z]
            num_points: 補間点の数

        Returns:
            軌跡上の位置リスト
        """
        if num_points < 2:
            raise ValueError("num_points must be >= 2")

        path = []
        for i in range(num_points):
            t = i / (num_points - 1)  # 0.0 → 1.0
            position = start_pos + t * (end_pos - start_pos)
            path.append(position)

        return path

    def circular_interpolation(
        self,
        start_pos: np.ndarray,
        via_pos: np.ndarray,
        end_pos: np.ndarray,
        num_points: int
    ) -> List[np.ndarray]:
        """
        円弧補間：3点を通る円弧パス

        使用例:
            start: [0, 0, 0]
            via: [100, 100, 0]  ← 円弧の最高点
            end: [200, 0, 0]

        Args:
            start_pos: 開始位置
            via_pos: 経由位置（円弧上の最高点など）
            end_pos: 終了位置
            num_points: 補間点の数

        Returns:
            円弧上の位置リスト
        """
        if num_points < 3:
            raise ValueError("num_points must be >= 3 for circular arc")

        # 円の中心と半径を計算（3点を通る円）
        # 簡略化: 2D 平面での円弧（Z 軸は線形補間）
        center, radius = self._fit_circle(start_pos[:2], via_pos[:2], end_pos[:2])

        # 開始角・経由角・終了角を計算
        angle_start = math.atan2(start_pos[1] - center[1], start_pos[0] - center[0])
        angle_via = math.atan2(via_pos[1] - center[1], via_pos[0] - center[0])
        angle_end = math.atan2(end_pos[1] - center[1], end_pos[0] - center[0])

        # 角度が正の方向に増加するよう調整
        if angle_via < angle_start:
            angle_via += 2 * math.pi
        if angle_end < angle_via:
            angle_end += 2 * math.pi

        path = []
        for i in range(num_points):
            t = i / (num_points - 1)  # 0.0 → 1.0

            # 角度を補間
            angle = angle_start + t * (angle_end - angle_start)

            # XY 座標を円周上に配置
            x = center[0] + radius * math.cos(angle)
            y = center[1] + radius * math.sin(angle)

            # Z 座標は線形補間
            z = start_pos[2] + t * (end_pos[2] - start_pos[2])

            path.append(np.array([x, y, z]))

        return path

    def _fit_circle(self, p1: np.ndarray, p2: np.ndarray, p3: np.ndarray) -> Tuple[np.ndarray, float]:
        """
        3点を通る円の中心と半径を計算

        Args:
            p1, p2, p3: 2D points

        Returns:
            center: 円の中心 [cx, cy]
            radius: 円の半径
        """
        # Cramer's rule を使用
        ax, ay = p1
        bx, by = p2
        cx, cy = p3

        d = 2 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
        if abs(d) < self.tolerance:
            raise ValueError("Three points are collinear; cannot fit circle")

        ux = ((ax**2 + ay**2) * (by - cy) + (bx**2 + by**2) * (cy - ay) + (cx**2 + cy**2) * (ay - by)) / d
        uy = ((ax**2 + ay**2) * (cx - bx) + (bx**2 + by**2) * (ax - cx) + (cx**2 + cy**2) * (bx - ax)) / d

        center = np.array([ux, uy])
        radius = np.linalg.norm(np.array([ax, ay]) - center)

        return center, radius

    def trapezoidal_velocity_profile(
        self,
        distance: float,
        max_velocity: float,
        acceleration: float,
        sampling_time: float = 0.01
    ) -> List[Tuple[float, float]]:
        """
        梯形速度プロフィール：加速 → 定速 → 減速

        使用例:
            移動距離: 1000 mm
            最大速度: 500 mm/s
            加速度: 200 mm/s²
            サンプリング時間: 0.01 s

        Args:
            distance: 総移動距離 (mm)
            max_velocity: 最大速度 (mm/s)
            acceleration: 加速度 (mm/s²)
            sampling_time: サンプリング時間 (s)

        Returns:
            [(時刻, 速度), ...] のリスト
        """
        # 加速時間
        t_accel = max_velocity / acceleration
        s_accel = 0.5 * acceleration * t_accel**2

        # 減速時間（対称）
        t_decel = t_accel
        s_decel = s_accel

        # 定速走行距離
        s_const = distance - s_accel - s_decel

        if s_const < 0:
            # 最大速度に到達しない場合
            t_accel = math.sqrt(distance / acceleration)
            max_velocity_actual = acceleration * t_accel
            t_decel = t_accel
            s_accel = 0.5 * acceleration * t_accel**2
            s_const = 0
        else:
            max_velocity_actual = max_velocity
            t_const = s_const / max_velocity_actual

        profile = []
        time = 0.0

        # 加速フェーズ
        while time <= t_accel:
            velocity = acceleration * time
            profile.append((time, velocity))
            time += sampling_time

        # 定速フェーズ
        time_const_start = t_accel
        time_const_end = t_accel + (s_const / max_velocity_actual if s_const > 0 else 0)
        while time < time_const_end:
            profile.append((time, max_velocity_actual))
            time += sampling_time

        # 減速フェーズ
        time_decel_start = time_const_end
        time_decel_end = time_const_end + t_decel
        while time <= time_decel_end:
            velocity = max_velocity_actual - acceleration * (time - time_decel_start)
            velocity = max(0, velocity)  # 負の速度は避ける
            profile.append((time, velocity))
            time += sampling_time

        return profile

    def combine_path_and_velocity(
        self,
        path: List[np.ndarray],
        velocity_profile: List[Tuple[float, float]],
        sampling_time: float = 0.01
    ) -> List[TrajectoryPoint]:
        """
        空間パスと速度プロフィールを統合して軌跡を生成

        Args:
            path: 空間上の位置リスト
            velocity_profile: [(時刻, 速度), ...] のリスト
            sampling_time: サンプリング時間

        Returns:
            TrajectoryPoint のリスト
        """
        # パスの総距離を計算
        distances = [0.0]
        for i in range(1, len(path)):
            dist = np.linalg.norm(path[i] - path[i-1])
            distances.append(distances[-1] + dist)
        total_distance = distances[-1]

        # 速度プロフィールから総時間を取得
        total_time = velocity_profile[-1][0] if velocity_profile else 0

        trajectory = []
        for t, v in velocity_profile:
            # 時刻 t における移動距離を計算
            # 速度プロフィールの積分（数値積分）
            s = 0.0
            for i in range(len(velocity_profile) - 1):
                t_prev, v_prev = velocity_profile[i]
                t_curr, v_curr = velocity_profile[i + 1]
                if t_curr <= t:
                    s += 0.5 * (v_prev + v_curr) * (t_curr - t_prev)
                else:
                    s += 0.5 * (v_prev + v) * (t - t_prev)
                    break

            # 移動距離 s に対応するパス上の位置を補間
            s = min(s, total_distance)  # 上限クリップ
            s_normalized = s / total_distance if total_distance > 0 else 0

            # パスのセグメントを探す
            segment_idx = 0
            for i in range(len(distances) - 1):
                if distances[i] / total_distance <= s_normalized <= distances[i+1] / total_distance:
                    segment_idx = i
                    break

            # セグメント内で線形補間
            if distances[segment_idx + 1] != distances[segment_idx]:
                t_segment = (s - distances[segment_idx]) / (distances[segment_idx + 1] - distances[segment_idx])
            else:
                t_segment = 0
            t_segment = max(0, min(1, t_segment))

            position = path[segment_idx] + t_segment * (path[segment_idx + 1] - path[segment_idx])

            trajectory.append(TrajectoryPoint(
                position=position,
                velocity=v,
                time=t,
                segment_idx=segment_idx
            ))

        return trajectory


def main():
    """メイン実行：ロボット軌跡計画の例"""

    planner = RobotTrajectoryPlanner()

    print("=" * 70)
    print("Robot Trajectory Planning Examples")
    print("=" * 70)

    # Example 1: 直線補間
    print("\n【Example 1】直線補間（Linear Interpolation）")
    print("-" * 70)
    start = np.array([0., 0., 0.])
    end = np.array([1000., 0., 0.])
    linear_path = planner.linear_interpolation(start, end, 11)
    print(f"開始位置: {start}")
    print(f"終了位置: {end}")
    print(f"補間点数: 11")
    print("軌跡上の位置:")
    for i, pos in enumerate(linear_path):
        print(f"  Point {i:2d}: [{pos[0]:7.1f}, {pos[1]:7.1f}, {pos[2]:7.1f}] mm")

    # Example 2: 円弧補間
    print("\n【Example 2】円弧補間（Circular Interpolation）")
    print("-" * 70)
    start = np.array([0., 0., 0.])
    via = np.array([100., 100., 0.])
    end = np.array([200., 0., 0.])
    arc_path = planner.circular_interpolation(start, via, end, 11)
    print(f"開始位置: {start}")
    print(f"経由位置: {via}")
    print(f"終了位置: {end}")
    print(f"補間点数: 11")
    print("円弧上の位置:")
    for i, pos in enumerate(arc_path):
        print(f"  Point {i:2d}: [{pos[0]:7.1f}, {pos[1]:7.1f}, {pos[2]:7.1f}] mm")

    # Example 3: 速度プロフィール
    print("\n【Example 3】梯形速度プロフィール（Trapezoidal Profile）")
    print("-" * 70)
    distance = 1000.0  # mm
    max_velocity = 500.0  # mm/s
    acceleration = 200.0  # mm/s²
    profile = planner.trapezoidal_velocity_profile(distance, max_velocity, acceleration)
    print(f"総移動距離: {distance} mm")
    print(f"最大速度: {max_velocity} mm/s")
    print(f"加速度: {acceleration} mm/s²")
    print(f"サンプル数: {len(profile)}")
    print("速度プロフィール（抜粋）:")
    for i in range(0, len(profile), max(1, len(profile) // 10)):
        t, v = profile[i]
        print(f"  t={t:6.2f}s, v={v:7.2f} mm/s")
    print(f"  ... (最終) t={profile[-1][0]:6.2f}s, v={profile[-1][1]:7.2f} mm/s")

    # Example 4: パス + 速度の統合軌跡
    print("\n【Example 4】統合軌跡（Path + Velocity Profile）")
    print("-" * 70)
    simple_path = planner.linear_interpolation(
        np.array([0., 0., 0.]),
        np.array([1000., 0., 0.]),
        100
    )
    trajectory = planner.combine_path_and_velocity(simple_path, profile)
    print(f"軌跡点数: {len(trajectory)}")
    print("軌跡の抜粋:")
    for i in range(0, len(trajectory), max(1, len(trajectory) // 10)):
        pt = trajectory[i]
        print(f"  t={pt.time:6.2f}s, pos=[{pt.position[0]:7.1f}, {pt.position[1]:7.1f}, {pt.position[2]:7.1f}], v={pt.velocity:7.2f} mm/s")

    print("\n【Learning Insights】")
    print("-" * 70)
    print("""
    1. 直線補間 (Linear):
       - 最もシンプルな軌跡
       - VC ではよく使われるが、実機の加減速に対応できない

    2. 円弧補間 (Circular):
       - ロボットの関節が「コーナーで急激に曲がらない」ようにする
       - 実機での加工品質向上（面圧が均等）
       - 実機のモータ負荷低減

    3. 速度プロフィール:
       - 加速度・最大速度はロボット性能で制限される
       - VC での理論値 vs 実機での実現可能性のギャップがここにある
       - Newton Physics Simulator で実機の加減速特性を反映

    4. 統合軌跡:
       - 空間パス + 時間軸プロフィール = 実行可能な軌跡
       - これが「VC -> 実機」で実際に実行されるもの
       - ここで 0.1mm の精度検証が活きる
    """)


if __name__ == "__main__":
    main()
