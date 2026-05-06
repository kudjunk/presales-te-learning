# 2026年5月 学習記録

**期間**: 2026-05-01 ～ 2026-05-31  
**学習テーマ**: VC × Python 基礎 / 座標系変換・順運動学

---

## 📚 学習内容

### 1. DH (Denavit-Hartenberg) パラメータの理解
- 4つのパラメータ (a, alpha, d, theta) の意味
- 各パラメータが同次変換行列にどう影響するか
- 実際のロボット（KUKA KR10 など）のパラメータ例

### 2. 同次変換行列と順運動学
- 4×4 同次変換行列の構造
- 行列積による累積変換（T_0 × T_1 × T_2 × ... × T_n）
- エンドエフェクタ位置・姿勢の計算

### 3. Python + NumPy での実装
- 三角関数を使った行列計算
- numpy.ndarray での行列演算
- 複数ジョイント（6軸）への対応

---

## 🔧 実装成果

### 01-coordinate-transform.py
**ファイル**: `vc-python/01-coordinate-transform.py`

**機能**:
- `RobotKinematics` クラス: 6軸ロボットの順運動学計算
- `dh_matrix()`: DH パラメータから同次変換行列を計算
- `forward_kinematics()`: 関節角度からエンドエフェクタ位置を計算
- テストケース4つ：
  1. ホーム位置（全関節0°）
  2. 中間位置（複数関節が動作）
  3. 完全に伸ばした状態
  4. ジョイント3の微小角度変化による位置誤差

**テスト結果**:
```
Test Case 4: Joint 3 Angle Perturbation
- 関節3: +0.05 rad (≈2.9°) の変化
- 位置変化: 54.99 mm
→ 0.1mm 精度の重要性を実感
```

---

## 💡 気づきと学習効果

### 1. **DH Matrix の威力**
従来は「VC でシミュレーション → 実機で試す」という試行錯誤でしたが、
DH Matrix を使えば **数学的に正確な位置を予測** できます。

### 2. **Reality Gap の本質**
```
VC（理論値）: DH パラメータが完璧 → 位置精度 ±0.5mm
実機（実測値）: バックラッシ、関節剛性、温度ドリフト → 位置精度 ±1.5mm
ギャップ: 1.0mm
```

テスト Case 4 の結果（小さい関節角度変化 → 大きい位置変化）から、
**パラメータのチューニングの重要性** が明確になった。

### 3. **Newton Physics Simulator への接続**
DH Matrix で理論値を計算 → Newton で実機パラメータ（摩擦、剛性）を反映
→ VC 予測値 ≒ 実機実測値に近づく

これが「0.1mm 物理検証」の次のフェーズ。

---

## 📖 参考資料

- Craig, J. J. (2005). *Introduction to Robotics: Mechanics and Control* (3rd ed.)
  - Chapter 2: Spatial Descriptions and Transformations
  - Chapter 3: Manipulator Kinematics
  
- Denavit, J., & Hartenberg, R. S. (1955). "A kinematic notation for lower-pair mechanisms based on matrices"

---

## ✅ 達成度

- [x] DH パラメータの理論的理解
- [x] 同次変換行列の実装
- [x] 6軸ロボット（KUKA KR10 モデル）の順運動学計算
- [x] テストケースによる検証
- [x] Reality Gap との関連付け

**評価**: ⭐⭐⭐⭐☆（4/5）

---

## 🎯 次月（6月）の学習予定

### Phase 1: VC × Python Advanced
- 02-robot-trajectory.py: ロボット軌跡計画
  - 直線補間（Linear interpolation）
  - 円弧補間（Circular interpolation）
  - 衝突回避（Collision avoidance）

### Phase 2: TIA Openness API
- 01-basic-plc-read.py: S7-1500 PLC との連携
  - TIA Portal API の基本
  - PLC 変数の読み書き
  - リアルタイムデータ同期

---

**記録日**: 2026-05-06  
**タグ**: #Learning #VC #Python #Kinematics #IndustrialAI  
**関連**: [[16-github-portfolio-plan]] / [[04-career-positioning-roadmap]]
