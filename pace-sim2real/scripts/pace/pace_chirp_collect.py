#!/usr/bin/env python3
"""
pace_chirp_collect.py — 真机 chirp 数据采集脚本（带安全预检查）

chirp 围绕当前实际关节角 q_center 小幅摆动，采集前强制执行限位预检查。
任何关节计划轨迹越界 → abort，不允许真机运行。

用法:
  # 仅预检查（不写任何电机命令）
  python scripts/pace/pace_chirp_collect.py --preflight-only

  # 真机采集（默认用当前 encoder 角度作为 chirp 中心）
  python scripts/pace/pace_chirp_collect.py --enable-real-run

  # 打印限位信息
  python scripts/pace/pace_chirp_collect.py --print-limits

  # 自定义安全余量
  python scripts/pace/pace_chirp_collect.py --enable-real-run --safety-margin 0.20
"""

import argparse
import math
import os
import struct
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional, Dict, List, Tuple

import numpy as np
import torch

try:
    import matplotlib.pyplot as plt
    HAS_MPL = True
except ImportError:
    HAS_MPL = False

# ──────────────────────────────────────────────────────────────────────
#  joint order definitions（从 C++ 部署代码和 PACE 配置文件中验证）
# ──────────────────────────────────────────────────────────────────────

# Deployment order: leg-grouped, FL → FR → HL → HR, each (HipX, HipY, Knee)
# 来源: Mydog_integrated_hardware_interface.hpp JOINT_TO_SLAVE_MAP + SAFETY_ENCODER 数组
DEPLOY_JOINT_ORDER = [
    "FL_HipX_joint", "FL_HipY_joint", "FL_Knee_joint",
    "FR_HipX_joint", "FR_HipY_joint", "FR_Knee_joint",
    "HL_HipX_joint", "HL_HipY_joint", "HL_Knee_joint",
    "HR_HipX_joint", "HR_HipY_joint", "HR_Knee_joint",
]

# Isaac/PACE order: type-grouped, all HipX → all HipY → all Knee
# 来源: mydog_pace_env_cfg.py MYDOG_JOINT_ORDER
ISAAC_JOINT_ORDER = [
    "FL_HipX_joint", "FR_HipX_joint", "HL_HipX_joint", "HR_HipX_joint",
    "FL_HipY_joint", "FR_HipY_joint", "HL_HipY_joint", "HR_HipY_joint",
    "FL_Knee_joint", "FR_Knee_joint", "HL_Knee_joint", "HR_Knee_joint",
]

# ──────────────────────────────────────────────────────────────────────
#  编码器 → URDF 转换常量（来自 C++ Mydog_integrated_hardware_interface.hpp）
# ──────────────────────────────────────────────────────────────────────
ENCODER_COUNTS_PER_DEGREE = 4369.0
URDF_RAD_PER_ENCODER_COUNT = (math.pi / 180.0) / ENCODER_COUNTS_PER_DEGREE

# 标定锚点: CALIB_URDF_RAD + CALIB_ENCODER_COUNT
CALIB_URDF_RAD = [
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
]
CALIB_ENCODER_COUNT = [
    -352855, 0, 0, -347850, 0, -6500,
    -351619, 0, 12, -351060, 0, 2950,
]
# 编码器→URDF 方向符号: +1 enc↑→URDF↑, -1 enc↑→URDF↓
JOINT_ENCODER_TO_URDF_SIGN = [
    1, -1, 1, -1, 1, 1,
    1, -1, 1, -1, -1, 1,
]

# ──────────────────────────────────────────────────────────────────────
#  硬件编码器硬限位（来自 C++ SAFETY_ENCODER_MIN/MAX，最高优先级）
# ──────────────────────────────────────────────────────────────────────
SAFETY_ENCODER_MIN = [
    -512000, -252000, 0, -502000, -994000, -6500,
    -505000, -238000, 12, -504000, -178000, 2950,
]
SAFETY_ENCODER_MAX = [
    -1900, 792000, 520800, -1000, 48000, 507800,
    -108, 804000, 515400, -610, 860000, 522500,
]

# ──────────────────────────────────────────────────────────────────────
#  URDF 限位（从实际 URDF 文件提取，左右不对称，最保守）
# ──────────────────────────────────────────────────────────────────────
URDF_JOINT_LOWER_RAD = [
    -0.6, -3.21, 0.0,   # FL HipX, HipY, Knee
    -1.178, -2.67, 0.0,  # FR
    -0.6, -3.21, 0.0,    # HL
    -1.178, -2.67, 0.0,  # HR
]
URDF_JOINT_UPPER_RAD = [
    1.178, 0.96, 2.1,    # FL
    0.6, 1.51, 2.1,      # FR
    1.178, 0.96, 2.1,    # HL
    0.6, 1.51, 2.1,      # HR
]

# C++ 侧的对称化 URDF 限位（更宽，参考用）
CPP_URDF_JOINT_LOWER_RAD = [-1.178, -3.84, 0.0] * 4
CPP_URDF_JOINT_UPPER_RAD = [1.178, 0.26, 2.1] * 4

# 关节 → EtherCAT 从站编号（来自 JOINT_TO_SLAVE_MAP）
# deploy order: FL_HipX→slave1, FL_HipY→slave2, FL_Knee→slave3,
#                FR_HipX→slave12, FR_HipY→slave11, FR_Knee→slave10,
#                HL_HipX→slave6, HL_HipY→slave5, HL_Knee→slave4,
#                HR_HipX→slave8, HR_HipY→slave9, HR_Knee→slave7
JOINT_TO_SLAVE_MAP = [1, 2, 3, 12, 11, 10, 6, 5, 4, 8, 9, 7]

# 编码器计数安全余量（与 C++ CheckEncoderSafetyLimit 中 margin=2000 一致）
ENCODER_COUNT_MARGIN = 2000

# ──────────────────────────────────────────────────────────────────────
#  关节类型默认安全余量
# ──────────────────────────────────────────────────────────────────────
DEFAULT_SAFETY_MARGIN_BY_TYPE = {
    "HipX": 0.10,
    "HipY": 0.15,
    "Knee": 0.15,
}
DEFAULT_SAFETY_MARGIN = 0.15  # 统一默认


def _joint_type(name: str) -> str:
    if "HipX" in name:
        return "HipX"
    elif "HipY" in name:
        return "HipY"
    elif "Knee" in name:
        return "Knee"
    return "Unknown"


# ──────────────────────────────────────────────────────────────────────
#  共享内存读取 (robot_state_shm)
# ──────────────────────────────────────────────────────────────────────

class RobotStateShm:
    """
    读写 robot_state_shm 共享内存（ROBO_CORE 库，pdata 前有 header）。

    ShmRobotDataAll 打包布局 (__attribute__((packed)))，struct 内偏移:
      JointPosition:    0
      JointVelocity:   48
      JointTorque:     96
      ImuRpy:         144
      ImuAcc:         156
      ImuOmega:       168
      joint_cmd[0]:   180  (每个 20 bytes: kp,goal_pos,kd,vel,tau_ff)
      kp_base[3]:     420
      kd_base[3]:     432
      ...

    pdata 偏移自动检测: 搜索 kp_base=910.0 标记 (init_RobotDataAll 写入),
    然后 struct_offset = marker_pos - 420。
    """

    SHM_NAME = "/quardLeg.robot_state_shm"
    KP_BASE_MARKER = 910.0  # init_RobotDataAll 写入的特征值
    KP_BASE_STRUCT_OFFSET = 420  # kp_base 在 struct 内的偏移

    # struct 内偏移
    JOINT_POS_STRUCT_OFF = 0
    JOINT_CMD_STRUCT_OFF = 180
    JOINT_CMD_STRIDE = 20

    def __init__(self, shm_name: Optional[str] = None, writable: bool = False):
        self._shm_name = shm_name or self.SHM_NAME
        self._writable = writable
        self._available = False
        self._struct_offset = 0  # pdata 在文件中的偏移

    def open(self) -> bool:
        import mmap as _mmap
        shm_path = f"/dev/shm{self._shm_name}"
        access = _mmap.ACCESS_WRITE if self._writable else _mmap.ACCESS_READ

        try:
            if not os.path.exists(shm_path):
                return False
            mode = os.O_RDWR if self._writable else os.O_RDONLY
            self._fd = os.open(shm_path, mode)
            size = os.fstat(self._fd).st_size
            self._map = _mmap.mmap(self._fd, size, access=access)
            self._available = True
        except Exception:
            return False

        # 自动检测 pdata 偏移: 搜索 kp_base=910.0 标记
        self._struct_offset = self._detect_struct_offset()
        if self._struct_offset < 0:
            self._available = False
            self.close()
            print(f"[ERROR] 无法在 {self._shm_name} 中找到 kp_base 标记，SHM 可能未正确初始化")
            return False

        return True

    def _detect_struct_offset(self) -> int:
        """搜索 kp_base=910.0 来确定 ShmRobotDataAll 在文件中的偏移"""
        target = struct.pack("f", self.KP_BASE_MARKER)
        size = len(self._map)
        for off in range(0, size - 4, 4):
            if self._map[off:off+4] == target:
                return off - self.KP_BASE_STRUCT_OFFSET
        return -1

    @property
    def is_available(self) -> bool:
        return self._available

    def _file_offset(self, struct_off: int) -> int:
        return self._struct_offset + struct_off

    # ── 读取 ──

    def read_joint_pos(self) -> Optional[np.ndarray]:
        """读取 12 个 joint_pos (deployment order, URDF rad)."""
        if not self._available:
            return None
        try:
            off = self._file_offset(self.JOINT_POS_STRUCT_OFF)
            data = self._map[off:off + 48]
            return np.frombuffer(data, dtype=np.float32).copy()
        except Exception:
            return None

    # ── 写入 joint_cmd（deployment order） ──

    def write_joint_cmd(self, deploy_idx: int, kp: float, goal_pos: float,
                        kd: float = 0.0, goal_vel: float = 0.0, tau_ff: float = 0.0):
        """写入单个关节的 joint_cmd 到共享内存 (deployment order index).

        C++ ShmRobotDataAll 中 joint_cmd 和 JointPosition 使用相同的 C++ 关节顺序
        (deployment order: FL_HipX=0, FL_HipY=1, ..., HR_Knee=11)。
        从站映射由 C++ 硬件接口内部 GetMotorIndexFromJoint() 完成，不体现在 SHM 层面。
        """
        if not self._available or not self._writable:
            return
        base = self._file_offset(self.JOINT_CMD_STRUCT_OFF) + deploy_idx * self.JOINT_CMD_STRIDE
        self._map[base + 0:base + 4] = struct.pack("f", kp)
        self._map[base + 4:base + 8] = struct.pack("f", goal_pos)
        self._map[base + 8:base + 12] = struct.pack("f", kd)
        self._map[base + 12:base + 16] = struct.pack("f", goal_vel)
        self._map[base + 16:base + 20] = struct.pack("f", tau_ff)

    def write_all_joint_cmds(self, goal_pos_deploy: np.ndarray, kp: float, kd: float):
        """批量写入 12 个关节的 goal_joint_pos (deployment order)，kp/kd 相同。"""
        for di in range(12):
            self.write_joint_cmd(di, kp=kp, goal_pos=float(goal_pos_deploy[di]), kd=kd)

    def close(self):
        if self._map is not None:
            self._map.close()
        if self._fd is not None:
            os.close(self._fd)
        self._available = False


# 全局共享内存读取器（用于外部注入，如测试/仿真模式）
_g_shm: Optional[RobotStateShm] = None


def get_shm(shm_name: str = "/quardLeg.robot_state_shm") -> RobotStateShm:
    global _g_shm
    if _g_shm is None or _g_shm._shm_name != shm_name:
        _g_shm = RobotStateShm(shm_name=shm_name)
        if not _g_shm.open():
            print(f"[WARN] 无法打开共享内存 {shm_name}。")
    return _g_shm


def get_shm_writer(shm_name: str = "/quardLeg.robot_state_shm") -> RobotStateShm:
    global _g_shm
    # 每次创建新实例，确保可写（避免复用旧的只读实例）
    if _g_shm is not None:
        _g_shm.close()
    _g_shm = RobotStateShm(shm_name=shm_name, writable=True)
    if not _g_shm.open():
        print(f"[WARN] 无法以读写模式打开共享内存 {shm_name}。")
    return _g_shm


def list_available_shm() -> List[str]:
    """列出 /dev/shm/ 下存在的共享内存文件"""
    import glob
    return sorted([os.path.basename(p) for p in glob.glob("/dev/shm/*")])


# ──────────────────────────────────────────────────────────────────────
#  q_center 提供者接口（可插拔）
# ──────────────────────────────────────────────────────────────────────

def read_current_q_center_from_shm(shm_name: str = "/robot_state_shm") -> Optional[np.ndarray]:
    """从共享内存读取当前 12 个关节角 (deployment order, URDF rad)."""
    shm = get_shm(shm_name)
    return shm.read_joint_pos()


# ──────────────────────────────────────────────────────────────────────
#  限位计算工具
# ──────────────────────────────────────────────────────────────────────

def encoder_to_urdf_rad(joint_idx: int, counts: int) -> float:
    """编码器计数 → URDF 弧度（使用真机标定锚点）"""
    if joint_idx < 0 or joint_idx >= 12:
        return float(counts) * URDF_RAD_PER_ENCODER_COUNT
    sign = JOINT_ENCODER_TO_URDF_SIGN[joint_idx]
    return CALIB_URDF_RAD[joint_idx] + sign * (counts - CALIB_ENCODER_COUNT[joint_idx]) * URDF_RAD_PER_ENCODER_COUNT


def encoder_limits_to_urdf_rad() -> Tuple[np.ndarray, np.ndarray]:
    """将 SAFETY_ENCODER_MIN/MAX 转换为 URDF 弧度（deployment order）。

    sign=-1 的关节: enc_min → URDF 上限, enc_max → URDF 下限（因为编码器增大 URDF 减小）。
    返回的 lower/upper 始终满足 lower < upper。
    """
    q_min_enc = np.array([encoder_to_urdf_rad(i, SAFETY_ENCODER_MIN[i]) for i in range(12)])
    q_max_enc = np.array([encoder_to_urdf_rad(i, SAFETY_ENCODER_MAX[i]) for i in range(12)])
    lo = np.minimum(q_min_enc, q_max_enc)
    hi = np.maximum(q_min_enc, q_max_enc)
    return lo, hi


def urdf_to_encoder_counts(joint_idx: int, q_urdf: float) -> float:
    """URDF 弧度 → 编码器计数（逆标定公式）。

    正向: q = C + S * (counts - E) * R
    逆向: counts = E + S * (q - C) / R
    其中 S = JOINT_ENCODER_TO_URDF_SIGN (S²=1, 所以 1/S = S)
    """
    if joint_idx < 0 or joint_idx >= 12:
        return 0.0
    sign = JOINT_ENCODER_TO_URDF_SIGN[joint_idx]
    return CALIB_ENCODER_COUNT[joint_idx] + sign * (q_urdf - CALIB_URDF_RAD[joint_idx]) / URDF_RAD_PER_ENCODER_COUNT


def get_conservative_lower_rad(joint_idx: int) -> float:
    """取最保守的下限（URDF 文件限位 vs C++ 对称化限位）"""
    urdf_lo = URDF_JOINT_LOWER_RAD[joint_idx]
    cpp_lo = CPP_URDF_JOINT_LOWER_RAD[joint_idx]
    return max(urdf_lo, cpp_lo)  # 更大的下限更保守


def get_conservative_upper_rad(joint_idx: int) -> float:
    """取最保守的上限（URDF 文件限位 vs C++ 对称化限位）"""
    urdf_hi = URDF_JOINT_UPPER_RAD[joint_idx]
    cpp_hi = CPP_URDF_JOINT_UPPER_RAD[joint_idx]
    return min(urdf_hi, cpp_hi)  # 更小的上限更保守


# ──────────────────────────────────────────────────────────────────────
#  joint order mapping
# ──────────────────────────────────────────────────────────────────────

def build_deploy_to_isaac_map() -> np.ndarray:
    """返回 deploy_index → isaac_index 的映射数组"""
    mapping = np.zeros(12, dtype=int)
    for di, name in enumerate(DEPLOY_JOINT_ORDER):
        mapping[di] = ISAAC_JOINT_ORDER.index(name)
    return mapping


def build_isaac_to_deploy_map() -> np.ndarray:
    """返回 isaac_index → deploy_index 的映射数组"""
    mapping = np.zeros(12, dtype=int)
    for ii, name in enumerate(ISAAC_JOINT_ORDER):
        mapping[ii] = DEPLOY_JOINT_ORDER.index(name)
    return mapping


# ──────────────────────────────────────────────────────────────────────
#  preflight check
# ──────────────────────────────────────────────────────────────────────

@dataclass
class PreflightResult:
    passed: bool
    q_center_deploy: np.ndarray  # deployment order, rad
    q_center_isaac: np.ndarray   # isaac order, rad
    amplitude_isaac: np.ndarray  # isaac order, rad
    planned_min_isaac: np.ndarray
    planned_max_isaac: np.ndarray
    planned_min_enc_deploy: np.ndarray  # 计划范围 → encoder counts (deploy order)
    planned_max_enc_deploy: np.ndarray
    hardware_lower_deploy: np.ndarray
    hardware_upper_deploy: np.ndarray
    hardware_lower_isaac: np.ndarray
    hardware_upper_isaac: np.ndarray
    urdf_lower_deploy: np.ndarray
    urdf_upper_deploy: np.ndarray
    urdf_lower_isaac: np.ndarray
    urdf_upper_isaac: np.ndarray
    safety_margin_rad: float
    encoder_count_margin: int
    per_joint_pass: List[bool]
    per_joint_notes: List[str]
    limit_source_files: List[str]


def run_preflight(
    q_center_deploy: np.ndarray,
    amplitude_isaac: np.ndarray,
    safety_margin: float,
    strict: bool = True,
) -> PreflightResult:
    """
    执行限位预检查。检查顺序与 C++ 部署代码一致:

      1. 编码器计数硬限位 (最高优先级) — SAFETY_ENCODER_MIN/MAX
      2. URDF 关节角限位 (第二优先级) — dog_4.3.urdf <limit>

    计划轨迹在 URDF rad 空间生成，先转为 encoder counts 做编码器限位检查，
    再在 URDF rad 空间做关节角限位检查。
    """
    deploy_to_isaac = build_deploy_to_isaac_map()
    isaac_to_deploy = build_isaac_to_deploy_map()

    # q_center 转换到 isaac order
    q_center_isaac = q_center_deploy[isaac_to_deploy]

    # 计划范围 (isaac order, URDF rad)
    planned_min_isaac = q_center_isaac - amplitude_isaac
    planned_max_isaac = q_center_isaac + amplitude_isaac

    # 计划范围 (deploy order, URDF rad)
    planned_min_deploy = planned_min_isaac[deploy_to_isaac]
    planned_max_deploy = planned_max_isaac[deploy_to_isaac]

    # 计划范围 → 编码器计数 (deploy order)
    planned_min_enc = np.array([
        urdf_to_encoder_counts(i, planned_min_deploy[i]) for i in range(12)
    ])
    planned_max_enc = np.array([
        urdf_to_encoder_counts(i, planned_max_deploy[i]) for i in range(12)
    ])

    # 安全编码器限位 (deploy order)
    enc_min = np.array(SAFETY_ENCODER_MIN, dtype=np.float64)
    enc_max = np.array(SAFETY_ENCODER_MAX, dtype=np.float64)

    # 硬件编码器限位 → URDF rad (deploy order)
    hw_lo_deploy, hw_hi_deploy = encoder_limits_to_urdf_rad()

    # 保守 URDF 限位 (deploy order)
    urdf_lo_deploy = np.array([get_conservative_lower_rad(i) for i in range(12)])
    urdf_hi_deploy = np.array([get_conservative_upper_rad(i) for i in range(12)])

    # 转换到 isaac order
    hw_lo_isaac = hw_lo_deploy[isaac_to_deploy]
    hw_hi_isaac = hw_hi_deploy[isaac_to_deploy]
    urdf_lo_isaac = urdf_lo_deploy[isaac_to_deploy]
    urdf_hi_isaac = urdf_hi_deploy[isaac_to_deploy]

    # ── 逐关节检查 (deploy order) ──
    # 优先级 1: 编码器计数硬限位 (与 C++ CheckEncoderSafetyLimit 一致)
    # 优先级 2: URDF 关节角限位 (与 C++ CheckPositionLimitAndTorque 一致)
    per_joint_pass = []
    per_joint_notes = []
    for i in range(12):
        name = DEPLOY_JOINT_ORDER[i]
        jt = _joint_type(name)

        # --- 优先级 1: 编码器计数限位 ---
        enc_plan_min = planned_min_enc[i]
        enc_plan_max = planned_max_enc[i]
        enc_lo = enc_min[i] + ENCODER_COUNT_MARGIN
        enc_hi = enc_max[i] - ENCODER_COUNT_MARGIN

        if enc_plan_min < enc_lo:
            per_joint_pass.append(False)
            per_joint_notes.append(
                f"ENC: plan_min={enc_plan_min:.0f} < SAFETY_MIN+margin={enc_lo:.0f} "
                f"(SAFETY_MIN={SAFETY_ENCODER_MIN[i]}) [{jt}]"
            )
            continue
        if enc_plan_max > enc_hi:
            per_joint_pass.append(False)
            per_joint_notes.append(
                f"ENC: plan_max={enc_plan_max:.0f} > SAFETY_MAX-margin={enc_hi:.0f} "
                f"(SAFETY_MAX={SAFETY_ENCODER_MAX[i]}) [{jt}]"
            )
            continue

        # --- 优先级 2: URDF 关节角限位 ---
        pm = planned_min_deploy[i]
        pM = planned_max_deploy[i]
        lo_urdf = max(hw_lo_deploy[i], urdf_lo_deploy[i]) + safety_margin
        hi_urdf = min(hw_hi_deploy[i], urdf_hi_deploy[i]) - safety_margin

        if pm < lo_urdf:
            per_joint_pass.append(False)
            per_joint_notes.append(
                f"URDF: plan_min={pm:.4f} < limit+safety={lo_urdf:.4f} [{jt}]"
            )
            continue
        if pM > hi_urdf:
            per_joint_pass.append(False)
            per_joint_notes.append(
                f"URDF: plan_max={pM:.4f} > limit-safety={hi_urdf:.4f} [{jt}]"
            )
            continue

        per_joint_pass.append(True)
        per_joint_notes.append("OK")

    passed = all(per_joint_pass) if strict else True

    limit_sources = [
        "Mydog_integrated_hardware_interface.hpp:SAFETY_ENCODER_MIN/MAX (编码器计数硬限位, 最高优先级)",
        "Mydog_integrated_hardware_interface.hpp:JOINT_TO_SLAVE_MAP (关节→EtherCAT从站映射)",
        "Mydog_integrated_hardware_interface.hpp:JOINT_ENCODER_TO_URDF_SIGN (编码器→URDF方向符号)",
        "dog_4.3.urdf <limit lower=... upper=...> (URDF关节角限位, 第二优先级)",
        "mydog_pace_env_cfg.py:MYDOG_JOINT_ORDER (Isaac/PACE order)",
    ]

    return PreflightResult(
        passed=passed,
        q_center_deploy=q_center_deploy,
        q_center_isaac=q_center_isaac,
        amplitude_isaac=amplitude_isaac,
        planned_min_isaac=planned_min_isaac,
        planned_max_isaac=planned_max_isaac,
        planned_min_enc_deploy=planned_min_enc,
        planned_max_enc_deploy=planned_max_enc,
        hardware_lower_deploy=hw_lo_deploy,
        hardware_upper_deploy=hw_hi_deploy,
        hardware_lower_isaac=hw_lo_isaac,
        hardware_upper_isaac=hw_hi_isaac,
        urdf_lower_deploy=urdf_lo_deploy,
        urdf_upper_deploy=urdf_hi_deploy,
        urdf_lower_isaac=urdf_lo_isaac,
        urdf_upper_isaac=urdf_hi_isaac,
        safety_margin_rad=safety_margin,
        encoder_count_margin=ENCODER_COUNT_MARGIN,
        per_joint_pass=per_joint_pass,
        per_joint_notes=per_joint_notes,
        limit_source_files=limit_sources,
    )


def print_preflight_table(result: PreflightResult):
    """打印预检查结果表格（编码器计数 + URDF rad 双层检查）"""
    deploy_to_isaac = build_deploy_to_isaac_map()

    print()
    print("=" * 180)
    print("  PREFLIGHT CHECK — 真机 chirp 安全预检查")
    print("  检查顺序: [1] 编码器计数硬限位 (最高优先级) → [2] URDF 关节角限位")
    print("=" * 180)

    # 编码器计数检查表格
    header_enc = (
        f"{'idx':>3s}  {'joint':<16s}  {'slave':>5s}  {'sign':>4s}  "
        f"{'plan_enc_min':>12s}  {'plan_enc_max':>12s}  "
        f"{'SAFETY_MIN':>10s}  {'SAFETY_MAX':>10s}  "
        f"{'margin':>6s}  {'OK?':>4s}"
    )
    print(header_enc)
    print("-" * 180)

    for di in range(12):
        name = DEPLOY_JOINT_ORDER[di]
        slave = JOINT_TO_SLAVE_MAP[di]
        sign = JOINT_ENCODER_TO_URDF_SIGN[di]
        pem = result.planned_min_enc_deploy[di]
        peM = result.planned_max_enc_deploy[di]
        smin = SAFETY_ENCODER_MIN[di]
        smax = SAFETY_ENCODER_MAX[di]

        # 判断编码器检查是否通过
        enc_pass = (pem >= smin + ENCODER_COUNT_MARGIN and peM <= smax - ENCODER_COUNT_MARGIN)
        ok = "PASS" if enc_pass else "FAIL"

        print(
            f"{di:3d}  {name:<16s}  {slave:5d}  {sign:+4d}  "
            f"{pem:12.0f}  {peM:12.0f}  "
            f"{smin:10d}  {smax:10d}  "
            f"{ENCODER_COUNT_MARGIN:6d}  {ok:>4s}"
        )

    print("-" * 180)

    # URDF rad 检查表格
    print()
    print(f"{'idx':>3s}  {'joint':<16s}  {'q_center':>8s}  {'ampl':>6s}  "
          f"{'plan_min':>8s}  {'plan_max':>8s}  "
          f"{'urdf_lo':>8s}  {'urdf_hi':>8s}  "
          f"{'eff_lo':>8s}  {'eff_hi':>8s}  "
          f"{'margin':>6s}  {'OK?':>4s}")
    print("-" * 120)

    for di in range(12):
        name = DEPLOY_JOINT_ORDER[di]
        ii = deploy_to_isaac[di]
        qc = result.q_center_isaac[ii]
        amp = result.amplitude_isaac[ii]
        pm = result.planned_min_isaac[ii]
        pM = result.planned_max_isaac[ii]
        ulo = result.urdf_lower_isaac[ii]
        uhi = result.urdf_upper_isaac[ii]
        hw_lo = result.hardware_lower_isaac[ii]
        hw_hi = result.hardware_upper_isaac[ii]
        eff_lo = max(hw_lo, ulo)
        eff_hi = min(hw_hi, uhi)
        ok = "PASS" if result.per_joint_pass[di] else "FAIL"

        print(
            f"{di:3d}  {name:<16s}  {qc:8.4f}  {amp:6.4f}  "
            f"{pm:8.4f}  {pM:8.4f}  "
            f"{ulo:8.4f}  {uhi:8.4f}  "
            f"{eff_lo:8.4f}  {eff_hi:8.4f}  "
            f"{result.safety_margin_rad:6.4f}  {ok:>4s}"
        )

    print("-" * 120)

    # 不通过的关节详情
    failed = [(i, result.per_joint_notes[i]) for i in range(12) if not result.per_joint_pass[i]]
    if failed:
        print()
        for i, note in failed:
            print(f"  [{DEPLOY_JOINT_ORDER[i]}] {note}")

    print()
    if result.passed:
        print("  RESULT: ALL JOINTS PASSED — 编码器硬限位 + URDF 限位均通过，可以开始采集")
    else:
        failed_joints = [DEPLOY_JOINT_ORDER[i] for i, _ in failed]
        print(f"  RESULT: FAILED — 以下关节不通过: {failed_joints}")
        print("  → ABORT. 不允许真机运行。请减小 amplitude 或调整初始姿态。")
    print("=" * 180)
    print()


# ──────────────────────────────────────────────────────────────────────
#  命令行参数
# ──────────────────────────────────────────────────────────────────────

def build_argparser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="真机 chirp 数据采集（带安全预检查）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )

    # 模式
    mode = p.add_argument_group("运行模式")
    mode.add_argument("--preflight-only", action="store_true",
                      help="只执行预检查（读取当前姿态和限位），不写任何电机命令")
    mode.add_argument("--enable-real-run", action="store_true",
                      help="真机运行 chirp 采集（默认启用 --use-current-pose-as-center 和 --strict-limits）")
    mode.add_argument("--print-limits", action="store_true",
                      help="打印 12 个关节真实限位和顺序")
    mode.add_argument("--simulation", action="store_true",
                      help="仿真模式: 使用 Isaac Lab 仿真器而非真机")

    # chirp 参数
    chirp = p.add_argument_group("chirp 参数")
    chirp.add_argument("--task", type=str, default="Isaac-Pace-MyDog-v0",
                       help="任务名称 (simulation mode)")
    chirp.add_argument("--num-envs", type=int, default=1,
                       help="并行环境数 (simulation mode)")
    chirp.add_argument("--min-frequency", type=float, default=0.1,
                       help="chirp 最小频率 (Hz)")
    chirp.add_argument("--max-frequency", type=float, default=10.0,
                       help="chirp 最大频率 (Hz)")
    chirp.add_argument("--duration", type=float, default=20.0,
                       help="chirp 持续时间 (s)")

    # 安全参数
    safety = p.add_argument_group("安全参数")
    safety.add_argument("--safety-margin", type=float, default=None,
                        help="限位安全余量 (rad)，默认 0.15")
    safety.add_argument("--use-current-pose-as-center", action="store_true", default=True,
                        help="使用当前 encoder 角度作为 q_center (真机默认启用)")
    safety.add_argument("--strict-limits", action="store_true", default=True,
                        help="任何关节越界立即 abort (真机默认启用)")
    safety.add_argument("--q-center-file", type=str, default=None,
                        help="从 JSON 文件读取 q_center (deploy order, 12 floats in rad)")
    safety.add_argument("--amplitude", type=float, default=0.3,
                        help="chirp 振幅 (rad), 默认 0.3")

    # PD 增益（真机模式写入 joint_cmd）
    pd = p.add_argument_group("PD 增益 & 采集参数（真机模式）")
    pd.add_argument("--kp", type=float, default=80.0,
                    help="位置增益 Kp (Nm/rad), 默认 80")
    pd.add_argument("--kd", type=float, default=2.0,
                    help="速度增益 Kd (Nm·s/rad), 默认 2.0")
    pd.add_argument("--kp-group", type=str, default=None,
                    help="预设 Kp 分组: kp_80/kp_120/kp_200/kp_400，自动设置 --kp 和 data 子目录")
    pd.add_argument("--control-dt", type=float, default=0.0025,
                    help="控制周期 (s), 默认 0.0025 (400Hz)")
    pd.add_argument("--shm-name", type=str, default="/quardLeg.robot_state_shm",
                    help="共享内存名称, 默认 /quardLeg.robot_state_shm")

    # Isaac Lab 参数
    isaac = p.add_argument_group("Isaac Lab (simulation mode)")
    isaac.add_argument("--device", type=str, default=None,
                       help="设备: cpu, cuda, cuda:N")
    isaac.add_argument("--headless", action="store_true",
                       help="无头模式")

    return p


# ──────────────────────────────────────────────────────────────────────
#  联合顺序映射表打印
# ──────────────────────────────────────────────────────────────────────

def print_joint_order_mapping():
    """打印 deploy ↔ isaac 映射表"""
    d2i = build_deploy_to_isaac_map()
    i2d = build_isaac_to_deploy_map()

    print()
    print("=" * 100)
    print("  JOINT ORDER MAPPING")
    print("=" * 100)
    print(f"{'deploy_idx':>10s}  {'deploy_name':<18s}  →  {'isaac_idx':>9s}  {'isaac_name':<18s}")
    print("-" * 100)
    for di in range(12):
        ii = d2i[di]
        print(f"{di:10d}  {DEPLOY_JOINT_ORDER[di]:<18s}  →  {ii:9d}  {ISAAC_JOINT_ORDER[ii]:<18s}")
    print("-" * 100)
    print()


def print_limits():
    """打印 12 个关节的完整限位和映射链"""
    hw_lo, hw_hi = encoder_limits_to_urdf_rad()

    print()
    print("=" * 160)
    print("  完整映射链: 关节 → 从站 → 编码器限位 → URDF 弧度限位")
    print("=" * 160)

    # 编码器计数限位表
    header_enc = (
        f"{'idx':>3s}  {'joint':<16s}  {'slave':>5s}  {'sign':>4s}  "
        f"{'calib_enc':>10s}  {'calib_urdf':>9s}  "
        f"{'SAFETY_MIN':>10s}  {'SAFETY_MAX':>10s}  "
        f"{'margin':>6s}"
    )
    print(header_enc)
    print("-" * 160)
    for i in range(12):
        name = DEPLOY_JOINT_ORDER[i]
        slave = JOINT_TO_SLAVE_MAP[i]
        sign = JOINT_ENCODER_TO_URDF_SIGN[i]
        print(
            f"{i:3d}  {name:<16s}  {slave:5d}  {sign:+4d}  "
            f"{CALIB_ENCODER_COUNT[i]:10d}  {CALIB_URDF_RAD[i]:9.2f}  "
            f"{SAFETY_ENCODER_MIN[i]:10d}  {SAFETY_ENCODER_MAX[i]:10d}  "
            f"{ENCODER_COUNT_MARGIN:6d}"
        )
    print("-" * 160)

    # URDF rad 限位表
    print()
    header_rad = (
        f"{'idx':>3s}  {'joint':<16s}  "
        f"{'enc_lo→rad':>10s}  {'enc_hi→rad':>10s}  "
        f"{'urdf_lo':>10s}  {'urdf_hi':>10s}  "
        f"{'eff_lo':>10s}  {'eff_hi':>10s}"
    )
    print(header_rad)
    print("-" * 120)
    for i in range(12):
        name = DEPLOY_JOINT_ORDER[i]
        urdf_lo = get_conservative_lower_rad(i)
        urdf_hi = get_conservative_upper_rad(i)
        eff_lo = max(hw_lo[i], urdf_lo)
        eff_hi = min(hw_hi[i], urdf_hi)
        print(
            f"{i:3d}  {name:<16s}  "
            f"{hw_lo[i]:10.4f}  {hw_hi[i]:10.4f}  "
            f"{urdf_lo:10.4f}  {urdf_hi:10.4f}  "
            f"{eff_lo:10.4f}  {eff_hi:10.4f}"
        )
    print("-" * 120)

    # 转换公式
    print()
    print("  编码器→URDF 转换:")
    print(f"    URDF_RAD_PER_ENCODER_COUNT = (π/180°) / {ENCODER_COUNTS_PER_DEGREE:.0f} = {URDF_RAD_PER_ENCODER_COUNT:.6e} rad/count")
    print(f"    q_urdf = CALIB_URDF_RAD + SIGN * (counts - CALIB_ENCODER) * RAD_PER_COUNT")
    print(f"    counts = CALIB_ENCODER + SIGN * (q_urdf - CALIB_URDF_RAD) / RAD_PER_COUNT")
    print()
    print("  enc_lo→rad / enc_hi→rad: SAFETY_ENCODER_MIN/MAX 转换为 URDF rad")
    print("  urdf_lo / urdf_hi: URDF 文件限位（左右不对称）")
    print("  eff_lo / eff_hi: 有效限位 (URDF 检查用)")
    print("  sign: +1=编码器↑→URDF↑, -1=编码器↑→URDF↓")
    print("  检查优先级: [1] 编码器计数 SAFETY_MIN/MAX (最高) → [2] URDF 关节角 effective limits")
    print("=" * 160)
    print()


# ──────────────────────────────────────────────────────────────────────
#  chirp 轨迹生成（围绕 q_center）
# ──────────────────────────────────────────────────────────────────────

def generate_chirp_trajectory(
    q_center_isaac: np.ndarray,
    amplitude_isaac: np.ndarray,
    duration: float,
    sample_rate: float,
    min_freq: float,
    max_freq: float,
    device: str = "cpu",
    zoh_rate: Optional[float] = None,
) -> Tuple[torch.Tensor, torch.Tensor]:
    """
    生成围绕 q_center 的 chirp 轨迹 (isaac order).

    q_des(t) = q_center + chirp_offset(t)
    chirp_offset(t) = sin(phase(t)) * amplitude

    zoh_rate: 若指定 (Hz)，对 smooth chirp 做零阶保持展开。
        例如 zoh_rate=50 → 每 400/50=8 步重复相同值，
        模拟 C++ SetJointCommand 50Hz 读共享内存的 stair-step 效果。
        展开后的 400Hz 轨迹记录真实系统输入，消除 fit.py 回放时的输入不一致。

    Returns:
        trajectory: (num_steps, 12) 目标关节角 (isaac order, rad)
        time: (num_steps,) 时间轴
    """
    num_steps = int(duration * sample_rate)
    t = torch.linspace(0, duration, steps=num_steps, device=device)
    f0 = min_freq
    f1 = max_freq
    phase = 2 * math.pi * (f0 * t + ((f1 - f0) / (2 * duration)) * t ** 2)
    chirp_signal = torch.sin(phase)  # (num_steps,)

    # ZOH: 按 stride 展开，模拟 C++ 50Hz 读共享内存的 stair-step
    if zoh_rate is not None and zoh_rate > 0:
        stride = int(sample_rate / zoh_rate)
        if stride > 1:
            # 对原始 smooth chirp 做 ZOH：每个 block 取 block 起始点的值
            smooth = chirp_signal.clone()
            for i in range(0, num_steps, stride):
                end = min(i + stride, num_steps)
                chirp_signal[i:end] = smooth[i]

    trajectory = torch.zeros((num_steps, 12), device=device)
    amp_t = torch.tensor(amplitude_isaac, device=device)
    qc_t = torch.tensor(q_center_isaac, device=device)
    for j in range(12):
        trajectory[:, j] = qc_t[j] + chirp_signal * amp_t[j]

    return trajectory, t


# ──────────────────────────────────────────────────────────────────────
#  强提示
# ──────────────────────────────────────────────────────────────────────

REAL_RUN_WARNING = """
╔══════════════════════════════════════════════════════════════════════════════╗
║                     ⚠️  真机运行前安全检查  ⚠️                            ║
║                                                                              ║
║  必须确认以下安全条件：                                                      ║
║  ✓ 机器人必须悬空，四足不能接触地面、支架、身体、线缆                        ║
║  ✓ 当前姿态必须接近正常工作区                                                ║
║  ✓ 膝盖不能接近机械伸直极限 (min > 0.05 rad from 0, max < 2.0 rad)          ║
║  ✓ 若 planned_min/planned_max 触碰任意限位，必须重新摆初始姿态或减小 amplitude║
║  ✓ 所有 12 个关节 preflight check 必须通过                                   ║
║  ✓ 紧急停止按钮可用                                                          ║
║                                                                              ║
╚══════════════════════════════════════════════════════════════════════════════╝
"""


def print_real_run_warning():
    print(REAL_RUN_WARNING)


# ──────────────────────────────────────────────────────────────────────
#  metadata 构建
# ──────────────────────────────────────────────────────────────────────

def _compute_safe_amplitude(q_center_deploy: np.ndarray, requested_amp: float,
                            safety_margin: float) -> np.ndarray:
    """为每个关节计算最大安全振幅 (isaac order)，不超过请求值。

    HipX 可能因重力挂在下限位附近，自动裁剪振幅。"""
    deploy_to_isaac = build_deploy_to_isaac_map()
    isaac_to_deploy = build_isaac_to_deploy_map()

    q_center_isaac = q_center_deploy[isaac_to_deploy]
    amplitude = np.full(12, requested_amp, dtype=np.float64)

    hw_lo_dep, hw_hi_dep = encoder_limits_to_urdf_rad()
    urdf_lo_dep = np.array([get_conservative_lower_rad(i) for i in range(12)])
    urdf_hi_dep = np.array([get_conservative_upper_rad(i) for i in range(12)])

    eff_lo = np.maximum(hw_lo_dep, urdf_lo_dep)
    eff_hi = np.minimum(hw_hi_dep, urdf_hi_dep)

    for di in range(12):
        name = DEPLOY_JOINT_ORDER[di]
        ii = deploy_to_isaac[di]
        qc = q_center_isaac[ii]
        lo_safe = eff_lo[di] + safety_margin
        hi_safe = eff_hi[di] - safety_margin
        max_amp = min(qc - lo_safe, hi_safe - qc)
        if max_amp < amplitude[ii]:
            amplitude[ii] = max(0.05, max_amp)
            if amplitude[ii] < requested_amp:
                print(f"  [INFO] {name}: amplitude {requested_amp}→{amplitude[ii]:.2f} "
                      f"(q_center={qc:.3f}, safe_range=[{lo_safe:.3f}, {hi_safe:.3f}])")

    return amplitude


def _print_knee_warnings(result: PreflightResult):
    deploy_to_isaac = build_deploy_to_isaac_map()
    for di in range(12):
        name = DEPLOY_JOINT_ORDER[di]
        if "Knee" in name:
            ii = deploy_to_isaac[di]
            pm = result.planned_min_isaac[ii]
            pM = result.planned_max_isaac[ii]
            if pm < 0.05:
                print(f"  [WARN] {name}: plan_min={pm:.4f} 接近膝盖伸直极限 0.0 rad!")
            if pM > 2.0:
                print(f"  [WARN] {name}: plan_max={pM:.4f} 超过 2.0 rad 安全上限!")


def build_metadata(result: PreflightResult, args: argparse.Namespace) -> dict:
    deploy_to_isaac = build_deploy_to_isaac_map()

    return {
        "q_center_deploy_order": result.q_center_deploy.tolist(),
        "q_center_isaac_order": result.q_center_isaac.tolist(),
        "amplitude_isaac_order": result.amplitude_isaac.tolist(),
        "hardware_limits_deploy_order": {
            "lower": result.hardware_lower_deploy.tolist(),
            "upper": result.hardware_upper_deploy.tolist(),
        },
        "hardware_limits_isaac_order": {
            "lower": result.hardware_lower_isaac.tolist(),
            "upper": result.hardware_upper_isaac.tolist(),
        },
        "urdf_limits_deploy_order": {
            "lower": result.urdf_lower_deploy.tolist(),
            "upper": result.urdf_upper_deploy.tolist(),
        },
        "urdf_limits_isaac_order": {
            "lower": result.urdf_lower_isaac.tolist(),
            "upper": result.urdf_upper_isaac.tolist(),
        },
        "safety_margin": result.safety_margin_rad,
        "planned_min_deploy_order": result.planned_min_isaac[build_deploy_to_isaac_map()].tolist(),
        "planned_max_deploy_order": result.planned_max_isaac[build_deploy_to_isaac_map()].tolist(),
        "planned_min_isaac_order": result.planned_min_isaac.tolist(),
        "planned_max_isaac_order": result.planned_max_isaac.tolist(),
        "preflight_passed": result.passed,
        "limit_source_files": result.limit_source_files,
        "joint_order_mapping": {
            "deploy_order": DEPLOY_JOINT_ORDER,
            "isaac_order": ISAAC_JOINT_ORDER,
            "deploy_to_isaac": deploy_to_isaac.tolist(),
        },
        "chirp_params": {
            "min_frequency_hz": args.min_frequency,
            "max_frequency_hz": args.max_frequency,
            "duration_s": args.duration,
        },
    }


# ──────────────────────────────────────────────────────────────────────
#  main
# ──────────────────────────────────────────────────────────────────────

def main():
    parser = build_argparser()
    args = parser.parse_args()

    # ── 模式互斥检查 ──
    if args.simulation and args.enable_real_run:
        print("ERROR: --simulation 和 --enable-real-run 不能同时使用")
        sys.exit(1)

    # ── 安全余量 ──
    if args.safety_margin is not None:
        safety_margin = args.safety_margin
    else:
        safety_margin = DEFAULT_SAFETY_MARGIN

    # ── --print-limits ──
    if args.print_limits:
        print_joint_order_mapping()
        print_limits()
        if not args.preflight_only and not args.enable_real_run:
            return

    # ── 获取 q_center ──
    q_center_deploy: Optional[np.ndarray] = None

    if args.q_center_file:
        import json
        with open(args.q_center_file) as f:
            data = json.load(f)
        q_center_deploy = np.array(data["q_center_deploy_order"], dtype=np.float64)
        print(f"[INFO] 从文件读取 q_center: {args.q_center_file}")
    elif args.use_current_pose_as_center:
        shm_name = getattr(args, 'shm_name', '/robot_state_shm')
        q_center_deploy = read_current_q_center_from_shm(shm_name)
        if q_center_deploy is not None and len(q_center_deploy) == 12:
            print("[INFO] 从共享内存读取当前 q_center (deployment order)")
        else:
            if args.enable_real_run:
                print("ERROR: 真机模式下无法从共享内存读取当前关节角。")
                print("  请确认 robot_state_shm 已创建且可访问。")
                print("  或使用 --q-center-file 从 JSON 文件加载。")
                sys.exit(1)
            else:
                print("[WARN] 无法读取当前关节角，使用零位作为 q_center（仅 preflight/test 模式）")
                q_center_deploy = np.zeros(12)

    if q_center_deploy is None:
        print("[WARN] 未指定 q_center，使用零位")
        q_center_deploy = np.zeros(12)

    # ── amplitude: 自动为 HipX 裁剪到安全范围 ──
    amplitude_isaac = _compute_safe_amplitude(
        q_center_deploy, args.amplitude, safety_margin
    )

    # ── --preflight-only: 用当前姿态直接检查，不写任何命令 ──
    if args.preflight_only:
        result = run_preflight(
            q_center_deploy=q_center_deploy,
            amplitude_isaac=amplitude_isaac,
            safety_margin=safety_margin,
            strict=args.strict_limits,
        )
        print_preflight_table(result)
        _print_knee_warnings(result)
        if result.passed:
            print("[OK] Preflight check PASSED.")
        else:
            print("[FAIL] Preflight check FAILED.")
        return

    # ── 仿真模式 ──
    if args.simulation:
        result = run_preflight(
            q_center_deploy=q_center_deploy,
            amplitude_isaac=amplitude_isaac,
            safety_margin=safety_margin,
            strict=args.strict_limits,
        )
        print_preflight_table(result)
        _print_knee_warnings(result)
        if not result.passed:
            print("=" * 60)
            print("  ABORT: Preflight check FAILED. 不允许真机运行。")
            print("=" * 60)
            sys.exit(1)
        run_simulation_collection(args, result)
        return

    # ── 真机模式: 先移中心 → 再 preflight → 再 chirp ──
    if args.enable_real_run:
        kp = args.kp
        kd = args.kd
        robot_name = "mydog"
        if args.kp_group:
            group_map = {"kp_80": 80.0, "kp_120": 120.0, "kp_200": 200.0, "kp_400": 400.0}
            if args.kp_group in group_map:
                kp = group_map[args.kp_group]
                robot_name = f"mydog/{args.kp_group}"
            else:
                print(f"ERROR: 未知 Kp 分组: {args.kp_group}")
                print(f"  可选: {list(group_map.keys())}")
                sys.exit(1)

        print_real_run_warning()

        print()
        response = input("确认所有安全条件已满足？输入 YES 继续: ")
        if response.strip() != "YES":
            print("ABORT: 用户取消。")
            return

        # 第 1 步: 把 HipX 拉到 0 rad (kp=120 克服重力+摩擦)
        safe_center = move_robot_to_center(args, kp=120.0, kd=kd)

        # 第 2 步: 以移动后的实际姿态重新计算 amplitude + preflight
        print()
        print("[INFO] 移动完成，重新计算安全振幅并 preflight...")
        amplitude_isaac = _compute_safe_amplitude(safe_center, args.amplitude, safety_margin)
        result = run_preflight(
            q_center_deploy=safe_center,
            amplitude_isaac=amplitude_isaac,
            safety_margin=safety_margin,
            strict=True,
        )
        print_preflight_table(result)
        _print_knee_warnings(result)

        if not result.passed:
            print("=" * 60)
            print("  ABORT: Preflight check FAILED. 不允许真机运行。")
            print("=" * 60)
            sys.exit(1)

        print(f"[INFO] Kp={kp}, Kd={kd}, control_dt={args.control_dt}s")
        print(f"[INFO] 开始真机 chirp 采集 (joint_cmd → SetJointCommand → EtherCAT 完整链路)...")

        run_real_collection(args, result, kp=kp, kd=kd, robot_name=robot_name)
        return

    # ── 未指定任何模式 ──
    print("[INFO] 未指定运行模式。")
    print("  --preflight-only : 只执行预检查")
    print("  --enable-real-run : 真机采集")
    print("  --simulation      : 仿真采集")
    print("  --print-limits    : 打印限位信息")


def move_robot_to_center(args: argparse.Namespace, kp: float, kd: float) -> np.ndarray:
    """真机采集第 1 步: 通过 joint_cmd 把 HipX 拉到 0 rad, HipY/Knee 保持当前。

    走完整安全链路: joint_cmd → IdleState/JointDampingState 读取 → SetJointCommand
    → CheckEncoderSafetyLimit → CheckPositionLimitAndTorque → EtherCAT PDO → 电机。

    Returns: 移动后的 q_center (deploy order, 从 SHM 读回的实际值)
    """
    shm_name = getattr(args, 'shm_name', '/quardLeg.robot_state_shm')
    shm = get_shm_writer(shm_name)
    if not shm.is_available:
        print("ERROR: 无法打开共享内存，不能移动机器人。")
        sys.exit(1)

    # 读当前姿态
    current = shm.read_joint_pos()
    if current is None:
        print("ERROR: 无法从共享内存读取当前关节角。")
        sys.exit(1)

    # 构建安全中心姿态: HipX→0, HipY/Knee 保持当前（或设为保守默认）
    safe_pose = current.copy()
    for di in range(12):
        name = DEPLOY_JOINT_ORDER[di]
        if "HipX" in name:
            safe_pose[di] = 0.0  # HipX 水平
        elif "HipY" in name:
            # 如果当前 HipY 太靠近上限 (0.26)，拉到 -0.8
            if current[di] > -0.4:
                safe_pose[di] = -0.8
        elif "Knee" in name:
            # 如果 Knee 太靠近伸直 (0.0)，弯到 1.0
            if current[di] < 0.5:
                safe_pose[di] = 1.0

    print()
    print("=" * 80)
    print("  第 1 步: 移动机器人到安全中心姿态 (joint_cmd → 完整安全链路)")
    print("=" * 80)
    print(f"  kp={kp}, kd={kd}")
    print()
    print(f"  {'idx':>3s}  {'joint':<16s}  {'current':>10s}  {'→ goal':>10s}")
    print(f"  {'-'*45}")
    for di in range(12):
        name = DEPLOY_JOINT_ORDER[di]
        print(f"  {di:3d}  {name:<16s}  {current[di]:10.4f}  → {safe_pose[di]:10.4f}")

    # 写入 joint_cmd
    for di in range(12):
        shm.write_joint_cmd(di, kp=kp, goal_pos=float(safe_pose[di]), kd=kd)
    print()
    print("  [INFO] 已写入 joint_cmd，等待 3 秒让 PD 控制器到位...")

    # 等待并监控到位
    settled = False
    for sec in range(10):  # 最多等 10 秒
        time.sleep(1.0)
        cur = shm.read_joint_pos()
        if cur is None:
            continue
        max_err = 0.0
        for di in range(12):
            if "HipX" in DEPLOY_JOINT_ORDER[di]:
                err = abs(cur[di] - safe_pose[di])
                max_err = max(max_err, err)
        print(f"  [{sec+1}s] max HipX error = {max_err:.4f} rad", end="")
        if max_err < 0.10:
            print(" ✓ (到位)")
            settled = True
            break
        print()

    if not settled:
        print()
        print(f"  [WARN] HipX 残余误差 {max_err:.3f} rad (重力/kp=80 平衡点)。")
        print(f"         建议减小 --amplitude (如 0.20) 或提高 move 阶段 kp。")

    # 读回最终实际位置作为 q_center
    final = shm.read_joint_pos()
    if final is None:
        final = safe_pose

    print(f"  {'-'*45}")
    print(f"  移动后实际位置 (作为 q_center):")
    for di in range(12):
        name = DEPLOY_JOINT_ORDER[di]
        print(f"  {di:3d}  {name:<16s}  = {final[di]:10.4f} rad")
    print("=" * 80)

    return final


def run_real_collection(args: argparse.Namespace, result: PreflightResult,
                        kp: float, kd: float, robot_name: str):
    """真机模式: 通过共享内存 joint_cmd 发送 chirp 轨迹到 C++ 部署代码。

    C++ 部署链路:
      Python 写 ShmRobotDataAll.joint_cmd[i].goal_joint_pos (deploy order)
      → C++ main loop 读共享内存并调 SetJointCommand(kp, goal_pos, kd, 0, 0)
      → EtherCAT 线程 ApplyTorqueCommands 做 PD 闭环 (+ 重力补偿 + 摩擦补偿)
      → 电机执行

    同时从共享内存读回 JointPosition (deploy order) 作为实测数据保存。
    """
    import mmap as _mmap

    shm_name = getattr(args, 'shm_name', '/robot_state_shm')
    shm = get_shm_writer(shm_name)
    if not shm.is_available:
        print("ERROR: 无法以读写模式打开 robot_state_shm。真机采集不可用。")
        sys.exit(1)

    # 控制参数
    control_dt = args.control_dt
    sample_rate = int(1.0 / control_dt)
    duration = args.duration
    num_steps = int(duration * sample_rate)

    # 生成 chirp 轨迹 (isaac order), ZOH@50Hz 模拟 C++ SetJointCommand 的 stair-step
    zoh_rate = 50.0  # C++ main loop 读共享内存的频率
    trajectory_isaac, t_traj = generate_chirp_trajectory(
        q_center_isaac=result.q_center_isaac,
        amplitude_isaac=result.amplitude_isaac,
        duration=duration,
        sample_rate=sample_rate,
        min_freq=args.min_frequency,
        max_freq=args.max_frequency,
        device="cpu",
        zoh_rate=zoh_rate,
    )
    print(f"[INFO] chirp 轨迹已做 ZOH@{zoh_rate:.0f}Hz 展开 (stride={int(sample_rate/zoh_rate)}), "
          f"与 C++ SetJointCommand stair-step 一致")

    # 转换到 deploy order 用于共享内存写入
    deploy_to_isaac = build_deploy_to_isaac_map()
    isaac_to_deploy = build_isaac_to_deploy_map()
    trajectory_deploy = trajectory_isaac[:, isaac_to_deploy].numpy()  # (num_steps, 12) deploy order

    # 数据缓冲区 (isaac order — 与 fit.py 兼容)
    dof_pos_buffer = np.zeros((num_steps, 12), dtype=np.float32)       # 实测, isaac order
    dof_target_buffer = np.zeros((num_steps, 12), dtype=np.float32)    # 目标, isaac order

    # 第一步: 写入初始 kp/kd/pos 让 PD 控制器就绪
    print("[INFO] 写入初始 joint_cmd (kp/kd/初始位置) ...")
    for di in range(12):
        shm.write_joint_cmd(di, kp=kp, goal_pos=trajectory_deploy[0, di], kd=kd)

    time.sleep(0.1)  # 让 C++ 读取一次

    print(f"[INFO] 开始 chirp 采集循环 ({num_steps} 步, {control_dt*1000:.1f}ms/步, 共 {duration}s)...")
    print(f"[INFO] Kp={kp}, Kd={kd}")
    print(f"[INFO] 实测 joint_pos 从共享内存 JointPosition 读回 (deploy order)")
    print()

    t_start = time.perf_counter()
    for step in range(num_steps):
        loop_start = time.perf_counter()

        # 写入当前步 chirp 目标 (deploy order)
        for di in range(12):
            shm.write_joint_cmd(di, kp=kp, goal_pos=float(trajectory_deploy[step, di]), kd=kd)

        # 读回实测 joint_pos (deploy order → 转为 isaac order)
        jp = shm.read_joint_pos()
        if jp is not None:
            dof_pos_buffer[step, :] = jp[deploy_to_isaac]  # deploy → isaac
        dof_target_buffer[step, :] = trajectory_isaac[step, :].numpy()  # isaac order

        # 进度打印
        if step % 400 == 0:
            elapsed = time.perf_counter() - t_start
            print(f"  [{step}/{num_steps}] t={step*control_dt:.2f}s / {duration}s, "
                  f"wall={elapsed:.1f}s")

        # 精确控制周期
        elapsed = time.perf_counter() - loop_start
        sleep_time = control_dt - elapsed
        if sleep_time > 0:
            time.sleep(sleep_time)

    t_total = time.perf_counter() - t_start
    print(f"[INFO] 采集完成。总耗时 {t_total:.1f}s (期望 {duration}s)")

    # ── 保存数据 ──
    data_dir = project_root() / "data" / robot_name
    data_dir.mkdir(parents=True, exist_ok=True)

    metadata = build_metadata(result, args)
    metadata.update({
        "kp": kp,
        "kd": kd,
        "control_dt": control_dt,
        "sample_rate_hz": sample_rate,
        "num_steps": num_steps,
        "robot_name": robot_name,
        "data_source": "real_robot_shm",
        "data_order": "isaac_order",
        "zoh_rate_hz": zoh_rate,
        "note": "des_dof_pos 已做 ZOH@50Hz 展开，模拟 C++ SetJointCommand stair-step。"
                "fit.py 回放时无需额外处理，系统辨识对象包含 50Hz ZOH 环节。",
    })

    torch.save({
        "time": t_traj.cpu(),
        "dof_pos": torch.from_numpy(dof_pos_buffer).cpu(),
        "des_dof_pos": torch.from_numpy(dof_target_buffer).cpu(),
        "metadata": metadata,
    }, data_dir / "chirp_data.pt")

    print(f"[INFO] 数据已保存到 {data_dir / 'chirp_data.pt'}")

    shm.close()


def project_root() -> Path:
    from pace_sim2real.utils.paths import project_root as _pr
    return _pr()


def run_simulation_collection(args: argparse.Namespace, result: PreflightResult):
    """仿真模式: 使用 Isaac Lab 进行 chirp 采集（围绕 q_center）"""

    from isaaclab.app import AppLauncher

    # 需要构造 AppLauncher 参数
    parser_sim = argparse.ArgumentParser()
    parser_sim.add_argument("--num_envs", type=int, default=args.num_envs)
    parser_sim.add_argument("--task", type=str, default=args.task)
    AppLauncher.add_app_launcher_args(parser_sim)

    sim_args_list = ["--task", args.task, "--num_envs", str(args.num_envs)]
    if args.headless:
        sim_args_list.append("--headless")
    if args.device:
        sim_args_list.extend(["--device", args.device])

    sim_args = parser_sim.parse_args(sim_args_list)
    app_launcher = AppLauncher(sim_args)
    simulation_app = app_launcher.app

    import gymnasium as gym
    import isaaclab_tasks  # noqa: F401
    from isaaclab_tasks.utils import parse_env_cfg
    import pace_sim2real.tasks  # noqa: F401
    from pace_sim2real.utils import project_root

    env_cfg = parse_env_cfg(args.task, device=sim_args.device, num_envs=args.num_envs)
    env = gym.make(args.task, cfg=env_cfg)

    print(f"[INFO]: Gym observation space: {env.observation_space}")
    print(f"[INFO]: Gym action space: {env.action_space}")

    articulation = env.unwrapped.scene["robot"]
    joint_order = env_cfg.sim2real.joint_order  # isaac order
    joint_ids = torch.tensor(
        [articulation.joint_names.index(name) for name in joint_order],
        device=env.unwrapped.device,
    )

    # 将 q_center 从 isaac order 转换为 env joint_ids order
    # joint_order 本身是 isaac order，所以直接使用
    q_center_t = torch.tensor(result.q_center_isaac, device=env.unwrapped.device).unsqueeze(0)

    env.reset()
    articulation.write_joint_position_to_sim(q_center_t, joint_ids=joint_ids)
    articulation.write_joint_velocity_to_sim(torch.zeros_like(q_center_t), joint_ids=joint_ids)

    duration = args.duration
    sample_rate = int(1.0 / env.unwrapped.sim.get_physics_dt())
    num_steps = int(duration * sample_rate)

    trajectory, t = generate_chirp_trajectory(
        q_center_isaac=result.q_center_isaac,
        amplitude_isaac=result.amplitude_isaac,
        duration=duration,
        sample_rate=sample_rate,
        min_freq=args.min_frequency,
        max_freq=args.max_frequency,
        device=str(env.unwrapped.device),
    )

    data_dir = project_root() / "data" / env_cfg.sim2real.robot_name
    data_dir.mkdir(parents=True, exist_ok=True)

    dof_pos_buffer = torch.zeros(num_steps, len(joint_ids), device=env.unwrapped.device)
    dof_target_pos_buffer = torch.zeros(num_steps, len(joint_ids), device=env.unwrapped.device)

    counter = 0
    while simulation_app.is_running():
        with torch.inference_mode():
            dof_pos_buffer[counter, :] = env.unwrapped.scene.articulations["robot"].data.joint_pos[0, joint_ids]
            actions = torch.zeros(env.action_space.shape, device=env.unwrapped.device)
            actions[:, joint_ids] = trajectory[counter % num_steps, :].unsqueeze(0).repeat(env.unwrapped.num_envs, 1)
            obs, _, _, _, _ = env.step(actions)
            dof_target_pos_buffer[counter, :] = env.unwrapped.scene.articulations["robot"]._data.joint_pos_target[0, joint_ids]
            counter += 1
            if counter % 400 == 0:
                print(f"[INFO]: Step {counter / sample_rate:.1f} seconds")
            if counter >= num_steps:
                break

    env.close()
    time.sleep(1)

    # 保存数据和 metadata
    metadata = build_metadata(result, args)
    torch.save({
        "time": t.cpu(),
        "dof_pos": dof_pos_buffer.cpu(),
        "des_dof_pos": dof_target_pos_buffer.cpu(),
        "metadata": metadata,
    }, data_dir / "chirp_data.pt")

    print(f"[INFO] 数据已保存到 {data_dir / 'chirp_data.pt'}")

    simulation_app.close()


if __name__ == "__main__":
    main()
