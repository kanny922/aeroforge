/**
 * 全部物理常量（宪法第 7 条：禁止散落魔法数字）。
 * 单位一律 SI；角度弧度；NED（z 向下为正）。
 * 每项标注单位与来源；「初值/标定」项在 M1 实测后修订。
 * 参数表与推导见 docs/spec.md §5.9。
 */

/** 标准重力加速度，m/s²。来源：ISO 80000-3 标准重力。NED 下沿 +z。 */
export const GRAVITY = 9.80665;

/** 海平面大气密度，kg/m³。来源：ISA 国际标准大气。 */
export const AIR_DENSITY_SEA_LEVEL = 1.225;

/** 参考机型 AF-450 质量，kg。来源：PX4 Gazebo Iris iris.sdf（多源核实）。 */
export const MASS = 1.5;

/** 滚转惯量 Ixx，kg·m²。来源：PX4 Gazebo Iris iris.sdf。 */
export const INERTIA_XX = 0.029125;

/** 俯仰惯量 Iyy，kg·m²。来源：同上。 */
export const INERTIA_YY = 0.029125;

/** 偏航惯量 Izz，kg·m²。来源：同上。 */
export const INERTIA_ZZ = 0.055225;

/** 电机臂长（中心到电机），m。来源：DJI F450 轴距 450 mm 之半。 */
export const ARM_LENGTH = 0.225;

/** 电机 xy 偏距 d = l/√2，m。来源：对称 X 布局几何推导（spec §5.4.1）。 */
export const MOTOR_OFFSET = ARM_LENGTH / Math.SQRT2;

/** 推力系数 k_T，N·s²/rad²。来源：Iris motorConstant（M1 核对上游）。 */
export const THRUST_COEFFICIENT = 8.54858e-6;

/** 反扭矩系数 k_Q = 0.06·k_T，N·m·s²/rad²。来源：Iris momentConstant 0.06。 */
export const TORQUE_COEFFICIENT = 0.06 * THRUST_COEFFICIENT;

/** 标称电压下电机转速上限，rad/s（≈10500 RPM）。来源：Iris maximumVelocity（M1 核对）。 */
export const MAX_ROTOR_SPEED = 1100;

/** 电机一阶时间常数，s。初值：无刷电机+桨量级（Mahony 2012），M1 阶跃标定。 */
export const MOTOR_TIME_CONSTANT = 0.02;

/** 桨盘半径，m。来源：Iris iris.sdf 转子 collision 半径（已核实）。 */
export const ROTOR_RADIUS = 0.128;

/** 单桨盘面积 πR²，m²。几何推导。 */
export const DISK_AREA = Math.PI * ROTOR_RADIUS * ROTOR_RADIUS;

/** 机身阻力系数（钝体立方体量级）。来源：White《Fluid Mechanics》立方体 Cd≈1.05；M1 标定。 */
export const BODY_DRAG_COEFFICIENT = 1.05;

/** 机身参考面积 0.47×0.11，m²。来源：Iris collision box 0.47×0.47×0.11 正面投影；各向同性简化，M1 标定。 */
export const BODY_REFERENCE_AREA = 0.47 * 0.11;

/** 桨盘轴向阻力系数（垂直来流圆盘）。来源：White/Munson 圆盘 Cd≈1.17；M1 标定。 */
export const DISK_DRAG_COEFFICIENT = 1.17;

/** 旋翼品质因数。来源：10 寸桨 @1.5 kg 盘载荷实测 0.5–0.6（benchmark §6.1）；
 * 0.7 应留给大直径高效桨（Leishman《Principles of Helicopter Aerodynamics》小旋翼上限）。 */
export const FIGURE_OF_MERIT = 0.55;

/** 电调×电机总效率（电功率→轴功率）。标定方法：悬停时测输入电流与总推力，
 * 反解 η = P_ideal/(FM·V·I)（benchmark §6.1）。 */
export const MOTOR_EFFICIENCY = 0.8;

/** 电池串联单体数（4S LiPo）。设计选型。 */
export const BATTERY_CELL_COUNT = 4;

/** 单体满电电压，V。来源：LiPo 充电截止 4.2 V（电池手册通用值）。 */
export const BATTERY_CELL_FULL = 4.2;

/** 单体标称电压，V。来源：LiPo 标称 3.7 V。 */
export const BATTERY_CELL_NOMINAL = 3.7;

/** 单体低压保护阈值，V。来源：负载下保守截止 3.5 V（spec §5.7）；触发降落指令。 */
export const BATTERY_CELL_PROTECTION = 3.5;

/** 电池容量，C（5000 mAh）。设计选型：F450 级常见配置。 */
export const BATTERY_CAPACITY_COULOMB = 5.0 * 3600;

/** 满电内阻，Ω。初值：4S 动力电池组典型量级，M1 实测。 */
export const BATTERY_INTERNAL_RESISTANCE = 0.02;

/** 内阻随 DoD 线性增长系数（放空时约翻倍）。初值：LiPo 老化/放电特性量级，M1 标定。 */
export const BATTERY_RESISTANCE_GROWTH = 1.0;

/**
 * 单体开路电压-DoD 曲线（分段线性节点）。
 * 来源：典型 LiPo 0.2–0.5C 放电曲线形状（电池手册通用曲线），初值，M1 标定。
 * DoD = 1 − SoC。
 */
export const BATTERY_OCV_CURVE: readonly (readonly [number, number])[] = [
  [0.0, 4.2],
  [0.1, 4.06],
  [0.3, 3.92],
  [0.5, 3.82],
  [0.7, 3.73],
  [0.9, 3.6],
  [1.0, 3.45],
];

/** 固定积分步长，s（200 Hz）。来源：项目宪法第 4 条。 */
export const FIXED_TIMESTEP = 0.005;

/**
 * 姿态积分子步数（每个 5 ms 物理步内，中点法二阶子步的个数）。
 * 来源：benchmark §6.2 修复（变角速率收敛阶 ≥ 1.8，守恒律漂移 < 1e-3）。
 */
export const ATTITUDE_SUBSTEPS = 4;

/** 默认湍流强度 σ，m/s。来源：MIL-F-8785C 轻度湍流 ≈5 ft/s ≈1.5 m/s。 */
export const TURBULENCE_INTENSITY_DEFAULT = 1.5;

/** 默认湍流尺度长度 L，m。初值：低空量级（MIL-HDBK-1797 低空公式量级），关卡可注入。 */
export const TURBULENCE_SCALE_LENGTH_DEFAULT = 50;

/** Dryden 滤波器空速下限，m/s。数值保护：悬停时 V→0 会除零；设计决策。 */
export const DRYDEN_MIN_AIRSPEED = 1.0;

/** 时间缩放允许范围。来源：本轮任务要求 0.1x–4x。 */
export const TIME_SCALE_MIN = 0.1;
export const TIME_SCALE_MAX = 4.0;