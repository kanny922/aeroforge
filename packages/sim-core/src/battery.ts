/**
 * 电池模型（4S LiPo，简化电化学）。
 * 物理含义：OCV 随 DoD 分段线性下降；内阻随 DoD 线性增长；
 * 电流由总推力经动量理论反推；端电压 V = OCV − I·R；
 * 单体电压 < 3.5 V 触发低压保护（输出 'land' 降落指令标志）。
 * 状态量：SoC；控制量：总推力 T；关键公式：
 *   P = T^{3/2} / (FM·η·√(2ρ·4A_disk))
 *     理想诱导功率 T^{3/2}/√(2ρ·4A_disk)（致动盘动量理论，Leishman 2006）
 *     除以 FM 得轴功率，再除以 η 得电功率。
 *   V² − OCV·V + P·R = 0  ⇒  V = (OCV + √(OCV² − 4PR)) / 2
 *   SoC' = SoC − I·dt / Q_cap          （库仑计数）
 * 参考：docs/spec.md §5.7；曲线节点为典型 LiPo 放电曲线初值（M1 标定）。
 */

import {
  AIR_DENSITY_SEA_LEVEL,
  BATTERY_CAPACITY_COULOMB,
  BATTERY_CELL_COUNT,
  BATTERY_CELL_NOMINAL,
  BATTERY_CELL_PROTECTION,
  BATTERY_INTERNAL_RESISTANCE,
  BATTERY_OCV_CURVE,
  BATTERY_RESISTANCE_GROWTH,
  DISK_AREA,
  FIGURE_OF_MERIT,
  MOTOR_EFFICIENCY,
} from './constants.js';
import type { BatteryState } from './types.js';

/** 分段线性插值 OCV（单体），V。DoD = 1 − SoC。 */
export function cellOpenCircuitVoltage(stateOfCharge: number): number {
  const dod = Math.min(1, Math.max(0, 1 - stateOfCharge));
  const curve = BATTERY_OCV_CURVE;
  for (let i = 1; i < curve.length; i++) {
    const [x1, y1] = curve[i]!;
    if (dod <= x1) {
      const [x0, y0] = curve[i - 1]!;
      const t = (dod - x0) / (x1 - x0);
      return y0 + (y1 - y0) * t;
    }
  }
  return curve[curve.length - 1]![1];
}

/** 内阻随 DoD 增长，Ω。 */
export function internalResistance(stateOfCharge: number): number {
  const dod = 1 - stateOfCharge;
  return BATTERY_INTERNAL_RESISTANCE * (1 + BATTERY_RESISTANCE_GROWTH * dod);
}

/**
 * 总推力反推电功率，W：理想诱导功率 / 品质因数得轴功率，再除以电调×电机总效率得电功率。
 */
export function electricalPower(totalThrust: number, airDensity: number): number {
  const thrust = Math.max(0, totalThrust);
  const totalDiskArea = 4 * DISK_AREA;
  return (
    thrust ** 1.5 /
    (FIGURE_OF_MERIT * MOTOR_EFFICIENCY * Math.sqrt(2 * airDensity * totalDiskArea))
  );
}

/** 由 OCV、功率、内阻解端电压（取物理正根）；超最大功率时钳到最大功率点。 */
export function solveTerminalVoltage(openCircuit: number, power: number, resistance: number): number {
  const discriminant = openCircuit * openCircuit - 4 * power * resistance;
  if (discriminant <= 0) return openCircuit / 2;
  return (openCircuit + Math.sqrt(discriminant)) / 2;
}

/** 推进电池状态一步（纯函数）。 */
export function advanceBattery(
  previous: BatteryState,
  totalThrust: number,
  dt: number,
  airDensity: number = AIR_DENSITY_SEA_LEVEL,
): BatteryState {
  const openCircuit = cellOpenCircuitVoltage(previous.stateOfCharge) * BATTERY_CELL_COUNT;
  const resistance = internalResistance(previous.stateOfCharge);
  const power = electricalPower(totalThrust, airDensity);
  const terminalVoltage = solveTerminalVoltage(openCircuit, power, resistance);
  const current = power / terminalVoltage;
  const stateOfCharge = Math.max(0, previous.stateOfCharge - (current * dt) / BATTERY_CAPACITY_COULOMB);
  const protection =
    terminalVoltage / BATTERY_CELL_COUNT < BATTERY_CELL_PROTECTION ? 'land' : 'none';
  return { stateOfCharge, terminalVoltage, current, protection };
}

/** 电压降额后的电机转速上限，rad/s（spec §5.7）；不超过额定上限。 */
export function maxRotorSpeedAtVoltage(terminalVoltage: number, nominalMax: number): number {
  const nominalPackVoltage = BATTERY_CELL_COUNT * BATTERY_CELL_NOMINAL;
  return nominalMax * Math.min(1, Math.max(0, terminalVoltage / nominalPackVoltage));
}