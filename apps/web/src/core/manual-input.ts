import type { ManualCommand } from '@aeroforge/control';

const AXIS_KEYS = {
  KeyW: ['pitch', 1],
  KeyS: ['pitch', -1],
  KeyA: ['roll', -1],
  KeyD: ['roll', 1],
  KeyQ: ['vertical', -1],
  KeyE: ['vertical', 1],
  ArrowLeft: ['yaw', -1],
  ArrowRight: ['yaw', 1],
} as const;

type Axis = (typeof AXIS_KEYS)[keyof typeof AXIS_KEYS][0];

export function isManualKey(code: string): boolean {
  return code in AXIS_KEYS;
}

/** 键盘集合 → 摇杆指令；方向键仅用于偏航，WASD/QE 为主映射 */
export function manualCommandFromKeys(keys: ReadonlySet<string>): ManualCommand {
  const command: Record<Axis, number> = { roll: 0, pitch: 0, yaw: 0, vertical: 0 };
  for (const code of keys) {
    const binding = AXIS_KEYS[code as keyof typeof AXIS_KEYS];
    if (binding) command[binding[0]] += binding[1];
  }
  return {
    roll: Math.max(-1, Math.min(1, command.roll)),
    pitch: Math.max(-1, Math.min(1, command.pitch)),
    yaw: Math.max(-1, Math.min(1, command.yaw)),
    vertical: Math.max(-1, Math.min(1, command.vertical)),
  };
}
