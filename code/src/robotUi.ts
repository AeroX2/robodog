import type { CanMessage, RobotJoint, RobotState } from './robotLink'

export const PARTS = ['hip', 'thigh', 'knee'] as const
export type Part = (typeof PARTS)[number]
export type Board = RobotState['monitor']['boards'][number]
export type CanHistory = Map<string, CanMessage[]>

export const title = (text: string) => text[0].toUpperCase() + text.slice(1).replaceAll('_', ' ')

/** "front_left_thigh" → "FL thigh" */
export function shortName(key: string) {
  const words = key.split('_')
  return words.slice(0, -1).map((word) => word[0].toUpperCase()).join('') + ' ' + words.at(-1)
}

export const HOMING_STEP = {
  check: 'Checking the motor',
  start: 'Starting',
  min: 'Finding the first stop',
  max: 'Finding the second stop',
  center: 'Returning to the middle',
  read: 'Reading the result',
}

export function timestamp(time: number) {
  const date = new Date(time)
  return date.toTimeString().slice(0, 8) + '.' + String(date.getMilliseconds()).padStart(3, '0')
}

export function failed(line: CanMessage) {
  return line.direction === 'ERROR' || (line.direction === 'RX' &&
    /^(Stall|Driver or|Center blocked|Center overshoot|No contact|Check caps|Check saved|Timeout|Travel exceeded|Short stroke|Stroke mismatch|Invalid|Rejected|Init errors=[1-9])/.test(line.text))
}

/** The newest failure since the last successful homing run. */
export function lastFailure(lines: CanMessage[] = []) {
  for (let i = lines.length - 1; i >= 0; i--) {
    const line = lines[i]
    if (failed(line)) return line
    if (line.text === 'Center reached, disabled' || line.text.startsWith('H cycle ')) break
  }
}

/** The first reply after the newest command that starts with prefix. */
export function lastReply(lines: CanMessage[] = [], prefix: string) {
  for (let i = lines.length - 1; i >= 0; i--) {
    if (lines[i].direction === 'TX' && lines[i].text.startsWith(prefix)) {
      return lines.slice(i + 1).find((line) => line.direction !== 'TX')
    }
  }
}

export type StatusKind = 'off' | 'on' | 'homing' | 'fault' | 'offline' | 'unassigned'

export function jointStatus(joint: RobotJoint | undefined, board: Board | undefined, history: CanHistory): { kind: StatusKind; label: string } {
  if (!joint?.motor_id) return { kind: 'unassigned', label: 'No motor' }
  if (!joint.online) return { kind: 'offline', label: 'Offline' }
  if (joint.homing) return { kind: 'homing', label: 'Homing' }
  if (joint.armed) return { kind: 'on', label: 'On' }
  if (board?.ready === false) return { kind: 'fault', label: 'Init fault' }
  if (lastFailure(history.get(joint.motor_id))) return { kind: 'fault', label: 'Fault' }
  if (joint.check_direction) return { kind: 'off', label: 'Check direction' }
  return { kind: 'off', label: joint.blocker ? 'Blocked' : 'Off' }
}

