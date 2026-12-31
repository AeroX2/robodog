export const SWING_FRACTION = 0.22
export const WALK_FRAME_COUNT = 61
export const WALK_CYCLE_MS = 6000
export const WALK_MIN_SPEED = 0.25
export const WALK_MAX_SPEED = 2
export const JOINT_LIMIT_MARGIN = 2

export function interpolateWalkAngle(start, end, fraction) {
  return start + (end - start) * fraction
}

export function walkFramePosition(phase) {
  return phase * (WALK_FRAME_COUNT - 1)
}
