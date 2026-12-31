import { Vector3 } from 'three'

import { SWING_FRACTION } from './walk.mjs'
export { SWING_FRACTION } from './walk.mjs'

export function createDefaultPath() {
  return [
    new Vector3(0, 0.08, 0),
    new Vector3(0, 0, 0.045),
    new Vector3(0, -0.08, 0),
    new Vector3(0, 0, 0),
  ]
}

// Quintic interpolation with matching velocities and zero acceleration at the nodes.
function interpolate(start: number, end: number, startSlope: number, endSlope: number, t: number, duration: number) {
  const t2 = t * t
  const t3 = t2 * t
  const blend = t3 * (10 + t * (-15 + t * 6))
  const fromSlope = t - t3 * (6 + t * (-8 + t * 3))
  const toSlope = t3 * (-4 + t * (7 - t * 3))
  return start + (end - start) * blend + duration * (startSlope * fromSlope + endSlope * toSlope)
}

export function sampleFootPath(points: Vector3[], phase: number, target = new Vector3()) {
  const [rear, apex, front, mid] = points
  const stanceDuration = 1 - SWING_FRACTION
  const stanceSlope = (rear.y - front.y) / stanceDuration
  if (phase < SWING_FRACTION) {
    // One arc across the swing. The midpoint adjustment and lift both
    // vanish with zero slope and curvature where the foot meets the ground.
    const t = phase / SWING_FRACTION
    const arc = (4 * t * (1 - t)) ** 3
    const y = interpolate(rear.y, front.y, stanceSlope, stanceSlope, t, SWING_FRACTION)
    const correction = apex.y - (rear.y + front.y) / 2
    return target.set(0, y + arc * correction, Math.max(0, apex.z) * arc)
  }
  const duration = stanceDuration / 2
  const elapsed = phase - SWING_FRACTION
  if (elapsed < duration)
    return target.set(0, interpolate(front.y, mid.y, stanceSlope, stanceSlope, elapsed / duration, duration), 0)
  return target.set(0, interpolate(mid.y, rear.y, stanceSlope, stanceSlope, (elapsed - duration) / duration, duration), 0)
}
