import type { LegId } from './kinematics.ts'

import { SWING_FRACTION } from './walk.mjs'

const MASS = 12
const WEIGHT = MASS * 9.81
const STIFFNESS = 760
const DAMPING = 48
const INERTIA = 3.2
const ANGULAR_DAMPING = 9
const ANGULAR_STIFFNESS = 230
const MAX_STEP = 1 / 120
const CONTACT_BLEND = 0.065
// Keep some load on the third stance foot as its diagonal partner lifts.
const THIRD_FOOT_SHARE = 0.12
const DIAGONAL: Record<LegId, LegId> = {
  front_left: 'back_right',
  front_right: 'back_left',
  back_left: 'front_right',
  back_right: 'front_left',
}

const MOUNTS: Record<LegId, [number, number]> = {
  front_left: [0.331, -0.677],
  front_right: [-0.331, -0.677],
  back_left: [0.331, 0.677],
  back_right: [-0.331, 0.677],
}

export type PhysicsState = {
  z: number
  vz: number
  roll: number
  pitch: number
  rollVelocity: number
  pitchVelocity: number
}

export function createPhysicsState(): PhysicsState {
  return { z: 0, vz: 0, roll: 0, pitch: 0, rollVelocity: 0, pitchVelocity: 0 }
}

const smooth = (value: number) => {
  const t = Math.max(0, Math.min(1, value))
  return t * t * (3 - 2 * t)
}

export function stanceWeight(phase: number) {
  if (phase < SWING_FRACTION) return 0
  return smooth((phase - SWING_FRACTION) / CONTACT_BLEND) * smooth((1 - phase) / CONTACT_BLEND)
}

export function advanceWalkPhysics(
  body: PhysicsState,
  order: readonly LegId[],
  phase: number,
  cyclesPerSecond: number,
  delta: number,
  enabled: boolean,
) {
  const duration = Math.min(delta, 0.1)
  const steps = Math.ceil(duration / MAX_STEP)
  const dt = duration / steps
  for (let index = 0; index < steps; index += 1) {
    const stepPhase = phase - (steps - 1 - index) * dt * cyclesPerSecond
    const weights = order.map((_, leg) => stanceWeight((stepPhase - leg / order.length + 2) % 1))
    const shares = order.map((leg, i) => {
      const opposite = weights[order.indexOf(DIAGONAL[leg])]
      return weights[i] * (THIRD_FOOT_SHARE + (1 - THIRD_FOOT_SHARE) * opposite)
    })
    const support = shares.reduce((total, share) => total + share, 0)
    let force = 0
    let rollTorque = 0
    let pitchTorque = 0
    if (enabled && support > 0) {
      order.forEach((leg, index) => {
        const [x, y] = MOUNTS[leg]
        const displacement = body.z + body.roll * y - body.pitch * x
        const velocity = body.vz + body.rollVelocity * y - body.pitchVelocity * x
        // Transfer the static load between stance legs as feet lift and land.
        const preload = WEIGHT * shares[index] / support
        const load = Math.max(0, preload - weights[index] * (STIFFNESS * displacement + DAMPING * velocity))
        force += load
        rollTorque += y * load
        pitchTorque -= x * load
      })
      force -= WEIGHT
    } else {
      force = -4 * (STIFFNESS * body.z + DAMPING * body.vz)
    }
    body.vz += (force / MASS) * dt
    body.z += body.vz * dt
    body.rollVelocity += (rollTorque / INERTIA - ANGULAR_STIFFNESS * body.roll / INERTIA - ANGULAR_DAMPING * body.rollVelocity) * dt
    body.pitchVelocity += (pitchTorque / INERTIA - ANGULAR_STIFFNESS * body.pitch / INERTIA - ANGULAR_DAMPING * body.pitchVelocity) * dt
    body.roll += body.rollVelocity * dt
    body.pitch += body.pitchVelocity * dt
  }
}
