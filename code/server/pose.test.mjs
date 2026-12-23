import assert from 'node:assert/strict'
import fs from 'node:fs'
import test from 'node:test'
import { LEGS, STANDING_POSE } from '../src/kinematics.ts'
import { resolveLimit } from '../src/limits.mjs'

const { joints } = JSON.parse(fs.readFileSync(new URL('../motor_map.json', import.meta.url), 'utf8'))

test('the standing pose is inside every measured limit', () => {
  for (const [leg, { joints: names }] of Object.entries(LEGS)) names.forEach((name, index) => {
    const joint = Object.values(joints).find((entry) => entry.urdf_joint === name)
    const degrees = STANDING_POSE[leg][index] * 180 / Math.PI
    const [lower, upper] = [resolveLimit(joint, 0).degrees, resolveLimit(joint, 1).degrees]
    assert.ok(degrees > lower && degrees < upper, `${name} stands at ${degrees.toFixed(1)}, limits ${lower} to ${upper}`)
  })
})
