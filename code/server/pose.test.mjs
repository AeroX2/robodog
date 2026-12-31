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

test('preview unloads and loads stance legs smoothly', async () => {
  const { stanceWeight } = await import('../src/walkPhysics.ts')
  const { SWING_FRACTION } = await import('../src/walkPath.ts')
  assert.equal(stanceWeight(0), 0)
  assert.equal(stanceWeight(SWING_FRACTION), 0)
  assert.ok(stanceWeight(SWING_FRACTION + 0.01) < 0.2)
  assert.equal(stanceWeight(0.5), 1)
  assert.ok(stanceWeight(0.99) < 0.2)
  assert.equal(stanceWeight(1), 0)
})

test('preview body motion stays similar at different frame rates and settles when disabled', async () => {
  const { advanceWalkPhysics, createPhysicsState } = await import('../src/walkPhysics.ts')
  const order = ['front_left', 'back_right', 'front_right', 'back_left']
  const simulate = (fps) => {
    const state = createPhysicsState()
    for (let tick = 1; tick <= 20 * fps; tick += 1) {
      advanceWalkPhysics(state, order, (tick / fps / 3) % 1, 1 / 3, 1 / fps, true)
      assert.ok(Math.abs(state.z) < 0.03)
      assert.ok(Math.abs(state.roll) < 0.1 && Math.abs(state.pitch) < 0.1)
    }
    return state
  }
  const slow = simulate(30)
  const fast = simulate(120)
  for (const key of ['z', 'roll', 'pitch']) assert.ok(Math.abs(slow[key] - fast[key]) < 0.002)
  for (let i = 0; i < 120; i++) advanceWalkPhysics(slow, order, 0, 1 / 3, 1 / 60, false)
  for (const key of ['z', 'roll', 'pitch']) assert.ok(Math.abs(slow[key]) < 0.001)
})

test('fixed-hip crawl keeps three feet down and matches foot velocity at contact', async () => {
  const { createDefaultPath, sampleFootPath, SWING_FRACTION } = await import('../src/walkPath.ts')
  const path = createDefaultPath()
  const sample = (phase) => sampleFootPath(path, (phase + 1) % 1)
  const h = 1e-5
  for (const contact of [0, SWING_FRACTION]) {
    const before = sample(contact - h)
    const at = sample(contact)
    const after = sample(contact + h)
    for (const axis of ['y', 'z']) {
      const arriving = (at[axis] - before[axis]) / h
      const leaving = (after[axis] - at[axis]) / h
      assert.ok(Math.abs(arriving - leaving) < 1e-4)
    }
    assert.ok(Math.abs(at.z) < 1e-12)
  }
  let highest = 0
  for (let i = 0; i < 400; i++) {
    const phase = i / 400
    const feet = [0, 1, 2, 3].map((leg) => sample(phase - leg / 4))
    assert.ok(feet.filter(({ z }) => z > 0).length <= 1)
    assert.ok(feet.every(({ x, z }) => x === 0 && z >= -1e-12))
    highest = Math.max(highest, feet[0].z)
  }
  assert.ok(Math.abs(highest - 0.045) < 1e-12)
})

test('default stance foot travel is linear across the midpoint', async () => {
  const { createDefaultPath, sampleFootPath, SWING_FRACTION } = await import('../src/walkPath.ts')
  const path = createDefaultPath()
  for (let i = 0; i <= 20; i++) {
    const t = i / 20
    const foot = sampleFootPath(path, SWING_FRACTION + t * (1 - SWING_FRACTION))
    assert.ok(Math.abs(foot.y - (-0.08 + t * 0.16)) < 1e-10)
    assert.equal(foot.z, 0)
  }
})

test('crawl swing has one forward speed peak and limits body rocking in the preview', async () => {
  const { createDefaultPath, sampleFootPath, SWING_FRACTION } = await import('../src/walkPath.ts')
  const { advanceWalkPhysics, createPhysicsState } = await import('../src/walkPhysics.ts')
  const path = createDefaultPath()
  const samples = Array.from({ length: 101 }, (_, i) => sampleFootPath(path, i * SWING_FRACTION / 100).y)
  const speeds = samples.slice(1).map((y, i) => samples[i] - y)
  for (let i = 1; i < 50; i++) assert.ok(speeds[i] > speeds[i - 1])
  for (let i = 51; i < 100; i++) assert.ok(speeds[i] < speeds[i - 1])

  const order = ['front_left', 'back_right', 'front_right', 'back_left']
  for (const speed of [0.25, 1, 2]) {
    const body = createPhysicsState()
    for (let i = 0; i < 720 / speed; i++) {
      advanceWalkPhysics(body, order, (i * speed / 360) % 1, speed / 6, 1 / 60, true)
      assert.ok(Math.hypot(body.roll, body.pitch) < 0.04)
      assert.ok(Math.hypot(body.rollVelocity, body.pitchVelocity) < 0.15)
    }
  }
})
