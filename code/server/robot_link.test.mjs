import assert from 'node:assert/strict'
import { test } from 'node:test'
import { PracticeBus } from './practice_bus.mjs'
import { RobotLink, TICK_MS } from './robot_link.mjs'

const ID = '1F4383B7'
const KEY = 'front_left_thigh'

function setup({ gearing = null, limits = [-10, 150], unsure = false } = {}) {
  let clock = 1000
  const joint = {
    motor_id: ID, motor_rad_per_deg: gearing, urdf_joint: 'j', urdf_deg: limits,
    mesh_stop_deg: [null, null], mesh_stop_firm: [false, false], override_deg: unsure ? [null, null] : limits,
  }
  const map = { joints: { [KEY]: joint } }
  let link
  const bus = new PracticeBus([ID], (line) => link.receive(line))
  link = new RobotLink({
    send: (id, command) => bus.send(id, command), readMap: () => map, now: () => clock,
    saveGearing: (key, value) => { map.joints[key].motor_rad_per_deg = value },
  })
  const motor = bus.motors.get(ID)
  const run = (ms, client = true) => {
    for (let t = 0; t < ms; t += TICK_MS) {
      clock += TICK_MS
      if (client) link.heartbeat()
      bus.tick()
      link.tick()
    }
  }
  run(80)
  const actual = () => link.inspect(KEY).actual
  // A motor geared -9:1, moved by hand from lower to upper.
  const byHand = (degrees) => { motor.angle = 3 - (degrees * 9 * Math.PI) / 180; run(80) }
  const calibrate = () => { byHand(-10); link.capture(KEY, 0); byHand(150); link.capture(KEY, 1); byHand(60) }
  return { link, bus, motor, map, run, actual, byHand, calibrate }
}

const near = (value, expected, tolerance = 0.5) => assert.ok(Math.abs(value - expected) <= tolerance, `${value} is not near ${expected}`)

test('capturing both limits finds gearing, direction and position', () => {
  const s = setup()
  assert.throws(() => s.link.enable(KEY), /Run H/)
  s.calibrate()
  near(s.map.joints[KEY].motor_rad_per_deg, (-9 * Math.PI) / 180, 1e-4)
  near(s.actual(), 60, 0.01)
})

test('enabling holds position, with limits set before power', () => {
  const s = setup()
  s.calibrate()
  s.bus.log.length = 0
  s.link.enable(KEY)
  assert.deepEqual(s.bus.log.map(([, command]) => command.match(/^(MLC|MLV|C a|ME1|M)/)[0]), ['MLC', 'MLV', 'C a', 'M', 'ME1'])
  s.run(1000)
  near(s.actual(), 60, 0.05)
})

test('moves at the set speed and stops short of the limits', () => {
  const s = setup()
  s.calibrate()
  s.link.enable(KEY)
  s.link.setGoal(KEY, 999)
  s.run(1000)
  near(s.link.sessions.get(KEY).setpoint, 80, 1)
  s.run(6000)
  near(s.actual(), 148)
  s.link.setGoal(KEY, -999)
  s.run(10000)
  near(s.actual(), -8)
})

test('a blocked joint turns everything off', () => {
  const s = setup()
  s.calibrate()
  s.link.enable(KEY)
  s.motor.stuck = true
  s.link.setGoal(KEY, 140)
  s.run(3000)
  assert.equal(s.link.anyArmed, false)
  assert.equal(s.motor.on, false)
  assert.match(s.link.message, /could not follow/)
})

test('a silent motor turns everything off and must be captured again', () => {
  const s = setup()
  s.calibrate()
  s.link.enable(KEY)
  s.motor.silent = true
  s.run(700)
  assert.equal(s.link.anyArmed, false)
  assert.match(s.link.message, /Lost contact/)
  s.run(2000)
  s.motor.silent = false
  s.run(200)
  assert.equal(s.actual(), null)
  assert.throws(() => s.link.enable(KEY), /Run H/)
})

test('after a reboot one capture is enough', () => {
  const s = setup({ gearing: (-9 * Math.PI) / 180 })
  s.byHand(-10)
  s.link.capture(KEY, 0)
  s.byHand(40)
  near(s.actual(), 40, 0.01)
})

test('holds position when the browser goes away', () => {
  const s = setup()
  s.calibrate()
  s.link.enable(KEY)
  s.link.setGoal(KEY, 140)
  s.run(5000, false)
  const held = s.actual()
  assert.ok(held < 118, `kept moving to ${held}`)
  s.run(1000, false)
  near(s.actual(), held, 0.1)
  assert.equal(s.motor.on, true)
})

test('refuses unconfirmed limits, a position outside them, and an unhealthy motor', () => {
  const unsure = setup({ unsure: true })
  assert.throws(() => unsure.link.capture(KEY, 0), /Limits tab/)
  assert.throws(() => unsure.link.enable(KEY), /Limits tab/)
  const outside = setup()
  outside.calibrate()
  outside.byHand(170)
  assert.throws(() => outside.link.enable(KEY), /outside/)
  const unhealthy = setup()
  unhealthy.calibrate()
  unhealthy.link.receive(`rcv ${ID} 0310040000000000 E b F`)
  assert.throws(() => unhealthy.link.enable(KEY), /start up/)
})

test('ignores malformed lines', () => {
  const s = setup()
  for (const line of ['', 'OK', 'rcv', 'rcv 1F4383B7', 'rcv 1F4383B7 0', 'rcv zz 00', 'rcv 1F4383B7 000000C07F00000000']) s.link.receive(line)
  assert.equal(s.link.boards.size, 1)
})

// Stops at -10 and 150 degrees on a motor geared -9:1.
function withStops(options) {
  const s = setup(options)
  s.motor.stops = [150, -10].map((degrees) => 3 - (degrees * 9 * Math.PI) / 180)
  s.motor.angle = 0
  s.run(80)
  return s
}

test('H maps the two stops onto the simulator limits', () => {
  const s = withStops()
  s.link.home(KEY)
  assert.throws(() => s.link.enable(KEY), /Finding/)
  s.run(60000)
  assert.ok(s.bus.log.some(([, command]) => command === 'H cycle 5 200 2 5 1'))
  assert.equal(s.link.homing, null)
  near(s.actual(), 70, 0.01)
  assert.throws(() => s.link.enable(KEY), /direction/)
  s.link.confirmDirection(KEY, false)
  near(s.map.joints[KEY].motor_rad_per_deg, (-9 * Math.PI) / 180, 1e-4)
  s.byHand(-10)
  near(s.actual(), -10, 0.01)
  s.byHand(150)
  near(s.actual(), 150, 0.01)
  s.byHand(60)
  s.link.enable(KEY)
  s.link.setGoal(KEY, 100)
  s.run(4000)
  near(s.actual(), 100)
})

test('H after a reboot needs no direction check, unless the range changed', () => {
  const s = withStops({ gearing: (-9 * Math.PI) / 180 })
  s.link.home(KEY)
  s.run(60000)
  assert.equal(s.link.inspect(KEY).blocker, null)
  s.motor.stops[0] += 8
  s.link.home(KEY)
  s.run(60000)
  assert.match(s.link.message, /different distance/)
  assert.throws(() => s.link.enable(KEY), /direction/)
})

test('H stays within a calibration saved on the board', () => {
  const s = withStops()
  s.motor.saved = { low: 0, high: 25, amps: 3, travel: 60 }
  s.link.home(KEY)
  s.run(60000)
  assert.ok(s.bus.log.some(([, command]) => command === 'H cycle 3 60 2 5 1'))
  assert.match(s.link.message, /at 3 A/)
})

test('H refuses old firmware without moving', () => {
  const s = withStops()
  s.motor.version = '1.0.0'
  s.link.home(KEY)
  s.run(2000)
  assert.match(s.link.message, /too old/)
  assert.ok(!s.bus.log.some(([, command]) => command.startsWith('H cycle')))
})

test('H stops on a stall, a closed page, lost contact and Stop', () => {
  for (const [spoil, message, client] of [
    [(s) => { s.motor.stuck = true }, /Stall/, true],
    [() => {}, /page was closed/, false],
    [(s) => { s.motor.silent = true }, /Lost contact/, true],
    [(s) => s.link.stop(), /Stopped/, true],
  ]) {
    const s = withStops()
    s.link.home(KEY)
    s.run(2000)
    assert.equal(s.link.homing.phase, 'min')
    spoil(s)
    s.run(4000, client)
    assert.equal(s.link.homing, null)
    assert.match(s.link.message, message)
    assert.equal(s.bus.log.at(-1)[1], 'S')
    assert.equal(s.actual(), null)
  }
})
