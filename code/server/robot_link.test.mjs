import assert from 'node:assert/strict'
import { test } from 'node:test'
import { PracticeBus } from './practice_bus.mjs'
import { encodeCommand, RobotLink, TICK_MS } from './robot_link.mjs'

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

test('enabling holds position, before power without setting limits', () => {
  const s = setup()
  s.calibrate()
  s.bus.log.length = 0
  s.link.enable(KEY)
  assert.deepEqual(s.bus.log.map(([, command]) => command), ['ME1'])
  s.run(1000)
  near(s.actual(), 60, 0.05)
})

test('sends the clamped target immediately and lets the motor set the speed', () => {
  const s = setup()
  s.calibrate()
  s.link.enable(KEY)
  s.link.setGoal(KEY, 999)
  s.motor.velocity = 3
  s.run(TICK_MS)
  near(s.link.sessions.get(KEY).setpoint, 148, 0.001)
  s.run(1000)
  assert.ok(s.link.anyArmed && s.actual() < 148)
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
  s.motor.velocity = 3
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
  assert.ok(s.bus.log.some(([, command]) => command === 'H cycle 5 100 5 1'))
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
  assert.ok(s.bus.log.some(([, command]) => command === 'H cycle 3 60 5 1'))
  assert.match(s.link.message, /at 3 A/)
})

test('H refuses mismatched firmware without moving', () => {
  const s = withStops()
  s.motor.version = '1.0.0'
  s.link.home(KEY)
  s.run(2000)
  assert.match(s.link.message, /does not match RoboDog/)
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

test('serial H cycle uses an extended CAN frame and a padded FD payload', () => {
  const command = 'H cycle 5 60 2 5 1'
  const [can, ext, id, hex, flags] = encodeCommand(ID, command).trim().split(' ')
  assert.deepEqual([can, ext, id, flags], ['can', 'ext', ID, 'Fb'])
  const data = Buffer.from(hex, 'hex')
  assert.equal(data.length, 20)
  assert.deepEqual(data.subarray(0, command.length), Buffer.from(command))
  assert.ok(data.subarray(command.length).every((byte) => byte === 0))
})

test('monitor shows live boards, logs replies, and forwards typed commands', () => {
  const { link, bus } = setup()
  assert.equal(link.monitorState().boards[0].id, ID)
  link.monitorCommand(ID, 'L?')
  assert.deepEqual(link.monitorState().messages.slice(-2), [
    { id: ID, direction: 'TX', text: 'L?' },
    { id: ID, direction: 'RX', text: 'LED1 PC2 LOW' },
  ])
  for (const command of ['MLC5', 'MLV20', 'MLC?', 'MLV?', 'ME1', 'M1.25', 'H cycle 5 60 2 5 1']) {
    link.monitorCommand(ID, command)
    assert.deepEqual(bus.log.at(-1), [ID, command])
  }
})

test('monitor H and H find limits use the managed homing sequence', () => {
  for (const command of ['H', 'H find limits']) {
    const s = setup()
    const { link, bus } = s
    link.monitorCommand(ID, command)
    assert.equal(link.homing.key, KEY)
    assert.equal(link.homing.phase, 'check')
    s.run(500)
    assert.ok(bus.log.some(([, sent]) => sent === 'H ?'))
    assert.ok(!bus.log.some(([, sent]) => sent === command))
  }
})

test('H uses its defaults without issuing current or velocity limit commands', () => {
  const s = withStops()
  s.link.home(KEY)
  s.run(2000)
  const commands = s.bus.log.map(([, command]) => command)
  assert.ok(commands.includes('H cycle 5 100 5 1'))
  assert.ok(!commands.some((command) => /^ML[CV]/.test(command)))
})

test('H refreshes cached initialization status before starting', () => {
  const s = withStops()
  s.link.boards.get(ID).ready = null
  s.link.home(KEY)
  s.run(2000)
  assert.ok(s.bus.log.some(([, command]) => command.startsWith('H cycle')))
})

test('H reports the actual initialization status and does not move a faulted board', () => {
  const s = withStops()
  const send = s.bus.send.bind(s.bus)
  s.bus.send = (id, command) => {
    if (command === 'I') s.link.receive(`rcv ${id} 0310030000000000 E b F`)
    else send(id, command)
  }
  s.link.home(KEY)
  s.run(2000)
  assert.match(s.link.message, /errors 0x10, motor status 3/)
  assert.ok(!s.bus.log.some(([, command]) => command.startsWith('H cycle')))
})

test('H retries a dropped status query and sends the motion command once', () => {
  const s = withStops()
  const send = s.bus.send.bind(s.bus)
  let requests = 0
  s.bus.send = (id, command) => {
    if (command === 'H ?' && ++requests === 1) return
    send(id, command)
  }
  s.link.home(KEY)
  s.run(2000)
  assert.equal(requests, 2)
  assert.equal(s.bus.log.filter(([, command]) => command.startsWith('H cycle')).length, 1)
})

test('explicit motor direction maps both homed endpoints without asking for confirmation', () => {
  const s = withStops()
  const joint = s.map.joints[KEY]
  joint.motor_direction = -1
  s.link.home(KEY)
  s.run(60000)
  assert.equal(s.link.inspect(KEY).blocker, null)
  assert.equal(s.link.state().joints[KEY].check_direction, false)
  s.byHand(-10)
  near(s.actual(), -10, 0.01)
  joint.motor_direction = 1
  near(s.actual(), 150, 0.01)
  joint.motor_direction = null
  near(s.actual(), -10, 0.01)
})

test('enabling refuses a board running a different firmware release', () => {
  const s = setup()
  s.calibrate()
  s.motor.version = '1.3.8'
  s.link.monitorCommand(ID, 'V')
  assert.throws(() => s.link.enable(KEY), /Expected 1\.3\.10/)
  assert.ok(!s.bus.log.some(([, command]) => command === 'ME1'))
})
