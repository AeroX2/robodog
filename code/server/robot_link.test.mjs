import assert from 'node:assert/strict'
import { test } from 'node:test'
import { PracticeBus, practiceMap, readyPracticeLegs } from './practice_bus.mjs'
import { readFileSync } from 'node:fs'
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
  assert.ok(s.bus.log.some(([, command]) => command === 'H cycle 7 100 5 1'))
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
  assert.deepEqual(link.monitorState().messages.slice(-2).map(({ id, direction, text }) => ({ id, direction, text })), [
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
  assert.ok(commands.includes('H cycle 7 100 5 1'))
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

function twoThighs() {
  const s = withStops()
  const otherKey = 'front_right_thigh'
  const otherId = '1F6E83CF'
  s.map.joints[otherKey] = { ...s.map.joints[KEY], motor_id: otherId, urdf_joint: 'other' }
  s.bus.motors.set(otherId, { ...s.motor, stops: [-8, 28] })
  s.run(80)
  return { ...s, otherKey, otherId }
}

test('group homing spaces start frames and maps each board’s endpoints', () => {
  const s = twoThighs()
  const send = s.bus.send.bind(s.bus)
  const starts = []
  s.bus.send = (id, command) => {
    if (command.startsWith('H cycle')) starts.push([id, s.link.now()])
    send(id, command)
  }
  s.link.homeGroup('thigh')
  s.run(2000)
  assert.deepEqual(starts.map(([id]) => id), [ID, s.otherId])
  assert.equal(starts[1][1] - starts[0][1], TICK_MS)
  assert.ok(s.motor.cycle && s.bus.motors.get(s.otherId).cycle)
  s.run(60000)
  assert.equal(s.link.session(s.otherKey).home.low, -8)
  assert.equal(s.link.session(s.otherKey).home.high, 28)
  assert.match(s.link.message, /2\/2 thighs/)
})

test('a group waits for every board and stops the others when one stalls', () => {
  const blocked = twoThighs()
  blocked.bus.motors.get(blocked.otherId).version = '1.3.8'
  blocked.link.homeGroup('thigh')
  blocked.run(2000)
  assert.ok(!blocked.bus.log.some(([, command]) => command.startsWith('H cycle')))

  const s = twoThighs()
  s.link.homeGroup('thigh')
  s.run(2000)
  s.motor.stuck = true
  s.run(80)
  assert.equal(s.bus.motors.get(s.otherId).cycle, null)
  assert.match(s.link.message, /Group stopped/)
})

test('group sends no H cycle while a board reports it is still waiting for rest', () => {
  const s = twoThighs()
  const send = s.bus.send.bind(s.bus)
  s.bus.send = (id, command) => {
    if (id === s.otherId && command === 'H check') s.bus.say(id, 'Waiting for rest (500 ms)')
    else send(id, command)
  }
  s.link.homeGroup('thigh')
  s.run(3000)
  assert.ok(!s.bus.log.some(([, command]) => command.startsWith('H cycle')))
  assert.match(s.link.message, /Waiting for rest \(500 ms\).*0\/2/)
})

test('group stops before sending another H cycle if a board misses its start acknowledgement', () => {
  const s = twoThighs()
  const send = s.bus.send.bind(s.bus)
  const starts = []
  s.bus.send = (id, command) => {
    if (command.startsWith('H cycle')) starts.push(id)
    else send(id, command)
  }
  s.link.homeGroup('thigh')
  s.run(3000)
  assert.deepEqual(starts, [ID])
  assert.match(s.link.message, /did not start the search.*Group stopped/)
})

test('turn on homed group enables only motors with accepted results', () => {
  const s = twoThighs()
  s.map.joints[KEY].motor_direction = -1
  s.map.joints[s.otherKey].motor_direction = -1
  const hipId = '1F7883C6'
  s.map.joints.front_left_hip = { ...s.map.joints[KEY], motor_id: hipId }
  s.bus.motors.set(hipId, { ...s.motor })
  s.run(80)
  s.link.homeGroup('thigh')
  assert.throws(() => s.link.enableHomedGroup(), /No motors/)
  s.run(60000)
  assert.deepEqual(s.link.state().homedGroup, { part: 'thigh', ready: 2 })
  assert.ok(!s.bus.log.some(([, command]) => command === 'ME1'))
  s.link.enableHomedGroup()
  assert.deepEqual(s.bus.log.filter(([, command]) => command === 'ME1'), [[ID, 'ME1'], [s.otherId, 'ME1']])
  assert.equal(s.link.state().homedGroup.ready, 0)
})

test('a rejected range cannot be enabled by the homed group action', () => {
  const s = twoThighs()
  s.map.joints[KEY].motor_direction = -1
  s.map.joints[s.otherKey].motor_direction = -1
  s.map.joints[s.otherKey].motor_rad_per_deg = -1
  s.link.homeGroup('thigh')
  s.run(60000)
  assert.match(s.link.message, /1\/2 thighs/)
  assert.equal(s.link.state().homedGroup.ready, 1)
  s.link.enableHomedGroup()
  assert.deepEqual(s.bus.log.filter(([, command]) => command === 'ME1'), [[ID, 'ME1']])
})

test('a stopped homing group cannot turn on motors', () => {
  const s = twoThighs()
  s.link.homeGroup('thigh')
  s.run(2000)
  s.link.stop()
  s.run(80)
  assert.equal(s.link.state().homedGroup, null)
  assert.throws(() => s.link.enableHomedGroup(), /No motors/)
})

test('turn on group enables every ready joint of that part and names the ones it skipped', () => {
  const s = setup()
  s.calibrate()
  s.map.joints.front_right_thigh = { ...s.map.joints[KEY], motor_id: '1F6E83CF' } // never heard on the bus
  s.bus.log.length = 0
  s.link.enableGroup('thigh')
  assert.deepEqual(s.bus.log.filter(([, command]) => command === 'ME1'), [[ID, 'ME1']])
  assert.ok(s.link.state().joints[KEY].armed)
  assert.match(s.link.message, /Turned on 1 thigh\. Skipped front right thigh: Motor not heard/)
  s.link.enableGroup('thigh') // already on: nothing new to send
  assert.equal(s.bus.log.filter(([, command]) => command === 'ME1').length, 1)
})

test('turn on group refuses when no joint of that part can turn on', () => {
  const s = setup()
  assert.throws(() => s.link.enableGroup('thigh'), /No thighs turned on\. front left thigh: Run H/)
  assert.throws(() => s.link.enableGroup('knee'), /No knee joints/)
  assert.ok(!s.bus.log.some(([, command]) => command === 'ME1'))
})

test('every practice leg is ready to turn on, using the real CAN IDs', () => {
  const map = JSON.parse(readFileSync(new URL('../motor_map.json', import.meta.url), 'utf8'))
  const fake = practiceMap(map)
  let clock = 1000
  let link
  const bus = new PracticeBus(Object.values(fake.joints).map((joint) => joint.motor_id), (line) => link.receive(line))
  link = new RobotLink({ send: (id, command) => bus.send(id, command), readMap: () => fake, now: () => clock, saveGearing: () => {} })
  readyPracticeLegs(link, bus, fake)
  for (let t = 0; t < 5000; t += TICK_MS) {
    clock += TICK_MS
    link.heartbeat()
    bus.tick()
    link.tick()
  }
  for (const [key, joint] of Object.entries(map.joints)) {
    if (joint.motor_id) assert.equal(fake.joints[key].motor_id, joint.motor_id)
    assert.equal(link.inspect(key).blocker, null, key)
  }
  for (const part of ['hip', 'thigh', 'knee']) link.enableGroup(part)
  assert.equal(Object.values(link.state().joints).filter((joint) => joint.armed).length, Object.keys(map.joints).length)
})

function walkSetup() {
  const s = setup({ gearing: 0.2 })
  const keys = ['front_left', 'front_right', 'back_left', 'back_right']
    .flatMap((leg) => [`${leg}_thigh`, `${leg}_knee`])
  const hipId = '1F7883C6'
  for (const [index, key] of [...keys, 'back_left_hip'].entries()) {
    const id = key === KEY ? ID : key.endsWith('_hip') ? hipId : (0x1F000100 + index).toString(16).toUpperCase()
    s.map.joints[key] = { ...s.map.joints[KEY], motor_id: id }
    if (key !== KEY) s.bus.motors.set(id, { ...s.motor })
  }
  s.run(500)
  for (const key of keys) s.link.session(key).reference = { degrees: 70, motor: 0 }
  s.bus.log.length = 0
  const frames = Array.from({ length: 61 }, (_, i) =>
    Object.fromEntries(keys.map((key) => [key, 70 + 2 * Math.sin(i / 60 * 2 * Math.PI)])))
  return { ...s, keys, hipId, frames }
}

test('hardware walk repeats and stops using only the eight thigh and knee IDs', () => {
  const s = walkSetup()
  const owner = {}
  s.link.startWalk(s.frames, owner)
  assert.equal(s.bus.log.filter(([, command]) => command === 'ME1').length, 8)
  assert.ok(!s.bus.log.some(([id]) => id === s.hipId))
  assert.equal(s.link.state().walkPhase, null)
  for (let i = 0; i < 30; i++) {
    s.link.walkHeartbeat(owner)
    s.run(500)
  }
  assert.equal(s.link.state().walking, true)
  near(s.link.state().walkPhase, 0.2667, 0.001)
  assert.ok(s.bus.log.some(([, command]) => command.startsWith('M0.')))
  s.link.stopWalk()
  s.run(80)
  assert.equal(s.link.state().walking, false)
  assert.ok([...s.bus.motors.values()].every((motor) => !motor.on))
  assert.equal(s.bus.log.filter(([, command]) => command === 'S').length, 8)
  assert.ok(!s.bus.log.some(([id, command]) => id === s.hipId && /^(M|S$)/.test(command)))
})

test('hardware walk validates all joints before enabling and stops without its owner', () => {
  const s = walkSetup()
  const owner = {}
  const brokenFrames = s.frames.map((frame) => ({ ...frame, [KEY]: Infinity }))
  assert.throws(() => s.link.startWalk(brokenFrames, owner), /Invalid walk test trajectory/)
  assert.ok(!s.bus.log.some(([, command]) => command === 'ME1'))
  s.link.startWalk(s.frames, owner)
  for (let i = 0; i < 10; i++) {
    s.link.walkHeartbeat({})
    s.run(500)
  }
  assert.equal(s.link.state().walking, false)
  assert.match(s.link.message, /stopped responding/)
  assert.ok([...s.bus.motors.values()].every((motor) => !motor.on))
})

test('a previous homing result in memory does not cap a new 7 A search', () => {
  const s = withStops()
  s.motor.found = { low: -8, high: 25, amps: 5, travel: 60 }
  s.link.home(KEY)
  s.run(2000)
  assert.ok(s.bus.log.some(([, command]) => command === 'H cycle 7 100 5 1'))
})

test('a stored cap hidden by an in-memory result is applied after the firmware rejects the higher cap', () => {
  const s = withStops()
  s.motor.saved = { low: -8, high: 25, amps: 5, travel: 60 }
  s.motor.found = { ...s.motor.saved }
  s.link.home(KEY)
  s.run(2000)
  assert.deepEqual(s.bus.log.filter(([, command]) => command.startsWith('H cycle')).map(([, command]) => command),
    ['H cycle 7 100 5 1', 'H cycle 5 60 5 1'])
  assert.equal(s.link.homing.phase, 'min')
})

test('walk uses joint readiness and takes over an already enabled thigh', () => {
  const s = walkSetup()
  s.map.joints[KEY].motor_direction = 1
  s.link.session(KEY).home = { low: -20, high: 20, sign: 1, checked: false }
  s.link.enable(KEY)
  s.link.setGoal(KEY, 100)
  s.link.startWalk(s.frames, {})
  assert.equal(s.link.state().walking, true)
  assert.equal(s.link.session(KEY).goal, 70)
  assert.equal(s.bus.log.filter(([id, command]) => id === ID && command === 'ME1').length, 1)
})

test('walk still refuses an unconfirmed direction or armed hip', () => {
  const s = walkSetup()
  s.link.session(KEY).home = { low: -20, high: 20, sign: 1, checked: false }
  assert.throws(() => s.link.startWalk(s.frames, {}), /Check the direction/)
  s.link.session('back_left_hip').armed = true
  assert.throws(() => s.link.startWalk(s.frames, {}), /Turn off the hips/)
  assert.ok(!s.bus.log.some(([, command]) => command === 'ME1'))
})

test('reconnect restores a referenced walk joint without running homing', () => {
  const s = setup({ gearing: 0.2 })
  s.map.joints[KEY].motor_direction = 1
  s.motor.found = { low: -20, high: 20, amps: 10, travel: 100 }
  s.link.boards.clear()
  s.bus.log.length = 0
  s.run(500)
  assert.equal(s.link.inspect(KEY).blocker, null)
  assert.equal(s.link.inspect(KEY).actual, 70)
  assert.ok(s.bus.log.some(([, command]) => command === 'H ?'))
  assert.ok(!s.bus.log.some(([, command]) => command.startsWith('H cycle') || command === 'ME1'))
})

test('reconnect does not use saved-only endpoints as live references', () => {
  const s = setup({ gearing: 0.2 })
  s.map.joints[KEY].motor_direction = 1
  s.motor.saved = { low: -20, high: 20, amps: 10, travel: 100 }
  s.link.boards.clear()
  s.run(500)
  assert.equal(s.link.inspect(KEY).actual, null)
})

test('walk eases from the measured pose into the same absolute trajectory as the simulator', () => {
  const s = walkSetup()
  s.link.session(KEY).reference.degrees = -7
  s.link.startWalk(s.frames, {})
  const motor = s.link.walk.motors.find(({ key }) => key === KEY)
  assert.equal(s.link.session(KEY).goal, -7)
  assert.deepEqual(motor.goals, s.frames.map((frame) => frame[KEY]))
  s.run(1000)
  near(s.link.session(KEY).goal, 31.5)
})

test('walk reports an out-of-range simulator path without moving any joint', () => {
  const s = walkSetup()
  const wide = s.frames.map((frame) => ({ ...frame, [KEY]: frame[KEY] + 100 }))
  assert.throws(() => s.link.startWalk(wide, {}), /simulator walk exceeds its joint range/)
  assert.ok(!s.bus.log.some(([, command]) => command === 'ME1'))
})

test('hardware walk changes pace without jumping phase or changing motor limits', () => {
  const s = walkSetup()
  const owner = {}
  s.link.startWalk(s.frames, owner, 0.5)
  s.run(2400)
  const phase = s.link.state().walkPhase
  near(phase, 0.0333, 0.001)
  s.link.setWalkSpeed(2, {})
  assert.equal(s.link.walk.speed, 0.5)
  s.link.setWalkSpeed(2, owner)
  assert.equal(s.link.state().walkPhase, phase)
  s.link.walkHeartbeat(owner)
  s.run(600)
  near(s.link.state().walkPhase, phase + 0.2, 0.001)
  assert.throws(() => s.link.setWalkSpeed(0, owner), /Invalid walk speed/)
  assert.ok(!s.bus.log.some(([, command]) => /^ML[CV]/.test(command)))
})

test('CAN history retains separate controller logs and delivers updates in order', () => {
  const s = twoThighs()
  s.bus.say(ID, 'Stall without confirmed travel')
  const last = s.link.monitorHistory().at(-1)
  assert.equal(last.time, s.link.now())
  for (let i = 0; i < 550; i++) s.bus.say(s.otherId, `H run ${i}`)
  const history = s.link.monitorHistory()
  assert.ok(history.includes(last))
  const updates = s.link.monitorHistory(last.sequence)
  assert.equal(updates.length, 500)
  assert.equal(updates[0].text, 'H run 50')
  assert.equal(updates.at(-1).text, 'H run 549')
  assert.deepEqual(s.link.monitorHistory(updates.at(-1).sequence), [])
})

test('a failed group search records the reason against the affected controller', () => {
  const s = twoThighs()
  s.link.homeGroup('thigh')
  s.run(2000)
  s.motor.stuck = true
  s.run(80)
  const failures = s.link.monitorHistory().filter((line) => line.direction === 'ERROR')
  assert.equal(failures.length, 1)
  assert.equal(failures[0].id, ID)
  assert.match(failures[0].text, /Stall/)
})
