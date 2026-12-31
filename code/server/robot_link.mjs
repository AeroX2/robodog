// Drives the leg motors over CAN and tracks where they really are.
//
// The motors report shaft radians measured from wherever they were at power-up,
// so each joint must be matched to the simulator after every power-up. The H
// command does that: the board finds both mechanical stops, and those two motor
// angles become the simulator's lower and upper limits. A joint can also be
// "captured" by hand at its limits. Gearing and direction are kept in
// motor_map.json.
//
// The firmware has no limits of its own and holds its last target if commands
// stop. Everything that keeps the robot safe therefore happens here.
import { resolveLimit } from '../src/limits.mjs'
import { JOINT_LIMIT_MARGIN as LIMIT_MARGIN, WALK_CYCLE_MS, WALK_FRAME_COUNT, WALK_MIN_SPEED, WALK_MAX_SPEED, interpolateWalkAngle, walkFramePosition } from '../src/walk.mjs'

const DEG = 180 / Math.PI
export const TICK_MS = 40
const STALE_MS = 500 // an enabled motor silent for this long stops everything
const LOST_MS = 2000 // silent for this long may mean a reboot, which moves zero
const CLIENT_LOST_MS = 2500 // no browser: hold position
const OUTSIDE_TOLERANCE = 5 // degrees past a limit that enabling still accepts
const BLOCKED_DEG = 15 // Check for progress when this far from the target.
const PROGRESS_RAD = 0.01
const BLOCKED_MS = 500
const RESEND_MS = 500
const MIN_CAPTURE_RAD = 0.5
const MOTOR_READY = 4 // SimpleFOC FOCMotorStatus::motor_ready
// H cycle <amps> <max travel> <speed> <min stroke>, in motor radians.
// See firmware/src/app/rotation_limits.cpp in moteus-controller.
export const HOME = { amps: 7, travel: 100, speed: 5, minimum: 1 }
// Match custom_firmware_version in moteus-controller/firmware/platformio.ini.
export const REQUIRED_FIRMWARE = '1.3.10'
const VERSION_RETRY_MS = 1000
const HOME_REST_MS = 1000 // the board wants 500 ms at rest before it starts
const HOME_QUERY_INTERVAL_MS = 120
const HOME_PREFLIGHT_TIMEOUT_MS = 2500
const HOME_REPLY_MS = 1000
const WALK_ENTRY_MS = 2000
const WALK_JOINTS = ['front_left', 'front_right', 'back_left', 'back_right']
  .flatMap((leg) => [`${leg}_thigh`, `${leg}_knee`])
const HOME_GEARING_TOLERANCE = 0.1 // a bigger change than this may be a jam
const HOME_FAILED = /^(Stall|Stopped|Invalid|Short stroke|Unstable|Driver or|Timeout|No contact|Center blocked|Center overshoot|Shaft |Travel exceeded|Check |Motor enabled|Rejected|Waiting|Need |Stroke mismatch|Search speed|Auto travel|FW )/
const HOME_PHASES = [['Seeking minimum', 'min'], ['Seeking maximum', 'max'], ['Centering', 'center']]

const clamp = (value, low, high) => Math.min(high, Math.max(low, value))
const validWalkSpeed = (speed) => Number.isFinite(speed) && speed >= WALK_MIN_SPEED && speed <= WALK_MAX_SPEED
const spoken = (key) => key.replaceAll('_', ' ')

const versionMismatch = (version) => `Firmware ${version} does not match RoboDog. Expected ${REQUIRED_FIRMWARE}.`

export function encodeCommand(id, command) {
  const bytes = Buffer.from(command + '\0', 'ascii')
  const length = [1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64].find((size) => size >= bytes.length)
  if (!length) throw new Error('CAN command is too long.')
  const payload = Buffer.alloc(length)
  bytes.copy(payload)
  return `can ext ${id} ${payload.toString('hex').toUpperCase()} Fb\r\n`
}

export class RobotLink {
  /**
   * @param send (id, command) => void
   * @param readMap () => motor map; saveGearing (key, radPerDeg) => void
   */
  constructor({ send, readMap, saveGearing, now = Date.now }) {
    Object.assign(this, { readMap, saveGearing, now })
    this.messages = []
    this.history = new Map()
    this.sequence = 0
    this.send = (id, command) => {
      this.record(id, 'TX', command)
      send(id, command)
    }
    this.boards = new Map()
    this.sessions = new Map()
    this.message = ''
    this.lastClient = now()
    this.repeatStop = false
    this.homingById = new Map()
    this.homingBatch = null
    this.completedHoming = null
    this.walk = null
    this.nextGroupQueryAt = 0
  }

  record(id, direction, text) {
    const line = { id, direction, text, time: this.now(), sequence: ++this.sequence }
    if (!this.history.has(id)) this.history.set(id, [])
    const log = this.history.get(id)
    log.push(line)
    if (log.length > 500) log.shift()
    this.messages.push(line)
    if (this.messages.length > 100) this.messages.shift()
  }

  monitorHistory(after = 0) {
    const messages = []
    for (const log of this.history.values()) {
      for (let i = log.length - 1; i >= 0 && log[i].sequence > after; i--) messages.push(log[i])
    }
    return messages.sort((a, b) => a.sequence - b.sequence)
  }

  monitorCommand(id, text) {
    const command = typeof text === 'string' ? text.trim() : ''
    if (!this.boards.has(id) || this.now() - this.boards.get(id).seen >= STALE_MS) throw new Error('Select a live controller.')
    if (/^H(?:\s+find\s+limits)?$/i.test(command)) {
      const { joints } = this.readMap()
      const joint = Object.keys(joints).find((key) => joints[key].motor_id === id)
      if (!joint) throw new Error('Assign this controller to a joint before finding its limits.')
      this.home(joint)
      return
    }
    if (!/^[\x20-\x7e]{1,63}$/.test(command)) throw new Error('Enter one ASCII CAN command, up to 63 bytes.')
    this.send(id, command)
  }

  monitorState() {
    return {
      boards: [...this.boards].filter(([, board]) => this.now() - board.seen < STALE_MS)
        .map(([id, board]) => ({ id, angle: board.angle, velocity: board.velocity, ready: board.ready })),
      messages: this.messages,
    }
  }

  /** Feeds one line of text from the CAN adapter. */
  receive(line) {
    const [kind, idText, hex] = line.trim().split(/\s+/)
    if (kind?.toLowerCase() !== 'rcv' || !hex || !/^[0-9a-f]+$/i.test(idText) || !/^([0-9a-f]{2})+$/i.test(hex)) return
    const id = idText.toUpperCase().padStart(8, '0')
    const data = Buffer.from(hex, 'hex')
    const now = this.now()
    if (data[0] === 0x00 && data.length >= 9) {
      const angle = data.readFloatLE(1)
      if (!Number.isFinite(angle)) return
      let board = this.boards.get(id)
      if (!board || now - board.seen > LOST_MS) {
        this.forget(id)
        board = { ready: null, version: null, versionRequestedAt: -Infinity }
        this.boards.set(id, board)
        this.send(id, 'I') // init status: did it start up healthy?
        this.send(id, 'U40') // report position every 40 ms
      }
      board.angle = angle
      const velocity = data.readFloatLE(5)
      board.velocity = Number.isFinite(velocity) ? velocity : null
      board.seen = now
    } else if (data[0] === 0x03 && data.length >= 3) {
      const board = this.boards.get(id)
      const init = { errors: data[1], status: data[2] }
      if (board) board.ready = init.errors === 0 && init.status === MOTOR_READY
      const homing = this.homingById.get(id)
      if (homing?.phase === 'check') homing.init = init
      this.record(id, 'RX', `Init errors=${data[1]} motor status=${data[2]}`)
    } else if (data[0] === 0x04) {
      const text = data.subarray(1).toString('latin1').replace(/\0.*$/s, '').trim()
      this.record(id, 'RX', text)
      const version = text.match(/^FW (\d+\.\d+\.\d+)(?:\+|$)/)?.[1]
      const board = this.boards.get(id)
      if (board && version) board.version = version
      const homing = this.homingById.get(id)
      if (homing) this.homingReply(homing, text, version)
      else if (board?.walkReference) this.restoreWalkReference(id, board, text)
    } else if (data[0] === 0x01 && data.length >= 8) {
      this.record(id, 'RX', `Driver ready=${data[2]} fault=${data[3]} registers=${data.subarray(1, 8).toString('hex')}`)
    }
  }

  restoreWalkReference(id, board, text) {
    const query = board.walkReference
    if (this.now() - query.at > HOME_REPLY_MS) {
      board.walkReference = null
      return
    }
    if (text === 'Referenced (motor rad)') query.referenced = true
    else if (/^(Saved only|No calibration)/.test(text)) board.walkReference = null
    else if (query.referenced) {
      const range = text.match(/^min=(\S+) max=(\S+)/)
      if (!range) return
      board.walkReference = null
      const [, low, high] = range.map(Number)
      const joint = this.readMap().joints[query.key]
      const session = this.sessions.get(query.key)
      if (joint?.motor_id !== id || session?.reference || session?.home ||
          !Number.isFinite(low) || !Number.isFinite(high) || high - low < HOME.minimum) return
      this.session(query.key).home = { low, high, sign: Math.sign(joint.motor_rad_per_deg) || 1, checked: false }
    }
  }

  /** Drops what was learned about a motor whose zero may have moved. */
  forget(id) {
    for (const [key, joint] of Object.entries(this.readMap().joints)) if (joint.motor_id === id) this.sessions.delete(key)
  }

  session(key) {
    if (!this.sessions.has(key)) this.sessions.set(key, { ends: [null, null], reference: null, home: null, armed: false })
    return this.sessions.get(key)
  }

  inspect(key) {
    const joint = this.readMap().joints[key]
    const board = joint.motor_id ? this.boards.get(joint.motor_id) : undefined
    const age = board ? this.now() - board.seen : Infinity
    const session = this.sessions.get(key)
    const online = age < STALE_MS
    const limits = [resolveLimit(joint, 0), resolveLimit(joint, 1)]
    let gearing = joint.motor_rad_per_deg
    if (gearing && joint.motor_direction) gearing = Math.abs(gearing) * joint.motor_direction
    let reference = session?.reference ?? null
    const home = session?.home
    if (home) {
      // The two stops H found are the two limits in the simulator.
      const sign = joint.motor_direction ?? home.sign
      gearing = (sign * (home.high - home.low)) / (limits[1].degrees - limits[0].degrees)
      reference = { degrees: limits[0].degrees, motor: sign > 0 ? home.low : home.high }
    }
    const known = online && gearing && reference
    const actual = known ? reference.degrees + (board.angle - reference.motor) / gearing : null
    let blocker = null
    if (!joint.motor_id) blocker = 'No motor ID'
    else if (!online) blocker = 'Motor not heard'
    else if (this.homingById.has(joint.motor_id)) blocker = 'Finding its limits'
    else if (limits.some((limit) => limit.unsure)) blocker = 'Confirm both limits in the Limits tab'
    else if (actual === null) blocker = 'Run H to find its limits'
    else if (home && !home.checked && !joint.motor_direction) blocker = 'Check the direction first'
    else if (board.ready !== true) blocker = board.ready === null ? 'Waiting for motor status' : 'Motor did not start up properly'
    else if (!board.version) blocker = 'Waiting for firmware version'
    else if (board.version !== REQUIRED_FIRMWARE) blocker = versionMismatch(board.version)
    else if (actual < limits[0].degrees - OUTSIDE_TOLERANCE || actual > limits[1].degrees + OUTSIDE_TOLERANCE) blocker = 'Position is outside its limits: capture it again'
    return { joint, board, session, online, limits, gearing, reference, actual, blocker }
  }

  /** Has the board find both stops with H. It ends at the midpoint, motor off. */
  home(key) {
    if (this.homing) throw new Error(`Wait for ${spoken(this.homing.key)} to finish first.`)
    if (this.homingBatch) throw new Error('Wait for the group homing run to finish.')
    this.startHoming(key)
  }

  homeGroup(part) {
    if (!['hip', 'thigh', 'knee'].includes(part)) throw new Error('Unknown joint group.')
    if (this.anyArmed) throw new Error('Turn off the motors and stop any active homing before starting a group.')
    const joints = Object.entries(this.readMap().joints)
      .filter(([key, joint]) => key.endsWith(`_${part}`) && joint.motor_id)
      .map(([key]) => key)
    if (!joints.length) throw new Error(`No controllers are assigned to the ${part}s.`)
    for (const key of joints) {
      if (!this.inspect(key).online) throw new Error(`${spoken(key)} is offline.`)
    }
    this.completedHoming = null
    this.homingBatch = { part, total: joints.length, completed: 0, starting: false, results: [] }
    try {
      for (const key of joints) this.startHoming(key)
    } catch (error) {
      this.stop(`Group homing could not start. ${error.message}`)
    }
  }

  startHoming(key) {
    const { joint, online } = this.inspect(key)
    if (!online) throw new Error('That motor is not reporting its position.')
    const session = this.session(key)
    if (session.armed) throw new Error('Turn this motor off before finding its limits.')
    Object.assign(session, { ends: [null, null], reference: null, home: null })
    const id = joint.motor_id
    this.homingById.set(id, { key, id, phase: 'check', since: this.now(), init: null, lastQueryAt: this.now(), version: null, status: false, rest: null, saved: null, referenced: false })
    this.message = ''
    this.send(id, 'S')
  }

  homingReply(homing, text, version) {
    if (homing.phase === 'check') {
      if (version) homing.version = version
      if (/^(Disabled, shaft stable|Waiting for rest|Waiting for 500 ms|Motor enabled|Invalid shaft reading)/.test(text))
        homing.rest = text
      if (/^(Saved only|No calibration|Referenced)/.test(text)) {
        homing.status = true
        homing.useSavedCaps = text.startsWith('Saved only')
      }
      const saved = text.match(/cap A=([\d.]+) rad=([\d.]+)/)
      if (saved) homing.saved = { amps: Number(saved[1]), travel: Number(saved[2]) }
      return
    }
    if (homing.phase === 'read') {
      if (text.startsWith('Referenced')) homing.referenced = true
      const found = text.match(/^min=(\S+) max=(\S+)/)
      if (found && homing.referenced) this.homingDone(homing, Number(found[1]), Number(found[2]))
      return
    }
    if (homing.phase === 'start' && text === 'Check saved limits' && homing.saved && !homing.useSavedCaps &&
        (homing.saved.amps < HOME.amps || homing.saved.travel < HOME.travel)) {
      homing.useSavedCaps = true
      return this.beginHoming(homing, this.now())
    }
    if (HOME_FAILED.test(text)) return this.homingFailed(homing, text)
    const phase = HOME_PHASES.find(([start]) => text.startsWith(start))
    if (phase) homing.phase = phase[1]
    else if (text === 'Center reached, disabled' && homing.phase === 'center') {
      Object.assign(homing, { phase: 'read', since: this.now() })
      this.send(homing.id, 'H ?')
    }
  }

  homingFailed(homing, reason) {
    const { key, id } = homing
    this.record(id, 'ERROR', `H did not finish on ${spoken(key)}: ${reason}`)
    const batch = this.homingBatch
    if (batch) return this.stop(`H did not finish on ${spoken(key)}: ${reason}. Group stopped after ${batch.completed}/${batch.total} joints.`)
    this.homingById.delete(id)
    this.send(id, 'S')
    this.message = `H did not finish on ${spoken(key)}: ${reason}. That motor is off.`
  }

  homingDone(homing, low, high) {
    const { key, id, amps } = homing
    if (!(high - low >= HOME.minimum)) return this.homingFailed(homing, 'the board reported no usable range')
    this.homingById.delete(id)
    this.send(id, 'S')
    if (this.homingBatch) this.homingBatch.completed += 1
    const joint = this.readMap().joints[key]
    const before = joint.motor_rad_per_deg
    const session = this.session(key)
    session.home = { low, high, sign: before ? Math.sign(before) : joint.motor_direction ?? 1, checked: false }
    const { gearing } = this.inspect(key)
    this.message = `Found both limits of ${spoken(key)}${amps < HOME.amps ? ` at ${amps} A` : ''}.`
    if (before && Math.abs(Math.abs(gearing / before) - 1) > HOME_GEARING_TOLERANCE) {
      this.record(id, 'ERROR', `H travel changed: measured ${(high - low).toFixed(3)} rad, expected ${Math.abs((high - low) * before / gearing).toFixed(3)} rad`)
      this.message = `${spoken(key)} moved a different distance than last time. ${joint.motor_direction ? 'Check nothing jammed it.' : 'Check nothing jammed it, then check the direction again.'}`
      return
    }
    this.homingBatch?.results.push({ key, id, home: session.home })
    if (!before && !joint.motor_direction) return
    session.home.checked = true
    this.saveGearing(key, Math.abs(gearing) * session.home.sign)
  }

  /** H cannot tell which stop is which, so the user checks once per joint. */
  confirmDirection(key, matches) {
    const { home } = this.session(key)
    if (!home || home.checked || this.readMap().joints[key].motor_direction) return
    if (!matches) home.sign *= -1
    home.checked = true
    this.saveGearing(key, this.inspect(key).gearing)
    this.message = ''
  }

  tickHoming(homing, now, clientLost) {
    if (clientLost) return this.homingFailed(homing, 'the simulator page was closed')
    if (!this.inspect(homing.key).online) return this.stop(`Lost contact with ${spoken(homing.key)} during H. All motors were told to stop.`)
    const waited = now - homing.since
    if (homing.phase === 'check') {
      if (homing.init && (homing.init.errors !== 0 || homing.init.status !== MOTOR_READY))
        return this.homingFailed(homing, `the board reported initialization errors 0x${homing.init.errors.toString(16)}, motor status ${homing.init.status} (expected 4)`)
      if (homing.version && homing.version !== REQUIRED_FIRMWARE)
        return this.homingFailed(homing, versionMismatch(homing.version))
      const query = !homing.init ? 'I'
        : !homing.version ? 'V'
        : !homing.status ? 'H ?'
        : homing.rest !== 'Disabled, shaft stable' ? 'H check' : null
      if (query) {
        if (waited >= HOME_PREFLIGHT_TIMEOUT_MS) {
          const reason = query === 'H check' && homing.rest ? homing.rest : `the board did not answer ${query}`
          return this.homingFailed(homing, reason)
        }
        if (now - homing.lastQueryAt >= HOME_QUERY_INTERVAL_MS &&
            (!this.homingBatch || now >= this.nextGroupQueryAt)) {
          if (this.homingBatch) this.nextGroupQueryAt = now + TICK_MS
          homing.lastQueryAt = now
          this.send(homing.id, query)
        }
        return
      }
      if (!this.homingBatch && waited >= HOME_REST_MS) this.beginHoming(homing, now)
    } else if (homing.phase === 'start' && waited > HOME_REPLY_MS) this.homingFailed(homing, 'the board did not start the search')
    else if (homing.phase === 'read' && waited > HOME_REPLY_MS) this.homingFailed(homing, 'the board did not report what it found')
    else if (now > homing.deadline) this.homingFailed(homing, 'it took too long')
  }

  beginHoming(homing, now) {
    // H ? also reports the last in-memory result, which does not cap a new cycle.
    const saved = homing.useSavedCaps ? homing.saved : null
    homing.amps = Math.min(HOME.amps, saved?.amps ?? Infinity)
    const travel = Math.min(HOME.travel, saved?.travel ?? Infinity)
    Object.assign(homing, { phase: 'start', since: now, deadline: now + 3 * (13000 + (1500 * travel) / HOME.speed) })
    this.send(homing.id, `H cycle ${homing.amps} ${Number(travel.toFixed(2))} ${HOME.speed} ${HOME.minimum}`)
  }

  /** The leg is being held at one of its limits right now. */
  capture(key, end) {
    const { joint, board, online, limits } = this.inspect(key)
    const session = this.session(key)
    if (session.armed || this.homingById.has(joint.motor_id)) throw new Error('Turn this motor off before capturing.')
    session.home = null
    if (!online) throw new Error('That motor is not reporting its position.')
    if (limits[end].unsure) throw new Error('Set this limit in the Limits tab first.')
    const point = { degrees: limits[end].degrees, motor: board.angle }
    const other = session.ends[1 - end]
    if (other) {
      const turned = point.motor - other.motor
      if (Math.abs(turned) < MIN_CAPTURE_RAD) throw new Error('The motor barely turned between the two limits.')
      this.saveGearing(key, turned / (point.degrees - other.degrees))
    } else if (joint.motor_rad_per_deg === null) {
      this.message = 'Now move it to the other limit and capture that too.'
    }
    session.ends[end] = point
    session.reference = point
  }

  startWalk(frames, client, speed = 1) {
    if (!validWalkSpeed(speed)) throw new Error('Invalid walk speed.')
    if (this.walk) throw new Error('The hardware walk is already running.')
    if (this.homing) throw new Error('Wait for homing to finish before starting the walk test.')
    if ([...this.sessions].some(([key, session]) => session.armed && !WALK_JOINTS.includes(key)))
      throw new Error('Turn off the hips before starting the walk test.')
    if (!Array.isArray(frames) || frames.length !== WALK_FRAME_COUNT || frames.some((frame) =>
      !frame || Object.keys(frame).length !== WALK_JOINTS.length ||
      WALK_JOINTS.some((key) => !Number.isFinite(frame[key]))))
      throw new Error('Invalid walk test trajectory.')
    const motors = WALK_JOINTS.map((key) => {
      if (!this.readMap().joints[key]) throw new Error(`Missing ${spoken(key)}.`)
      const { joint, actual, limits, blocker, session } = this.inspect(key)
      if (blocker) throw new Error(`${spoken(key)}: ${blocker}.`)
      const lower = limits[0].degrees + LIMIT_MARGIN
      const upper = limits[1].degrees - LIMIT_MARGIN
      const goals = frames.map((frame) => frame[key])
      if (goals.some((goal) => goal < lower - 1e-6 || goal > upper + 1e-6))
        throw new Error(`${spoken(key)}: the simulator walk exceeds its joint range. Adjust the foot path in the preview.`)
      return { key, id: joint.motor_id, actual, goals, session }
    })
    if (new Set(motors.map(({ id }) => id)).size !== motors.length)
      throw new Error('The walk test needs a separate controller for each joint.')
    for (const { key, session, actual } of motors) {
      if (session.armed) {
        Object.assign(session, { goal: actual, progress: null, clientLost: false })
      } else {
        this.enable(key)
      }
    }
    this.heartbeat()
    const time = this.now()
    this.walk = { motors, time, client, lastSeen: time, speed, phase: 0, phaseAt: time + WALK_ENTRY_MS }
    this.message = 'Hardware walk running on thighs and knees.'
  }

  stopWalk(reason = 'Hardware walk stopped. Thighs and knees are off.') {
    if (!this.walk) return
    const { motors } = this.walk
    this.walk = null
    for (const { id, session } of motors) {
      session.armed = false
      this.send(id, 'S')
    }
    this.message = reason
  }

  walkHeartbeat(client) {
    if (this.walk && this.walk.client === client) this.walk.lastSeen = this.now()
  }

  walkPhase(now) {
    const { phase, phaseAt, speed } = this.walk
    const elapsed = now - phaseAt
    return elapsed < 0 ? null : (phase + elapsed * speed / WALK_CYCLE_MS) % 1
  }

  setWalkSpeed(speed, client) {
    if (!this.walk || this.walk.client !== client) return
    if (!validWalkSpeed(speed)) throw new Error('Invalid walk speed.')
    const now = this.now()
    const phase = this.walkPhase(now)
    if (phase !== null) Object.assign(this.walk, { phase, phaseAt: now })
    this.walk.speed = speed
  }

  tickWalk(now) {
    const { motors, time, lastSeen } = this.walk
    if (now - lastSeen > CLIENT_LOST_MS) return this.stopWalk('Walk stopped because the simulator stopped responding.')
    for (const { key, id, session } of motors) {
      const info = this.inspect(key)
      if (info.blocker || info.joint.motor_id !== id || info.session !== session || !session.armed)
        return this.stopWalk(`Walk stopped on ${spoken(key)}: ${info.blocker ?? 'motor no longer active'}.`)
    }
    const elapsed = now - time
    const phase = this.walkPhase(now)
    if (phase === null) {
      const t = elapsed / WALK_ENTRY_MS
      const eased = t * t * (3 - 2 * t)
      for (const { key, goals, actual } of motors) this.setGoal(key, actual + eased * (goals[0] - actual))
      return
    }
    const position = walkFramePosition(phase)
    const index = Math.floor(position)
    for (const { key, goals } of motors)
      this.setGoal(key, interpolateWalkAngle(goals[index], goals[index + 1], position - index))
  }

  homedMotorsToEnable() {
    if (this.homing || this.homingBatch) return []
    return (this.completedHoming?.results ?? []).filter(({ key, id, home }) =>
      home.checked && this.readMap().joints[key]?.motor_id === id &&
      this.sessions.get(key)?.home === home && !this.sessions.get(key).armed &&
      !this.inspect(key).blocker)
  }

  enableHomedGroup() {
    const motors = this.homedMotorsToEnable()
    if (!motors.length) throw new Error('No motors from the last group are ready to turn on.')
    for (const { key } of motors) this.enable(key)
  }

  /** Turns on every hip, thigh or knee that can be turned on, and says which it skipped and why. */
  enableGroup(part) {
    if (this.walk) throw new Error('Stop the walk test before turning on another motor.')
    if (this.homingBatch) throw new Error('Wait for group homing to finish before turning on a motor.')
    const keys = Object.keys(this.readMap().joints).filter((key) => key.endsWith(`_${part}`))
    if (!keys.length) throw new Error(`No ${part} joints are in the motor map.`)
    const skipped = []
    let turnedOn = 0
    let alreadyOn = 0
    for (const key of keys) {
      if (this.sessions.get(key)?.armed) {
        alreadyOn++
        continue
      }
      const { blocker } = this.inspect(key)
      if (blocker) skipped.push(`${key.replaceAll('_', ' ')}: ${blocker}`)
      else {
        this.enable(key)
        turnedOn++
      }
    }
    if (!turnedOn && !alreadyOn && skipped.length) throw new Error(`No ${part}s turned on. ${skipped.join('; ')}.`)
    this.message = skipped.length ? `Turned on ${turnedOn} ${part}${turnedOn === 1 ? '' : 's'}. Skipped ${skipped.join('; ')}.` : ''
  }

  enable(key) {
    if (this.walk) throw new Error('Stop the walk test before turning on another motor.')
    if (this.homingBatch) throw new Error('Wait for group homing to finish before turning on a motor.')
    const { joint, actual, blocker } = this.inspect(key)
    if (blocker) throw new Error(blocker)
    const session = this.session(key)
    if (session.armed) return
    Object.assign(session, { armed: true, goal: actual, setpoint: actual, progress: null, clientLost: false, sentAt: this.now() })
    // The firmware captures the shaft angle when enabling.
    this.send(joint.motor_id, 'ME1')
    this.message = ''
  }

  disable(key) {
    const session = this.sessions.get(key)
    const id = this.readMap().joints[key].motor_id
    if (session) session.armed = false
    if (this.homingById.has(id)) {
      if (this.homingBatch) return this.stop('Group homing stopped.')
      this.homingById.delete(id)
    }
    if (id) this.send(id, 'S')
  }

  /** Turns every motor off. Legs go limp. */
  stop(reason = 'Stopped. All motors are off.') {
    this.walk = null
    for (const session of this.sessions.values()) session.armed = false
    this.homingById.clear()
    this.homingBatch = null
    this.completedHoming = null
    for (const id of this.boards.keys()) this.send(id, 'S')
    this.repeatStop = true // once more on the next tick, in case a frame was lost
    this.message = reason
  }

  setGoal(key, degrees) {
    const session = this.sessions.get(key)
    if (!session?.armed || !Number.isFinite(degrees)) return
    const { limits } = this.inspect(key)
    session.goal = clamp(degrees, limits[0].degrees + LIMIT_MARGIN, limits[1].degrees - LIMIT_MARGIN)
  }

  get homing() {
    return this.homingById.values().next().value ?? null
  }

  get anyArmed() {
    return this.homingBatch !== null || this.homing !== null || [...this.sessions.values()].some((session) => session.armed)
  }

  heartbeat() {
    this.lastClient = this.now()
  }

  tick() {
    const now = this.now()
    if (this.repeatStop) {
      this.repeatStop = false
      if (!this.anyArmed) for (const id of this.boards.keys()) this.send(id, 'S')
    }
    const clientLost = now - this.lastClient > CLIENT_LOST_MS
    if (this.walk) this.tickWalk(now)
    if (this.homingById.size) {
      for (const homing of this.homingById.values()) this.tickHoming(homing, now, clientLost)
      const batch = this.homingBatch
      if (batch && this.homingById.size) {
        const active = [...this.homingById.values()]
        if (!batch.starting) {
          batch.starting = active.every((homing) => homing.phase === 'check' &&
            homing.init?.errors === 0 && homing.init.status === MOTOR_READY &&
            homing.version === REQUIRED_FIRMWARE && homing.status &&
            homing.rest === 'Disabled, shaft stable' && now - homing.since >= HOME_REST_MS)
        }
        // Space out start frames and wait for each acknowledgement. Sweeps overlap.
        if (batch.starting && !active.some((homing) => homing.phase === 'start')) {
          const next = active.find((homing) => homing.phase === 'check')
          if (next) this.beginHoming(next, now)
        }
      }
    } else if (this.homingBatch) {
      const { part, completed, total, results } = this.homingBatch
      this.homingBatch = null
      if (completed === total && results.length) this.completedHoming = { part, results }
      this.message = `Found limits for ${results.length}/${total} ${part}s.`
      if (results.length < completed) this.message += ' Some measured ranges differed from their saved calibration.'
    } else {
      for (const [id, board] of this.boards) {
        if (board.version || now - board.seen >= STALE_MS || now - board.versionRequestedAt < VERSION_RETRY_MS) continue
        board.versionRequestedAt = now
        this.send(id, 'V')
        break
      }
      if (!this.anyArmed) {
        for (const key of WALK_JOINTS) {
          const id = this.readMap().joints[key]?.motor_id
          const board = this.boards.get(id)
          const session = this.sessions.get(key)
          if (!board || board.version !== REQUIRED_FIRMWARE || now - board.seen >= STALE_MS) continue
          if (board.ready === null && now - (board.walkStatusAt ?? -Infinity) >= VERSION_RETRY_MS) {
            board.walkStatusAt = now
            this.send(id, 'I')
            break
          }
          if (board.walkReference !== undefined || session?.home || session?.reference) continue
          board.walkReference = { key, at: now, referenced: false }
          this.send(id, 'H ?')
          break
        }
      }
    }
    for (const [key, session] of this.sessions) {
      if (!session.armed) continue
      const name = spoken(key)
      const { joint, board, online, gearing, reference, actual } = this.inspect(key)
      if (!online || actual === null) return this.stop(`Lost contact with ${name}. All motors are off.`)
      if (board.version !== REQUIRED_FIRMWARE) return this.stop(versionMismatch(board.version))
      if (clientLost) session.goal = session.clientLost ? session.setpoint : actual
      session.clientLost = clientLost
      const next = session.goal
      const remaining = next - actual
      const direction = Math.sign(remaining)
      if (Math.abs(remaining) <= BLOCKED_DEG) {
        session.progress = null
      } else if (!session.progress || session.progress.direction !== direction ||
                 direction * (actual - session.progress.angle) * Math.abs(gearing) >= PROGRESS_RAD) {
        session.progress = { angle: actual, direction, since: now }
      } else if (now - session.progress.since > BLOCKED_MS) {
        if (this.walk) return this.stopWalk(`Walk stopped because ${name} could not follow.`)
        return this.stop(`${name} could not follow. Something may be in the way. All motors are off.`)
      }
      if (next !== session.setpoint || now - session.sentAt > RESEND_MS) {
        session.setpoint = next
        session.sentAt = now
        this.send(joint.motor_id, `M${(reference.motor + (next - reference.degrees) * gearing).toFixed(4)}`)
      }
    }
  }

  state() {
    const map = this.readMap()
    const assigned = new Set(Object.values(map.joints).map((joint) => joint.motor_id))
    const joints = {}
    for (const key of Object.keys(map.joints)) {
      const { joint, online, limits, gearing, actual, blocker, session } = this.inspect(key)
      joints[key] = {
        urdf_joint: joint.urdf_joint,
        motor_id: joint.motor_id,
        limits: limits.map((limit) => limit.degrees),
        plug_stop: Boolean(joint.mesh_stop_by?.includes('plug')),
        online,
        actual,
        blocker,
        armed: session?.armed ?? false,
        goal: session?.armed ? session.goal : null,
        homing: this.homingById.get(joint.motor_id)?.phase ?? null,
        check_direction: Boolean(session?.home && !session.home.checked && !joint.motor_direction),
        captured: (session?.ends ?? [null, null]).map(Boolean),
        ratio: gearing ? Math.abs(gearing) * DEG : null,
      }
    }
    const unassigned = [...this.boards].filter(([id, board]) => !assigned.has(id) && this.now() - board.seen < LOST_MS)
      .map(([id, board]) => ({ id, turns: board.angle / (2 * Math.PI) }))
    const batch = this.homingBatch
    const homingBatch = batch ? {
      part: batch.part,
      completed: batch.completed,
      total: batch.total,
      active: [...this.homingById.values()].map(({ key }) => key),
    } : null
    const homedGroup = this.completedHoming ? {
      part: this.completedHoming.part,
      ready: this.homedMotorsToEnable().length,
    } : null
    const walkPhase = this.walk ? this.walkPhase(this.now()) : null
    return { joints, unassigned, homingBatch, homedGroup, walking: this.walk !== null, walkPhase, message: this.message }
  }
}
