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

const DEG = 180 / Math.PI
export const TICK_MS = 40
const STALE_MS = 500 // an enabled motor silent for this long stops everything
const LOST_MS = 2000 // silent for this long may mean a reboot, which moves zero
const CLIENT_LOST_MS = 2500 // no browser: hold position
const LIMIT_MARGIN = 2 // degrees kept clear of each limit
const OUTSIDE_TOLERANCE = 5 // degrees past a limit that enabling still accepts
const BLOCKED_DEG = 15 // this far behind for BLOCKED_MS means something is in the way
const BLOCKED_MS = 500
const RESEND_MS = 500
const MIN_CAPTURE_RAD = 0.5
const MOTOR_READY = 4 // SimpleFOC FOCMotorStatus::motor_ready
// H cycle <amps> <max travel> <speed> <min stroke> <rebound>, in motor radians.
// See firmware/src/app/rotation_limits.cpp in moteus-controller.
export const HOME = { amps: 5, travel: 200, speed: 2, minimum: 5, rebound: 1 }
const HOME_FIRMWARE = [1, 3, 4] // the first version with H cycle
const HOME_REST_MS = 1000 // the board wants 500 ms at rest before it starts
const HOME_REPLY_MS = 1000
const HOME_GEARING_TOLERANCE = 0.1 // a bigger change than this may be a jam
const HOME_FAILED = /^(Stall|Stopped|Invalid|Short stroke|Unstable|Driver or|Timeout|No contact|Center blocked|Center overshoot|Shaft |Travel exceeded|Check |Motor enabled|Rejected|Waiting|Need |Stroke mismatch|Search speed|Auto travel|FW )/
const HOME_PHASES = [['Seeking minimum', 'min'], ['Seeking maximum', 'max'], ['Centering', 'center']]
export const SETTING_RANGES = { speed: [5, 90], amps: [0.5, 5] }

const clamp = (value, low, high) => Math.min(high, Math.max(low, value))
const spoken = (key) => key.replaceAll('_', ' ')

function olderThan(version, wanted) {
  for (let i = 0; i < wanted.length; i += 1) if (version[i] !== wanted[i]) return version[i] < wanted[i]
  return false
}

export class RobotLink {
  /**
   * @param send (id, command) => void
   * @param readMap () => motor map; saveGearing (key, radPerDeg) => void
   */
  constructor({ send, readMap, saveGearing, now = Date.now }) {
    Object.assign(this, { send, readMap, saveGearing, now })
    this.boards = new Map()
    this.sessions = new Map()
    this.settings = { speed: 20, amps: 1.5 }
    this.message = ''
    this.lastClient = now()
    this.lastTick = now()
    this.repeatStop = false
    this.homing = null // the one H search in progress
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
        board = { ready: null }
        this.boards.set(id, board)
        this.send(id, 'I') // init status: did it start up healthy?
        this.send(id, 'U40') // report position every 40 ms
      }
      board.angle = angle
      board.seen = now
    } else if (data[0] === 0x03 && data.length >= 3) {
      const board = this.boards.get(id)
      if (board) board.ready = data[1] === 0 && data[2] === MOTOR_READY
    } else if (data[0] === 0x04 && this.homing?.id === id) {
      this.homingReply(data.subarray(1).toString('latin1').replace(/\0.*$/s, '').trim())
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
    let reference = session?.reference ?? null
    const home = session?.home
    if (home) {
      // The two stops H found are the two limits in the simulator.
      gearing = (home.sign * (home.high - home.low)) / (limits[1].degrees - limits[0].degrees)
      reference = { degrees: limits[0].degrees, motor: home.sign > 0 ? home.low : home.high }
    }
    const known = online && gearing && reference
    const actual = known ? reference.degrees + (board.angle - reference.motor) / gearing : null
    let blocker = null
    if (!joint.motor_id) blocker = 'No motor ID'
    else if (!online) blocker = 'Motor not heard'
    else if (this.homing?.key === key) blocker = 'Finding its limits'
    else if (limits.some((limit) => limit.unsure)) blocker = 'Confirm both limits in the Limits tab'
    else if (actual === null) blocker = 'Run H to find its limits'
    else if (home && !home.checked) blocker = 'Check the direction first'
    else if (board.ready !== true) blocker = board.ready === null ? 'Waiting for motor status' : 'Motor did not start up properly'
    else if (actual < limits[0].degrees - OUTSIDE_TOLERANCE || actual > limits[1].degrees + OUTSIDE_TOLERANCE) blocker = 'Position is outside its limits: capture it again'
    return { joint, board, session, online, limits, gearing, reference, actual, blocker }
  }

  /** Has the board find both stops with H. It ends at the midpoint, motor off. */
  home(key) {
    const { joint, board, online } = this.inspect(key)
    if (this.homing) throw new Error(`Wait for ${spoken(this.homing.key)} to finish first.`)
    if (!online) throw new Error('That motor is not reporting its position.')
    if (board.ready !== true) throw new Error('That motor did not start up properly.')
    const session = this.session(key)
    if (session.armed) throw new Error('Turn this motor off before finding its limits.')
    Object.assign(session, { ends: [null, null], reference: null, home: null })
    const id = joint.motor_id
    this.homing = { key, id, phase: 'check', since: this.now(), version: null, status: false, saved: null, referenced: false }
    this.message = ''
    this.send(id, 'S')
    this.send(id, 'V')
    this.send(id, 'H ?')
    // H may not ask for more than the motor's own limits, which driving lowers.
    this.send(id, `MLC${HOME.amps}`)
    this.send(id, `MLV${HOME.speed * 5}`)
  }

  homingReply(text) {
    const homing = this.homing
    if (homing.phase === 'check') {
      const version = text.match(/^FW (\d+)\.(\d+)\.(\d+)/)
      if (version) homing.version = version.slice(1).map(Number)
      if (/^(Saved only|No calibration|Referenced)/.test(text)) homing.status = true
      const saved = text.match(/cap A=([\d.]+) rad=([\d.]+)/)
      if (saved) homing.saved = { amps: Number(saved[1]), travel: Number(saved[2]) }
      return
    }
    if (homing.phase === 'read') {
      if (text.startsWith('Referenced')) homing.referenced = true
      const found = text.match(/^min=(\S+) max=(\S+)/)
      if (found && homing.referenced) this.homingDone(Number(found[1]), Number(found[2]))
      return
    }
    if (HOME_FAILED.test(text)) return this.homingFailed(text)
    const phase = HOME_PHASES.find(([start]) => text.startsWith(start))
    if (phase) homing.phase = phase[1]
    else if (text === 'Center reached, disabled' && homing.phase === 'center') {
      Object.assign(homing, { phase: 'read', since: this.now() })
      this.send(homing.id, 'H ?')
    }
  }

  homingFailed(reason) {
    const { key, id } = this.homing
    this.homing = null
    this.send(id, 'S')
    this.message = `H did not finish on ${spoken(key)}: ${reason}. That motor is off.`
  }

  homingDone(low, high) {
    const { key, id, amps } = this.homing
    if (!(high - low >= HOME.minimum)) return this.homingFailed('the board reported no usable range')
    this.homing = null
    this.send(id, 'S')
    const before = this.readMap().joints[key].motor_rad_per_deg
    const session = this.session(key)
    session.home = { low, high, sign: before < 0 ? -1 : 1, checked: false }
    const { gearing } = this.inspect(key)
    this.message = `Found both limits of ${spoken(key)}${amps < HOME.amps ? ` at ${amps} A, the most its saved calibration allows` : ''}.`
    if (!before) return
    if (Math.abs(gearing / before - 1) > HOME_GEARING_TOLERANCE) {
      this.message = `${spoken(key)} moved a different distance than last time. Check nothing jammed it, then check the direction again.`
      return
    }
    session.home.checked = true
    this.saveGearing(key, gearing)
  }

  /** H cannot tell which stop is which, so the user checks once per joint. */
  confirmDirection(key, matches) {
    const { home } = this.session(key)
    if (!home || home.checked) return
    if (!matches) home.sign *= -1
    home.checked = true
    this.saveGearing(key, this.inspect(key).gearing)
    this.message = ''
  }

  tickHoming(now, clientLost) {
    const homing = this.homing
    if (clientLost) return this.homingFailed('the simulator page was closed')
    if (!this.inspect(homing.key).online) return this.stop(`Lost contact with ${spoken(homing.key)} during H. All motors were told to stop.`)
    const waited = now - homing.since
    if (homing.phase === 'check') {
      if (waited < HOME_REST_MS) return
      if (!homing.version) return this.homingFailed('the board did not report its firmware version')
      if (olderThan(homing.version, HOME_FIRMWARE)) return this.homingFailed(`firmware ${homing.version.join('.')} is too old, it needs ${HOME_FIRMWARE.join('.')} or newer`)
      if (!homing.status) return this.homingFailed('the board did not answer H ?')
      const { joint, limits } = this.inspect(homing.key)
      const stroke = joint.motor_rad_per_deg && Math.abs(joint.motor_rad_per_deg) * (limits[1].degrees - limits[0].degrees)
      // A calibration saved on the board caps what H may ask for.
      homing.amps = Math.min(HOME.amps, homing.saved?.amps ?? Infinity)
      const travel = Math.min(HOME.travel, stroke ? stroke * 1.5 : Infinity, homing.saved?.travel ?? Infinity)
      Object.assign(homing, { phase: 'start', since: now, deadline: now + 3 * (13000 + (1500 * travel) / HOME.speed) })
      // Sent once only: repeating it could start a second search.
      this.send(homing.id, `H cycle ${homing.amps} ${Number(travel.toFixed(2))} ${HOME.speed} ${HOME.minimum} ${HOME.rebound}`)
    } else if (homing.phase === 'start' && waited > HOME_REPLY_MS) this.homingFailed('the board did not start the search')
    else if (homing.phase === 'read' && waited > HOME_REPLY_MS) this.homingFailed('the board did not report what it found')
    else if (now > homing.deadline) this.homingFailed('it took too long')
  }

  /** The leg is being held at one of its limits right now. */
  capture(key, end) {
    const { joint, board, online, limits } = this.inspect(key)
    const session = this.session(key)
    if (session.armed || this.homing?.key === key) throw new Error('Turn this motor off before capturing.')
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

  enable(key) {
    const { joint, board, gearing, actual, blocker } = this.inspect(key)
    if (blocker) throw new Error(blocker)
    const session = this.session(key)
    if (session.armed) return
    Object.assign(session, { armed: true, goal: actual, setpoint: actual, behindSince: null, sentAt: this.now() })
    // Limits first, then hold exactly where it is, and only then power on.
    this.send(joint.motor_id, `MLC${this.settings.amps.toFixed(2)}`)
    this.send(joint.motor_id, `MLV${((SETTING_RANGES.speed[1] * 1.5) * Math.abs(gearing)).toFixed(2)}`)
    this.send(joint.motor_id, 'C a')
    this.send(joint.motor_id, `M${board.angle.toFixed(4)}`)
    this.send(joint.motor_id, 'ME1')
    this.message = ''
  }

  disable(key) {
    const session = this.sessions.get(key)
    const id = this.readMap().joints[key].motor_id
    if (session) session.armed = false
    if (this.homing?.key === key) this.homing = null
    if (id) this.send(id, 'S')
  }

  /** Turns every motor off. Legs go limp. */
  stop(reason = 'Stopped. All motors are off.') {
    for (const session of this.sessions.values()) session.armed = false
    this.homing = null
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

  setSetting(name, value) {
    const range = SETTING_RANGES[name]
    if (!range || !Number.isFinite(value)) return
    this.settings[name] = clamp(value, ...range)
    if (name !== 'amps') return
    for (const [key, session] of this.sessions) if (session.armed) this.send(this.readMap().joints[key].motor_id, `MLC${this.settings.amps.toFixed(2)}`)
  }

  get anyArmed() {
    return this.homing !== null || [...this.sessions.values()].some((session) => session.armed)
  }

  heartbeat() {
    this.lastClient = this.now()
  }

  tick() {
    const now = this.now()
    const seconds = Math.min(0.1, (now - this.lastTick) / 1000)
    this.lastTick = now
    if (this.repeatStop) {
      this.repeatStop = false
      if (!this.anyArmed) for (const id of this.boards.keys()) this.send(id, 'S')
    }
    const clientLost = now - this.lastClient > CLIENT_LOST_MS
    if (this.homing) this.tickHoming(now, clientLost)
    for (const [key, session] of this.sessions) {
      if (!session.armed) continue
      const name = spoken(key)
      const { joint, online, gearing, reference, actual } = this.inspect(key)
      if (!online || actual === null) return this.stop(`Lost contact with ${name}. All motors are off.`)
      if (Math.abs(actual - session.setpoint) > BLOCKED_DEG) {
        session.behindSince ??= now
        if (now - session.behindSince > BLOCKED_MS) return this.stop(`${name} could not follow. Something may be in the way. All motors are off.`)
      } else session.behindSince = null
      if (clientLost) session.goal = session.setpoint
      const step = this.settings.speed * seconds
      const next = session.setpoint + clamp(session.goal - session.setpoint, -step, step)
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
        homing: this.homing?.key === key ? this.homing.phase : null,
        check_direction: Boolean(session?.home && !session.home.checked),
        captured: (session?.ends ?? [null, null]).map(Boolean),
        ratio: gearing ? Math.abs(gearing) * DEG : null,
      }
    }
    const unassigned = [...this.boards].filter(([id, board]) => !assigned.has(id) && this.now() - board.seen < LOST_MS)
      .map(([id, board]) => ({ id, turns: board.angle / (2 * Math.PI) }))
    return { joints, unassigned, settings: this.settings, message: this.message }
  }
}
