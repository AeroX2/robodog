import { REQUIRED_FIRMWARE } from './robot_link.mjs'

// Twelve pretend motors that answer like the real firmware, for trying the
// simulator (and testing the link) without a robot.
const PERIOD_MS = 40

const LAG = 8

/**
 * Puts every practice leg part way between its limits, with the stops where the
 * limits are and its position known, so all four legs can be turned on at once.
 */
export function readyPracticeLegs(link, bus, map) {
  bus.tick()
  for (const [key, joint] of Object.entries(map.joints)) {
    const { limits } = link.inspect(key)
    const part = limits[0].degrees + (limits[1].degrees - limits[0].degrees) * 0.45
    const motor = bus.motors.get(joint.motor_id)
    motor.stops = limits.map((limit) => (limit.degrees - part) * joint.motor_rad_per_deg).sort((a, b) => a - b)
    link.session(key).reference = { degrees: part, motor: 0 }
  }
}

function frame(id, bytes) {
  return `rcv ${id} ${Buffer.from(bytes).toString('hex').toUpperCase()} E b F`
}

export class PracticeBus {
  constructor(ids, receive) {
    this.receive = receive
    this.log = []
    this.motors = new Map(ids.map((id) => [id, { angle: 0, target: 0, velocity: 100, led: false, on: false, stuck: false, silent: false, stops: [-15, 15], version: REQUIRED_FIRMWARE, found: null, saved: null, cycle: null }]))
  }

  send(id, command) {
    this.log.push([id, command])
    if (this.log.length > 500) this.log.shift()
    const motor = this.motors.get(id)
    if (!motor || motor.silent) return
    if (command === 'I') this.receive(frame(id, [3, 0, 4, 0, 0, 0, 0, 0]))
    else if (command === 'V') this.say(id, `FW ${motor.version}+practice`)
    else if (command === 'T') this.receive(frame(id, [1, 0, 1, 0, 0, 0, 0, 0]))
    else if (/^L[01?]$/.test(command)) {
      if (command !== 'L?') motor.led = command === 'L1'
      this.say(id, `LED1 PC2 ${motor.led ? 'HIGH' : 'LOW'}`)
    }
    else if (command === 'ME?') this.say(id, `Status: ${Number(motor.on || !!motor.cycle)}`)
    else if (command === 'H check') this.say(id, motor.on || motor.cycle ? 'Motor enabled. Send S' : 'Disabled, shaft stable')
    else if (command === 'MLU?') this.say(id, 'Limits| volt: 12.000')
    else if (/^MMG[0-6]$/.test(command)) this.say(id, (command === 'MMG0' ? motor.target : command === 'MMG6' ? motor.angle : 0).toFixed(4))
    else if (command === 'H ?') this.report(id, motor)
    else if (command.startsWith('H cycle ')) this.startCycle(id, motor, command.split(' ').slice(2).map(Number))
    else if (command === 'S' || command === 'ME0') {
      if (motor.cycle) this.say(id, 'Stopped')
      motor.on = false
      motor.cycle = null
    }
    else if (command === 'ME1' && !motor.on) {
      motor.target = motor.angle
      motor.on = true
    }
    else if (/^M-?\d/.test(command)) motor.target = Number(command.slice(1))
  }

  say(id, text) {
    this.receive(frame(id, [4, ...Buffer.from(text), 0]))
  }

  report(id, motor) {
    const known = motor.found ?? motor.saved
    if (!known) return this.say(id, 'No calibration')
    this.say(id, motor.found ? 'Referenced (motor rad)' : 'Saved only. H home required')
    this.say(id, `min=${known.low.toFixed(4)} max=${known.high.toFixed(4)} mid=${((known.low + known.high) / 2).toFixed(4)}`)
    this.say(id, `Run A -/+ 0.500/0.500 cap A=${known.amps.toFixed(3)} rad=${known.travel.toFixed(3)}`)
  }

  startCycle(id, motor, [amps, travel, speed]) {
    if (motor.saved && (amps > motor.saved.amps || travel > motor.saved.travel)) return this.say(id, 'Check saved limits')
    motor.found = null
    motor.cycle = { amps, travel, speed, phase: 'min', from: motor.angle }
    this.say(id, `Seeking minimum A=${amps.toFixed(3)}`)
  }

  /** Like H cycle: to the lower stop, the upper stop, then the middle. */
  tickCycle(id, motor, ms) {
    const { cycle, stops } = motor
    const goal = { min: stops[0], max: stops[1], center: (stops[0] + stops[1]) / 2 }[cycle.phase]
    const step = (cycle.speed * ms) / 1000
    if (motor.stuck) {
      motor.cycle = null
      return this.say(id, 'Stall without confirmed travel')
    }
    motor.angle += Math.min(step, Math.max(-step, goal - motor.angle))
    if (Math.abs(motor.angle - cycle.from) >= cycle.travel) {
      motor.cycle = null
      return this.say(id, 'Travel exceeded or reversed')
    }
    if (motor.angle !== goal) return
    cycle.from = goal
    if (cycle.phase === 'min') {
      cycle.phase = 'max'
      this.say(id, 'Seeking maximum A=5.000')
    } else if (cycle.phase === 'max') {
      cycle.phase = 'center'
      this.say(id, 'Centering A=0.050')
    } else {
      motor.found = { low: stops[0], high: stops[1], amps: cycle.amps, travel: cycle.travel }
      motor.cycle = null
      this.say(id, 'Center reached, disabled')
    }
  }

  tick(ms = PERIOD_MS) {
    for (const [id, motor] of this.motors) {
      const before = motor.angle
      if (motor.cycle) this.tickCycle(id, motor, ms)
      else if (motor.on && !motor.stuck) {
        // A first-order lag, so the ghost visibly trails like a real leg.
        const step = (motor.target - motor.angle) * Math.min(1, (ms / 1000) * LAG)
        const most = (motor.velocity * ms) / 1000
        motor.angle += Math.min(most, Math.max(-most, step))
      }
      if (motor.silent) continue
      const data = Buffer.alloc(12)
      data.writeFloatLE(motor.angle, 1)
      data.writeFloatLE((motor.angle - before) * 1000 / ms, 5)
      this.receive(frame(id, data))
    }
  }
}

/** A throwaway copy of the motor map with every joint ready to use. Keeps the real CAN IDs where it can. */
export function practiceMap(map) {
  const copy = structuredClone(map)
  const used = new Set()
  Object.values(copy.joints).forEach((joint, index) => {
    if (!joint.motor_id || used.has(joint.motor_id)) joint.motor_id = (index + 1).toString(16).toUpperCase().padStart(8, '0')
    used.add(joint.motor_id)
    joint.motor_rad_per_deg = (index % 2 ? -1 : 1) * 0.157
    joint.override_deg = joint.override_deg.map((value, end) => value ?? joint.mesh_stop_deg[end] ?? joint.urdf_deg[end])
  })
  return copy
}
