import fs from 'node:fs'
import { resolveLimit } from '../src/limits.mjs'
import { PracticeBus, practiceMap, readyPracticeLegs } from './practice_bus.mjs'
import { RobotLink, TICK_MS, encodeCommand } from './robot_link.mjs'

const FILE = new URL('../motor_map.json', import.meta.url)
const ADAPTER = { vendorId: '0483', productId: '5740' } // mjbots fdcanusb
const numberOrNull = (value) => value === null || Number.isFinite(value)

// A board's CAN ID is 29 bits, written as 8 hex digits (moteus_can_id.h).
function parseMotorId(text) {
  const hex = String(text).trim().replace(/^0x/i, '')
  if (!/^[0-9a-f]{1,8}$/i.test(hex) || parseInt(hex, 16) > 0x1fffffff) {
    throw new Error(`"${text}" is not a motor ID. Expected hex like 1F4383B7, up to 1FFFFFFF.`)
  }
  return hex.toUpperCase().padStart(8, '0')
}

function applyEdit(joints, name, edit) {
  const joint = joints[name]
  if ('motor_id' in edit) {
    const id = edit.motor_id === null ? null : parseMotorId(edit.motor_id)
    const owner = id && Object.keys(joints).find((other) => other !== name && joints[other].motor_id === id)
    if (owner) throw new Error(`${id} is already used by ${owner.replaceAll('_', ' ')}.`)
    joint.motor_id = id
  }
  if ('motor_direction' in edit && ![null, 1, -1].includes(edit.motor_direction))
    throw new Error('Choose a valid motor direction.')
  if ('override_deg' in edit) {
    const pair = edit.override_deg
    if (!Array.isArray(pair) || pair.length !== 2 || !pair.every(numberOrNull)) throw new Error('Limits must be two angles.')
    const span = () => resolveLimit(joint, 1).degrees - resolveLimit(joint, 0).degrees
    const before = span()
    const old = joint.override_deg
    joint.override_deg = pair
    if (!(span() > 0)) {
      joint.override_deg = old
      throw new Error('The lower limit must be below the upper limit.')
    }
    // The motor turns just as far between the stops, now over a new range.
    if (joint.motor_rad_per_deg) joint.motor_rad_per_deg *= before / span()
  }
  if ('motor_direction' in edit) joint.motor_direction = edit.motor_direction
}

/** Serves motor_map.json and connects the simulator to the robot. */
export function robotServer() {
  return {
    name: 'robot-server',
    apply: 'serve',
    configureServer(server) {
      let map = JSON.parse(fs.readFileSync(FILE, 'utf8'))
      let connection = null // { link, label, close }
      let status = ''
      let connecting = false

      const save = () => fs.writeFileSync(FILE, `${JSON.stringify(map, null, 2)}\n`)
      const reload = () => { map = JSON.parse(fs.readFileSync(FILE, 'utf8')) }

      const disconnect = (reason = '') => {
        const old = connection
        connection = null
        status = reason
        if (!old) return
        old.link.stop()
        old.close()
      }

      const connectPractice = () => {
        const fake = practiceMap(map)
        let link
        const bus = new PracticeBus(Object.values(fake.joints).map((joint) => joint.motor_id), (line) => link.receive(line))
        link = new RobotLink({
          send: (id, command) => bus.send(id, command),
          readMap: () => fake,
          saveGearing: (key, value) => { fake.joints[key].motor_rad_per_deg = value },
        })
        readyPracticeLegs(link, bus, fake)
        const timer = setInterval(() => bus.tick(), TICK_MS)
        connection = { link, label: 'Practice motors', close: () => clearInterval(timer) }
      }

      const connectSerial = async (path) => {
        const { SerialPort } = await import('serialport')
        const port = new SerialPort({ path, baudRate: 115200, autoOpen: false })
        await new Promise((resolve, reject) => port.open((error) => (error ? reject(error) : resolve())))
        const link = new RobotLink({
          send: (id, command) => {
            if (port.isOpen) port.write(encodeCommand(id, command))
          },
          readMap: () => map,
          saveGearing: (key, value) => {
            map.joints[key].motor_rad_per_deg = value
            save()
          },
        })
        let text = ''
        port.on('data', (chunk) => {
          text += chunk.toString('latin1')
          const lines = text.split('\n')
          text = lines.pop().slice(-512)
          for (const line of lines) link.receive(line)
        })
        const mine = { link, label: path, close: () => port.drain(() => port.close(() => {})) }
        const lost = (error) => {
          if (connection === mine) disconnect(`Lost the CAN adapter${error?.message ? `: ${error.message}` : ''}. Motors that were on are still holding, and a running H keeps going: cut their power if needed.`)
        }
        port.on('error', lost)
        port.on('close', lost)
        connection = mine
      }

      const listPorts = async () => {
        const { SerialPort } = await import('serialport')
        return (await SerialPort.list()).map((port) => ({
          path: port.path,
          name: port.friendlyName ?? port.manufacturer ?? '',
          adapter: port.vendorId?.toLowerCase() === ADAPTER.vendorId && port.productId?.toLowerCase() === ADAPTER.productId,
        }))
      }

      const actions = {
        ports: async (_, client) => client.send('robot:ports', await listPorts()),
        connect: async ({ port }) => {
          if (connecting) return
          connecting = true
          try {
            disconnect()
            reload() // the limits may have been recalculated since the server started
            if (port === 'practice') connectPractice()
            else await connectSerial(port)
          } finally {
            connecting = false
          }
        },
        disconnect: () => disconnect(),
        monitorHistory: ({ after }, client) => {
          const messages = connection?.link.monitorHistory(after)
          if (messages?.length) client.send('robot:history', messages)
        },
        monitor: ({ id, command }) => connection?.link.monitorCommand(id, command),
        heartbeat: () => connection?.link.heartbeat(),
        startWalk: ({ frames, speed }, client) => connection?.link.startWalk(frames, client, speed),
        walkSpeed: ({ speed }, client) => connection?.link.setWalkSpeed(speed, client),
        walkHeartbeat: (_, client) => connection?.link.walkHeartbeat(client),
        stopWalk: () => connection?.link.stopWalk(),
        home: ({ joint }) => connection?.link.home(joint),
        homeGroup: ({ part }) => connection?.link.homeGroup(part),
        enableHomedGroup: () => connection?.link.enableHomedGroup(),
        enableGroup: ({ part }) => ['hip', 'thigh', 'knee'].includes(part) && connection?.link.enableGroup(part),
        direction: ({ joint, matches }) => connection?.link.confirmDirection(joint, matches === true),
        capture: ({ joint, end }) => connection?.link.capture(joint, end === 1 ? 1 : 0),
        enable: ({ joint }) => connection?.link.enable(joint),
        disable: ({ joint }) => connection?.link.disable(joint),
        goal: ({ joint, degrees }) => connection?.link.setGoal(joint, degrees),
        stop: () => connection?.link.stop(),
      }

      server.ws.on('robot:do', async (data, client) => {
        try {
          if (!Object.hasOwn(actions, data?.action)) return
          if ('joint' in data && !Object.hasOwn(map.joints, data.joint)) return
          await actions[data.action](data, client)
        } catch (error) {
          if (connection && data?.action === 'monitor' && connection.link.boards.has(data.id))
            connection.link.record(data.id, 'ERROR', error.message)
          if (connection) connection.link.message = error.message
          else status = error.message
        }
      })

      const timer = setInterval(() => {
        connection?.link.tick()
        server.ws.send('robot:state', {
          connected: connection?.label ?? null,
          monitor: connection?.link.monitorState() ?? { boards: [], messages: [] },
          ...(connection?.link.state() ?? { joints: {}, unassigned: [], homingBatch: null, homedGroup: null, walking: false, walkPhase: null, message: status }),
        })
      }, TICK_MS)
      server.httpServer?.once('close', () => {
        clearInterval(timer)
        disconnect()
      })

      server.middlewares.use('/motor-map', async (request, response) => {
        response.setHeader('Content-Type', 'application/json')
        try {
          reload()
          if (request.method === 'POST') {
            // Requiring JSON stops other web pages from posting here unasked.
            if (!request.headers['content-type']?.startsWith('application/json')) throw new Error('Expected JSON.')
            let body = ''
            for await (const chunk of request) body += chunk
            const { joint, edit } = JSON.parse(body)
            if (connection?.link.anyArmed) throw new Error('Turn the motors off before changing limits, directions, or IDs.')
            if (!Object.hasOwn(map.joints, joint)) throw new Error('Unknown joint.')
            const before = map.joints[joint].motor_id
            applyEdit(map.joints, joint, edit)
            if (map.joints[joint].motor_id !== before) {
              // A different motor: nothing learned about the old one applies.
              map.joints[joint].motor_rad_per_deg = null
              if (!('motor_direction' in edit)) delete map.joints[joint].motor_direction
              if (connection) connection.link.sessions.delete(joint)
            }
            if ('motor_direction' in edit && connection?.label === 'Practice motors') {
              connection.link.readMap().joints[joint].motor_direction = edit.motor_direction
            }
            // Limits H found follow the new angles; ones set by hand do not.
            const session = 'override_deg' in edit && connection?.link.sessions.get(joint)
            if (session) Object.assign(session, { ends: [null, null], reference: null })
            save()
          }
          response.end(JSON.stringify(map))
        } catch (error) {
          response.statusCode = 400
          response.end(JSON.stringify({ error: error.message }))
        }
      })
    },
  }
}
