import { useEffect, useState } from 'react'

export type RobotJoint = {
  urdf_joint: string
  motor_id: string | null
  limits: [number, number]
  /** A cable or its plug, not plastic, stops this joint at one end. */
  plug_stop: boolean
  online: boolean
  /** Where the real joint is, in simulator degrees. Null until captured. */
  actual: number | null
  /** Why it cannot be turned on, if it cannot. */
  blocker: string | null
  armed: boolean
  goal: number | null
  /** How far the H search has got, while it runs. */
  homing: 'check' | 'start' | 'min' | 'max' | 'center' | 'read' | null
  /** H found the limits, but not yet which one is which. */
  check_direction: boolean
  captured: [boolean, boolean]
  ratio: number | null
}

export type CanMessage = {
  id: string
  direction: 'RX' | 'TX' | 'ERROR'
  text: string
  time: number
  sequence: number
}

export type RobotState = {
  monitor: {
    boards: { id: string; angle: number; velocity: number | null; ready: boolean | null }[]
    messages: CanMessage[]
  }
  connected: string | null
  joints: Record<string, RobotJoint>
  unassigned: { id: string; turns: number }[]
  homingBatch: { part: string; completed: number; total: number; active: string[] } | null
  homedGroup: { part: string; ready: number } | null
  walking: boolean
  walkPhase: number | null
  message: string
}

export type SerialPortInfo = { path: string; name: string; adapter: boolean }

const hot = import.meta.hot

/** The newest state, for code that runs every frame. */
export const live: { state: RobotState } = {
  state: { monitor: { boards: [], messages: [] }, connected: null, joints: {}, unassigned: [], homingBatch: null, homedGroup: null, walking: false, walkPhase: null, message: '' },
}
hot?.on('robot:state', (state: RobotState) => { live.state = state })

export function tellRobot(action: string, data: Record<string, unknown> = {}) {
  hot?.send('robot:do', { ...data, action })
}

/** The state for panels: refreshed a few times a second, not every message. */
export function useRobotState() {
  const [state, setState] = useState(live.state)
  useEffect(() => {
    const refresh = window.setInterval(() => setState(live.state), 100)
    return () => window.clearInterval(refresh)
  }, [])
  return state
}

export function useSerialPorts() {
  const [ports, setPorts] = useState<SerialPortInfo[]>([])
  useEffect(() => {
    hot?.on('robot:ports', setPorts)
    tellRobot('ports')
    const refresh = window.setInterval(() => { if (!live.state.connected) tellRobot('ports') }, 2000)
    return () => {
      window.clearInterval(refresh)
      hot?.off('robot:ports', setPorts)
    }
  }, [])
  return ports
}

export function useCanHistory(enabled = true) {
  const [history, setHistory] = useState<Map<string, CanMessage[]>>(new Map())
  useEffect(() => {
    if (!enabled) return
    let after = 0
    const logs = new Map<string, CanMessage[]>()
    const receive = (messages: CanMessage[]) => {
      for (const line of messages) {
        if (line.sequence <= after) continue
        after = line.sequence
        const log = logs.get(line.id) ?? []
        log.push(line)
        if (log.length > 500) log.shift()
        logs.set(line.id, log)
      }
      setHistory(new Map(logs))
    }
    hot?.on('robot:history', receive)
    const refresh = () => tellRobot('monitorHistory', { after })
    refresh()
    const timer = window.setInterval(refresh, 150)
    return () => {
      window.clearInterval(timer)
      hot?.off('robot:history', receive)
    }
  }, [enabled])
  return history
}
