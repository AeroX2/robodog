import { useEffect, useState } from 'react'
import { CanMonitor } from './CanMonitor'
import { LEGS, type LegId } from './kinematics'
import { tellRobot, useRobotState, useSerialPorts, type RobotJoint } from './robotLink'

const PARTS = ['hip', 'thigh', 'knee'] as const
const HOMING = {
  check: 'Checking the motor',
  start: 'Starting',
  min: 'Finding the first stop',
  max: 'Finding the second stop',
  center: 'Returning to the middle',
  read: 'Reading the result',
}
const title = (text: string) => text[0].toUpperCase() + text.slice(1).replaceAll('_', ' ')

function JointCard({ name, id, joint }: { name: string; id: string; joint: RobotJoint }) {
  return (
    <div className="limit-joint">
      <div className="limit-head">
        <span>{name} <code className="robot-motor-id">{joint.motor_id ?? 'Unassigned'}</code></span>
        <output>{joint.actual === null ? '—' : `${joint.actual.toFixed(1)}°`}</output>
      </div>
      <p className={`limit-note robot-status ${joint.armed || joint.homing ? 'is-on' : ''}`}>
        {joint.homing ? `H: ${HOMING[joint.homing]}…` : joint.armed ? `On, going to ${joint.goal?.toFixed(1)}°` : joint.blocker ?? 'Ready, motor off'}
        {joint.ratio !== null && ` · geared ${joint.ratio.toFixed(1)}:1`}
      </p>
      {joint.plug_stop && !joint.armed && (
        <p className="limit-note is-error">A cable or its plug stops this joint at one end. H would push it into the plastic at up to 5 A, so set these limits by hand.</p>
      )}
      {joint.check_direction && (
        <>
          <p className="limit-note">Move this joint a little by hand. Does it move the same way in the simulator?</p>
          <div className="robot-row">
            <button className="is-go" onClick={() => tellRobot('direction', { joint: id, matches: true })}>Yes, same way</button>
            <button onClick={() => tellRobot('direction', { joint: id, matches: false })}>No, opposite way</button>
          </div>
        </>
      )}
      {joint.online && !joint.armed && !joint.homing && (
        <details className="robot-hand">
        <summary>Set limits by hand instead</summary>
        <div className="robot-row">
          <button onClick={() => tellRobot('capture', { joint: id, end: 0 })}>{joint.captured[0] ? '✓ ' : ''}It's at {joint.limits[0].toFixed(1)}° now</button>
          <button onClick={() => tellRobot('capture', { joint: id, end: 1 })}>{joint.captured[1] ? '✓ ' : ''}It's at {joint.limits[1].toFixed(1)}° now</button>
        </div>
        </details>
      )}
      {joint.motor_id && (
        <div className="robot-row">
          <button disabled={!joint.online} onClick={() => tellRobot('monitor', { id: joint.motor_id, command: 'L1' })}>LED on</button>
          <button disabled={!joint.online} onClick={() => tellRobot('monitor', { id: joint.motor_id, command: 'L0' })}>LED off</button>
        </div>
      )}
      <div className="robot-row">
        {!joint.armed && !joint.homing && <button disabled={!joint.online} onClick={() => tellRobot('home', { joint: id })}>H: find limits</button>}
        {joint.armed || joint.homing
          ? <button onClick={() => tellRobot('disable', { joint: id })}>{joint.homing ? 'Stop H' : 'Turn off'}</button>
          : <button className="is-go" disabled={joint.blocker !== null} onClick={() => tellRobot('enable', { joint: id })}>Turn on</button>}
      </div>
    </div>
  )
}

export function RobotPanel({ leg }: { leg: LegId }) {
  const state = useRobotState()
  const ports = useSerialPorts()
  const [chosen, setChosen] = useState('')
  const port = chosen || ports.find((item) => item.adapter)?.path || 'practice'

  useEffect(() => {
    tellRobot('heartbeat')
    const beat = window.setInterval(() => tellRobot('heartbeat'), 500)
    const onKey = (event: KeyboardEvent) => { if (event.key === 'Escape') tellRobot('stop') }
    window.addEventListener('keydown', onKey)
    return () => {
      window.clearInterval(beat)
      window.removeEventListener('keydown', onKey)
    }
  }, [])

  return (
    <section className="inspector-section">
      <div className="section-heading compact">
        <div>
          <p className="eyebrow">{state.connected ?? 'Not connected'}</p>
          <h2>{LEGS[leg].label}</h2>
        </div>
      </div>
      {!state.connected ? (
        <>
          <p className="limit-note">Close can_monitor.py first: only one program can use the CAN adapter at a time.</p>
          <div className="robot-row">
            <select aria-label="Connection" value={port} onChange={(event) => setChosen(event.target.value)}>
              <option value="practice">Practice, no robot</option>
              {ports.map((item) => <option key={item.path} value={item.path}>{item.path}{item.adapter ? ' (CAN adapter)' : ''}</option>)}
            </select>
            <button className="is-go" onClick={() => tellRobot('connect', { port })}>Connect</button>
          </div>
        </>
      ) : (
        <>
          <CanMonitor monitor={state.monitor} />
          <button className="robot-stop" onClick={() => tellRobot('stop')}>Stop all motors (Esc)</button>
          <p className="limit-note">Legs go limp when stopped, so support the robot. H pushes into both stops at up to 5 A, so keep the leg clear and watch any cables. This is not an emergency stop: keep a way to cut motor power.</p>
        </>
      )}
      {state.message && <p className="limit-note is-error" role="status">{state.message}</p>}
      {state.connected && state.settings && (
        <>
          <label className="robot-setting">Speed <output>{state.settings.speed}°/s</output>
            <input type="range" min={5} max={90} step={5} value={state.settings.speed} onChange={(event) => tellRobot('setting', { name: 'speed', value: Number(event.target.value) })} />
          </label>
          {PARTS.map((part) => {
            const id = `${leg}_${part}`
            const joint = state.joints[id]
            return joint && <JointCard key={id} id={id} name={title(part)} joint={joint} />
          })}
          <div className="robot-row">
            <button onClick={() => tellRobot('disconnect')}>Disconnect</button>
          </div>
          {state.unassigned.length > 0 && (
            <div className="limit-joint">
              <p className="limit-note">Motors without a joint. Turn one by hand to see which it is, then enter its ID in the Limits tab.</p>
              {state.unassigned.map((board) => (
                <div className="limit-head" key={board.id}><code>{board.id}</code><output>{board.turns.toFixed(2)} turns</output></div>
              ))}
            </div>
          )}
        </>
      )}
    </section>
  )
}
