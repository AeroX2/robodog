import { Fragment, useEffect, useState } from 'react'
import { LEGS, type LegId } from './kinematics'
import { tellRobot, useSerialPorts, type RobotState } from './robotLink'
import { PARTS, jointStatus, title, type CanHistory } from './robotUi'

type Props = { state: RobotState; history: CanHistory; selected: string; onSelect: (key: string) => void }

const LEG_IDS = Object.keys(LEGS) as LegId[]

export function MotorGrid({ state, history, selected, onSelect }: Props) {
  const ports = useSerialPorts()
  const [chosen, setChosen] = useState('')
  const port = chosen || ports.find((item) => item.adapter)?.path || 'practice'
  const group = state.homingBatch
  const boards = new Map(state.monitor.boards.map((board) => [board.id, board]))
  const busy = Boolean(group) || Object.values(state.joints).some((joint) => joint.armed || joint.homing)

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

  const everyBoard = (command: string) => {
    for (const board of state.monitor.boards) tellRobot('monitor', { id: board.id, command })
  }

  if (!state.connected) {
    return (
      <aside className="deck-motors">
        <div className="deck-heading"><h2>Connect</h2></div>
        <p className="limit-note">Close can_monitor.py first: only one program can use the CAN adapter at a time.</p>
        <label className="deck-field">
          <span>Connection</span>
          <select value={port} onChange={(event) => setChosen(event.target.value)}>
            <option value="practice">Practice, no robot</option>
            {ports.map((item) => <option key={item.path} value={item.path}>{item.path}{item.adapter ? ' (CAN adapter)' : ''}</option>)}
          </select>
        </label>
        <button type="button" className="deck-button is-go" onClick={() => tellRobot('connect', { port })}>Connect</button>
        {state.message && <p className="limit-note is-error" role="status">{state.message}</p>}
      </aside>
    )
  }

  return (
    <aside className="deck-motors">
      <div className="deck-heading">
        <div>
          <p className="eyebrow">{state.monitor.boards.length} boards online</p>
          <h2>{state.connected}</h2>
        </div>
        <button type="button" className="deck-button is-small" onClick={() => tellRobot('disconnect')}>Disconnect</button>
      </div>

      <div className="motor-grid">
        <span />
        {PARTS.map((part) => <span key={part} className="motor-col">{title(part)}</span>)}
        {LEG_IDS.map((leg) => (
          <Fragment key={leg}>
            <span className={`motor-leg ${selected.startsWith(leg + '_') ? 'is-active' : ''}`}>{LEGS[leg].code}</span>
            {PARTS.map((part) => {
              const key = `${leg}_${part}`
              const joint = state.joints[key]
              const status = jointStatus(joint, joint?.motor_id ? boards.get(joint.motor_id) : undefined, history)
              return (
                <button key={key} type="button" className={`motor-cell is-${status.kind}`} aria-pressed={key === selected}
                  aria-label={`${LEGS[leg].label} ${part}, ${status.label}`} onClick={() => onSelect(key)}>
                  <span className="motor-cell-top"><i aria-hidden="true" /><code>{joint?.motor_id?.slice(-4) ?? '—'}</code></span>
                  <strong>{joint?.actual == null ? '—' : `${joint.actual.toFixed(1)}°`}</strong>
                  <small>{status.label}</small>
                </button>
              )
            })}
          </Fragment>
        ))}
      </div>

      <div className="deck-group">
        <p className="eyebrow">Groups</p>
        {PARTS.map((part) => {
          const keys = LEG_IDS.map((leg) => `${leg}_${part}`).filter((key) => state.joints[key])
          const joints = keys.map((key) => state.joints[key])
          const ready = joints.filter((joint) => !joint.armed && !joint.homing && joint.blocker === null).length
          const on = joints.filter((joint) => joint.armed || joint.homing).length
          return (
            <div className="group-row" key={part}>
              <strong>{title(part)}s</strong>
              <button type="button" className="deck-button is-small" disabled={busy}
                title={`Find the limits of all four ${part}s together`} onClick={() => tellRobot('homeGroup', { part })}>
                Home <code>H</code>
              </button>
              <button type="button" className="deck-button is-small is-go" disabled={!ready || Boolean(group) || state.walking}
                title={ready ? `Turn on the ${ready} ${part}${ready === 1 ? '' : 's'} that are ready` : `No ${part}s are ready to turn on`}
                onClick={() => tellRobot('enableGroup', { part })}>
                On {ready > 0 && ready}
              </button>
              <button type="button" className="deck-button is-small" disabled={!on}
                onClick={() => keys.forEach((key) => {
                  if (state.joints[key].armed || state.joints[key].homing) tellRobot('disable', { joint: key })
                })}>
                Off {on > 0 && on}
              </button>
            </div>
          )
        })}
      </div>

      <div className="motor-legend" aria-hidden="true">
        <span className="is-off"><i />Off</span><span className="is-on"><i />On</span><span className="is-homing"><i />Homing</span>
        <span className="is-fault"><i />Fault</span><span className="is-offline"><i />Offline</span>
      </div>

      {group && <p className="limit-note" role="status">
        {title(group.part)}s {group.completed}/{group.total} homed{group.active.length ? ` · ${group.active.length} moving` : ''}
      </p>}
      {Object.values(state.joints).some((joint) => joint.plug_stop) && (
        <p className="limit-note">Home all moves every joint in the column, including ones a cable plug stops.</p>
      )}

      <div className="deck-group">
        <p className="eyebrow">Whole robot</p>
        {state.homedGroup && state.homedGroup.ready > 0 && (
          <button type="button" className="deck-button is-go" onClick={() => tellRobot('enableHomedGroup')}>
            Turn on {state.homedGroup.ready} homed {state.homedGroup.part}{state.homedGroup.ready === 1 ? '' : 's'}
          </button>
        )}
        <div className="deck-pair">
          <button type="button" className="deck-button" onClick={() => everyBoard('L1')}>All LEDs on</button>
          <button type="button" className="deck-button" onClick={() => everyBoard('L0')}>All LEDs off</button>
        </div>
        <button type="button" className="deck-button" onClick={() => everyBoard('I')}>Ask every board for status <code>I</code></button>
      </div>

      {state.unassigned.length > 0 && (
        <div className="deck-group">
          <p className="eyebrow">Motors without a joint</p>
          <p className="limit-note">Turn one by hand to see which it is, then enter its ID in the Limits tab.</p>
          {state.unassigned.map((board) => (
            <div className="deck-row" key={board.id}><code>{board.id}</code><span>{board.turns.toFixed(2)} turns</span></div>
          ))}
        </div>
      )}

      {state.message && <p className="limit-note is-error" role="status">{state.message}</p>}
      <p className="limit-note">Legs go limp when stopped, so support the robot. H pushes into both stops at up to 7 A, so keep the leg clear and watch any cables. Stop all is not an emergency stop: keep a way to cut motor power.</p>
    </aside>
  )
}
