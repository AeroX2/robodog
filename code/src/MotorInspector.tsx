import { useState } from 'react'
import { LEGS, type LegId } from './kinematics'
import { tellRobot, type RobotState } from './robotLink'
import { HOMING_STEP, jointStatus, lastReply, title, type CanHistory } from './robotUi'

type Props = { state: RobotState; history: CanHistory; jointKey: string; leg: LegId; part: string }
type Tab = 'move' | 'limits' | 'tuning' | 'diagnostics'
const TABS: [Tab, string][] = [['move', 'Move'], ['limits', 'Limits'], ['tuning', 'Tuning'], ['diagnostics', 'Diagnostics']]
const DIAGNOSTICS = [['Startup health', 'I'], ['Firmware version', 'V'], ['Enable state', 'ME?'], ['LED state', 'L?'], ['Motor target', 'MMG0'], ['Motor angle', 'MMG6']]

export function MotorInspector({ state, history, jointKey, leg, part }: Props) {
  const [tab, setTab] = useState<Tab>('move')
  const [goal, setGoal] = useState('')
  const [current, setCurrent] = useState('5')
  const [speed, setSpeed] = useState('20')
  const joint = state.joints[jointKey]
  const id = joint?.motor_id ?? null
  const board = id ? state.monitor.boards.find((item) => item.id === id) : undefined
  const lines = id ? history.get(id) : undefined
  const status = jointStatus(joint, board, history)
  const groupActive = Boolean(state.homingBatch)
  const live = Boolean(board)
  const raw = (command: string) => { if (id) tellRobot('monitor', { id, command }) }
  const reply = (prefix: string) => lastReply(lines, prefix)?.text

  const header = (
    <div className="inspector-head">
      <div>
        <p className="eyebrow">{LEGS[leg].label} leg</p>
        <h2>{title(part)}</h2>
        <code className="robot-motor-id">{id ? `CAN ${id}` : 'No motor assigned'}{joint?.ratio != null && ` · geared ${joint.ratio.toFixed(1)}:1`}</code>
      </div>
      <span className={`status-chip is-${status.kind}`}>{joint?.homing ? 'Homing' : status.label}</span>
    </div>
  )

  if (!state.connected || !joint) {
    return (
      <aside className="inspector deck-inspector">
        <section className="inspector-section">{header}<p className="limit-note">{state.connected ? 'This joint is not in the motor map.' : 'Connect to the robot or a practice bus to control this motor.'}</p></section>
      </aside>
    )
  }

  const [lo, hi] = joint.limits
  const percent = (value: number) => `${Math.max(0, Math.min(100, ((value - lo) / (hi - lo)) * 100))}%`
  const base = joint.goal ?? joint.actual
  const move = (degrees: number) => tellRobot('goal', { joint: jointKey, degrees })

  return (
    <aside className="inspector deck-inspector">
      <section className="inspector-section inspector-summary">
        {header}
        <div className="inspector-angle">
          <strong>{joint.actual == null ? '—' : `${joint.actual.toFixed(1)}°`}</strong>
          <span>{joint.homing ? `${HOMING_STEP[joint.homing]}…` : joint.armed && joint.goal != null ? `Goal ${joint.goal.toFixed(1)}°` : 'Motor off'}</span>
        </div>
        <div className="limit-bar" aria-label={`Limits ${lo.toFixed(1)}° to ${hi.toFixed(1)}°`}>
          {joint.actual != null && <i className="is-actual" style={{ left: percent(joint.actual) }} />}
          {joint.armed && joint.goal != null && <i className="is-goal" style={{ left: percent(joint.goal) }} />}
        </div>
        <div className="limit-bar-ends"><span>{lo.toFixed(1)}°</span><span>{hi.toFixed(1)}°</span></div>

        {joint.check_direction && (
          <div className="inspector-callout">
            <p>Move this joint a little by hand. Does it move the same way in the 3D view?</p>
            <div className="deck-pair">
              <button type="button" className="deck-button is-go" onClick={() => tellRobot('direction', { joint: jointKey, matches: true })}>Yes, same way</button>
              <button type="button" className="deck-button" onClick={() => tellRobot('direction', { joint: jointKey, matches: false })}>No, opposite</button>
            </div>
          </div>
        )}
        {joint.blocker && !joint.armed && <p className="limit-note">{joint.blocker}</p>}

        <div className="deck-pair">
          {joint.armed || joint.homing ? (
            <button type="button" className="deck-button" onClick={() => tellRobot('disable', { joint: jointKey })}>
              {joint.homing ? 'Stop homing' : 'Turn off'} <code>S</code>
            </button>
          ) : (
            <button type="button" className="deck-button is-go" disabled={joint.blocker !== null || groupActive}
              onClick={() => tellRobot('enable', { joint: jointKey })}>Turn on <code>ME1</code></button>
          )}
        </div>
      </section>

      <div className="inspector-tabs" role="tablist" aria-label="Motor controls">
        {TABS.map(([value, label]) => (
          <button key={value} type="button" role="tab" aria-selected={tab === value} onClick={() => setTab(value)}>{label}</button>
        ))}
      </div>

      <section className="inspector-section inspector-panel" role="tabpanel">
        {tab === 'move' && <>
          <p className="eyebrow">Go to angle</p>
          <form className="deck-pair" onSubmit={(event) => { event.preventDefault(); const value = Number.parseFloat(goal); if (Number.isFinite(value)) move(value) }}>
            <input className="deck-input" inputMode="decimal" aria-label="Goal in degrees" placeholder={base == null ? 'Degrees' : base.toFixed(1)}
              value={goal} onChange={(event) => setGoal(event.target.value)} disabled={!joint.armed} />
            <button type="submit" className="deck-button is-go" disabled={!joint.armed}>Move</button>
            <button type="button" className="deck-button" disabled={!joint.armed} onClick={() => move((lo + hi) / 2)}>Middle</button>
          </form>
          <div className="deck-jog">
            {[-5, -1, 1, 5].map((step) => (
              <button key={step} type="button" className="deck-button" disabled={!joint.armed || base == null}
                onClick={() => base != null && move(base + step)}>{step > 0 ? '+' : '−'}{Math.abs(step)}°</button>
            ))}
          </div>
          <p className="limit-note">{joint.armed ? 'Moves stay just inside the limits.' : 'Turn the motor on to move it.'}</p>
          <p className="eyebrow">Find it on the robot</p>
          <div className="deck-pair">
            <button type="button" className="deck-button" disabled={!live} onClick={() => raw('L1')}>LED on <code>L1</code></button>
            <button type="button" className="deck-button" disabled={!live} onClick={() => raw('L0')}>LED off <code>L0</code></button>
          </div>
        </>}

        {tab === 'limits' && <>
          <p className="eyebrow">Automatic</p>
          {joint.plug_stop && !joint.armed && (
            <p className="limit-note is-error">A cable or its plug stops this joint at one end. H would push it into the plug at up to 7 A, so set that limit by hand.</p>
          )}
          <button type="button" className="deck-button is-go" disabled={!joint.online || groupActive || joint.armed || Boolean(joint.homing)}
            onClick={() => tellRobot('home', { joint: jointKey })}>Find limits <code>H</code></button>
          <div className="deck-pair">
            <button type="button" className="deck-button" disabled={!live} onClick={() => raw('H check')}>Pre-check <code>H check</code></button>
            <button type="button" className="deck-button" disabled={!live} onClick={() => raw('H ?')}>Last result <code>H ?</code></button>
          </div>
          {(reply('H check') || reply('H ?')) && <p className="deck-reply">{reply('H ?') ?? reply('H check')}</p>}
          <p className="eyebrow">By hand</p>
          <p className="limit-note">Move the joint against a stop, then press the button for that end.</p>
          <div className="deck-pair">
            {[0, 1].map((end) => (
              <button key={end} type="button" className="deck-button" disabled={!joint.online || joint.armed || Boolean(joint.homing)}
                onClick={() => tellRobot('capture', { joint: jointKey, end })}>
                {joint.captured[end] ? '✓ ' : ''}It's at {joint.limits[end].toFixed(1)}°
              </button>
            ))}
          </div>
        </>}

        {tab === 'tuning' && <>
          {[
            { label: 'Current limit', unit: 'A', query: 'MLC?', prefix: 'MLC', value: current, setValue: setCurrent },
            { label: 'Speed limit', unit: 'rad/s', query: 'MLV?', prefix: 'MLV', value: speed, setValue: setSpeed },
          ].map((row) => (
            <div className="tuning-row" key={row.prefix}>
              <p className="eyebrow">{row.label}</p>
              <form className="deck-pair" onSubmit={(event) => { event.preventDefault(); if (Number.isFinite(Number.parseFloat(row.value))) raw(row.prefix + Number.parseFloat(row.value)) }}>
                <input className="deck-input" inputMode="decimal" aria-label={`${row.label} in ${row.unit}`} value={row.value} onChange={(event) => row.setValue(event.target.value)} />
                <button type="submit" className="deck-button" disabled={!live}>Set <code>{row.prefix}{row.value}</code></button>
                <button type="button" className="deck-button" disabled={!live} onClick={() => raw(row.query)}>Read</button>
              </form>
              {reply(row.prefix) && <p className="deck-reply">{reply(row.prefix)}</p>}
            </div>
          ))}
          <div className="tuning-row">
            <p className="eyebrow">Supply voltage</p>
            <button type="button" className="deck-button" disabled={!live} onClick={() => raw('MLU?')}>Read <code>MLU?</code></button>
            {reply('MLU?') && <p className="deck-reply">{reply('MLU?')}</p>}
          </div>
        </>}

        {tab === 'diagnostics' && <>
          <div className="deck-diagnostics">
            {DIAGNOSTICS.map(([label, command]) => (
              <button key={command} type="button" className="deck-button" disabled={!live} onClick={() => raw(command)}>
                <span>{label} <code>{command}</code></span>
                <small>{reply(command) ?? 'Not asked yet'}</small>
              </button>
            ))}
          </div>
          {board?.ready === false && <p className="limit-note is-error">This board reported errors when it started up.</p>}
          <p className="limit-note">Every command and reply also shows in the CAN console under the 3D view.</p>
        </>}
      </section>
    </aside>
  )
}
