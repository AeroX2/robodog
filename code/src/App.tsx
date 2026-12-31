import { useEffect, useMemo, useRef, useState } from 'react'
import { Activity, Check, Copy, Crosshair, Focus, Footprints, Pause, Play, RotateCcw } from 'lucide-react'
import { LEGS, type LegId } from './kinematics'
import { LimitsPanel } from './LimitsPanel'
import { CanConsole } from './CanConsole'
import { MotorGrid } from './MotorGrid'
import { MotorInspector } from './MotorInspector'
import { PARTS, type Part } from './robotUi'
import { tellRobot, useCanHistory, useRobotState } from './robotLink'
import { WALK_CYCLE_MS, WALK_MIN_SPEED, WALK_MAX_SPEED } from './walk.mjs'
import { SWING_FRACTION } from './walkPath'
import {
  GAIT_ORDER,
  PATH_POINT_LABELS,
  RobotViewport,
  type GaitSettings,
  type GaitTelemetry,
  type ViewerHandle,
  type ViewerTelemetry,
} from './RobotViewport'

const EMPTY_TELEMETRY: ViewerTelemetry = {
  converged: false,
  error: Infinity,
  iterations: 0,
  joints: [],
  actual: [0, 0, 0],
  target: [0, 0, 0],
  loaded: false,
  solving: false,
}

function formatMetres(value: number) {
  return Number.isFinite(value) ? value.toFixed(3) : '—'
}

function App() {
  const [leg, setLeg] = useState<LegId>('front_left')
  const [part, setPart] = useState<Part>('thigh')
  const [telemetry, setTelemetry] = useState(EMPTY_TELEMETRY)
  const [copied, setCopied] = useState(false)
  const [gaitMode, setGaitMode] = useState<Exclude<GaitSettings['mode'], 'pose'>>('robot')
  const [gaitPlaying, setGaitPlaying] = useState(false)
  const [walkSpeed, setWalkSpeed] = useState(1)
  const [physicsEnabled, setPhysicsEnabled] = useState(false)
  const [gaitTelemetry, setGaitTelemetry] = useState<GaitTelemetry>({
    phase: 0,
    swingLeg: 'front_left',
    contacts: 4,
    bodyOffset: 0,
    roll: 0,
    pitch: 0,
    distance: 0,
    speed: 0,
  })
  const viewerRef = useRef<ViewerHandle>(null)
  const robotState = useRobotState()
  const [walkError, setWalkError] = useState('')
  const [showHardware, setShowHardware] = useState(false)
  const deck = gaitMode === 'robot'
  const canHistory = useCanHistory(deck)
  const jointKey = `${leg}_${part}`
  const selectJoint = (key: string) => {
    const nextLeg = (Object.keys(LEGS) as LegId[]).find((id) => key.startsWith(id + '_'))
    const nextPart = PARTS.find((name) => key === `${nextLeg}_${name}`)
    if (nextLeg && nextPart) {
      setLeg(nextLeg)
      setPart(nextPart)
    }
  }
  const chooseMode = (mode: typeof gaitMode) => {
    setGaitPlaying(false)
    setGaitMode(mode)
  }
  const hardwareView = gaitMode === 'walk' && Boolean(robotState.connected) && (showHardware || robotState.walking)
  const walkPhase = hardwareView ? robotState.walkPhase ?? 0 : gaitTelemetry.phase
  const swingLeg = hardwareView
    ? GAIT_ORDER[Math.floor(walkPhase * GAIT_ORDER.length)]
    : gaitTelemetry.swingLeg
  const walking = hardwareView ? robotState.walking && robotState.walkPhase !== null : gaitPlaying

  useEffect(() => {
    if (gaitMode !== 'walk') return
    const beat = window.setInterval(() => {
      tellRobot('heartbeat')
      tellRobot('walkHeartbeat')
    }, 500)
    const stopWithEscape = (event: KeyboardEvent) => {
      if (event.key === 'Escape') tellRobot('stopWalk')
    }
    window.addEventListener('keydown', stopWithEscape)
    return () => {
      tellRobot('stopWalk')
      window.clearInterval(beat)
      window.removeEventListener('keydown', stopWithEscape)
    }
  }, [gaitMode])

  const startHardwareWalk = () => {
    setWalkError('')
    try {
      const frames = viewerRef.current?.hardwareWalkFrames()
      if (frames?.length) {
        setShowHardware(true)
        tellRobot('startWalk', { frames, speed: walkSpeed })
      }
    } catch (error) {
      setWalkError(error instanceof Error ? error.message : 'Could not prepare the walk path.')
    }
  }

  const gait = useMemo<GaitSettings>(() => ({
    mode: gaitMode,
    playing: gaitPlaying,
    speed: walkSpeed * 1000 / WALK_CYCLE_MS,
    physics: physicsEnabled,
    hardware: hardwareView,
  }), [gaitMode, gaitPlaying, physicsEnabled, hardwareView, walkSpeed])

  const command = useMemo(() => ({
    leg,
    target_m: telemetry.target.map((value) => Number(value.toFixed(4))),
    joints_rad: Object.fromEntries(telemetry.joints.map((joint) => [joint.name, Number(joint.radians.toFixed(5))])),
    ...(gaitMode === 'walk' ? {
      gait: {
        cycle_phase: Number(gaitTelemetry.phase.toFixed(4)),
        speed_hz: walkSpeed * 1000 / WALK_CYCLE_MS,
        path: 'per-leg editable',
        physics_preview: physicsEnabled,
      },
    } : {}),
  }), [leg, telemetry, gaitMode, gaitTelemetry.phase, physicsEnabled, walkSpeed])


  const copyCommand = async () => {
    await navigator.clipboard.writeText(JSON.stringify(command, null, 2))
    setCopied(true)
    window.setTimeout(() => setCopied(false), 1400)
  }

  const status = !telemetry.loaded
    ? 'Loading model'
    : gaitMode === 'limits'
      ? 'Checking joint limits'
    : gaitMode === 'robot'
      ? 'Robot link'
    : hardwareView
      ? 'Live hardware joint positions'
      : gaitMode === 'walk' && gaitPlaying
      ? `${LEGS[gaitTelemetry.swingLeg].code} swing phase`
      : gaitMode === 'walk'
        ? 'Walk sequence paused'
    : telemetry.converged
      ? 'Target reached'
      : telemetry.error < 0.03
        ? 'Near joint limit'
        : 'Outside workspace'

  return (
    <main className="app-shell">
      <header className="topbar">
        <div className="brand-lockup">
          <div className="brand-mark" aria-hidden="true"><span /><span /><span /><span /></div>
          <div>
            <p className="eyebrow">Robodog control systems</p>
            <h1>Inverse kinematics lab</h1>
          </div>
        </div>
        <div className="top-modes" role="group" aria-label="Motion mode">
          {([['robot', 'Robot'], ['walk', 'Walk sequence'], ['limits', 'Limits']] as const).map(([mode, label]) => (
            <button key={mode} type="button" className={gaitMode === mode ? 'is-active' : ''} aria-pressed={gaitMode === mode} onClick={() => chooseMode(mode)}>{label}</button>
          ))}
        </div>
        <div className="topbar-end">
        <div className={`system-state ${telemetry.converged ? 'is-good' : ''}`}>
          <span className="state-light" />
          <span>{status}</span>
          <span className="state-detail">{hardwareView ? 'Encoder feedback' : telemetry.loaded ? `${(telemetry.error * 1000).toFixed(1)} mm error` : 'URDF + meshes'}</span>
        </div>
        {robotState.connected && (
          <button type="button" className="top-stop" onClick={() => tellRobot(robotState.walking ? 'stopWalk' : 'stop')}>
            Stop all motors <kbd>Esc</kbd>
          </button>
        )}
        </div>
      </header>

      <section className={`workspace ${deck ? 'is-deck' : ''}`}>
        {deck && <MotorGrid state={robotState} history={canHistory} selected={jointKey} onSelect={selectJoint} />}
        <div className="viewport-panel" id="robot-viewport">
          <div className="viewport-toolbar">
            <div className="leg-tabs" role="group" aria-label="Select a leg">
              {(Object.keys(LEGS) as LegId[]).map((id) => (
                <button key={id} className={id === leg ? 'is-active' : ''} onClick={() => setLeg(id)}>
                  <span>{LEGS[id].code}</span>
                  {LEGS[id].label}
                </button>
              ))}
            </div>
            <button className="icon-action" onClick={() => viewerRef.current?.resetCamera()} aria-label="Reset camera">
              <Focus size={18} />
            </button>
          </div>

          <div className="viewport">
            <RobotViewport ref={viewerRef} leg={leg} part={deck ? part : undefined} gait={gait} onTelemetry={setTelemetry} onGaitUpdate={setGaitTelemetry} />
            <div className="axis-key" aria-label="Axis colors: X red, Y green, Z blue">
              <span className="x">X</span><span className="y">Y</span><span className="z">Z</span>
            </div>
            <div className="drag-hint">
              {gaitMode === 'walk' ? <Footprints size={16} /> : <Crosshair size={16} />}
              {hardwareView ? 'Measured joint positions' : gaitMode === 'walk' ? 'Select and drag the path nodes' : gaitMode === 'limits' ? 'Use the sliders to move this leg' : 'Drag a leg part. Orange ghost: real position'}
            </div>
          </div>

          <div className="viewport-footer">
            <span>Orbit: left drag</span><span>Pan: right drag</span><span>Zoom: wheel</span>
            <strong>Body frame · metres · Z up</strong>
          </div>
          {deck && <CanConsole state={robotState} history={canHistory} jointKey={jointKey} onSelect={selectJoint} />}
        </div>

        {deck ? <MotorInspector state={robotState} history={canHistory} jointKey={jointKey} leg={leg} part={part} /> : <aside className="inspector">
          {gaitMode === 'limits' ? (
            <LimitsPanel leg={leg} onMove={(joint, degrees) => viewerRef.current?.setJointDegrees(joint, degrees)} onLimits={(joints) => viewerRef.current?.setLimits(joints)} />
          ) : <section className="inspector-section gait-section">
            <div className="section-heading compact">
              <div>
                <p className="eyebrow">Four-beat crawl</p>
                <h2>Walking cycle</h2>
              </div>
              <span className={`solve-chip ${walking ? 'is-good' : 'is-warn'}`}>
                {walking ? 'Running' : robotState.walking ? 'Moving to start' : 'Paused'}
              </span>
            </div>

            <div className="gait-phase" aria-label={`Gait phase ${Math.round(walkPhase * 100)} percent`}>
              <div className="phase-progress"><span style={{ width: `${walkPhase * 100}%` }} /></div>
              <div className="phase-legs">
                {GAIT_ORDER.map((id, index) => (
                  <div key={id} className={swingLeg === id && walking && walkPhase * GAIT_ORDER.length - index < SWING_FRACTION * GAIT_ORDER.length ? 'is-swing' : ''}>
                    <span>{LEGS[id].code}</span>
                    <small>{index + 1}</small>
                  </div>
                ))}
              </div>
            </div>

            <label className="walk-speed">
              <span>Walk speed <output>{Math.round(walkSpeed * 100)}%</output></span>
              <input type="range" min={WALK_MIN_SPEED} max={WALK_MAX_SPEED} step={0.05} value={walkSpeed}
                onChange={(event) => {
                  const speed = event.currentTarget.valueAsNumber
                  setWalkSpeed(speed)
                  if (robotState.walking) tellRobot('walkSpeed', { speed })
                }}
              />
            </label>

            <button className="primary-action gait-play" onClick={() => { setShowHardware(false); setGaitPlaying((playing) => !playing) }} disabled={!telemetry.loaded || robotState.walking}>
              {gaitPlaying ? <Pause size={17} /> : <Play size={17} />}
              {gaitPlaying ? 'Pause walking cycle' : 'Play walking cycle'}
            </button>

            {robotState.connected && (
              <div className="robot-row">
                {robotState.walking ? (
                  <button type="button" className="robot-stop" onClick={() => tellRobot('stopWalk')}>Stop hardware walk (Esc)</button>
                ) : (
                  <button type="button" onClick={startHardwareWalk} disabled={!telemetry.loaded || gaitPlaying}>
                    Run hardware walk (thighs and knees)
                  </button>
                )}
              </div>
            )}
            {(walkError || robotState.message) && <p className="limit-note" role="status">{walkError || robotState.message}</p>}

            {!hardwareView && <><div className="physics-preview">
              <button
                className={`secondary-action physics-toggle ${physicsEnabled ? 'is-active' : ''}`}
                aria-pressed={physicsEnabled}
                onClick={() => setPhysicsEnabled((enabled) => !enabled)}
              >
                <Activity size={16} /> Physics preview {physicsEnabled ? 'on' : 'off'}
              </button>
              {physicsEnabled && (
                <div className="physics-readout" aria-label="Physics preview telemetry">
                  <div><span>Contacts</span><strong>{gaitTelemetry.contacts} / 4</strong></div>
                  <div><span>Forward</span><strong>{gaitTelemetry.distance.toFixed(2)} m</strong></div>
                  <div><span>Speed</span><strong>{gaitTelemetry.speed.toFixed(2)} m/s</strong></div>
                  <div><span>Roll / pitch</span><strong>{gaitTelemetry.roll.toFixed(1)}&deg; / {gaitTelemetry.pitch.toFixed(1)}&deg;</strong></div>
                </div>
              )}
            </div>

            <div className="path-editor-guide">
              <div className="path-guide-heading">
                <div>
                  <span>Editing path</span>
                  <strong>{LEGS[leg].label}</strong>
                </div>
                <button className="text-action" onClick={() => viewerRef.current?.resetPath()}>
                  <RotateCcw size={14} /> Reset path
                </button>
              </div>
              <div className="path-node-key">
                {PATH_POINT_LABELS.map((label, index) => (
                  <div key={label}><span>{index + 1}</span><small>{label}</small></div>
                ))}
              </div>
              <p>Click a node in the 3D view, then drag it forward, backward, up, or down. The walk uses forward travel and foot lift with fixed hips.</p>
            </div>

            <button className="secondary-action" onClick={() => {
              setGaitPlaying(false)
              window.requestAnimationFrame(() => {
                setGaitTelemetry({
                  phase: 0,
                  swingLeg: 'front_left',
                  contacts: 4,
                  bodyOffset: 0,
                  roll: 0,
                  pitch: 0,
                  distance: 0,
                  speed: 0,
                })
                viewerRef.current?.resetPose()
              })
            }}>
              <RotateCcw size={16} /> Stop at spring stance
            </button></>}
          </section>}

          {hardwareView && <section className="inspector-section joints-section">
            <h2>Live joint angles</h2>
            <div className="joint-list">
              {['thigh', 'knee'].map((part) => {
                const joint = robotState.joints[`${leg}_${part}`]
                return <div className="joint-row" key={part}>
                  <span>{part === 'thigh' ? 'Thigh' : 'Knee'}</span>
                  <strong>{joint?.actual == null ? '—' : `${joint.actual.toFixed(1)}°`}</strong>
                  <span>{joint?.goal == null ? '' : `Target ${joint.goal.toFixed(1)}°`}</span>
                </div>
              })}
            </div>
          </section>}
          {!hardwareView && gaitMode !== 'limits' && <><section className="inspector-section joints-section">
            <div className="section-heading compact">
              <div>
                <p className="eyebrow">Solved output</p>
                <h2>{gaitMode === 'walk' ? 'Live joint command' : 'Joint command'}</h2>
              </div>
              <span className={`solve-chip ${telemetry.converged ? 'is-good' : 'is-warn'}`}>
                {telemetry.converged ? 'Solved' : 'Limited'}
              </span>
            </div>

            <div className="joint-list">
              {telemetry.joints.length > 0 ? telemetry.joints.map((joint, index) => {
                const lowerDeg = joint.lower * 180 / Math.PI
                const upperDeg = joint.upper * 180 / Math.PI
                const progress = ((joint.degrees - lowerDeg) / (upperDeg - lowerDeg)) * 100
                return (
                  <div className="joint-row" key={joint.name}>
                    <div className="joint-index">J{index + 1}</div>
                    <div className="joint-main">
                      <div className="joint-label"><span>{joint.shortName}</span><code>{joint.radians.toFixed(4)} rad</code></div>
                      <div className="joint-track"><span style={{ width: `${Math.max(0, Math.min(100, progress))}%` }} /></div>
                      <div className="joint-limits"><span>{lowerDeg.toFixed(0)}°</span><span>{upperDeg.toFixed(0)}°</span></div>
                    </div>
                    <strong>{joint.degrees.toFixed(1)}°</strong>
                  </div>
                )
              }) : <div className="loading-lines"><span /><span /><span /></div>}
            </div>

            <button className="primary-action" onClick={copyCommand} disabled={!telemetry.loaded}>
              {copied ? <Check size={17} /> : <Copy size={17} />}
              {copied ? 'Command copied' : 'Copy joint command'}
            </button>
          </section>

          <section className="inspector-section diagnostics-section">
            <p className="eyebrow">Solver diagnostics</p>
            <div className="diagnostic-grid">
              <div><span>Position error</span><strong>{Number.isFinite(telemetry.error) ? `${(telemetry.error * 1000).toFixed(1)} mm` : '—'}</strong></div>
              <div><span>Iterations</span><strong>{telemetry.iterations}</strong></div>
              <div><span>Method</span><strong>Damped least squares</strong></div>
              <div><span>Constraints</span><strong>Measured joint limits</strong></div>
            </div>
            <button className="secondary-action" onClick={() => viewerRef.current?.resetPose()}>
              <RotateCcw size={16} /> {gaitMode === 'walk' ? 'Reset spring stance' : 'Reset minimum pose'}
            </button>
          </section></>}
        </aside>}
      </section>
    </main>
  )
}

export default App
