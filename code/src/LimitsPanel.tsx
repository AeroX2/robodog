import { useEffect, useState } from 'react'
import { LEGS, STANDING_POSE, type LegId } from './kinematics'
import { resolveLimit, type MotorMapJoint } from './limits.mjs'

type MotorMap = { joints: Record<string, MotorMapJoint> }

const PARTS = ['hip', 'thigh', 'knee'] as const
const SLIDER_MARGIN = 45

async function requestMap(body?: object): Promise<MotorMap> {
  const response = await fetch('/motor-map', body && {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(body),
  })
  const result = await response.json()
  if (!response.ok) throw new Error(result.error)
  return result
}

export function LimitsPanel({ leg, onMove, onLimits }: {
  leg: LegId
  onMove: (joint: string, degrees: number) => void
  onLimits: (joints: Record<string, MotorMapJoint>) => void
}) {
  const [map, setMap] = useState<MotorMap | null>(null)
  const [error, setError] = useState('')
  const [angles, setAngles] = useState<Record<string, number>>({})

  const load = (body?: object) => {
    requestMap(body).then((next) => {
      setMap(next)
      onLimits(next.joints)
      setError('')
    }).catch((reason: Error) => setError(`Not saved or loaded: ${reason.message}`))
  }

  useEffect(() => load(), [])

  const move = (key: string, joint: MotorMapJoint, degrees: number) => {
    setAngles((current) => ({ ...current, [key]: degrees }))
    onMove(joint.urdf_joint, degrees)
  }

  return (
    <section className="inspector-section limits-section">
      <div className="section-heading compact">
        <div>
          <p className="eyebrow">Joint limits</p>
          <h2>{LEGS[leg].label}</h2>
        </div>
      </div>
      <p className="limit-note">
        Move a joint to where it really stops, cables included, then set that as its limit. Changes save to motor_map.json.
      </p>
      {error && <p className="limit-note is-error" role="alert">{error}</p>}
      {map && PARTS.map((part, index) => {
        const key = `${leg}_${part}`
        const joint = map.joints[key]
        const limits = [resolveLimit(joint, 0), resolveLimit(joint, 1)]
        const angle = angles[key] ?? Number((STANDING_POSE[leg][index] * 180 / Math.PI).toFixed(1))
        const setOverride = (end: number, value: number | null) => {
          const override = [...joint.override_deg]
          override[end] = value
          load({ joint: key, edit: { override_deg: override } })
        }
        return (
          <div className="limit-joint" key={key}>
            <div className="limit-head"><span>{part[0].toUpperCase() + part.slice(1)}</span><output>{angle.toFixed(1)}°</output></div>
            <input
              type="range"
              aria-label={`${part} angle`}
              min={Math.min(joint.urdf_deg[0], limits[0].degrees) - SLIDER_MARGIN}
              max={Math.max(joint.urdf_deg[1], limits[1].degrees) + SLIDER_MARGIN}
              step={0.5}
              value={angle}
              onChange={(event) => move(key, joint, Number(event.target.value))}
            />
            <div className="limit-ends">
              {(['Lower', 'Upper'] as const).map((name, end) => (
                <div className="limit-end" key={name}>
                  <span>{name}</span>
                  <strong>{limits[end].degrees.toFixed(1)}°</strong>
                  <small className={limits[end].unsure ? 'is-unsure' : ''}>{limits[end].source}</small>
                  <button onClick={() => move(key, joint, limits[end].degrees)}>Go to {name.toLowerCase()}</button>
                  <button onClick={() => setOverride(end, angle)}>Set to {angle.toFixed(1)}°</button>
                  {joint.override_deg[end] !== null && <button onClick={() => setOverride(end, null)}>Undo mine</button>}
                </div>
              ))}
            </div>
            <div className="limit-motor">
              <label>Motor direction
                <select
                  aria-label={`${part} motor direction`}
                  value={joint.motor_direction ?? ''}
                  onChange={(event) => load({ joint: key, edit: {
                    motor_direction: event.target.value === '' ? null : Number(event.target.value),
                  } })}
                >
                  <option value="">Use learned direction</option>
                  <option value="1">Same as simulator</option>
                  <option value="-1">Opposite to simulator</option>
                </select>
              </label>
              <label>Motor ID
                <input
                  key={`${key}-${joint.motor_id}`}
                  type="text"
                  placeholder="1F4383B7"
                  maxLength={10}
                  spellCheck={false}
                  autoComplete="off"
                  defaultValue={joint.motor_id ?? ''}
                  onKeyDown={(event) => event.key === 'Enter' && event.currentTarget.blur()}
                  onBlur={(event) => {
                    const value = event.target.value.trim() || null
                    if (value !== joint.motor_id) load({ joint: key, edit: { motor_id: value } })
                  }}
                />
              </label>
            </div>
          </div>
        )
      })}
    </section>
  )
}
