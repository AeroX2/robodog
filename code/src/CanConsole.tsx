import { useEffect, useMemo, useRef, useState } from 'react'
import { tellRobot, type CanMessage, type RobotState } from './robotLink'
import { failed, shortName, timestamp, type CanHistory } from './robotUi'

type Scope = 'motor' | 'all' | 'problems'
type Props = { state: RobotState; history: CanHistory; jointKey: string; onSelect: (key: string) => void }

/** The CAN log and command line, docked under the 3D view and following the selected motor. */
export function CanConsole({ state, history, jointKey, onSelect }: Props) {
  const [scope, setScope] = useState<Scope>('motor')
  const [filter, setFilter] = useState('')
  const [paused, setPaused] = useState<CanMessage[] | null>(null)
  const [clearedAt, setClearedAt] = useState(0)
  const [command, setCommand] = useState('')
  const [commands, setCommands] = useState<string[]>([])
  const [cursor, setCursor] = useState(0)
  const log = useRef<HTMLDivElement>(null)

  const keys = new Map<string, string>()
  for (const [key, joint] of Object.entries(state.joints)) if (joint.motor_id) keys.set(joint.motor_id, key)
  const id = state.joints[jointKey]?.motor_id ?? null
  const live = Boolean(id && state.monitor.boards.some((board) => board.id === id))
  const name = shortName(jointKey)

  const lines = useMemo(() => [...history.values()].flat().filter((line) => line.sequence > clearedAt)
    .sort((a, b) => a.sequence - b.sequence), [history, clearedAt])
  const problems = lines.filter(failed).length
  const visible = useMemo(() => {
    const query = filter.trim().toLowerCase()
    return (paused ?? lines).filter((line) =>
      (scope === 'all' || (scope === 'problems' ? failed(line) : line.id === id)) &&
      (!query || line.text.toLowerCase().includes(query))).slice(-400)
  }, [lines, paused, scope, id, filter])

  useEffect(() => {
    if (log.current && !paused) log.current.scrollTop = log.current.scrollHeight
  }, [visible, paused])

  function send(text: string) {
    if (!id || !live || !text.trim()) return
    tellRobot('monitor', { id, command: text.trim() })
    const next = [...commands, text.trim()].slice(-100)
    setCommands(next)
    setCursor(next.length)
    setCommand('')
  }

  const scopes: [Scope, string][] = [['motor', `This motor · ${name}`], ['all', 'All boards'], ['problems', `Problems${problems ? ` (${problems})` : ''}`]]

  return (
    <section className="deck-console" aria-label="CAN console">
      <header>
        <h2>CAN console</h2>
        <div className="console-scopes" role="group" aria-label="Show messages from">
          {scopes.map(([value, label]) => (
            <button key={value} type="button" aria-pressed={scope === value} onClick={() => setScope(value)}>{label}</button>
          ))}
        </div>
        <input type="search" aria-label="Filter messages" placeholder="Filter text" value={filter} onChange={(event) => setFilter(event.target.value)} />
        <button type="button" onClick={() => setPaused(paused ? null : lines)}>{paused ? 'Resume' : 'Pause'}</button>
        <button type="button" onClick={() => { setClearedAt(lines.at(-1)?.sequence ?? clearedAt); setPaused(null) }}>Clear</button>
      </header>
      <div ref={log} className="console-log" aria-label="CAN messages" tabIndex={0}>
        {visible.length === 0 && <p>{filter ? 'No matches' : scope === 'motor' && !id ? 'This joint has no motor assigned.' : 'Waiting for messages…'}</p>}
        {visible.map((line) => {
          const key = keys.get(line.id)
          return <div key={line.sequence} className={`is-${line.direction.toLowerCase()} ${failed(line) ? 'is-problem' : ''}`}>
            <time>{timestamp(line.time)}</time>
            {key ? <button type="button" onClick={() => onSelect(key)}>{shortName(key)}</button> : <code>{line.id}</code>}
            <b>{line.direction}</b>
            <span>{line.text}</span>
          </div>
        })}
      </div>
      <form onSubmit={(event) => { event.preventDefault(); send(command) }}>
        <label htmlFor="can-command">{id ? `${name} ›` : 'No motor'}</label>
        <input id="can-command" disabled={!live} autoComplete="off" value={command}
          placeholder={live ? 'Type a raw command, e.g. MLC?' : 'Select a motor that is online'}
          onChange={(event) => setCommand(event.target.value)}
          onKeyDown={(event) => {
            if (event.key !== 'ArrowUp' && event.key !== 'ArrowDown') return
            event.preventDefault()
            const index = Math.min(commands.length, Math.max(0, cursor + (event.key === 'ArrowUp' ? -1 : 1)))
            setCursor(index)
            setCommand(commands[index] ?? '')
          }} />
        <button type="submit" disabled={!live || !command.trim()}>Send</button>
      </form>
    </section>
  )
}
