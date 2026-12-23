import { useState } from 'react'
import { tellRobot, type RobotState } from './robotLink'

export function CanMonitor({ monitor }: { monitor: RobotState['monitor'] }) {
  const [selected, setSelected] = useState('')
  const [command, setCommand] = useState('')
  const board = monitor.boards.find(({ id }) => id === selected) ?? monitor.boards[0]
  const messages = monitor.messages.filter(({ id }) => id === board?.id)

  return (
    <details className="robot-hand">
      <summary>CAN monitor · {monitor.boards.length} live</summary>
      <label className="robot-row">
        <select aria-label="CAN controller" value={board?.id ?? ''} onChange={(event) => setSelected(event.target.value)}>
          {!board && <option value="">No controllers online</option>}
          {monitor.boards.map(({ id }) => <option key={id}>{id}</option>)}
        </select>
      </label>
      {board && <p className="limit-note">
        {board.angle.toFixed(3)} rad · {board.velocity?.toFixed(2) ?? '—'} rad/s · {board.ready === null ? 'Checking' : board.ready ? 'Ready' : 'Init fault'}
      </p>}
      <div className="robot-row">
        <button disabled={!board} onClick={() => board && tellRobot('monitor', { id: board.id, command: 'L1' })}>LED on</button>
        <button disabled={!board} onClick={() => board && tellRobot('monitor', { id: board.id, command: 'L0' })}>LED off</button>
      </div>
      <div className="can-monitor-log" aria-label="CAN messages" tabIndex={0}>
        {messages.length ? messages.slice().reverse().map(({ direction, text }, index) =>
          <div key={index}><strong>{direction}</strong> {text}</div>,
        ) : 'No messages yet.'}
      </div>
      <form className="robot-row" onSubmit={(event) => {
        event.preventDefault()
        if (!board || !command.trim()) return
        tellRobot('monitor', { id: board.id, command })
        setCommand('')
      }}>
        <input aria-label="CAN command" placeholder="Enter a controller command" value={command} onChange={(event) => setCommand(event.target.value)} />
        <button disabled={!board || !command.trim()}>Send</button>
      </form>
      <p className="limit-note">Latest messages first. Commands go to the selected controller. H is a shortcut for Find limits.</p>
    </details>
  )
}
