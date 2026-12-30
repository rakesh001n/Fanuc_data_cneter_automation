import { useState } from 'react'
import {
  ArrowUpRight,
  ChevronDown,
  ChevronUp,
  History,
  Send,
  Terminal,
} from 'lucide-react'
import { useNavigate } from 'react-router-dom'
import { usePlant } from '../store'
import { submitCommand } from '../services/commandService'
import { stages } from '../mocks/data'
import { Button } from './common'

const examples = [
  'Inspect rack 3 server 2',
  'Remove drive 1 from rack 3 server 2',
  'Show faults on rack 3',
  'Show robot status',
  'Show task history',
]
export function Console() {
  const [text, type] = useState(''),
    [expanded, expand] = useState(false),
    [output, write] = useState('Ready for a local command.'),
    [showHistory, historyMode] = useState(false)
  const { commands, active } = usePlant(),
    navigate = useNavigate()
  return (
    <footer className="console">
      <div className="row between">
        <div className="console-title">
          <Terminal size={15} />
          Command console <span>LOCAL INTERPRETER</span>
        </div>
        <div className="row">
          <small>
            {active ? stages[active.operation][active.index] : 'Idle'}
          </small>
          <button
            className="icon-btn"
            aria-label="Command history"
            onClick={() => {
              expand(true)
              historyMode(!showHistory)
            }}
          >
            <History size={15} />
          </button>
          <button
            className="icon-btn"
            aria-label="Toggle command output"
            aria-expanded={expanded}
            onClick={() => expand(!expanded)}
          >
            {expanded ? <ChevronDown size={15} /> : <ChevronUp size={15} />}
          </button>
        </div>
      </div>
      <form
        className="prompt"
        onSubmit={(e) => {
          e.preventDefault()
          if (text.trim()) {
            write(submitCommand(text, path => navigate(`/demo${path}`)))
            type('')
            expand(true)
            historyMode(false)
          }
        }}
      >
        <span>›</span>
        <input
          aria-label="Operator command"
          placeholder="Inspect rack 3 server 2…"
          value={text}
          onChange={(e) => type(e.target.value)}
        />
        <Button type="submit" variant="default" disabled={!text.trim()}>
          Send <Send size={14} />
        </Button>
      </form>
      {expanded && (
        <div className="console-extra">
          <code aria-live="polite">{output}</code>
          <div className="suggestions">
            {(showHistory ? commands : examples).map((s) => (
              <button key={s} onClick={() => type(s)}>
                {s}
                <ArrowUpRight size={12} />
              </button>
            ))}
            {showHistory && !commands.length && (
              <small>No command history yet.</small>
            )}
          </div>
        </div>
      )}
    </footer>
  )
}
