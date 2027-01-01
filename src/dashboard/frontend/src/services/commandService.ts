import { components, drives, racks, servers, chassis } from '../config/targets'
import { get, notify, selectTarget, set } from '../store'
import type { ComponentName, Target } from '../types'
import { inject, resetFault } from './faultService'
import { cancel, start } from './taskService'

type Request =
  | {
      operation: 'inspect_status' | 'remove_hdd' | 'set_fault' | 'reset_fault'
      target: Target
      component?: ComponentName
    }
  | { operation: 'navigate'; page: string; rack?: number }
  | { operation: 'cancel' }
export function interpret(input: string): Request {
  const text = input.toLowerCase().trim()
  if (/^cancel (current )?task$/.test(text)) return { operation: 'cancel' }
  if (/^show (robot status|task history)$/.test(text))
    return {
      operation: 'navigate',
      page: text.includes('robot') ? '/robot' : '/history',
    }
  function number(name: string) {
    return Number(text.match(new RegExp(`\\b${name}\\s+(\\d+)\\b`))?.[1])
  }
  const rack = number('rack'),
    server = number('server'),
    drive = number('drive')
  if (/^show faults/.test(text)) {
    if (!racks.includes(rack)) throw Error('Specify maintenance rack 3.')
    return { operation: 'navigate', page: '/faults', rack }
  }
  const remove = /^remove\b/.test(text)
  if (!/^(check|inspect|remove|set|reset)\b/.test(text))
    throw Error(
      'Command not recognized. Choose a suggestion or specify a supported operation.',
    )
  if (
    !racks.includes(rack) ||
    !servers.includes(server) ||
    (remove && !drives.includes(drive))
  )
    throw Error(
      remove
        ? 'Please specify the rack, server and drive number: rack 3, server 1–4, drive 1–6.'
        : 'The maintenance target is rack 3 server 2.',
    )
  const target = { rack, server, drive: remove ? drive : 1 }
  if (remove) return { operation: 'remove_hdd', target }
  if (/^(check|inspect)/.test(text))
    return { operation: 'inspect_status', target }
  const component = components.find((c) => text.includes(c.toLowerCase()))
  if (!component)
    throw Error(
      'Which status indicator? Specify Data, Temperature, Power, PCIe, Memory or Overall Status.',
    )
  return {
    operation: text.startsWith('reset') ? 'reset_fault' : 'set_fault',
    target,
    component,
  }
}
let last = '',
  lastAt = 0
export function submitCommand(text: string, navigate: (path: string) => void) {
  const normalized = text.trim().toLowerCase()
  if (!normalized || (normalized === last && Date.now() - lastAt < 750))
    return 'Duplicate or empty submission ignored.'
  last = normalized
  lastAt = Date.now()
  set({
    commands: [text, ...get().commands.filter((c) => c !== text)].slice(0, 24),
  })
  try {
    const req = interpret(text)
    if (req.operation === 'navigate') {
      if (req.rack) selectTarget({ rack: req.rack })
      navigate(req.page)
    } else if (req.operation === 'cancel') cancel()
    else {
      selectTarget(req.target)
      if (
        req.operation === 'inspect_status' ||
        req.operation === 'remove_hdd'
      ) {
        const inspect = req.operation === 'inspect_status'
        if (
          start(
            inspect ? 'Inspection' : 'HDD removal',
            req.target,
            'Nominal',
            get().settings.distance,
            text,
          )
        )
          navigate(inspect ? '/inspection' : '/maintenance')
      } else if (req.component) {
        if (req.operation === 'set_fault')
          inject(req.target, req.component, true, '#ef4444')
        else resetFault(chassis(req.target).id, req.component)
        navigate('/faults')
      }
    }
    return `${JSON.stringify(req)} · ${get().toast?.text ?? 'Ready'}`
  } catch (error) {
    const message = (error as Error).message
    notify(message)
    return message
  }
}
