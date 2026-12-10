import { useId, useState, type ReactNode } from 'react'
import { fieldIssueProps, useIssuesAt } from './issues.tsx'

interface FieldShellProps {
  id: string
  label: ReactNode
  path?: string
  hint?: ReactNode
  wide?: boolean
  children: (props: { invalid?: boolean; describedBy?: string }) => ReactNode
}

/** De-emphasizes a trailing unit such as "(in/s²)" without changing the label's text or accessible name. */
export function FieldLabel({ text }: { text: ReactNode }) {
  if (typeof text !== 'string') return <>{text}</>
  const match = /^(.*\S)(\s+)(\([^()]+\))$/u.exec(text)
  if (!match) return <>{text}</>
  return <>{match[1]}{match[2]}<span className="field-unit">{match[3]}</span></>
}

/** Label + control + optional hint + inline validation message. The label text alone names the control. */
function FieldShell({ id, label, path, hint, wide, children }: FieldShellProps) {
  const issues = useIssuesAt(path)
  const wiring = fieldIssueProps(path, issues)
  const describedBy = [hint ? `${id}-hint` : '', wiring.message ? `${id}-msg` : ''].filter(Boolean).join(' ') || undefined
  return <div className={`${wiring.className}${wide ? ' robot-wide' : ''}`} data-path={path}>
    <label htmlFor={id}><FieldLabel text={label} /></label>
    <div className="field-body">
      {children({ invalid: wiring.invalid, describedBy })}
      {hint && <small className="field-hint" id={`${id}-hint`}>{hint}</small>}
      {wiring.message && <div id={`${id}-msg`}>{wiring.message}</div>}
    </div>
  </div>
}

interface NumberInputProps {
  label: string
  value: number | null
  onChange: (value: number) => void
  /** When given, clearing the field stores "unknown" instead of keeping the last number. */
  onClear?: () => void
  path?: string
  hint?: ReactNode
  /** Fixed decimal places for display; defaults to 10 significant digits. */
  decimals?: number
  precise?: boolean
  wide?: boolean
}

export function NumberInput({ label, value, onChange, onClear, path, hint, decimals, precise, wide }: NumberInputProps) {
  const id = useId()
  const [draft, setDraft] = useState<{ text: string; value: number | null } | null>(null)
  const format = (number: number) => precise ? String(number) : String(decimals === undefined ? Number(number.toPrecision(10)) : Number(number.toFixed(decimals)))
  const same = draft && (draft.value === value
    || (draft.value !== null && value !== null && Math.abs(draft.value - value) < 1e-12 * Math.max(1, Math.abs(value))))
  return <FieldShell id={id} label={label} path={path} hint={hint} wide={wide}>
    {({ invalid, describedBy }) => <input id={id} type="number" inputMode="decimal" step="any"
      aria-invalid={invalid} aria-describedby={describedBy}
      value={same ? draft.text : value === null ? '' : format(value)}
      placeholder={onClear ? 'Unknown' : undefined}
      onFocus={() => setDraft({ text: value === null ? '' : format(value), value })}
      onBlur={() => setDraft(null)}
      onChange={event => {
        const { value: text, valueAsNumber, validity } = event.currentTarget
        const cleared = !text && !validity.badInput
        const next = Number.isFinite(valueAsNumber) ? valueAsNumber : cleared && onClear ? null : value
        setDraft({ text, value: next })
        if (Number.isFinite(valueAsNumber)) onChange(valueAsNumber)
        else if (cleared) onClear?.()
      }} />}
  </FieldShell>
}

export function TextInput({ label, value, onChange, path, hint, placeholder, mono, wide }: {
  label: string; value: string; onChange: (value: string) => void; path?: string; hint?: ReactNode
  placeholder?: string; mono?: boolean; wide?: boolean
}) {
  const id = useId()
  return <FieldShell id={id} label={label} path={path} hint={hint} wide={wide}>
    {({ invalid, describedBy }) => <input id={id} className={mono ? 'mono' : undefined} value={value} placeholder={placeholder}
      spellCheck={mono ? false : undefined} autoComplete="off" aria-invalid={invalid} aria-describedby={describedBy}
      onChange={event => onChange(event.currentTarget.value)} />}
  </FieldShell>
}

export function SelectInput({ label, value, onChange, path, hint, wide, children }: {
  label: string; value: string | number; onChange: (value: string) => void; path?: string; hint?: ReactNode
  wide?: boolean; children: ReactNode
}) {
  const id = useId()
  return <FieldShell id={id} label={label} path={path} hint={hint} wide={wide}>
    {({ invalid, describedBy }) => <select id={id} value={value} aria-invalid={invalid} aria-describedby={describedBy}
      onChange={event => onChange(event.currentTarget.value)}>{children}</select>}
  </FieldShell>
}

/** Accessible on/off switch built on a native checkbox. */
export function Toggle({ label, checked, onChange, hideLabel, className }: {
  label: string; checked: boolean; onChange: (checked: boolean) => void; hideLabel?: boolean; className?: string
}) {
  return <label className={`toggle${className ? ` ${className}` : ''}`}>
    <input type="checkbox" role="switch" checked={checked} aria-label={hideLabel ? label : undefined}
      onChange={event => onChange(event.currentTarget.checked)} />
    <span className="toggle-track" aria-hidden="true"><span className="toggle-thumb" /></span>
    {!hideLabel && <span className="toggle-text">{label}</span>}
  </label>
}
