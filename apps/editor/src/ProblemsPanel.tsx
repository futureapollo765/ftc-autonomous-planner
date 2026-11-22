import { AREA_ORDER, SeverityIcon, type DescribedIssue } from './issues.tsx'

/** IDE-style problems bar pinned to the bottom of the window. */
export function ProblemsPanel({ issues, open, onToggle, onFix }: {
  issues: DescribedIssue[]
  open: boolean
  onToggle: (open: boolean) => void
  onFix: (issue: DescribedIssue) => void
}) {
  const errors = issues.filter(issue => issue.severity === 'error')
  const warnings = issues.length - errors.length
  const first = errors[0] ?? issues[0]
  const state = errors.length ? 'error' : warnings ? 'warning' : 'ok'
  // Areas with errors come first so blocking problems are always at the top.
  const groups = AREA_ORDER.map(area => [area, issues.filter(issue => issue.area === area)] as const)
    .filter(([, list]) => list.length)
    .sort(([, x], [, y]) => Number(!x.some(issue => issue.severity === 'error')) - Number(!y.some(issue => issue.severity === 'error')))

  return <section className={`problems validation ${state}${open ? ' open' : ''}`} aria-label="Problems">
    <div className="problems-bar">
      <button type="button" className="problems-toggle" aria-expanded={open} aria-controls="problems-list"
        disabled={!issues.length} onClick={() => onToggle(!open)}>
        <SeverityIcon severity={state} />
        <span className="problems-summary">
          {errors.length
            ? <strong>{errors.length} error{errors.length === 1 ? '' : 's'} block{errors.length === 1 ? 's' : ''} export</strong>
            : <strong>Ready to export</strong>}
          {warnings > 0 && <span className="problems-warnings"> · {warnings} warning{warnings === 1 ? '' : 's'}</span>}
        </span>
        {!open && first && <span className="problems-first">
          <b>{first.location}{first.setting ? ` · ${first.setting}` : ''}</b> — {first.message}
        </span>}
        {issues.length > 0 && <span className="problems-chevron" aria-hidden="true">{open ? '▾' : '▴'}</span>}
      </button>
      {!open && first?.target && <button type="button" className="button compact problems-fix" onClick={() => onFix(first)}>Go to</button>}
    </div>
    {open && <div className="problems-list" id="problems-list">
      {groups.map(([area, list]) => <div key={area} className="problems-group">
        <h3>{area}<span>{list.length}</span></h3>
        <ul>{list.map((issue, index) => <li key={`${issue.path}-${index}`} className={issue.severity}>
          <SeverityIcon severity={issue.severity} />
          <div className="problem-text">
            <span className="problem-where">{issue.location}{issue.setting ? <span> · {issue.setting}</span> : null}
              <span className="problem-kind">{issue.severity === 'error' ? 'Error' : 'Warning'}</span></span>
            <span className="problem-message">{issue.message}</span>
          </div>
          {issue.target && <button type="button" className="button compact" onClick={() => onFix(issue)}
            aria-label={`Go to ${issue.location}${issue.setting ? ` ${issue.setting}` : ''}`}>Go to</button>}
        </li>)}</ul>
      </div>)}
      <p className="problems-legend muted"><SeverityIcon severity="error" /> Errors must be fixed before Export Java. <SeverityIcon severity="warning" /> Warnings are reminders; export still works.</p>
    </div>}
  </section>
}
