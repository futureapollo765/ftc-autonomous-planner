import { calibrationBasis, pedroCalibrationStatus, withPedroAssumptions, PEDRO_CALIBRATION_KEYS, type Project } from '../../../packages/project/index.ts';
import { NumberInput } from './fields.tsx';
import { CountBadge, IssueCallout, useIssuesUnder } from './issues.tsx';

const labels: Record<typeof PEDRO_CALIBRATION_KEYS[number], string> = {
  maxForwardVelocity: 'Maximum forward speed (in/s)', maxStrafeVelocity: 'Maximum strafe speed (in/s)',
  forwardDeceleration: 'Natural forward deceleration (in/s²)', strafeDeceleration: 'Natural strafe deceleration (in/s²)',
  headingP: 'Heading P (power/rad)', forwardP: 'Forward position P (power/in)', strafeP: 'Strafe position P (power/in)',
  brakeFeedforward: 'Brake feedforward (power per in/s)', coastP: 'Coast velocity P (power per in/s)', coastFeedforward: 'Coast feedforward (power per in/s)',
  forwardLinearBrake: 'Forward linear brake (s)', strafeLinearBrake: 'Strafe linear brake (s)',
  forwardQuadraticBrake: 'Forward quadratic brake (s²/in)', strafeQuadraticBrake: 'Strafe quadratic brake (s²/in)',
  headingLinearBrake: 'Heading linear brake (s)', headingQuadraticBrake: 'Heading quadratic brake (s²/rad)',
  positionTolerance: 'Position tolerance (in)', headingTolerance: 'Heading tolerance (rad)', velocityTolerance: 'Velocity tolerance (in/s)', pathTimeoutSeconds: 'Segment timeout (s)',
};
const groups: [string, (typeof PEDRO_CALIBRATION_KEYS[number])[]][] = [
  ['Measured speeds', ['maxForwardVelocity', 'maxStrafeVelocity', 'forwardDeceleration', 'strafeDeceleration']],
  ['Feedback', ['headingP', 'forwardP', 'strafeP', 'brakeFeedforward', 'coastP', 'coastFeedforward']],
  ['Braking', ['forwardLinearBrake', 'strafeLinearBrake', 'forwardQuadraticBrake', 'strafeQuadraticBrake', 'headingLinearBrake', 'headingQuadraticBrake']],
  ['Completion', ['positionTolerance', 'headingTolerance', 'velocityTolerance', 'pathTimeoutSeconds']],
];

export function PedroSettings({project,onChange}:{project:Project;onChange:(mutate:(project:Project)=>void)=>void}) {
  const tuning = project.pedroCalibration;
  const status = pedroCalibrationStatus(project);
  const issues = useIssuesUnder('pedroCalibration');
  const grouped = new Set(groups.flatMap(([,keys]) => keys));
  const rest = PEDRO_CALIBRATION_KEYS.filter(key => !grouped.has(key));
  return <details className="card" open data-path="pedroCalibration">
    <summary>Pedro tuning <span className={`status-chip ${status}`}>{status}</span> <CountBadge issues={issues} /></summary>
    <p className="muted robot-note">Parameters for Pedro’s follower. Measure and tune them on the robot before autonomous operation. Geometry and localization edits mark this tuning for review.</p>
    <IssueCallout paths={['pedroCalibration']} />
    {tuning ? <>
      {[...groups, ...(rest.length ? [['Other', rest] as [string, typeof rest]] : [])].map(([title, keys]) => <div key={title}>
        <h4>{title}</h4>
        <div className="robot-fields">{keys.map(key=><NumberInput key={key} label={labels[key]} value={tuning[key]} path={`pedroCalibration.${key}`}
          onChange={value=>onChange(draft=>{draft.pedroCalibration![key]=value;draft.pedroCalibration!.provenance='unknown';draft.pedroCalibration!.basis=null;})}
          onClear={()=>onChange(draft=>{draft.pedroCalibration![key]=null;draft.pedroCalibration!.provenance='unknown';draft.pedroCalibration!.basis=null;})}/>)}</div>
      </div>)}
      <div className="robot-calibration-actions">{(['assumed','measured'] as const).map(provenance=><button key={provenance} type="button" className="button" onClick={()=>onChange(draft=>{draft.pedroCalibration!.provenance=provenance;draft.pedroCalibration!.basis=calibrationBasis(draft);})}>Record Pedro as {provenance}</button>)}</div>
    </>:
      <button type="button" className="button" onClick={()=>onChange(draft=>{draft.pedroCalibration=withPedroAssumptions(draft).pedroCalibration;})}>Load example Pedro assumptions</button>}
  </details>;
}
