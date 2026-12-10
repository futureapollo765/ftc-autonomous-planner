import { useState } from 'react';
import { calibrationBasis, pedroCalibrationStatus, pedroRuntimeSettings, pedroTranslationGain, withPedroAssumptions, PEDRO_CALIBRATION_KEYS, type Project } from '../../../packages/project/index.ts';
import { NumberInput, TextInput, Toggle } from './fields.tsx';
import { CountBadge, IssueCallout, useIssuesUnder } from './issues.tsx';

const labels: Record<typeof PEDRO_CALIBRATION_KEYS[number], string> = {
  maxForwardVelocity: 'Maximum forward speed (in/s)', maxStrafeVelocity: 'Maximum strafe speed (in/s)',
  forwardDeceleration: 'Natural forward deceleration (in/s²)', strafeDeceleration: 'Natural strafe deceleration (in/s²)',
  headingP: 'Raw heading P (power/rad)', forwardP: 'Forward primary P (power/in)', strafeP: 'Strafe primary P (power/in)',
  forwardSecondaryP: 'Forward secondary P (power/in)', strafeSecondaryP: 'Strafe secondary P (power/in)',
  brakeFeedforward: 'Brake feedforward (power per in/s)', coastP: 'Coast velocity P (power per in/s)', coastFeedforward: 'Coast feedforward (power per in/s)',
  forwardLinearBrake: 'Forward linear brake (s)', strafeLinearBrake: 'Strafe linear brake (s)',
  forwardQuadraticBrake: 'Forward quadratic brake (s²/in)', strafeQuadraticBrake: 'Strafe quadratic brake (s²/in)',
  headingLinearBrake: 'Heading linear brake (s)', headingQuadraticBrake: 'Heading quadratic brake (s²/rad)',
  positionTolerance: 'Position tolerance (in)', headingTolerance: 'Heading tolerance (rad)', velocityTolerance: 'Velocity tolerance (in/s)', pathTimeoutSeconds: 'Motion block timeout (s)',
};
const groups: [string, (typeof PEDRO_CALIBRATION_KEYS[number])[]][] = [
  ['Measured speeds', ['maxForwardVelocity', 'maxStrafeVelocity', 'forwardDeceleration', 'strafeDeceleration']],
  ['Feedback', ['headingP', 'forwardP', 'forwardSecondaryP', 'strafeP', 'strafeSecondaryP', 'brakeFeedforward', 'coastP', 'coastFeedforward']],
  ['Braking', ['forwardLinearBrake', 'strafeLinearBrake', 'forwardQuadraticBrake', 'strafeQuadraticBrake', 'headingLinearBrake', 'headingQuadraticBrake']],
  ['Completion', ['positionTolerance', 'headingTolerance', 'velocityTolerance', 'pathTimeoutSeconds']],
];

export function PedroSettings({project,onChange}:{project:Project;onChange:(mutate:(project:Project)=>void)=>void}) {
  const tuning = project.pedroCalibration;
  const status = pedroCalibrationStatus(project);
  const issues = useIssuesUnder('pedroCalibration');
  const runtimeIssues = useIssuesUnder('pedroRuntime');
  const policy = pedroRuntimeSettings(project);
  const [previewError, setPreviewError] = useState(1);
  const complete = !!tuning && PEDRO_CALIBRATION_KEYS.every(key => tuning[key] !== null)
    && !issues.some(issue => issue.severity === 'error' && issue.path.startsWith('pedroCalibration.'));
  const grouped = new Set(groups.flatMap(([,keys]) => keys));
  const rest = PEDRO_CALIBRATION_KEYS.filter(key => !grouped.has(key));
  return <><details className="card" open data-path="pedroCalibration">
    <summary>Pedro tuning <span className={`status-chip ${status}`}>{status}</span> <CountBadge issues={issues} /></summary>
    <p className="muted robot-note">Parameters for Pedro’s follower. Measure and tune them on the robot before autonomous operation. Geometry and localization edits mark this tuning for review.</p>
    <IssueCallout paths={['pedroCalibration']} />
    {tuning ? <>
      {[...groups, ...(rest.length ? [['Other', rest] as [string, typeof rest]] : [])].map(([title, keys]) => <div key={title}>
        <h4>{title}</h4>
        {title === 'Feedback' && <p className="muted robot-note">For each axis, Pedro uses the secondary gain below 2.5 inches of absolute position error and the primary gain at or above 2.5 inches.</p>}
        <div className="robot-fields">{keys.map(key=><NumberInput precise key={key} label={labels[key]} value={tuning[key]} path={`pedroCalibration.${key}`}
          onChange={value=>onChange(draft=>{draft.pedroCalibration![key]=value;draft.pedroCalibration!.provenance='unknown';draft.pedroCalibration!.basis=null;})}
          onClear={()=>onChange(draft=>{draft.pedroCalibration![key]=null;draft.pedroCalibration!.provenance='unknown';draft.pedroCalibration!.basis=null;})}/>)}</div>
      </div>)}
      <details>
        <summary>Preview translation gains</summary>
        <NumberInput label="Position error (in)" value={previewError} onChange={setPreviewError}/>
        <div className="robot-metrics" aria-live="polite">{(['forward','strafe'] as const).map(axis =>
          <div key={axis}><span>{axis === 'forward' ? 'Forward' : 'Strafe'} P (power/in)</span>
            <strong>{pedroTranslationGain(tuning, axis, previewError) ?? 'Unknown'}</strong></div>)}</div>
      </details>
      <div className="robot-calibration-actions">{(['assumed','measured'] as const).map(provenance=><button key={provenance} type="button" className="button" disabled={!complete} onClick={()=>onChange(draft=>{draft.pedroCalibration!.provenance=provenance;draft.pedroCalibration!.basis=calibrationBasis(draft);})}>Record Pedro as {provenance}</button>)}</div>
    </>:
      <button type="button" className="button" onClick={()=>onChange(draft=>{draft.pedroCalibration=withPedroAssumptions(draft).pedroCalibration;})}>Load example Pedro assumptions</button>}
  </details>
  <details className="card" open data-path="pedroRuntime">
    <summary>Autonomous behavior <CountBadge issues={runtimeIssues} /></summary>
    <p className="muted robot-note">The follower applies heading protection after selecting its calibration at INIT. The path uses your speed and acceleration limits. The wheel power cap stays live.</p>
    <h4>Power and heading limits</h4>
    <div className="robot-fields">
      {([
        ['maxDrivePower', 'Maximum wheel power'], ['maxPathSpeed', 'Fraction of calibrated path speed'], ['headingKpLimit', 'Effective heading P limit (power/rad)'],
        ['headingDeadbandDegrees', 'Heading deadband (°)'], ['maxHeadingFeedback', 'Maximum heading feedback'],
      ] as const).map(([key, label]) => <NumberInput key={key} precise label={label} value={policy[key]} path={`pedroRuntime.${key}`}
        onChange={value => onChange(draft => { (draft.pedroRuntime ??= {})[key] = value; })}/>)}
    </div>
    <h4>Startup and saved calibration</h4>
    <div className="toggle-list">
      <Toggle label="Enable startup power ramp" checked={policy.useStartupPowerRamp}
        onChange={value => onChange(draft => { (draft.pedroRuntime ??= {}).useStartupPowerRamp = value; })}/>
      {policy.useStartupPowerRamp && <div className="toggle-detail">
        <NumberInput label="Translation ramp (power/s)" precise path="pedroRuntime.driveStartupPowerPerSecond"
          value={policy.driveStartupPowerPerSecond}
          onChange={value => onChange(draft => { (draft.pedroRuntime ??= {}).driveStartupPowerPerSecond = value; })}/>
      </div>}
      {([['useSavedCalibration', 'Load matching saved calibration'], ['requireSavedCalibration', 'Require saved calibration']] as const).map(([key,label]) =>
        <Toggle key={key} label={label} checked={policy[key]} onChange={value => onChange(draft => { (draft.pedroRuntime ??= {})[key] = value; })}/>)}
    </div>
    <TextInput label="Saved calibration profile ID" path="pedroRuntime.savedProfileId" mono
      value={project.pedroRuntime?.savedProfileId ?? ''} placeholder="ftcplan"
      hint="Use the ID used by the robot’s calibration tool. Leave blank for ftcplan."
      onChange={value => onChange(draft => {
        if (value) (draft.pedroRuntime ??= {}).savedProfileId = value;
        else if (draft.pedroRuntime) delete draft.pedroRuntime.savedProfileId;
      })}/>
    <IssueCallout paths={['pedroRuntime.requireSavedCalibration']} />
  </details></>;
}
