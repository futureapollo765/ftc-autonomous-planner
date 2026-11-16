import { useState } from 'react';
import { calibrationBasis, pedroCalibrationStatus, withPedroAssumptions, PEDRO_CALIBRATION_KEYS, type Project } from '../../../packages/project/index.ts';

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
function TuningInput({label,value,onChange}:{label:string;value:number|null;onChange:(value:number|null)=>void}) {
  const [draft,setDraft] = useState<{text:string; value:number|null}|null>(null);
  return <label className="field"><span>{label}</span><input type="number" step="any" placeholder="Unknown"
    value={draft?.value===value ? draft.text : value ?? ''} onFocus={()=>setDraft({text:value===null?'':String(value),value})} onBlur={()=>setDraft(null)}
    onChange={event=>{const next=event.target.value===''?null:event.target.valueAsNumber;setDraft({text:event.target.value,value:next===null||Number.isFinite(next)?next:value});if(next===null||Number.isFinite(next))onChange(next);}}/></label>;
}
export function PedroSettings({project,onChange}:{project:Project;onChange:(mutate:(project:Project)=>void)=>void}) {
  const tuning = project.pedroCalibration;
  const status = pedroCalibrationStatus(project);
  return <details className="section" open><summary>Pedro tuning <span className="robot-status">{status}</span></summary>
    <p className="muted">These parameters belong to Pedro’s Foresight follower. Measure and tune them on the robot before autonomous operation.</p>
    {tuning ? <><div className="fields">{PEDRO_CALIBRATION_KEYS.map(key=><TuningInput key={key} label={labels[key]} value={tuning[key]}
      onChange={value=>onChange(draft=>{draft.pedroCalibration![key]=value;draft.pedroCalibration!.provenance='unknown';draft.pedroCalibration!.basis=null;})}/>)}</div>
      <div className="robot-calibration-actions">{(['assumed','measured'] as const).map(provenance=><button key={provenance} onClick={()=>onChange(draft=>{draft.pedroCalibration!.provenance=provenance;draft.pedroCalibration!.basis=calibrationBasis(draft);})}>Record Pedro as {provenance}</button>)}</div>
      <p className="warning">Pedro tuning {status}. Wheel geometry and localization edits require review of this tuning.</p></>:
      <button onClick={()=>onChange(draft=>{draft.pedroCalibration=withPedroAssumptions(draft).pedroCalibration;})}>Load example Pedro assumptions</button>}
  </details>;
}
