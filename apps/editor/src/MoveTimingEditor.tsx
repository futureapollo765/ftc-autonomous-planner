import { displayDistance, storedDistance } from '../../../packages/geometry/index.ts';
import { pedroJoins } from '../../../packages/geometry/curves.ts';
import { moveSpeedLimit, moveTravelLength } from '../../../packages/project/timing.ts';
import type { Project } from '../../../packages/project/index.ts';
import { NumberInput, SelectInput } from './fields.tsx';

interface Props {
  project: Project;
  index: number;
  change: (edit: (draft: Project) => void) => void;
}

export function MoveTimingEditor({ project, index, change }: Props) {
  const steps = project.routine.steps;
  const step = steps[index];
  if (!step || !('x' in step)) return null;
  const timing = step.timing;
  const unit = project.ui.distanceUnit;
  const limit = project.limits.maxWheelVel;
  const next = steps[index + 1];
  const reversal = project.exportTarget === 'pedro-3.0' && pedroJoins(project.routine).get(index)?.reversal;
  const wait = next?.type === 'wait' ? next.seconds : 0;
  const path = `routine.steps.${index}.timing`;
  const previous = steps.slice(0, index).reverse().find(move => 'x' in move);
  const length = moveTravelLength(previous && 'x' in previous ? previous : project.routine.start, step, project.exportTarget);
  const speed = moveSpeedLimit(timing, length, limit);
  const initialDuration = Number.isFinite(length / speed) && length > 0 && speed > 0
    ? Math.max(0.01, Math.ceil(100 * length / speed) / 100) : 1;

  function setTiming(value: typeof timing) {
    change(draft => {
      const move = draft.routine.steps[index];
      if ('x' in move) {
        if (value) move.timing = value;
        else delete move.timing;
      }
    });
  }

  function setWait(seconds: number) {
    change(draft => {
      const sequence = draft.routine.steps;
      const following = sequence[index + 1];
      if (following?.type === 'wait') {
        if (seconds === 0) sequence.splice(index + 1, 1);
        else following.seconds = seconds;
      } else if (seconds !== 0) sequence.splice(index + 1, 0, { type: 'wait', seconds });
    });
  }

  return <fieldset className="move-timing">
    <legend>Move timing</legend>
    <div className="fields">
      <SelectInput label="Travel setting" value={timing?.mode ?? 'global'} path={path}
        onChange={mode => {
          if (mode === 'duration') setTiming({ mode, seconds: initialDuration });
          else if (mode === 'speed') setTiming({ mode, speed: limit });
          else setTiming(undefined);
        }}>
        <option value="global">Use global speed</option>
        <option value="speed">Speed limit</option>
        <option value="duration">Target travel time</option>
      </SelectInput>
      {timing?.mode === 'speed' && <NumberInput
        label={`Move speed limit (${unit}/s)`} path={`${path}.speed`}
        value={displayDistance(timing.speed, unit)}
        hint={`Global speed limit is ${Number(displayDistance(limit, unit).toFixed(3))} ${unit}/s.`}
        onChange={value => setTiming({ mode: 'speed', speed: storedDistance(value, unit) })} />}
      {timing?.mode === 'duration' && <NumberInput
        label="Target travel time (s)" value={timing.seconds} path={`${path}.seconds`}
        hint={Number.isFinite(speed) && speed > 0
          ? `Requested cruise limit is ${Number(displayDistance(speed, unit).toFixed(2))} ${unit}/s. Acceleration, braking and feedback affect arrival time.`
          : 'Enter a positive travel time.'}
        onChange={seconds => setTiming({ mode: 'duration', seconds })} />}
      <NumberInput label="Wait after arrival (s)" value={wait} onChange={setWait}
        path={next?.type === 'wait' ? `routine.steps.${index + 1}.seconds` : undefined}
        hint={reversal
          ? 'Automatic reversal stop. The return begins once the robot settles. A positive wait adds dwell here.'
          : 'Adds or edits the following Wait step. Set to zero to remove the dwell.'} />
    </div>
  </fieldset>;
}
