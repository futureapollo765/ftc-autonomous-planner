import { pedroCurveControls, sampleCubic } from '../geometry/markers.ts'
import { roadRunnerSplineLength } from '../geometry/curves.ts'
import type { MoveTiming, Point, Project } from './schema.ts'

/** Linear speed ceiling in inches/second. Duration describes nominal cruise time. */
export function moveSpeedLimit(timing: MoveTiming | undefined, length: number, global: number): number {
  if (!timing) return global
  const requested = timing.mode === 'speed' ? timing.speed : length / timing.seconds
  return Math.min(global, requested)
}

/** Uses the selected backend's geometry, including curves with coincident endpoints. */
export function moveTravelLength(start: Point, step: Extract<Project['routine']['steps'][number], Point>, target: Project['exportTarget']): number {
  if (step.type === 'line') return Math.hypot(step.x - start.x, step.y - start.y)
  if (step.type === 'spline' && target === 'roadrunner-1.0') {
    return roadRunnerSplineLength(start, step, step.startTangent, step.endTangent)
  }
  return sampleCubic(start, ...pedroCurveControls(start, step), step).length
}
