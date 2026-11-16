import type { Project } from '../project/index.ts';
import { exportPedroBundleWithAssets } from '../export-pedro/core.ts';
import { exportRoadRunnerBundleWithAssets } from '../export-roadrunner/core.ts';
import pedroPins from '../../fixtures/pedro/pin.json';
import roadRunnerPins from '../../fixtures/ftc/pin.json';
import PlannedPedroAuto from '../export-pedro/templates/PlannedPedroAuto.java?raw';
import PlannerPedroRobot from '../export-pedro/templates/PlannerPedroRobot.java?raw';
import PlannerPedroLocalizer from '../export-pedro/templates/PlannerPedroLocalizer.java?raw';
import drive from '../export-roadrunner/templates/PlannerMecanumDrive.java?raw';
import trackingMath from '../export-roadrunner/templates/TrackingWheelMath.java?raw';

/** All export assets are embedded at build time; robot projects never leave the browser. */
export async function exportBundle(project: Project): Promise<Record<string, string>> {
  return project.exportTarget === 'pedro-3.0'
    ? exportPedroBundleWithAssets(project, {
      pins: pedroPins, templates: { PlannedPedroAuto, PlannerPedroRobot, PlannerPedroLocalizer }, trackingMath,
    })
    : exportRoadRunnerBundleWithAssets(project, { pins: roadRunnerPins, drive, trackingMath });
}
