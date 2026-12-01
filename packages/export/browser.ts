import type { Project } from '../project/index.ts';
import { exportPedroBundleWithAssets } from '../export-pedro/core.ts';
import { exportRoadRunnerBundleWithAssets } from '../export-roadrunner/core.ts';
import pedroPins from '../../fixtures/pedro/pin.json';
import roadRunnerPins from '../../fixtures/ftc/pin.json';
import PedroRoutine from '../export-pedro/templates/PedroRoutine.java?raw';
import PlannedPedroAuto from '../export-pedro/templates/PlannedPedroAuto.java?raw';
import PlannedPedroConfig from '../export-pedro/templates/PlannedPedroConfig.java?raw';
import PlannerPedroRobot from '../export-pedro/templates/PlannerPedroRobot.java?raw';
import PlannerPedroLocalizer from '../export-pedro/templates/PlannerPedroLocalizer.java?raw';
import PlannerForesight from '../export-pedro/templates/PlannerForesight.java?raw';
import PlannerControlTrace from '../export-pedro/templates/PlannerControlTrace.java?raw';
import PlannerDriveRamp from '../export-pedro/templates/PlannerDriveRamp.java?raw';
import PlannerHeadingControl from '../export-pedro/templates/PlannerHeadingControl.java?raw';
import PlannerHeadingSettling from '../export-pedro/templates/PlannerHeadingSettling.java?raw';
import PlannerHardwareLookup from '../export-pedro/templates/PlannerHardwareLookup.java?raw';
import ForesightHardwareFingerprint from '../export-pedro/templates/ForesightHardwareFingerprint.java?raw';
import ForesightCalibration from '../export-pedro/templates/ForesightCalibration.java?raw';
import PlannerSensorCheck from '../export-pedro/templates/PlannerSensorCheck.java?raw';
import drive from '../export-roadrunner/templates/PlannerMecanumDrive.java?raw';
import trackingMath from '../export-roadrunner/templates/TrackingWheelMath.java?raw';

const templates = {
  PedroRoutine, PlannedPedroAuto, PlannedPedroConfig, PlannerPedroRobot, PlannerPedroLocalizer, PlannerDriveRamp, PlannerForesight,
  PlannerHeadingControl, PlannerHeadingSettling, PlannerHardwareLookup, ForesightHardwareFingerprint,
  ForesightCalibration, PlannerSensorCheck, PlannerControlTrace,
};

/** All export assets are embedded at build time; robot projects never leave the browser. */
export async function exportBundle(project: Project): Promise<Record<string, string>> {
  return project.exportTarget === 'pedro-3.0'
    ? exportPedroBundleWithAssets(project, {
      pins: pedroPins, templates, trackingMath,
    })
    : exportRoadRunnerBundleWithAssets(project, { pins: roadRunnerPins, drive, trackingMath });
}
