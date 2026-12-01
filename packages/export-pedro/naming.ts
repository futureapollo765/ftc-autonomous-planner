// Java type names exclude literals, keywords, and the restricted type identifiers.
const keywords = new Set((
  'abstract assert boolean break byte case catch char class const continue default do double else enum extends final finally float for goto if implements import instanceof int interface long native new package private protected public return short static strictfp super switch synchronized this throw throws transient try void volatile while true false null _ var yield record sealed permits'
).split(' '));
const start = /^[\p{L}\p{Nl}\p{Sc}\p{Pc}]$/u;
const part = /^[\p{L}\p{Nl}\p{Sc}\p{Pc}\p{Nd}\p{Mn}\p{Mc}]$/u;

const packageClasses = [
  'PedroRoutine', 'PlannedPedroAuto', 'PlannedPedroConfig', 'PlannedPedroRoute', 'PlannerPedroRobot',
  'PlannerPedroLocalizer', 'PlannerForesight', 'PlannerDriveRamp', 'PlannerHeadingControl',
  'PlannerHeadingSettling', 'PlannerHardwareLookup', 'PlannerControlTrace', 'ForesightHardwareFingerprint',
  'ForesightCalibration', 'PlannerSensorCheck', 'PlannedDevices', 'TrackingWheelMath',
  'PlannedAuto', 'PlannedRoute', 'PlannedRobotConfig', 'PlannerMecanumDrive',
];
// These unqualified java.lang types and package roots are used by the setup and its TeamCode tests.
const runtimeDependencies = new Set((
  'AutoCloseable Boolean Character Class Double Error IllegalArgumentException IllegalStateException Integer InterruptedException Long Math Object Override Runnable RuntimeException SecurityException String StringBuilder System Thread Throwable java org com'
).split(' '));
const sharedMenu = ['FTC Planner Pedro Autonomous', 'FTC Planner Sensor Check', 'FTC Planner Autonomous'];

export type PedroProgramName = { title: string; className: string; filename: string; error?: string };

// Android Studio projects are commonly edited on case-insensitive, Unicode-normalizing volumes.
export function filenameKey(value: string): string { return value.normalize('NFC').toUpperCase(); }

function upperFirst(word: string): string {
  const [first, ...rest] = [...word];
  return first.toUpperCase() + rest.join('');
}

function classForTitle(title: string): string {
  const chars = [...title];
  if (chars.length && start.test(chars[0]) && chars.every(char => part.test(char)) && !keywords.has(title)) return title;

  const words = title.match(/[\p{L}\p{Nl}\p{Sc}\p{Pc}\p{Nd}\p{Mn}\p{Mc}]+/gu);
  if (!words) return '';
  let name = words.map(upperFirst).join('');
  if (!start.test([...name][0]) || keywords.has(title) || keywords.has(name)) name = 'Auto' + name;
  return name;
}

export function compiledFilenameError(className: string, nestedClass?: string): string | undefined {
  const suffix = nestedClass ? '$' + nestedClass + '.class' : '.class';
  const maxBytes = 255 - suffix.length;
  if (new TextEncoder().encode(className).length > maxBytes) {
    return `Shorten the program title so its Java class name fits within ${maxBytes} UTF-8 bytes. The compiler needs room for ${suffix}.`;
  }
}

/** The entered title is the menu label and the identity of a previously exported program. */
export function pedroProgramName(title: string, knownTitles: readonly string[] = []): PedroProgramName {
  const className = classForTitle(title);
  const filename = className && className + '.java';
  const result = { title, className, filename };
  const lengthError = compiledFilenameError(className);
  let error: string | undefined;
  if (!title.trim()) error = 'Enter a program title before exporting the route.';
  else if (title.startsWith('$') && title.endsWith('$')) error = 'The FTC SDK reserves menu names that start and end with $. Remove a dollar sign or choose a different title.';
  else if (/[\p{Cc}\p{Cf}\p{Cs}\p{Zl}\p{Zp}]/u.test(title)) error = 'Use a single-line program title without control or invisible formatting characters.';
  else if (!className) error = 'Include a letter, digit, underscore or currency symbol in the program title.';
  else if (lengthError) error = lengthError;
  else if (sharedMenu.includes(title)) error = '“' + title + '” is already an FTC menu entry in the shared setup. Choose a different program title.';
  else {
    const key = filenameKey(className);
    const shared = packageClasses.find(name => key === filenameKey(name) || key.startsWith(filenameKey(name) + '$'));
    const owner = knownTitles.find(name => name !== title && filenameKey(classForTitle(name)) === key);
    if (shared) error = filename + ' conflicts with the shared ' + shared + ' class. Choose a different program title.';
    else if (/^.+\$PlannerRouteData(?:0|[1-9][0-9]*)$/iu.test(className)) error = filename + ' uses a nested class name generated for large routes. Choose a different program title.';
    else if (runtimeDependencies.has(className)) error = 'The shared runner uses ' + className + ' from Java or the SDK. Choose a different title to avoid a class-name conflict.';
    else if (owner !== undefined) error = '“' + owner + '” already uses ' + (classForTitle(owner) + '.java') + '. Choose a different filename by changing the program title, or use “' + owner + '” to update that program.';
  }
  return error ? { ...result, error } : result;
}
