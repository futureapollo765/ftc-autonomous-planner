import { spawnSync } from 'node:child_process';
import { appendFileSync, copyFileSync, existsSync, mkdirSync, mkdtempSync, readFileSync, rmSync } from 'node:fs';
import { homedir, tmpdir } from 'node:os';
import { join, resolve } from 'node:path';

const pin = JSON.parse(readFileSync(new URL('./pin.json', import.meta.url), 'utf8'));
const namespacePath = join('org', 'firstinspires', 'ftc', 'teamcode', 'ftcplan');
const javaPath = join('TeamCode', 'src', 'main', 'java', namespacePath);
const requiredJavaClasses = ['PlannerPedroRobot', 'PlannerPedroLocalizer', 'PlannedPedroConfig', 'PlannedPedroRoute', 'PlannedPedroAuto'];

function run(command, args, cwd, env = process.env, quiet = false) {
  const result = spawnSync(command, args, {
    cwd, env, encoding: 'utf8', stdio: quiet ? ['ignore', 'pipe', 'inherit'] : 'inherit',
  });
  if (result.error) throw result.error;
  if (result.status !== 0) {
    throw new Error(`${command} ${args[0]} exited with ${result.status ?? result.signal}`);
  }
  return result.stdout?.trim();
}

function checkBundle(bundleArg) {
  const bundle = resolve(bundleArg);
  const javaClasses = [...requiredJavaClasses];
  for (const optional of ["TrackingWheelMath", "PlannedDevices"]) {
    if (existsSync(join(bundle, javaPath, `${optional}.java`))) javaClasses.push(optional);
  }
  for (const className of javaClasses) {
    const source = join(bundle, javaPath, `${className}.java`);
    if (!existsSync(source)) throw new Error(`Missing generated source ${source}`);
  }
  const androidSdk = process.env.ANDROID_HOME ?? process.env.ANDROID_SDK_ROOT
    ?? (process.platform === 'darwin' ? join(homedir(), 'Library', 'Android', 'sdk')
      : join(homedir(), 'Android', 'Sdk'));
  if (!existsSync(join(androidSdk, 'platforms', `android-${pin.androidCompileSdk}`, 'android.jar'))
      || !existsSync(join(androidSdk, 'build-tools', pin.androidBuildTools, 'source.properties'))) {
    throw new Error(`Set ANDROID_HOME to an SDK with platforms;android-${pin.androidCompileSdk} and build-tools;${pin.androidBuildTools}. Checked ${androidSdk}`);
  }

  const scratch = mkdtempSync(join(tmpdir(), 'ftc-plan-check-'));
  try {
    const checkout = join(scratch, 'quickstart');
    const androidUserHome = join(scratch, 'android-user');
    mkdirSync(checkout);
    mkdirSync(androidUserHome);
    run('git', ['init', '--quiet'], checkout);
    run('git', ['fetch', '--quiet', '--depth=1', pin.quickstartUrl, pin.quickstartCommit], checkout);
    run('git', ['checkout', '--quiet', '--detach', 'FETCH_HEAD'], checkout);
    const commit = run('git', ['rev-parse', 'HEAD'], checkout, process.env, true);
    if (commit !== pin.quickstartCommit) throw new Error(`Unexpected fixture commit ${commit}`);

    const wrapper = join(checkout, 'gradle', 'wrapper', 'gradle-wrapper.properties');
    const props = readFileSync(wrapper, 'utf8');
    if (!props.includes(`/gradle-${pin.gradleWrapper}-bin.zip`)) {
      throw new Error('Quickstart Gradle wrapper disagrees with fixture pin');
    }
    if (!props.includes('distributionSha256Sum=')) {
      appendFileSync(wrapper, `\ndistributionSha256Sum=${pin.gradleDistributionSha256}\n`);
    }

    appendFileSync(join(checkout, 'TeamCode', 'build.gradle'), `\ndependencies {\n    implementation 'com.pedropathing:core:${pin.pedroCore}'\n    implementation 'com.pedropathing:revhub:${pin.pedroRevhub}'\n}\n`);
    mkdirSync(join(checkout, javaPath), { recursive: true });
    for (const className of javaClasses) {
      const file = join(javaPath, `${className}.java`);
      copyFileSync(join(bundle, file), join(checkout, file));
    }

    const env = { ...process.env, ANDROID_HOME: androidSdk, ANDROID_USER_HOME: androidUserHome };
    delete env.ANDROID_SDK_ROOT;
    run('./gradlew', ['--no-daemon', '--no-watch-fs', ':TeamCode:compileDebugJavaWithJavac'], checkout, env);

    const compiledClasses = join(checkout, 'TeamCode', 'build', 'intermediates', 'javac', 'debug',
      'compileDebugJavaWithJavac', 'classes', namespacePath);
    for (const className of javaClasses) {
      if (!existsSync(join(compiledClasses, `${className}.class`))) {
        throw new Error(`Gradle did not produce ${className}.class`);
      }
    }
    console.log(`Compiled all ${javaClasses.length} generated Java sources in quickstart ${commit}.`);
  } finally {
    rmSync(scratch, { force: true, recursive: true });
  }
}

try {
  if (process.argv.length !== 3) throw new Error('Usage: node fixtures/pedro/check.mjs <exported-bundle-directory>');
  checkBundle(process.argv[2]);
} catch (error) {
  console.error(`Pedro FTC fixture check failed: ${error.message}`);
  process.exitCode = 1;
}
