import { spawnSync } from 'node:child_process';
import { appendFileSync, copyFileSync, cpSync, existsSync, mkdirSync, mkdtempSync, readdirSync, readFileSync, rmSync } from 'node:fs';
import { homedir, tmpdir } from 'node:os';
import { basename, dirname, join, resolve } from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';

const pin = JSON.parse(readFileSync(new URL('./pin.json', import.meta.url), 'utf8'));
const javaRoot = 'TeamCode/src/main/java';

export function filesUnder(root, prefix = '') {
  return readdirSync(join(root, prefix), { withFileTypes: true }).flatMap(entry => {
    const name = join(prefix, entry.name);
    if (entry.isDirectory()) return filesUnder(root, name);
    if (entry.isFile()) return [name];
    throw new Error(`Unexpected non-regular file in bundle: ${name}`);
  }).sort();
}

function run(command, args, cwd, env = process.env, quiet = false) {
  const result = spawnSync(command, args, {
    cwd, env, encoding: 'utf8', stdio: quiet ? ['ignore', 'pipe', 'inherit'] : 'inherit',
  });
  if (result.error) throw result.error;
  if (result.status !== 0) throw new Error(`${command} ${args[0]} exited with ${result.status ?? result.signal}`);
  return result.stdout?.trim();
}

export function checkBundle(bundleArg, runtimeTests = false, additionalTestFile) {
  const bundle = resolve(bundleArg);
  const sources = filesUnder(join(bundle, javaRoot)).filter(name => name.endsWith('.java'));
  if (!sources.some(name => name.endsWith('/PlannedPedroAuto.java'))) throw new Error('Missing generated autonomous OpMode');
  const androidSdk = process.env.ANDROID_HOME ?? process.env.ANDROID_SDK_ROOT
    ?? join(homedir(), ...(process.platform === 'darwin' ? ['Library', 'Android', 'sdk'] : ['Android', 'Sdk']));
  if (!existsSync(join(androidSdk, 'platforms', `android-${pin.androidCompileSdk}`, 'android.jar'))
      || !existsSync(join(androidSdk, 'build-tools', pin.androidBuildTools, 'source.properties'))) {
    throw new Error(`Set ANDROID_HOME to an SDK with platforms;android-${pin.androidCompileSdk} and build-tools;${pin.androidBuildTools}.`);
  }

  const checkout = mkdtempSync(join(tmpdir(), 'ftc-plan-sdk12-'));
  try {
    run('git', ['init', '--quiet'], checkout);
    // A local Git mirror is optional. Its dirty/untracked files cannot enter this checkout.
    run('git', ['fetch', '--quiet', '--depth=1', process.env.FTC_SDK_GIT_SOURCE ?? pin.sdkUrl, pin.sdkCommit], checkout);
    run('git', ['checkout', '--quiet', '--detach', 'FETCH_HEAD'], checkout);
    const commit = run('git', ['rev-parse', 'HEAD'], checkout, process.env, true);
    if (commit !== pin.sdkCommit) throw new Error(`Unexpected fixture revision ${commit}`);
    if (filesUnder(join(checkout, javaRoot)).some(name => name.endsWith('.java'))) {
      throw new Error('The stock TeamCode already contains Java sources');
    }
    const wrapper = join(checkout, 'gradle', 'wrapper', 'gradle-wrapper.properties');
    const properties = readFileSync(wrapper, 'utf8');
    if (!properties.includes(`/gradle-${pin.gradleWrapper}-bin.zip`)) throw new Error('Unexpected Gradle distribution');
    appendFileSync(wrapper, `\ndistributionSha256Sum=${pin.gradleDistributionSha256}\n`);
    appendFileSync(join(checkout, 'TeamCode', 'build.gradle'), `
repositories { maven { url = 'https://maven.brott.dev/' } }
${runtimeTests ? `android { testOptions { unitTests.returnDefaultValues = true } }\ntasks.withType(Test).configureEach { testLogging { exceptionFormat = 'full' } }` : ''}
dependencies {
    implementation 'com.pedropathing:core:${pin.pedroCore}'
    implementation 'com.pedropathing:revhub:${pin.pedroRevhub}'
    implementation 'com.acmerobotics.dashboard:dashboard:${pin.ftcDashboard}'
    ${runtimeTests ? `testImplementation 'junit:junit:${pin.junit}'
    testImplementation 'org.mockito:mockito-core:5.14.2'` : ''}
}
`);
    for (const source of sources) {
      const target = join(checkout, javaRoot, source);
      mkdirSync(dirname(target), { recursive: true });
      copyFileSync(join(bundle, javaRoot, source), target);
    }
    if (runtimeTests) {
      const tests = join(checkout, 'TeamCode/src/test/java/org/firstinspires/ftc/teamcode/ftcplan');
      cpSync(fileURLToPath(new URL('./tests', import.meta.url)), tests, { recursive: true });
      if (additionalTestFile) copyFileSync(additionalTestFile, join(tests, basename(additionalTestFile)));
    }
    const env = { ...process.env, ANDROID_HOME: androidSdk, ANDROID_USER_HOME: join(checkout, '.android-user') };
    delete env.ANDROID_SDK_ROOT;
    const tasks = [':TeamCode:compileDebugJavaWithJavac'];
    if (runtimeTests) tasks.push(':TeamCode:testDebugUnitTest');
    run('./gradlew', ['--console=plain', '--no-watch-fs', ...(process.env.FTC_GRADLE_OFFLINE === '1' ? ['--offline'] : []), ...tasks], checkout, env);
    const classesDir = join(checkout, 'TeamCode/build/intermediates/javac/debug/compileDebugJavaWithJavac/classes');
    for (const source of sources) {
      if (!existsSync(join(classesDir, source.replace(/\.java$/, '.class')))) throw new Error(`Missing compiled ${source}`);
    }
    console.log(`Compiled all ${sources.length} generated Java sources in stock FTC SDK ${pin.ftcSdk} (${commit}).`);
    if (runtimeTests) {
      const reports = join(checkout, 'TeamCode/build/test-results/testDebugUnitTest');
      const count = filesUnder(reports).filter(n => n.endsWith('.xml')).reduce((total, file) => {
        const match = /<testsuite\b[^>]*\btests="(\d+)"/.exec(readFileSync(join(reports, file), 'utf8'));
        return total + Number(match?.[1] ?? 0);
      }, 0);
      if (!count) throw new Error('Gradle produced no JUnit results');
      console.log(`Passed ${count} synthetic runtime regression tests.`);
    }
  } finally {
    rmSync(checkout, { force: true, recursive: true });
  }
}

if (process.argv[1] && import.meta.url === pathToFileURL(resolve(process.argv[1])).href) {
  if (!process.argv[2] || process.argv.length > 4 || (process.argv[3] && process.argv[3] !== '--synthetic')) {
    throw new Error('Usage: node fixtures/pedro/check.mjs <exported-bundle-directory> [--synthetic]');
  }
  checkBundle(process.argv[2], process.argv[3] === '--synthetic');
}
