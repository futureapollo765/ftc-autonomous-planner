import { createHash } from 'node:crypto';
import { spawn } from 'node:child_process';
import { existsSync } from 'node:fs';
import { mkdir, mkdtemp, readFile, rename, rm, writeFile } from 'node:fs/promises';
import { delimiter, dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const workerDirectory = fileURLToPath(new URL('.', import.meta.url));
const mainClass = 'ftcplan.pedro.PedroWorker';
const mainSource = join(workerDirectory, 'src/main/java/ftcplan/pedro/PedroWorker.java');
const buildDirectory = join(workerDirectory, '.build');
const javaRelease = '17';
const java = process.env.JAVA_HOME ? join(process.env.JAVA_HOME, 'bin', 'java') : 'java';
const javac = process.env.JAVA_HOME ? join(process.env.JAVA_HOME, 'bin', 'javac') : 'javac';
let activeChild;

for (const signal of ['SIGINT', 'SIGTERM']) {
  process.once(signal, () => {
    if (activeChild) {
      activeChild.kill(signal);
    } else {
      process.exit(signal === 'SIGINT' ? 130 : 143);
    }
  });
}

function sha256(bytes) {
  return createHash('sha256').update(bytes).digest('hex');
}

async function cacheDependency(pin) {
  const path = join(buildDirectory, pin.artifact.replaceAll(':', '-') + '.jar');
  if (existsSync(path) && sha256(await readFile(path)) === pin.sha256) {
    return path;
  }
  let bytes;
  try {
    const response = await fetch(pin.url, { signal: AbortSignal.timeout(30_000) });
    if (!response.ok) {
      throw new Error(`HTTP ${response.status}`);
    }
    bytes = Buffer.from(await response.arrayBuffer());
  } catch (error) {
    throw new Error(`Could not download ${pin.artifact} from ${pin.url}: ${error.message}`, { cause: error });
  }
  if (sha256(bytes) !== pin.sha256) {
    throw new Error(`SHA-256 mismatch downloading ${pin.artifact} from ${pin.url}`);
  }
  const temp = await mkdtemp(join(buildDirectory, 'dependency-'));
  try {
    const downloaded = join(temp, 'download.jar');
    await writeFile(downloaded, bytes);
    await rename(downloaded, path);
  } finally {
    await rm(temp, { recursive: true, force: true });
  }
  return path;
}

function run(command, args, input = 'ignore') {
  return new Promise((resolvePromise, reject) => {
    const child = spawn(command, args, { stdio: [input, 'inherit', 'inherit'] });
    activeChild = child;
    child.once('error', reject);
    child.once('close', (code, signal) => {
      activeChild = undefined;
      if (signal) {
        resolvePromise(signal === 'SIGINT' ? 130 : 143);
      } else {
        resolvePromise(code);
      }
    });
  });
}

async function build() {
  const lock = await readFile(join(workerDirectory, 'dependencies.lock.json'));
  await mkdir(buildDirectory, { recursive: true });
  const dependencies = await Promise.all(JSON.parse(lock).map(cacheDependency));
  const source = await readFile(mainSource);
  const buildId = sha256(Buffer.concat([Buffer.from(javaRelease), lock, source]));
  const classes = join(buildDirectory, 'classes-' + buildId);
  const classpath = [classes, ...dependencies].join(delimiter);
  if (!existsSync(classes)) {
    const temp = await mkdtemp(join(buildDirectory, 'classes-'));
    try {
      const result = await run(javac, ['--release', javaRelease, '-cp', classpath, '-d', temp, mainSource]);
      if (result !== 0) {
        throw new Error(`Worker javac exited with status ${result}`);
      }
      try {
        await rename(temp, classes);
      } catch (error) {
        if (!['EEXIST', 'ENOTEMPTY'].includes(error.code) || !existsSync(classes)) throw error;
      }
    } finally {
      await rm(temp, { recursive: true, force: true });
    }
  }
  return classpath;
}

async function main(args) {
  const [command, routeSource] = args;
  if (args.length === 0) {
    return run(java, ['-cp', await build(), mainClass], 'inherit');
  }
  if (command === 'build' && args.length === 1) {
    await build();
    return 0;
  }
  if (command === 'verify' && args.length === 2) {
    const routePath = resolve(routeSource);
    if (!existsSync(routePath)) throw new Error(`Generated Java source does not exist: ${routePath}`);
    const workerClasspath = await build();
    const temp = await mkdtemp(join(buildDirectory, 'parity-'));
    try {
      // Current setups include a separate routine descriptor. Legacy geometry exports stand alone.
      const siblingRoutine = join(dirname(routePath), 'PedroRoutine.java');
      const sources = [routePath];
      if (existsSync(siblingRoutine)) sources.push(siblingRoutine);
      else if (/\bPedroRoutine\b/.test(await readFile(routePath, 'utf8'))) {
        sources.push(fileURLToPath(new URL('../../packages/export-pedro/templates/PedroRoutine.java', import.meta.url)));
      }
      const result = await run(javac, ['--release', '8', '-cp', workerClasspath, '-d', temp, ...sources]);
      if (result !== 0) return result;
      return await run(java, ['-cp', [workerClasspath, temp].join(delimiter), mainClass, 'verify'], 'inherit');
    } finally {
      await rm(temp, { recursive: true, force: true });
    }
  }
  throw new Error('Usage: node worker.mjs [build | verify <PlannedPedroRoute.java>]');
}

try {
  process.exitCode = await main(process.argv.slice(2));
} catch (error) {
  console.error(`Pedro launcher: ${error.message}`);
  process.exitCode = 1;
}
