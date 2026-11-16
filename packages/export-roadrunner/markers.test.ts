import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { mkdtemp, readdir, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { delimiter, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import test from 'node:test';
import { resolveProject } from '../planning/index.ts';
import { exampleProject } from '../project/index.ts';
import { generateRoute } from './index.ts';

test('generated Road Runner dispatcher is ordered, exactly once, Stop-guarded, and fails closed', {timeout:120_000}, async () => {
  const directory = await mkdtemp(join(tmpdir(),'rr-dispatch-runtime-'));
  try {
    const build = fileURLToPath(new URL('../../jvm/roadrunner-worker/.build/', import.meta.url));
    const worker = fileURLToPath(new URL('../../jvm/roadrunner-worker/worker.mjs', import.meta.url));
    execFileSync(process.execPath,[worker,'build'],{stdio:'pipe'});
    const classpath = (await readdir(build)).filter(name => name.endsWith('.jar')).map(name => join(build,name)).join(delimiter);
    await writeFile(join(directory,'PlannedRoute.java'),generateRoute(resolveProject(exampleProject()).motion));
    await writeFile(join(directory,'DispatcherHarness.java'),String.raw`
import java.lang.reflect.*;
import java.util.*;
public final class DispatcherHarness {
  private static Object create() throws Exception {
    Class<?> type = Class.forName("org.firstinspires.ftc.teamcode.ftcplan.PlannedRoute$OrderedCommands");
    Constructor<?> constructor = type.getDeclaredConstructor(); constructor.setAccessible(true); return constructor.newInstance();
  }
  private static void add(Object dispatcher, Runnable callback) throws Exception {
    Method method = dispatcher.getClass().getDeclaredMethod("add", Runnable.class); method.setAccessible(true); method.invoke(dispatcher,callback);
  }
  private static void run(Object dispatcher, int index) throws Exception {
    Method method = dispatcher.getClass().getDeclaredMethod("run",int.class); method.setAccessible(true); method.invoke(dispatcher,index);
  }
  public static void main(String[] args) throws Exception {
    List<Integer> calls = new ArrayList<>(); Object ordered = create();
    for (int i=0;i<4;i++) { final int value=i; add(ordered,()->calls.add(value)); }
    run(ordered,2); run(ordered,0); run(ordered,1); run(ordered,3); run(ordered,3);
    if (!calls.equals(Arrays.asList(0,1,2,3))) throw new AssertionError("Native out-of-order triggers duplicated or reordered commands");
    Object stopped = create(); calls.clear(); final boolean[] active={true};
    for (int i=0;i<4;i++) { final int value=i; add(stopped,()->{ if(active[0]) { calls.add(value); active[0]=false; } }); }
    run(stopped,3); active[0]=true; run(stopped,3);
    if (!calls.equals(Arrays.asList(0))) throw new AssertionError("Stop allowed a later command or replay");
    Object failed = create(); calls.clear();
    add(failed,()->calls.add(0)); add(failed,()->{ calls.add(1); throw new IllegalStateException("device failure"); }); add(failed,()->calls.add(2));
    try { run(failed,2); throw new AssertionError("Failure was swallowed"); } catch (InvocationTargetException expected) {}
    run(failed,2);
    if (!calls.equals(Arrays.asList(0,1))) throw new AssertionError("Commands continued after failure");
    System.out.println("Ordered, exact-once, guarded Stop and failure checks passed");
  }
}`);
    execFileSync('javac',['--release','8','-cp',classpath,'-d',directory,join(directory,'PlannedRoute.java'),join(directory,'DispatcherHarness.java')],{stdio:'pipe'});
    const output = execFileSync('java',['-cp',[directory,classpath].join(delimiter),'DispatcherHarness'],{encoding:'utf8',stdio:'pipe'});
    assert.match(output,/checks passed/);
  } finally { await rm(directory,{recursive:true,force:true}); }
});
