import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { mkdtemp, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { delimiter, join } from 'node:path';
import test from 'node:test';
import { fileURLToPath } from 'node:url';
import { createDevice } from '../project/devices.ts';
import { pedroExampleProject } from '../project/index.ts';
import { resolvePedroProject } from '../planning/pedro.ts';
import { compileMotion } from '../planning/worker.ts';
import { exportPedroBundle, generatePedroRoute } from './index.ts';

function projectWithMarkers() {
  const project = pedroExampleProject();
  project.robot.devices = [];
  for (const preset of ['intake', 'flywheel', 'servo'] as const) {
    const device = createDevice(project, preset);
    device.enabled = true; device.hardwareName = `mechanism-${preset}`;
    if (device.kind === 'motor' && device.mode === 'velocity') { device.countsPerRevolution = 28; device.maxRpm = 6000; }
    project.robot.devices.push(device);
  }
  project.routine = { start: {x:0,y:0,heading:0}, steps: [
    {type:'line',x:12,y:0,markers:[
      {id:'line-end',progress:1,deviceId:'device-1',command:'stop'},
      {id:'line-start',progress:0,deviceId:'device-1',command:'power',value:0.5},
      {id:'line-middle-a',progress:0.4,deviceId:'device-2',command:'velocity',value:3000},
      {id:'line-middle-b',progress:0.4,deviceId:'device-3',command:'position',value:0.6},
    ]},
    {type:'bezier',x:42,y:24,control1:{x:13,y:0},control2:{x:15,y:24},headingMode:'constant',markers:[
      {id:'curve-start',progress:0,deviceId:'device-1',command:'power',value:0.25},
      {id:'curve-mid',progress:0.5,deviceId:'device-3',command:'position',value:0.2},
      {id:'curve-end',progress:1,deviceId:'device-2',command:'stop'},
    ]},
    {type:'wait',seconds:0.25},
    {type:'device',deviceId:'device-1',command:'stop'},
    {type:'line',x:48,y:24,markers:[{id:'last',progress:0.5,deviceId:'device-3',command:'position',value:0.4}]},
  ]};
  return project;
}

test('Pedro markers preserve continuous motion and use each curve’s geometric distance', async () => {
  const project = projectWithMarkers();
  const request = resolvePedroProject(project);
  const result = await compileMotion(request);
  const plain = structuredClone(project);
  for (const step of plain.routine.steps) if ('markers' in step) delete step.markers;
  const baseline = await compileMotion(resolvePedroProject(plain));
  assert.deepEqual(result.samples, baseline.samples);
  assert.deepEqual(result.phases, baseline.phases);
  assert.equal(result.duration, baseline.duration);
  assert.equal(result.pathLength, baseline.pathLength);
  assert.deepEqual(result.phases.map(phase => phase.type), ['trajectory','wait','device','trajectory']);
  assert.deepEqual(result.deviceEvents!.map(event => event.markerId ?? 'standalone'),
    ['line-start','line-middle-a','line-middle-b','line-end','curve-start','curve-mid','curve-end','standalone','last']);
  const events = result.deviceEvents!;
  assert.equal(events[0].time, 0);
  assert.equal(events[1].time, events[2].time);
  assert.equal(events[3].time, events[4].time);
  assert.equal(events[6].time, result.phases[0].endTime);
  assert.equal(events[5].stepIndex, 1);
  assert.deepEqual(result.motionPaths!.map(path => path.stepIndex), [0,1,4]);
  const curve = result.motionPaths![1];
  assert.equal(curve.samples.length, 257);
  assert.equal(curve.samples[0].progress, 0);
  assert.equal(curve.samples.at(-1)!.progress, 1);
  assert.ok(Math.abs(curve.samples[128].progress - 0.5) > 0.1, 'nonuniform curve must not confuse t with distance');
  // With constant heading and uniform preview speed, half geometric distance is half travel time.
  const curveStart = events[4].time, curveEnd = events[6].time;
  assert.ok(Math.abs(events[5].time - (curveStart + curveEnd) / 2) < 1e-8);
});

test('Pedro generated marker callbacks match preview and reject changed scheduling', {timeout:120_000}, async () => {
  const request = resolvePedroProject(projectWithMarkers());
  const source = generatePedroRoute(request.motion);
  const temp = await mkdtemp(join(tmpdir(), 'ftc-pedro-markers-'));
  try {
    const route = join(temp, 'PlannedPedroRoute.java');
    const worker = fileURLToPath(new URL('../../jvm/pedro-worker/worker.mjs', import.meta.url));
    const verify = () => execFileSync(process.execPath, [worker,'verify',route], {input:JSON.stringify(request),encoding:'utf8',timeout:90_000,stdio:'pipe'});
    await writeFile(route, source);
    assert.equal(JSON.parse(verify()).deviceEvents, 9);
    await writeFile(route, source.replace('"curve-mid", 1, 1, 0.5', '"curve-mid", 1, 1, 0.6'));
    assert.throws(verify, /device action/);
    await writeFile(route, source.replace('double target = progress * distance[256];', 'double target = progress * 0.8 * distance[256];'));
    assert.throws(verify, /callback timing/);
    await writeFile(route, source.replace('next++;', 'next = markers.length;'));
    assert.throws(verify, /callback timing/);
  } finally { await rm(temp, {recursive:true,force:true}); }
});

test('Pedro marker cursor is once-only across jumps, Stop, and command failure', async () => {
  const temp = await mkdtemp(join(tmpdir(), 'ftc-pedro-marker-lifecycle-'));
  try {
    const route = join(temp, 'PlannedPedroRoute.java');
    const harness = join(temp, 'MarkerHarness.java');
    await writeFile(route, generatePedroRoute(resolvePedroProject(projectWithMarkers()).motion));
    await writeFile(harness, `import java.util.*;
import com.pedropathing.algorithm.*;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.*;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.*;
import com.pedropathing.math.*;
import com.pedropathing.paths.*;
import com.pedropathing.paths.curves.Line;
import org.firstinspires.ftc.teamcode.ftcplan.PlannedPedroRoute;
public final class MarkerHarness {
 static void yes(boolean ok) { if (!ok) throw new AssertionError(); }
 static void finalFollowerTransition() {
  Localizer localizer = new Localizer() {
   Pose pose = new Pose(12,0,0);
   public void setPose(Pose value) { pose = value; }
   public MotionState state() { return MotionState.ofVelocity(pose, Velocity.zero()); }
   public void update() {} public void reset() {}
  };
  Drivetrain drive = new Drivetrain() {
   public void drive(DrivePowers powers, boolean scale) {}
   public double maxScaling(DrivePowers a, DrivePowers b) { return 1; }
   public void stop() {} public void stop(boolean brake) {}
   public Map<String,Object> debug() { return Collections.emptyMap(); }
   public double interpolateVelocity(double forward, double strafe, double heading) { return forward; }
  };
  ForesightConfig config = new ForesightConfig(c -> {
   c.naturalForwardDeceleration.set(30.0); c.naturalStrafeDeceleration.set(30.0);
   c.headingFeedback.set(Controller.staticFeedforward(0));
   c.forwardTranslational.set(Controller.staticFeedforward(0)); c.strafeTranslational.set(Controller.staticFeedforward(0));
   c.brake.set(Controller.staticFeedforward(0)); c.coast.set(Controller.staticFeedforward(0));
  });
  Follower follower = new Follower(localizer, drive, new Foresight(config));
  Path path = new CompoundPath(new AtomicPath(new Line(Vector2D.cartesian(0,0),Vector2D.cartesian(12,0))).constant(0));
  PlannedPedroRoute.Marker end = new PlannedPedroRoute.Marker("final",0,0,1,"device","stop",0);
  PlannedPedroRoute.MarkerCursor cursor = new PlannedPedroRoute.MarkerCursor(path,new PlannedPedroRoute.Marker[]{end});
  List<String> fired = new ArrayList<>();
  follower.follow(path); cursor.advance(follower.pathIndex(),follower.parametricCompletion(),()->true,m->fired.add(m.id));
  yes(fired.isEmpty());
  follower.update(.02);
  // Real Foresight resets local t to 0 but leaves the completed index observable for this update.
  yes(follower.pathIndex()==1 && follower.parametricCompletion()==0 && follower.isBusy());
  cursor.advance(follower.pathIndex(),follower.parametricCompletion(),()->true,m->fired.add(m.id));
  yes(fired.equals(Arrays.asList("final")));
  follower.update(.02); yes(follower.pathIndex()==-1);
  cursor.advance(follower.pathIndex(),follower.parametricCompletion(),()->true,m->fired.add(m.id));
  yes(fired.size()==1);
 }
 public static void main(String[] args) {
  finalFollowerTransition();
  PlannedPedroRoute.Marker[] markers = PlannedPedroRoute.markers()[0];
  PlannedPedroRoute.MarkerCursor cursor = new PlannedPedroRoute.MarkerCursor(PlannedPedroRoute.paths()[0], markers);
  List<String> fired = new ArrayList<>();
  cursor.advance(0,0,()->true,m->fired.add(m.id)); yes(fired.equals(Arrays.asList("line-start")));
  double middle = PlannedPedroRoute.markerParameter(PlannedPedroRoute.paths()[0].getSegments().get(0).curve,.4);
  cursor.advance(0,middle,()->true,m->fired.add(m.id)); yes(fired.equals(Arrays.asList("line-start","line-middle-a","line-middle-b")));
  cursor.advance(0,.2,()->true,m->fired.add(m.id)); yes(fired.size()==3);
  cursor.advance(1,0,()->true,m->fired.add(m.id)); yes(fired.get(3).equals("line-end") && fired.get(4).equals("curve-start"));
  cursor.advance(2,1,()->true,m->fired.add(m.id)); cursor.advance(2,1,()->true,m->fired.add(m.id)); yes(fired.size()==7);
  PlannedPedroRoute.MarkerCursor stopped = new PlannedPedroRoute.MarkerCursor(PlannedPedroRoute.paths()[0], markers);
  boolean[] active = {true}; List<String> partial = new ArrayList<>();
  stopped.advance(2,1,()->active[0],m->{partial.add(m.id);active[0]=false;});
  active[0]=true; stopped.advance(2,1,()->active[0],m->partial.add(m.id)); yes(partial.size()==1);
  PlannedPedroRoute.MarkerCursor failed = new PlannedPedroRoute.MarkerCursor(PlannedPedroRoute.paths()[0], markers);
  try { failed.advance(2,1,()->true,m->{throw new IllegalStateException("device failure");}); throw new AssertionError(); }
  catch (IllegalStateException expected) {}
  failed.advance(2,1,()->true,m->{throw new AssertionError("late command");});
  for (double invalid : new double[]{Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
   PlannedPedroRoute.MarkerCursor malformed = new PlannedPedroRoute.MarkerCursor(PlannedPedroRoute.paths()[0], markers);
   try { malformed.advance(0,invalid,()->true,m->{throw new AssertionError("invalid progress dispatched");}); throw new AssertionError(); }
   catch (IllegalStateException expected) {}
   malformed.advance(2,1,()->true,m->{throw new AssertionError("late invalid-progress command");});
  }
  System.out.println("marker lifecycle passed");
 }
}`);
    const dependency = fileURLToPath(new URL('../../jvm/pedro-worker/.build/com.pedropathing-core-3.0.2.jar',import.meta.url));
    execFileSync(process.execPath,[fileURLToPath(new URL('../../jvm/pedro-worker/worker.mjs',import.meta.url)),'build'],{stdio:'pipe'});
    execFileSync('javac',['--release','8','-cp',dependency,'-d',temp,route,fileURLToPath(new URL('./templates/PedroRoutine.java',import.meta.url)),harness],{stdio:'pipe'});
    assert.match(execFileSync('java',['-cp',[temp,dependency].join(delimiter),'MarkerHarness'],{encoding:'utf8'}), /marker lifecycle passed/);
    const bundle = await exportPedroBundle(projectWithMarkers());
    const auto = bundle['TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ftcplan/PlannedPedroAuto.java'];
    assert.match(auto, /cursor\.advance\(0, 0[\s\S]*?tick\(robot\.follower\)/);
    assert.match(auto,/checkTimeout\(started\);\s+cursor.advance\(robot.follower.pathIndex\(\), robot.follower.parametricCompletion\(\),\s+this::running/);
  } finally { await rm(temp,{recursive:true,force:true}); }
});
