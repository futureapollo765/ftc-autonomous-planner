import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { mkdir, mkdtemp, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { dirname, join, delimiter } from 'node:path';
import { fileURLToPath } from 'node:url';
import test from 'node:test';
import { pedroExampleProject, withPedroAssumptions } from '../project/index.ts';
import { exportPedroBundle } from './index.ts';

// Hardware doubles exercise sign, overflow, offset and SE(2) integration deterministically.
// fixtures/pedro/check.mjs independently compiles the complete export against the real FTC SDK.
const doubles: Record<string,string> = {
  'com/acmerobotics/dashboard/config/Config.java': `package com.acmerobotics.dashboard.config; public @interface Config {}`,
  'com/qualcomm/robotcore/eventloop/opmode/OpModeManagerImpl.java': `package com.qualcomm.robotcore.eventloop.opmode; public class OpModeManagerImpl { public static class ForceStopException extends RuntimeException {} }`,
  'com/qualcomm/robotcore/hardware/DcMotorSimple.java': `package com.qualcomm.robotcore.hardware; public interface DcMotorSimple { enum Direction {FORWARD, REVERSE} Direction getDirection(); }`,
  'com/qualcomm/robotcore/hardware/DcMotorEx.java': `package com.qualcomm.robotcore.hardware; public interface DcMotorEx extends DcMotorSimple { int getCurrentPosition(); }`,
  'com/qualcomm/robotcore/hardware/HardwareMap.java': `package com.qualcomm.robotcore.hardware; public class HardwareMap { public final java.util.Map<String,Object> devices=new java.util.HashMap<>(); public <T> T get(Class<T> type,String name){return type.cast(devices.get(name));} public <T> java.util.List<T> getAll(Class<T> type){return java.util.Collections.emptyList();} public java.util.Set<String> getNamesOf(Object device){return java.util.Collections.emptySet();} }`,
  'com/qualcomm/robotcore/hardware/IMU.java': `package com.qualcomm.robotcore.hardware; import com.qualcomm.hardware.rev.RevHubOrientationOnRobot; import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles; public interface IMU { class Parameters {public Parameters(RevHubOrientationOnRobot mount){}} boolean initialize(Parameters p); YawPitchRollAngles getRobotYawPitchRollAngles(); }`,
  'com/qualcomm/hardware/rev/RevHubOrientationOnRobot.java': `package com.qualcomm.hardware.rev; public class RevHubOrientationOnRobot { public enum LogoFacingDirection {UP,DOWN,FORWARD,BACKWARD,LEFT,RIGHT} public enum UsbFacingDirection {UP,DOWN,FORWARD,BACKWARD,LEFT,RIGHT} public RevHubOrientationOnRobot(LogoFacingDirection a,UsbFacingDirection b){} public static Object zyxOrientation(double z,double y,double x){return new Object();} public RevHubOrientationOnRobot(Object o){} }`,
  'org/firstinspires/ftc/robotcore/external/navigation/AngleUnit.java': `package org.firstinspires.ftc.robotcore.external.navigation; public enum AngleUnit {RADIANS}`,
  'org/firstinspires/ftc/robotcore/external/navigation/YawPitchRollAngles.java': `package org.firstinspires.ftc.robotcore.external.navigation; public class YawPitchRollAngles { private final double yaw; public YawPitchRollAngles(double value){yaw=value;} public double getYaw(AngleUnit unit){return yaw;} public long getAcquisitionTime(){return 0;} }`,
};
const harness = `package org.firstinspires.ftc.teamcode.ftcplan;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.navigation.*;
import com.pedropathing.math.*;
import static org.firstinspires.ftc.teamcode.ftcplan.PlannedPedroConfig.*;
public class LocalizerHarness {
 static class Motor implements DcMotorEx {
  int raw=Integer.MAX_VALUE-5;
  public Direction getDirection(){return Direction.REVERSE;}
  public int getCurrentPosition(){return -raw;}
 }
 static class Imu implements IMU {
  double yaw=3.0;
  public boolean initialize(Parameters p){return true;}
  public YawPitchRollAngles getRobotYawPitchRollAngles(){return new YawPitchRollAngles(yaw);}
 }
 static void near(double actual,double expected){if(Math.abs(actual-expected)>1e-8)throw new AssertionError(actual+" != "+expected);}
 public static void main(String[] args){
  IMU_ORIENTATION_CONFIRMED=true;
  HardwareMap map=new HardwareMap(); Imu imu=new Imu(); map.devices.put(IMU_NAME,imu);
  for(String name:MOTOR_NAMES)map.devices.put(name,new Motor());
  for(String name:POD_SOURCE_NAMES)if(!map.devices.containsKey(name))map.devices.put(name,new Motor());
  Pose start=new Pose(10,-20,1.2);
  PlannerPedroLocalizer localizer=new PlannerPedroLocalizer(map,start);
  localizer.update(); near(localizer.state().pose().x(),10); near(localizer.state().pose().y(),-20);
  String[] names=USE_TRACKING_WHEELS?POD_SOURCE_NAMES:MOTOR_NAMES;
  int[] signs=USE_TRACKING_WHEELS?POD_DIRECTIONS:ENCODER_DIRECTIONS;
  int[] ticks=USE_TRACKING_WHEELS?new int[]{700,200,100}:new int[]{50,550,450,150};
  for(int i=0;i<names.length;i++)((Motor)map.devices.get(names[i])).raw+=ticks[i]*signs[i];
  imu.yaw=3.5-2*Math.PI; // Cross the wrapped IMU boundary.
  localizer.update(); Pose expected=start.exp(new Twist(3,4,0.5));
  near(localizer.state().pose().x(),expected.x());near(localizer.state().pose().y(),expected.y());
  near(localizer.state().pose().heading(),expected.heading());near(localizer.totalHeading(),1.7);
  near(localizer.state().twist().vx/localizer.state().twist().omega,6);
  near(localizer.state().twist().vy/localizer.state().twist().omega,8);
  int[] rotation=USE_TRACKING_WHEELS?new int[]{200,200,-300}:new int[]{-50,50,-50,50};
  for(int i=0;i<names.length;i++)((Motor)map.devices.get(names[i])).raw+=rotation[i]*signs[i];
  imu.yaw+=0.5;localizer.update();
  near(localizer.state().pose().x(),expected.x());near(localizer.state().pose().y(),expected.y());
  near(localizer.state().twist().vx,0);near(localizer.state().twist().vy,0);
  near(localizer.totalHeading(),2.2);
  localizer.setPose(new Pose(-7,8,0.2));localizer.update();near(localizer.state().pose().x(),-7);near(localizer.state().pose().y(),8);
  localizer.reset();near(localizer.state().pose().x(),0);near(localizer.state().pose().y(),0);
  imu.yaw=Double.NaN;
  try{localizer.update();throw new AssertionError("Invalid yaw was accepted");}catch(IllegalStateException expectedError){}
  System.out.println("localizer passed");
 }
}
`;

test('generated Pedro localizer preserves arbitrary offset compensation, SDK signs, wrap and pose integration', async () => {
  const worker = fileURLToPath(new URL('../../jvm/pedro-worker/worker.mjs', import.meta.url));
  execFileSync(process.execPath, [worker, 'build']);
  const jar = fileURLToPath(new URL('../../jvm/pedro-worker/.build/com.pedropathing-core-3.0.2.jar', import.meta.url));
  const temp = await mkdtemp(join(tmpdir(), 'pedro-localizer-test-'));
  const java = (binary: string) => process.env.JAVA_HOME ? join(process.env.JAVA_HOME, 'bin', binary) : binary;
  try {
    for (const tracking of [false,true]) {
      let project = pedroExampleProject();
      project.calibration.inPerTick=.01;project.calibration.lateralInPerTick=.02;
      if(tracking){
        project.robot.geometry.poseOrigin={x:2,y:-3};
        for(const wheel of Object.values(project.robot.geometry.wheels)){wheel.x+=2;wheel.y-=3;}
        project.robot.localization.type='tracking-wheels';
        project.robot.localization.pods=[
          {name:'parallel',encoderSource:{hardwareName:project.robot.drive.motors.frontLeft.name,hub:'',channel:null},x:7,y:-3,rollingDirection:Math.atan2(.8,.6),direction:-1,diameter:1/Math.PI,countsPerRevolution:100,signedOffset:999},
          {name:'angleB',x:2,y:2,rollingDirection:Math.atan2(.6,-.8),direction:1,diameter:1/Math.PI,countsPerRevolution:100,signedOffset:999},
          {name:'third',x:-4,y:-3,rollingDirection:Math.PI/2,direction:-1,diameter:1/Math.PI,countsPerRevolution:100,signedOffset:999},
        ];
        project=withPedroAssumptions(project);
      }
      const bundle=await exportPedroBundle(project);
      const base=join(temp,tracking?'tracking':'drive');await mkdir(base,{recursive:true});
      const sources: string[]=[];
      const write=async(name:string,content:string)=>{const target=join(base,name);await mkdir(dirname(target),{recursive:true});await writeFile(target,content);sources.push(target);};
      for(const [name,source] of Object.entries(doubles))await write(name,source);
      for(const name of ['PlannerPedroLocalizer','PlannerHardwareLookup','TrackingWheelMath','PlannedPedroConfig'])await write(`${name}.java`,bundle[`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ftcplan/${name}.java`]);
      await write('LocalizerHarness.java',harness);
      execFileSync(java('javac'),['--release','8','-cp',jar,'-d',base,...sources],{stdio:'pipe'});
      const output=execFileSync(java('java'),['-cp',[base,jar].join(delimiter),'org.firstinspires.ftc.teamcode.ftcplan.LocalizerHarness'],{encoding:'utf8'});
      assert.match(output,/localizer passed/);
    }
  } finally { await rm(temp,{recursive:true,force:true}); }
});
