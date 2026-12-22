import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { mkdir, mkdtemp, rm, writeFile } from 'node:fs/promises';
import { dirname, join } from 'node:path';
import { tmpdir } from 'node:os';
import test from 'node:test';
import { pedroExampleProject, podHardwareName, type Project } from '../project/index.ts';
import { deviceJavaFiles } from './index.ts';
import { exportPedroBundle } from '../export-pedro/index.ts';
import { exportBundle as exportRoadRunnerBundle } from '../export-roadrunner/index.ts';

export function deviceTestProject(): Project {
  const project = pedroExampleProject();
  const common = { enabled:true, direction:1 as const, mount:{x:0,y:0,heading:0} };
  const motor = { kind:'motor' as const, mode:'power' as const, maxPower:0.7, zeroPowerBehavior:'BRAKE' as const, countsPerRevolution:null, maxRpm:null, velocityPidf:null };
  project.robot.devices = [
    {...common,...motor,id:'intake',label:'Intake',hardwareName:'intakeMotor'},
    {...common,...motor,id:'flywheel',label:'Flywheel',hardwareName:'flywheelMotor',direction:-1,mode:'velocity',maxRpm:6000,countsPerRevolution:28,zeroPowerBehavior:'FLOAT',velocityPidf:{p:10,i:1,d:2,f:3}},
    {...common,id:'claw',label:'Claw',hardwareName:'clawServo',kind:'servo',minPosition:0.1,maxPosition:0.9,stopPosition:0.2},
    {...common,id:'hold',label:'Holding servo',hardwareName:'holdServo',kind:'servo',minPosition:0,maxPosition:1,stopPosition:null},
    {...common,id:'feeder',label:'Feeder',hardwareName:'feederServo',kind:'continuous-servo',maxPower:0.6},
    {...common,...motor,id:'disabled',label:'Unused',hardwareName:'missingDisabled',enabled:false},
  ];
  project.robot.actuatorGroups = [{
    id:'pair', label:'Test pair', members:[{deviceId:'intake', scale:1}, {deviceId:'feeder', scale:-.5}],
  }, {
    id:'mixed', label:'Linked outputs', members:[
      {deviceId:'flywheel', command:'velocity', scale:-.5},
      {deviceId:'claw', position:{negative:.8,positive:.2}},
      {deviceId:'hold', position:{negative:.3,positive:.7}},
      {deviceId:'feeder', scale:.5},
    ],
  }];
  return project;
}

const doubles: Record<string,string> = {
  'com/qualcomm/robotcore/eventloop/opmode/OpModeManagerImpl.java': 'package com.qualcomm.robotcore.eventloop.opmode; public class OpModeManagerImpl { public static class ForceStopException extends RuntimeException {} }',
  'com/qualcomm/robotcore/hardware/DcMotorSimple.java': `package com.qualcomm.robotcore.hardware; public interface DcMotorSimple { enum Direction {FORWARD, REVERSE} void setDirection(Direction direction); }`,
  'com/qualcomm/robotcore/hardware/DcMotor.java': `package com.qualcomm.robotcore.hardware; public interface DcMotor extends DcMotorSimple {enum RunMode{RUN_USING_ENCODER,RUN_WITHOUT_ENCODER} enum ZeroPowerBehavior{BRAKE,FLOAT} void setPower(double value);void setMode(RunMode mode);void setZeroPowerBehavior(ZeroPowerBehavior value);}`,
  'com/qualcomm/robotcore/hardware/DcMotorEx.java': `package com.qualcomm.robotcore.hardware; public interface DcMotorEx extends DcMotor {void setVelocity(double value);void setVelocityPIDFCoefficients(double p,double i,double d,double f);}`,
  'com/qualcomm/robotcore/hardware/CRServo.java': `package com.qualcomm.robotcore.hardware; public interface CRServo extends DcMotorSimple {void setPower(double value);}`,
  'com/qualcomm/robotcore/hardware/Servo.java': `package com.qualcomm.robotcore.hardware; public interface Servo {enum Direction{FORWARD,REVERSE} void setDirection(Direction value);void setPosition(double value);}`,
  'com/qualcomm/robotcore/hardware/IMU.java': `package com.qualcomm.robotcore.hardware; public interface IMU {}`,
  'com/qualcomm/robotcore/hardware/HardwareMap.java': `package com.qualcomm.robotcore.hardware; public class HardwareMap { public final java.util.Map<String,Object> devices=new java.util.HashMap<>(); public <T> T get(Class<T> type,String name){Object result=devices.get(name);if(result==null)throw new IllegalArgumentException("Missing "+name);return type.cast(result);} }`,
};

const harness = (activePodNames: string) => `package org.firstinspires.ftc.teamcode.ftcplan;
import com.qualcomm.robotcore.hardware.*;
public class DevicesHarness {
 static class Motor implements DcMotorEx {
  double power=.33,velocity=450;Direction direction;RunMode mode;ZeroPowerBehavior zero;double[] pidf;
  int powerWrites,directionWrites;boolean failStop;
  RuntimeException velocityStopFailure,powerStopFailure;
  public void setPower(double value){power=value;powerWrites++;if(value==0 && powerStopFailure!=null)throw powerStopFailure;}
  public void setVelocity(double value){if(value==0 && velocityStopFailure!=null)throw velocityStopFailure;if(failStop&&value==0)throw new IllegalStateException("Controller disconnected");velocity=value;}
  public void setDirection(Direction value){direction=value;directionWrites++;}
  public void setMode(RunMode value){mode=value;}
  public void setZeroPowerBehavior(ZeroPowerBehavior value){zero=value;}
  public void setVelocityPIDFCoefficients(double p,double i,double d,double f){pidf=new double[]{p,i,d,f};}
 }
 static class PosServo implements Servo {double position=.45;int writes;Direction direction;public void setDirection(Direction value){direction=value;}public void setPosition(double value){position=value;writes++;}}
 static class ContinuousServo implements CRServo {double power=.33;Direction direction;boolean failDrive;public void setDirection(Direction value){direction=value;}public void setPower(double value){if(failDrive && value!=0)throw new IllegalStateException("Disconnected");power=value;}}
 static HardwareMap map(){HardwareMap m=new HardwareMap();for(String name:new String[]{"frontLeft","frontRight","backLeft","backRight","intakeMotor","flywheelMotor","parallel","perpendicular"})m.devices.put(name,new Motor());m.devices.put("imu",new IMU(){});m.devices.put("clawServo",new PosServo());m.devices.put("holdServo",new PosServo());m.devices.put("feederServo",new ContinuousServo());return m;}
 static Motor motor(HardwareMap m,String name){return (Motor)m.devices.get(name);}
 static PosServo servo(HardwareMap m,String name){return (PosServo)m.devices.get(name);}
 static void invalid(String id,String command,double value){
  HardwareMap m=map();PlannedDevices d=new PlannedDevices(m);d.start();
  d.apply("intake","power",.6);d.apply("flywheel","velocity",3000);
  rejected(()->d.apply(id,command,value));
  near(motor(m,"intakeMotor").power,0);near(motor(m,"flywheelMotor").velocity,0);
  rejected(()->d.apply("intake","power",.1));
 }
 static void near(double actual,double expected){if(Math.abs(actual-expected)>1e-8)throw new AssertionError(actual+" != "+expected);}
 static void yes(boolean condition){if(!condition)throw new AssertionError();}
 static void rejected(Runnable action){try{action.run();throw new AssertionError("Command accepted");}catch(IllegalArgumentException|IllegalStateException expected){}}
 public static void main(String[] args){
  HardwareMap m=map(); PlannedDevices d=new PlannedDevices(m);
  near(motor(m,"intakeMotor").power,0);near(motor(m,"flywheelMotor").power,0);near(motor(m,"flywheelMotor").velocity,0);
  yes(motor(m,"flywheelMotor").direction==DcMotorSimple.Direction.REVERSE);yes(motor(m,"flywheelMotor").mode==DcMotor.RunMode.RUN_USING_ENCODER);
  yes(motor(m,"intakeMotor").mode==DcMotor.RunMode.RUN_WITHOUT_ENCODER);near(motor(m,"flywheelMotor").pidf[3],3);
  yes(servo(m,"clawServo").writes==0);yes(servo(m,"holdServo").writes==0);
  rejected(()->d.apply("intake","power",.4));near(motor(m,"intakeMotor").power,0);
  rejected(()->d.apply("pair","power",1));d.start();
  d.apply("pair","power",.5);near(motor(m,"intakeMotor").power,.35);near(((ContinuousServo)m.devices.get("feederServo")).power,-.15);
  d.apply("intake","power",-.1);near(((ContinuousServo)m.devices.get("feederServo")).power,-.15);
  d.apply("pair","stop",0);near(motor(m,"intakeMotor").power,0);near(((ContinuousServo)m.devices.get("feederServo")).power,0);
  invalid("pair","power",1.1);invalid("pair","position",.3);
  d.apply("mixed","power",1);near(motor(m,"flywheelMotor").velocity,-1400);near(servo(m,"clawServo").position,.2);near(servo(m,"holdServo").position,.7);
  d.apply("mixed","power",-.5);near(motor(m,"flywheelMotor").velocity,700);near(servo(m,"clawServo").position,.65);
  d.apply("mixed","power",0);near(servo(m,"clawServo").position,.5);near(servo(m,"holdServo").position,.5);
  d.apply("hold","position",.6);int holdWrites=servo(m,"holdServo").writes;d.apply("mixed","stop",0);
  near(motor(m,"flywheelMotor").velocity,0);near(servo(m,"clawServo").position,.2);near(servo(m,"holdServo").position,.6);yes(servo(m,"holdServo").writes==holdWrites);
  HardwareMap failedGroup=map();PlannedDevices grouped=new PlannedDevices(failedGroup);grouped.start();
  ((ContinuousServo)failedGroup.devices.get("feederServo")).failDrive=true;
  rejected(()->grouped.apply("mixed","power",1));near(motor(failedGroup,"flywheelMotor").velocity,0);
  near(servo(failedGroup,"clawServo").position,.2);near(servo(failedGroup,"holdServo").position,.7);
  rejected(()->grouped.apply("intake","power",.1));
  d.apply("intake","power",-.3);d.apply("flywheel","velocity",3000);d.apply("claw","position",.8);d.apply("hold","position",.72);d.apply("feeder","power",-.5);
  near(motor(m,"intakeMotor").power,-.3);near(motor(m,"flywheelMotor").velocity,1400);near(servo(m,"clawServo").position,.8);near(((ContinuousServo)m.devices.get("feederServo")).power,-.5);
  invalid("intake","power",.8);invalid("flywheel","velocity",6001);invalid("claw","position",1);
  invalid("feeder","power",-.7);invalid("flywheel","power",.4);invalid("intake","power",Double.NaN);invalid("disabled","power",.1);invalid("hold","stop",0);
  d.apply("flywheel","stop",0);near(motor(m,"flywheelMotor").velocity,0);near(motor(m,"flywheelMotor").power,0);
  d.apply("flywheel","velocity",1200);motor(m,"flywheelMotor").failStop=true;
  rejected(d::close);near(motor(m,"intakeMotor").power,0);near(motor(m,"flywheelMotor").power,0);near(((ContinuousServo)m.devices.get("feederServo")).power,0);near(servo(m,"clawServo").position,.2);near(servo(m,"holdServo").position,.72);
  int writes=servo(m,"clawServo").writes;d.close();yes(servo(m,"clawServo").writes==writes);rejected(()->d.apply("intake","power",.1));
  HardwareMap stopMap=map();PlannedDevices stopping=new PlannedDevices(stopMap);stopping.start();
  stopping.apply("feeder","power",.5);
  RuntimeException signal=new com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl.ForceStopException();
  Motor stoppingMotor=motor(stopMap,"flywheelMotor");stoppingMotor.velocityStopFailure=signal;
  stoppingMotor.powerStopFailure=new IllegalStateException("Power disconnected");
  try {stopping.close();throw new AssertionError();} catch(RuntimeException e){yes(e==signal);yes(e.getSuppressed()[0]==stoppingMotor.powerStopFailure);}
  near(((ContinuousServo)stopMap.devices.get("feederServo")).power,0);
  HardwareMap cold=map();new PlannedDevices(cold).close();yes(servo(cold,"clawServo").writes==0);
  HardwareMap broken=map();broken.devices.remove("feederServo");rejected(()->new PlannedDevices(broken));near(motor(broken,"intakeMotor").power,0);near(motor(broken,"flywheelMotor").velocity,0);yes(servo(broken,"clawServo").writes==0);
  HardwareMap alias=map();Motor protectedMotor=motor(alias,"frontLeft");alias.devices.put("intakeMotor",protectedMotor);rejected(()->new PlannedDevices(alias));near(protectedMotor.power,.33);yes(protectedMotor.directionWrites==0);yes(protectedMotor.powerWrites==0);
  HardwareMap duplicate=map();duplicate.devices.put("flywheelMotor",motor(duplicate,"intakeMotor"));rejected(()->new PlannedDevices(duplicate));yes(motor(duplicate,"intakeMotor").directionWrites==1);near(motor(duplicate,"intakeMotor").power,0);
  if(args.length>0){
   HardwareMap podAlias=map();Motor protectedPod=motor(podAlias,"perpendicular");podAlias.devices.put("intakeMotor",protectedPod);
   rejected(()->new PlannedDevices(podAlias));near(protectedPod.power,.33);yes(protectedPod.directionWrites==0);yes(protectedPod.powerWrites==0);
  }
  if(args.length>0 && args[0].equals("shared")){
   HardwareMap wired=map();Motor shared=motor(wired,"intakeMotor");
   PlannedDevices active=new PlannedDevices(wired);active.start();active.apply("intake","power",.3);near(shared.power,.3);
   yes(shared.mode==DcMotor.RunMode.RUN_WITHOUT_ENCODER);near(shared.velocity,450);
   rejected(()->active.apply("intake","velocity",20));near(shared.power,0);near(shared.velocity,450);
   yes(motor(wired,"perpendicular").powerWrites==0);
   // A changed hardware configuration cannot silently let a velocity-controlled
   // mechanism use the same encoder. Check the live name before any output write.
   ${activePodNames}[1]="flywheelMotor";
   HardwareMap remapped=map();Motor feedback=motor(remapped,"flywheelMotor");
   rejected(()->new PlannedDevices(remapped));yes(feedback.powerWrites==0);yes(feedback.directionWrites==0);
  }
  System.out.println("mechanism lifecycle passed");
 }
}
`;

test('generated mechanism runtime enforces lifecycle, limits, units, aliases and independent cleanup', async () => {
  const temp = await mkdtemp(join(tmpdir(),'ftc-device-test-'));
  const java = (name:string) => process.env.JAVA_HOME ? join(process.env.JAVA_HOME,'bin',name) : name;
  try {
    for(const [backend, wiring] of [['pedro','drive'], ['pedro','dedicated'], ['pedro','shared'], ['rr','shared']]) {
      const tracking = wiring !== 'drive';
      const project = deviceTestProject();
      const pedro = backend === 'pedro';
      project.exportTarget = pedro ? 'pedro-3.0' : 'roadrunner-1.0';
      if(tracking)project.robot.localization.type = 'tracking-wheels';
      if(wiring === 'shared') {
        const intake = project.robot.devices!.find(device => device.id === 'intake')!;
        Object.assign(intake, {hub:'Expansion Hub', port:3});
        const pod = project.robot.localization.pods[0];
        pod.name = 'parallel';
        pod.encoderSource = {hardwareName:intake.hardwareName, hub:'Expansion Hub', channel:3};
      }
      const directory=join(temp,backend,wiring);await mkdir(directory,{recursive:true});
      const configName = pedro ? 'PlannedPedroConfig' : 'PlannedRobotConfig';
      const podNames = pedro ? 'POD_SOURCE_NAMES' : 'POD_NAMES';
      const config = `package org.firstinspires.ftc.teamcode.ftcplan;
        public class ${configName} {
          public static String[] MOTOR_NAMES={"frontLeft","frontRight","backLeft","backRight"};
          public static String FRONT_LEFT_NAME="frontLeft", FRONT_RIGHT_NAME="frontRight", BACK_LEFT_NAME="backLeft", BACK_RIGHT_NAME="backRight";
          public static String IMU_NAME="imu";
          public static String[] ${podNames}={${project.robot.localization.pods.map(pod => JSON.stringify(podHardwareName(pod))).join(',')}};
          public static boolean USE_TRACKING_WHEELS=${tracking};
        }`;
      const sources:string[]=[];
      for(const [file,source] of Object.entries({...doubles,[configName+'.java']:config,'DevicesHarness.java':harness(configName+'.'+podNames),'PlannedDevices.java':Object.values(deviceJavaFiles(project))[0]})) {
        const path=join(directory,file);await mkdir(dirname(path),{recursive:true});await writeFile(path,source);sources.push(path);
      }
      execFileSync(java('javac'),['--release','8','-d',directory,...sources],{stdio:'pipe'});
      const output=execFileSync(java('java'),['-cp',directory,'org.firstinspires.ftc.teamcode.ftcplan.DevicesHarness',...(tracking?[wiring]:[])],{encoding:'utf8'});
      assert.match(output,/mechanism lifecycle passed/);
    }
  } finally {await rm(temp,{recursive:true,force:true});}
});

test('both exporters bind enabled devices, split motion at commands and support empty registries', async () => {
  const project=deviceTestProject();
  project.routine.steps=[{type:'device',deviceId:'flywheel',command:'velocity',value:2400},{type:'line',x:-20,y:-40},{type:'device',deviceId:'intake',command:'power',value:.5},{type:'wait',seconds:1},{type:'device',deviceId:'flywheel',command:'stop'}];
  const prefix='TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ftcplan/';
  for(const pedro of [true,false]) {
    project.exportTarget=pedro?'pedro-3.0':'roadrunner-1.0';
    const bundle=await (pedro?exportPedroBundle(project):exportRoadRunnerBundle(project));
    assert.ok(bundle[prefix+'PlannedDevices.java']);
    assert.doesNotMatch(bundle[prefix+'PlannedDevices.java'],/missingDisabled/);
    const auto=bundle[prefix+(pedro?'PlannedPedroAuto.java':'PlannedAuto.java')];
    assert.match(auto,/devices = new PlannedDevices/);
    assert.ok(auto.indexOf('waitForStart()')<auto.indexOf('devices.start()'));
    assert.match(auto,/devices.apply/);
    const route=bundle[prefix+(pedro?'PlannedPedroRoute.java':'PlannedRoute.java')];
    assert.match(route,pedro?/new int\[\]\{3, 0, 3, 2, 3\}/:/builder.stopAndAdd/);
    assert.match(bundle['INTEGRATION.md'],/commanded states only/);
  }
  const empty=pedroExampleProject();empty.robot.devices=[];
  const emptyRegistry = (await exportPedroBundle(empty))[prefix+'PlannedDevices.java'];
  assert.ok(emptyRegistry);
  assert.doesNotMatch(emptyRegistry, /bind(?:Motor|Servo|ContinuousServo)\(map,/);
  empty.exportTarget='roadrunner-1.0';empty.routine.steps=[{type:'line',x:0,y:-40}];
  assert.equal(Object.keys(await exportRoadRunnerBundle(empty)).length,10);
});
