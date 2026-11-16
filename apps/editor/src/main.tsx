import React, { useEffect, useRef, useState } from "react";
import { createRoot } from "react-dom/client";
import { zipSync, strToU8, type Zippable } from "fflate";
import {
  pedroExampleProject,
  withPedroAssumptions,
  pedroCalibrationStatus,
  parseProject,
  serializeProject,
  validateProject,
  projectHash,
  calibrationStatus,
  type Project,
  type Step,
} from "../../../packages/project/index.ts";
import {
  displayAngle,
  displayDistance,
  storedAngle,
  storedDistance,
} from "../../../packages/geometry/index.ts";
import {
  matchingResult,
  poseAt,
  type CompilationResult,
} from "../../../packages/planning/index.ts";
import { resolveForBackend } from "../../../packages/planning/select.ts";
import { moveRoutePoint, smoothBezierJoin } from "../../../packages/geometry/curves.ts";
import { RobotInspector } from "./RobotInspector.tsx";
import { Field } from "./Field.tsx";
import { defaultDeviceCommand } from "../../../packages/project/devices.ts";
import { createPathMarker, movePathMarker, pathMarkers, updatePathMarkerCommand } from "../../../packages/project/markers.ts";
import { DeviceActionEditor, deviceActionSummary } from "./DeviceActionEditor.tsx";
import { DevicePreview } from "./DevicePreview.tsx";
import { browserOnly, exportProject, loadServerProject, previewProject } from "./services.ts";
import { MAX_PROJECT_BYTES, projectFile, readDraft, saveDraft, type DraftState } from "./drafts.ts";
import "./style.css";

const draftKey = `ftc-autonomous-planner:draft:v1:${import.meta.env.BASE_URL}`;

function download(name: string, content: BlobPart, type: string) {
  const url = URL.createObjectURL(new Blob([content], { type }));
  const link = document.createElement("a");
  link.href = url;
  link.download = name;
  link.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}
function NumberField({
  label,
  value,
  onChange,
}: {
  label: string;
  value: number;
  onChange: (value: number) => void;
}) {
  const [draft, setDraft] = useState<{text:string; value:number} | null>(null);
  const currentDraft = draft && Math.abs(draft.value - value) < 1e-12 * Math.max(1, Math.abs(value));
  return (
    <label className="field">
      {label}
      <input
        type="number"
        step="any"
        value={currentDraft ? draft.text : Number(value.toFixed(4))}
        onFocus={() => setDraft({text:String(Number(value.toFixed(4))), value})}
        onBlur={() => setDraft(null)}
        onChange={(event) => {
          const next = event.target.valueAsNumber;
          setDraft({text:event.target.value, value:Number.isFinite(next) ? next : value});
          if (Number.isFinite(next)) onChange(next);
        }}
      />
    </label>
  );
}

function App() {
  const [startupDraft] = useState<DraftState>(() => {
    if (!browserOnly) return { raw: null };
    try { return readDraft(window.localStorage, draftKey); }
    catch { return { raw: null, problem: 'Browser storage is unavailable. Use Save project to keep a file.' }; }
  });
  const [history, setHistory] = useState<{
    past: Project[];
    present: Project;
    future: Project[];
  }>(() => ({ past: [], present: startupDraft.project ?? pedroExampleProject(), future: [] }));
  const project = history.present;
  const isPedro = project.exportTarget === "pedro-3.0";
  const devices = project.robot.devices ?? [];
  const previewLabel = browserOnly ? "Browser path preview" : isPedro ? "Pedro path preview" : "Road Runner trajectory preview";
  const draftBaseline = useRef(startupDraft.raw);
  const [draftPaused, setDraftPaused] = useState(!!startupDraft.problem);
  const [draftStatus, setDraftStatus] = useState(startupDraft.problem ?? (startupDraft.project ? 'Restored the draft saved in this browser.' : 'Drafts stay in this browser.'));
  const [tab, setTab] = useState<"route" | "robot">("route");
  const [selected, setSelected] = useState(-1);
  const [selectedMarkerId,setSelectedMarkerId]=useState<string>();
  const selectedMarker=pathMarkers(project).find(({marker})=>marker.id===selectedMarkerId);
  const [placingMarker,setPlacingMarker]=useState(false);
  const [placingActionIndex,setPlacingActionIndex]=useState<number>();
  const [result, setResult] = useState<CompilationResult>();
  const [status, setStatus] = useState("Compiling motion preview…");
  const [message, setMessage] = useState("");
  const [time, setTime] = useState(0);
  const [playing, setPlaying] = useState(false);
  const [adding, setAdding] = useState(false);
  const revision = projectHash(project);
  const generation = useRef(0);
  const loadInput = useRef<HTMLInputElement>(null);
  const currentResult =
    result?.projectRevision === revision ? result : undefined;
  const issues = [
    ...validateProject(project, "export"),
    ...(currentResult?.warnings ?? []).map(message => ({ severity: 'warning' as const, path: 'preview', message })),
  ];
  const errors = issues.filter((issue) => issue.severity === "error");
  const pose =
    poseAt(currentResult?.samples ?? [], time) ?? project.routine.start;
  const change = (mutate: (draft: Project) => void) => {
    setPlaying(false);
    setPlacingMarker(false);
    setPlacingActionIndex(undefined);
    setHistory((previous) => {
      const draft = structuredClone(previous.present);
      mutate(draft);
      return {
        past: [...previous.past.slice(-99), previous.present],
        present: draft,
        future: [],
      };
    });
  };
  const replace = (next: Project) => {
    setPlaying(false);
    setSelectedMarkerId(undefined);
    setPlacingMarker(false);
    setPlacingActionIndex(undefined);
    setHistory((previous) => ({
      past: [...previous.past.slice(-99), previous.present],
      present: next,
      future: [],
    }));
    setSelected(-1);
    setTime(0);
  };
  const undo = () => {
    setPlaying(false);
    setPlacingMarker(false);
    setPlacingActionIndex(undefined);
    setHistory((state) =>
      state.past.length
        ? {
            past: state.past.slice(0, -1),
            present: state.past.at(-1)!,
            future: [state.present, ...state.future],
          }
        : state,
    );
  };
  const redo = () => {
    setPlaying(false);
    setPlacingMarker(false);
    setPlacingActionIndex(undefined);
    setHistory((state) =>
      state.future.length
        ? {
            past: [...state.past, state.present],
            present: state.future[0],
            future: state.future.slice(1),
          }
        : state,
    );
  };
  useEffect(() => {
    if (browserOnly) return;
    let active = true;
    loadServerProject()
      .then((value) => {
        if (active)
          setHistory({
            past: [],
            present: value,
            future: [],
          });
      })
      .catch((error) => setMessage(String(error)));
    return () => {
      active = false;
    };
  }, []);
  useEffect(() => {
    if (!browserOnly || draftPaused) return;
    try {
      draftBaseline.current = saveDraft(window.localStorage, draftKey, project, draftBaseline.current);
      setDraftStatus('Draft saved in this browser.');
    } catch (error) {
      setDraftPaused(true);
      setDraftStatus(error instanceof DOMException ? 'Browser storage is full or unavailable. Use Save project to keep a file.' : String(error instanceof Error ? error.message : error));
    }
  }, [revision, draftPaused]);
  useEffect(() => {
    if (!browserOnly) return;
    const changed = (event: StorageEvent) => {
      if ((event.key === draftKey || event.key === null) && event.newValue !== draftBaseline.current) {
        setDraftPaused(true);
        setDraftStatus('Another tab changed the saved draft. Save a project file before replacing it.');
      }
    };
    window.addEventListener('storage', changed);
    return () => window.removeEventListener('storage', changed);
  }, []);
  useEffect(() => {
    const token = ++generation.current;
    const controller = new AbortController();
    setPlaying(false);
    setTime(0);
    let request;
    try {
      request = resolveForBackend(project);
    } catch (error) {
      setStatus(String(error));
      return;
    }
    setStatus("Compiling motion preview…");
    const timer = setTimeout(async () => {
      try {
        const value = await previewProject(project, controller.signal);
        if (token === generation.current && matchingResult(request, value)) {
          setResult(value);
          setStatus(previewLabel);
        }
      } catch (error) {
        if (!controller.signal.aborted && token === generation.current)
          setStatus(error instanceof Error ? error.message : String(error));
      }
    }, 250);
    return () => {
      clearTimeout(timer);
      controller.abort();
    };
  }, [revision]);
  useEffect(() => {
    if (!playing || !currentResult) return;
    let frame: number,
      previous = performance.now();
    const tick = (now: number) => {
      const delta = (now - previous) / 1000;
      previous = now;
      setTime((value) => {
        const next = value + delta;
        if (next >= currentResult.duration) {
          setPlaying(false);
          return currentResult.duration;
        }
        return next;
      });
      frame = requestAnimationFrame(tick);
    };
    frame = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(frame);
  }, [playing, currentResult]);
  useEffect(() => {
    const listener = (event: KeyboardEvent) => {
      if (
        (event.metaKey || event.ctrlKey) &&
        event.key.toLowerCase() === "z" &&
        !(event.target instanceof HTMLInputElement)
      ) {
        event.preventDefault();
        if (event.shiftKey) redo();
        else undo();
      }
    };
    window.addEventListener("keydown", listener);
    return () => window.removeEventListener("keydown", listener);
  }, []);
  const add = (step: Step) => {
    change((draft) => draft.routine.steps.push(step));
    setSelected(project.routine.steps.length);
    setSelectedMarkerId(undefined);
  };
  const selectStep=(index:number)=>{setSelected(index);setSelectedMarkerId(undefined);};
  const placeMarker=(stepIndex:number,progress:number)=>{
    const source=placingActionIndex===undefined ? undefined : project.routine.steps[placingActionIndex];
    const action=source?.type==='device' ? source : undefined;
    const device=devices.find(device=>device.id===action?.deviceId) ?? devices.find(device=>device.enabled) ?? devices[0];
    if(!device)return;
    const marker=createPathMarker(project,device,progress,action);
    change(draft=>{
      const target=draft.routine.steps[stepIndex];
      if(!target || !('x' in target))return;
      (target.markers ??= []).push(marker);
      if(action && placingActionIndex!==undefined)draft.routine.steps.splice(placingActionIndex,1);
    });
    setSelected(stepIndex-(action && placingActionIndex!==undefined && placingActionIndex<stepIndex ? 1 : 0));
    setSelectedMarkerId(marker.id);
  };
  const positionAtEnd = () => {
    let point = { ...project.routine.start };
    for (const step of project.routine.steps) {
      if (step.type === "line" || step.type === "spline" || step.type === "bezier")
        point = { ...point, x: step.x, y: step.y };
      if (step.type === "bezier") {
        if (step.headingMode === 'linear' && step.endHeading !== undefined) point.heading=step.endHeading;
        if (step.headingMode === 'tangent') point.heading=Math.atan2(step.y-step.control2.y,step.x-step.control2.x);
      }
      if (step.type === "turn") point.heading += step.angle;
    }
    return point;
  };
  const exportJava = async () => {
    try {
      if (browserOnly) projectFile(project);
      const value = await exportProject(project);
      const files: Zippable = Object.fromEntries(
        Object.entries(value as Record<string, string>).map(
          ([path, content]) => [
            path,
            [strToU8(content), { mtime: new Date("2000-01-01T00:00:00Z") }] as [
              Uint8Array,
              { mtime: Date },
            ],
          ],
        ),
      );
      download(
        "ftc-autonomous.zip",
        zipSync(files) as BlobPart,
        "application/zip",
      );
      setMessage(
        "Java bundle exported. See INTEGRATION.md for the pinned FTC template and tuning requirements.",
      );
    } catch (error) {
      setMessage(String(error));
    }
  };
  const distance = (value: number) =>
    displayDistance(value, project.ui.distanceUnit);
  const angle = (value: number) => displayAngle(value, project.ui.angleUnit);
  const step = project.routine.steps[selected];
  return (
    <div className="app">
      <header>
        <div className="brand">
          <span className="brand-mark">↗</span>
          <div>
            FTC Autonomous Planner
            <small>Robot configuration & route studio</small>
          </div>
        </div>
        <div className="header-actions">
          <button onClick={() => loadInput.current?.click()}>
            Open project
          </button>
          <button
            onClick={() => {
              try {
                download("project.ftcplan.json", projectFile(project), "application/json");
                setMessage('Project file download started. Open project restores this file on any device.');
              } catch (error) { setMessage(error instanceof Error ? error.message : String(error)); }
            }}
          >
            Save project
          </button>
          <button
            className="primary"
            disabled={errors.length > 0}
            onClick={exportJava}
          >
            Export Java ↗
          </button>
        </div>
      </header>
      <input
        ref={loadInput}
        type="file"
        accept=".json"
        hidden
        aria-label="Load project file"
        onChange={async (event) => {
          try {
            const file = event.target.files?.[0];
            if (file) {
              if (file.size > MAX_PROJECT_BYTES) throw new Error('Choose a project file smaller than 20 MB.');
              const loaded = parseProject(await file.text());
              projectFile(loaded);
              replace(loaded);
              setMessage(`Loaded ${file.name}`);
            }
          } catch (error) {
            setMessage(String(error));
          }
          event.target.value = "";
        }}
      />
      <div className="project-bar">
        <input
          className="project-name"
          aria-label="Project name"
          value={project.name}
          onChange={(event) =>
            change((draft) => {
              draft.name = event.target.value;
            })
          }
        />
        <span className="muted">
          Mecanum ·{" "}
          {project.robot.localization.type === "drive-encoders"
            ? "drive encoders + IMU"
            : "tracking wheels + IMU"}{" "}
          · {isPedro ? "Pedro 3.0.2" : "Road Runner 1.0.1"}
        </span>
        <div className="history">
          <button disabled={!history.past.length} onClick={undo}>
            Undo
          </button>
          <button disabled={!history.future.length} onClick={redo}>
            Redo
          </button>
        </div>
      </div>
      {browserOnly && <div className="browser-storage" role="status">
        <div><strong>{draftStatus}</strong><p>Use <b>Save project</b> for a backup or to move between devices. Files are opened and exported on your device; project data is not uploaded. Clearing browser data removes the draft.</p></div>
        {draftPaused && <div className="storage-actions">
          <button onClick={() => {
            try {
              const raw = window.localStorage.getItem(draftKey);
              if (raw === null) setMessage('There is no saved browser draft to download.');
              else download('saved-draft.ftcplan.json', raw, 'application/json');
            } catch { setMessage('Browser storage is unavailable. Save project downloads the current project.'); }
          }}>Download saved draft</button>
          <button onClick={() => {
            try {
              const current = window.localStorage.getItem(draftKey);
              draftBaseline.current = saveDraft(window.localStorage, draftKey, project, current);
              setDraftPaused(false);
              setDraftStatus('Draft saved in this browser.');
            } catch { setMessage('The browser draft could not be saved. Use Save project to keep a file.'); }
          }}>Use current project as draft</button>
        </div>}
      </div>}
      <main>
        <aside className="panel inspector">
          <nav>
            <button
              className={tab === "route" ? "active" : ""}
              onClick={() => setTab("route")}
            >
              Autonomous route
            </button>
            <button
              className={tab === "robot" ? "active" : ""}
              onClick={() => setTab("robot")}
            >
              Robot inspector
            </button>
          </nav>
          {tab === "robot" ? (
            <RobotInspector project={project} onChange={change} />
          ) : (
            <>
              <section className="section"><label className="field">Motion library<select aria-label="Motion library" value={project.exportTarget} onChange={event=>{
                const target = event.target.value as Project['exportTarget'];
                change(draft=>{draft.exportTarget=target;if(target==='pedro-3.0'&&!draft.pedroCalibration)draft.pedroCalibration=withPedroAssumptions(draft).pedroCalibration;});
                if(target==='pedro-3.0')setMessage('Pedro uses its own tuning. Review example assumptions in Robot inspector. Legacy spline tangents convert to cubic Bezier handles.');
              }}><option value="pedro-3.0">Pedro 3.0.2</option><option value="roadrunner-1.0">Road Runner 1.0.1</option></select></label></section>
              <section className="section">
                <div className="section-title">
                  <h2>Starting pose</h2>
                  <button
                    className="text-button"
                    onClick={() => selectStep(-1)}
                  >
                    Select
                  </button>
                </div>
                <div className="fields">
                  <NumberField
                    label={`Start X (${project.ui.distanceUnit})`}
                    value={distance(project.routine.start.x)}
                    onChange={(value) =>
                      change((draft) => {
                        moveRoutePoint(draft, -1, storedDistance(value, project.ui.distanceUnit), draft.routine.start.y);
                      })
                    }
                  />
                  <NumberField
                    label={`Start Y (${project.ui.distanceUnit})`}
                    value={distance(project.routine.start.y)}
                    onChange={(value) =>
                      change((draft) => {
                        moveRoutePoint(draft, -1, draft.routine.start.x, storedDistance(value, project.ui.distanceUnit));
                      })
                    }
                  />
                  <NumberField
                    label={`Heading (${project.ui.angleUnit})`}
                    value={angle(project.routine.start.heading)}
                    onChange={(value) =>
                      change((draft) => {
                        draft.routine.start.heading = storedAngle(
                          value,
                          project.ui.angleUnit,
                        );
                      })
                    }
                  />
                </div>
              </section>
              <section className="section">
                <h2>Sequence</h2>
                <div className="step-list">
                  {project.routine.steps.map((item, index) => (<React.Fragment key={index}>
                    <button
                      key={index}
                      className={`step ${selected === index ? "selected" : ""}`}
                      onClick={() => selectStep(index)}
                    >
                      <span className="step-symbol">
                        {item.type === "line"
                          ? "↗"
                          : item.type === "turn"
                            ? "↺"
                            : item.type === "wait"
                              ? "◷"
                              : item.type === 'device' ? "⚙" : "∿"}
                      </span>
                      <span>
                        {item.type === "line"
                          ? "Straight move"
                          : item.type === "turn"
                            ? "Turn in place"
                            : item.type === "wait"
                              ? "Wait"
                              : item.type === 'device' ? `Device: ${devices.find(device=>device.id===item.deviceId)?.label ?? 'Missing device'}` : item.type === "bezier" ? "Bezier curve" : "Spline"}
                        <small>
                          {item.type === "line" || item.type === "spline" || item.type === "bezier"
                            ? `${distance(item.x).toFixed(1)}, ${distance(item.y).toFixed(1)} ${project.ui.distanceUnit}`
                            : item.type === "turn"
                              ? `${angle(item.angle).toFixed(1)} ${project.ui.angleUnit}`
                              : item.type === 'device' ? deviceActionSummary(item) : `${item.seconds} s`}
                        </small>
                      </span>
                      <span className="step-index">{index + 1}</span>
                    </button>
                    {'x' in item && [...(item.markers ?? [])].sort((a,b)=>a.progress-b.progress).map(marker=><button
                      key={marker.id} className={`path-marker-step ${selectedMarkerId===marker.id?'selected':''}`}
                      aria-label={`Path action: ${devices.find(device=>device.id===marker.deviceId)?.label ?? 'Missing device'} at ${Number((marker.progress*100).toFixed(1))}% of move ${index+1}`}
                      onClick={()=>{setSelected(index);setSelectedMarkerId(marker.id);}}>
                      <span>◈ {devices.find(device=>device.id===marker.deviceId)?.label ?? 'Missing device'}</span>
                      <small>{Number((marker.progress*100).toFixed(1))}% · {deviceActionSummary({type:'device',...marker})}</small>
                    </button>)}
                  </React.Fragment>))}
                </div>
                <div className="add-actions">
                  {isPedro && <button onClick={()=>{
                    const end=positionAtEnd();
                    const relative=(forward:number,left:number)=>({x:end.x+forward*Math.cos(end.heading)-left*Math.sin(end.heading),y:end.y+forward*Math.sin(end.heading)+left*Math.cos(end.heading)});
                    add({type:'bezier',...relative(36,24),control1:relative(12,0),control2:relative(24,24),headingMode:'constant'});
                    setHistory(state=>{const present=structuredClone(state.present);smoothBezierJoin(present,present.routine.steps.length-1);return {...state,present};});
                  }}>+ Bezier</button>}
                  <button
                    onClick={() => {
                      const end = positionAtEnd();
                      add({
                        type: "line",
                        x: end.x + 24 * Math.cos(end.heading),
                        y: end.y + 24 * Math.sin(end.heading),
                      });
                    }}
                  >
                    + Line
                  </button>
                  <button
                    onClick={() => add({ type: "turn", angle: Math.PI / 2 })}
                  >
                    + Turn
                  </button>
                  <button onClick={() => add({ type: "wait", seconds: 1 })}>
                    + Wait
                  </button>
                  <button disabled={!devices.length} onClick={()=>{
                    const device = devices.find(device=>device.enabled) ?? devices[0];
                    if (!device) return;
                    const index = Math.min(selected+1, project.routine.steps.length);
                    change(draft=>draft.routine.steps.splice(index,0,defaultDeviceCommand(device)));
                    setSelected(index);
                    setSelectedMarkerId(undefined);
                  }}>+ Device action</button>
                </div>
                <p className="muted">Device actions are inserted after the selected step, or at the start. <button className="text-button" onClick={()=>setTab('robot')}>Configure devices</button></p>
              </section>
              {selectedMarker && <section className="section">
                <div className="section-title"><h2>Device action on path</h2><button onClick={()=>{
                  change(draft=>{
                    for(const step of draft.routine.steps)if('x' in step)step.markers=step.markers?.filter(marker=>marker.id!==selectedMarker.marker.id);
                  });setSelectedMarkerId(undefined);
                }}>Delete path action</button></div>
                <div className="fields">
                  <label className="field">Attached move<select value={selectedMarker.stepIndex} onChange={event=>{
                    const index=Number(event.target.value);
                    change(draft=>movePathMarker(draft,selectedMarker.marker.id,index,selectedMarker.marker.progress));setSelected(index);
                  }}>{project.routine.steps.flatMap((step,index)=>'x' in step ? [<option key={index} value={index}>Move {index+1} · {step.type==='bezier'?'Bezier curve':step.type==='spline'?'Spline':'Straight move'}</option>] : [])}</select></label>
                  <NumberField label="Position along move (%)" value={selectedMarker.marker.progress*100}
                    onChange={value=>change(draft=>movePathMarker(draft,selectedMarker.marker.id,selectedMarker.stepIndex,value/100))}/>
                </div>
                <p className="muted">Drag the diamond along a path. Position is measured by distance along its attached move and follows curve edits.</p>
                <DeviceActionEditor key={selectedMarker.marker.id} project={project} step={{type:'device',...selectedMarker.marker}} trigger="path"
                  onChange={action=>change(draft=>{
                    const found=pathMarkers(draft).find(({marker})=>marker.id===selectedMarker.marker.id);
                    if(found)updatePathMarkerCommand(found.marker,action);
                  })}/>
              </section>}
              {step && !selectedMarker && (
                <section className="section">
                  <div className="section-title">
                    <h2>Edit step {selected + 1}</h2>
                    <button
                      onClick={() => {
                        change((draft) =>
                          draft.routine.steps.splice(selected, 1),
                        );
                        setSelected(-1);
                      }}
                    >
                      Delete
                    </button>
                  </div>
                  <div className="add-actions">
                    {([-1,1] as const).map(direction=><button key={direction}
                      disabled={selected+direction<0 || selected+direction>=project.routine.steps.length}
                      onClick={()=>{change(draft=>{
                        const [moving]=draft.routine.steps.splice(selected,1);
                        draft.routine.steps.splice(selected+direction,0,moving);
                      });setSelected(selected+direction);}}>{direction===-1?'Move earlier':'Move later'}</button>)}
                  </div>
                  {step.type==='device' && <DeviceActionEditor key={`${selected}-${step.deviceId}-${step.command}`} project={project} step={step}
                    onChange={next=>change(draft=>{draft.routine.steps[selected]=next;})}/>}
                  {step.type==='device' && <button disabled={!project.routine.steps.some(item=>'x' in item)} onClick={()=>{
                    setPlacingActionIndex(selected);setPlacingMarker(true);setAdding(false);
                  }}>Place on path instead</button>}
                  <div className="fields">
                    {(step.type === "line" || step.type === "spline" || step.type === "bezier") &&
                      (["x", "y"] as const).map((axis) => (
                        <NumberField
                          key={axis}
                          label={`Target ${axis.toUpperCase()} (${project.ui.distanceUnit})`}
                          value={distance(step[axis])}
                          onChange={(value) =>
                            change((draft) => {
                              const item = draft.routine.steps[selected];
                              if (
                                item.type === "line" ||
                                item.type === "spline" || item.type === "bezier"
                              )
                                moveRoutePoint(draft,selected,axis==='x'?storedDistance(value,project.ui.distanceUnit):item.x,axis==='y'?storedDistance(value,project.ui.distanceUnit):item.y);
                            })
                          }
                        />
                      ))}
                    {step.type === 'bezier' && <>
                      {(['control1','control2'] as const).flatMap((control,ci)=>(['x','y'] as const).map(axis=><NumberField key={control+axis} label={`Control ${ci+1} ${axis.toUpperCase()} (${project.ui.distanceUnit})`} value={distance(step[control][axis])} onChange={value=>change(draft=>{const item=draft.routine.steps[selected];if(item.type==='bezier')item[control][axis]=storedDistance(value,project.ui.distanceUnit);})}/>))}
                      <label className="field">Heading interpolation<select aria-label="Heading interpolation" value={step.headingMode} onChange={event=>change(draft=>{const item=draft.routine.steps[selected];if(item.type==='bezier'){item.headingMode=event.target.value as typeof item.headingMode;if(item.headingMode==='linear'&&item.endHeading===undefined)item.endHeading=draft.routine.start.heading;}})}><option value="constant">Constant</option><option value="linear">Linear</option><option value="tangent">Tangent</option></select></label>
                      {step.headingMode==='linear'&&<NumberField label={`End heading (${project.ui.angleUnit})`} value={angle(step.endHeading??0)} onChange={value=>change(draft=>{const item=draft.routine.steps[selected];if(item.type==='bezier')item.endHeading=storedAngle(value,project.ui.angleUnit);})}/>}
                      <button onClick={()=>change(draft=>smoothBezierJoin(draft,selected))}>Smooth join</button>
                    </>}
                    {step.type === "turn" && (
                      <NumberField
                        label={`Turn angle (${project.ui.angleUnit})`}
                        value={angle(step.angle)}
                        onChange={(value) =>
                          change((draft) => {
                            const item = draft.routine.steps[selected];
                            if (item.type === "turn")
                              item.angle = storedAngle(
                                value,
                                project.ui.angleUnit,
                              );
                          })
                        }
                      />
                    )}
                    {step.type === "wait" && (
                      <NumberField
                        label="Wait duration (s)"
                        value={step.seconds}
                        onChange={(value) =>
                          change((draft) => {
                            const item = draft.routine.steps[selected];
                            if (item.type === "wait") item.seconds = value;
                          })
                        }
                      />
                    )}
                    {step.type === "spline" &&
                      (["startTangent", "endTangent"] as const).map((key) => (
                        <NumberField
                          key={key}
                          label={`${key} (${project.ui.angleUnit})`}
                          value={angle(step[key])}
                          onChange={(value) =>
                            change((draft) => {
                              const item = draft.routine.steps[selected];
                              if (item.type === "spline")
                                item[key] = storedAngle(
                                  value,
                                  project.ui.angleUnit,
                                );
                            })
                          }
                        />
                      ))}
                  </div>
                  {step.type === "turn" && (
                    <p className="muted">
                      Positive turns counterclockwise. Angles beyond 360° retain
                      the full turn.
                    </p>
                  )}
                </section>
              )}
              <details className="section">
                <summary>Field & display</summary>
                <label className="field">Field map<select aria-label="Field map" value={project.field.layout??'grid'} onChange={event=>change(draft=>{draft.field.layout=event.target.value as 'grid'|'biobuzz-2026';if(draft.field.layout==='biobuzz-2026'){draft.field.width=144;draft.field.height=144;}})}><option value="biobuzz-2026">BIOBUZZ 2026–27 schematic</option><option value="grid">Plain grid</option></select></label>
                <div className="fields">
                  {(["width", "height", "grid"] as const).map((key) => (
                    <NumberField
                      key={key}
                      label={`Field ${key} (${project.ui.distanceUnit})`}
                      value={distance(project.field[key])}
                      onChange={(value) =>
                        change((draft) => {
                          draft.field[key] = storedDistance(
                            value,
                            project.ui.distanceUnit,
                          );
                        })
                      }
                    />
                  ))}
                  <label className="field">
                    Distance units
                    <select
                      value={project.ui.distanceUnit}
                      onChange={(event) =>
                        change((draft) => {
                          draft.ui.distanceUnit = event.target.value as
                            | "in"
                            | "mm";
                        })
                      }
                    >
                      <option value="in">Inches</option>
                      <option value="mm">Millimeters</option>
                    </select>
                  </label>
                  <label className="field">
                    Angle units
                    <select
                      value={project.ui.angleUnit}
                      onChange={(event) =>
                        change((draft) => {
                          draft.ui.angleUnit = event.target.value as
                            | "deg"
                            | "rad";
                        })
                      }
                    >
                      <option value="deg">Degrees</option>
                      <option value="rad">Radians</option>
                    </select>
                  </label>
                </div>
              </details>
            </>
          )}
        </aside>
        <section className="workspace">
          <div className="workspace-heading">
            <div>
              <h1>Field preview</h1>
              <p className="muted">Centered origin · +X right · +Y up</p>
            </div>
            <div className="field-tools"><button disabled={!devices.length || !project.routine.steps.some(step=>'x' in step)}
              className={placingMarker?'active':''} onClick={()=>{setPlacingMarker(!placingMarker);setPlacingActionIndex(undefined);setAdding(false);}}>
              {placingMarker?'Click path to place action':'Place device action'}
            </button><button
              className={adding ? "active" : ""}
              onClick={() => {setAdding(!adding);setPlacingMarker(false);setPlacingActionIndex(undefined);}}
            >
              {adding ? "Click field to place endpoint" : "Place line on field"}
            </button></div>
          </div>
          <Field
            project={project}
            result={currentResult}
            pose={pose}
            selected={selectedMarker?.stepIndex ?? selected}
            onSelect={selectStep}
            selectedMarker={selectedMarker ? {stepIndex:selectedMarker.stepIndex,markerId:selectedMarker.marker.id} : undefined}
            placingMarker={placingMarker}
            onMarkerSelect={(stepIndex,markerId)=>{setSelected(stepIndex);setSelectedMarkerId(markerId);}}
            onMarkerPlace={placeMarker}
            onMarkerMove={(_from,markerId,to,progress)=>{change(draft=>movePathMarker(draft,markerId,to,progress));setSelected(to);setSelectedMarkerId(markerId);}}
            onMarkerCancel={()=>{setPlacingMarker(false);setPlacingActionIndex(undefined);}}
            adding={adding}
            onAdd={(x, y) => {
              add({
                type: "line",
                x: Math.round(x * 100) / 100,
                y: Math.round(y * 100) / 100,
              });
              setAdding(false);
            }}
            onMove={(index,x,y)=>change(draft=>moveRoutePoint(draft,index,x,y))}
            onControlMove={(index,control,x,y)=>change(draft=>{const item=draft.routine.steps[index];if(item.type==='bezier')item[control]={x,y};})}
          />
          <div className="canvas-caption">
            <span>{isPedro ? 'Drag endpoints or square C1/C2 curve handles' : 'Drag a point to edit its position'}</span>
            <span>Calibration {isPedro ? pedroCalibrationStatus(project) : calibrationStatus(project)}</span>
          </div>
          {project.field.layout === 'biobuzz-2026' && <p className="muted">BIOBUZZ schematic · Review clearance on the physical field. No automatic obstacle avoidance.</p>}
          <div className="playback">
            <button
              className="play-button"
              disabled={!currentResult || currentResult.duration === 0}
              onClick={() => {
                if (time >= currentResult!.duration) setTime(0);
                setPlaying(!playing);
              }}
            >
              {playing ? "Pause" : "Play"}
            </button>
            <input
              // A revision temporarily clears max while compiling. Remount so native
              // range clamping cannot leave React's change tracker at the old value.
              key={revision}
              aria-label="Playback timeline"
              type="range"
              min="0"
              max={currentResult?.duration ?? 0}
              step="any"
              value={time}
              disabled={!currentResult}
              onChange={(event) => {
                setPlaying(false);
                const next = Number(event.target.value);
                const end = currentResult?.duration ?? 0;
                // Range controls round decimal values, even with step="any".
                // Preserve the exact endpoint so final commands and cleanup are visible.
                setTime(Math.abs(next - end) <= 1e-12 * Math.max(1, end) ? end : next);
              }}
            />
            <span className="time">
              {time.toFixed(2)} / {(currentResult?.duration ?? 0).toFixed(2)} s
            </span>
          </div>
          <div className="trajectory-status" role="status">
            <span
              className={currentResult ? "status-dot ready" : "status-dot"}
            />
            <div>
              <strong>
                {currentResult
                  ? previewLabel
                  : "Geometric preview"}
              </strong>
              <small>
                {currentResult
                  ? (browserOnly ? "Estimated timing · use the local app for library-generated preview" : isPedro ? "Estimated playback timing · Pedro controls motion on the robot" : "Commanded timing · physical tracking requires robot testing")
                  : status}
              </small>
            </div>
            <span className="pose-readout">
              X {distance(pose.x).toFixed(1)} · Y {distance(pose.y).toFixed(1)}{" "}
              · {angle(pose.heading).toFixed(1)} {project.ui.angleUnit}
            </span>
          </div>
          <DevicePreview project={project} result={currentResult} time={time}/>
        </section>
      </main>
      <footer>
        {message && (
          <div className="notice" role="status">
            {message}
            <button onClick={() => setMessage("")} aria-label="Dismiss message">
              ×
            </button>
          </div>
        )}
        {issues.length > 0 && (
          <details className="validation" open={errors.length > 0}>
            <summary>
              {errors.length
                ? `${errors.length} issue${errors.length === 1 ? "" : "s"} to resolve before export`
                : "Configuration and path notes"}{" "}
              · {issues.length} message{issues.length === 1 ? "" : "s"}
            </summary>
            <ul>
              {issues.map((issue, index) => (
                <li
                  key={index}
                  className={issue.severity === "error" ? "error" : "warning"}
                >
                  <strong>{issue.path}</strong> — {issue.message}
                </li>
              ))}
            </ul>
          </details>
        )}
      </footer>
    </div>
  );
}
createRoot(document.getElementById("root")!).render(<App />);
