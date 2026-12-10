import React, { useEffect, useMemo, useRef, useState } from "react";
import { createRoot } from "react-dom/client";
import { zipSync, strToU8, type Zippable } from "fflate";
import {
  pedroExampleProject,
  withPedroAssumptions,
  pedroCalibrationStatus,
  parseProject,
  validateProject,
  projectHash,
  calibrationStatus,
  ProjectFormatError,
  type Issue,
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
import { RobotInspector, type RobotFocus } from "./RobotInspector.tsx";
import { Field } from "./Field.tsx";
import { actionTargets, defaultDeviceCommand } from "../../../packages/project/devices.ts";
import { createPathMarker, movePathMarker, pathMarkers, updatePathMarkerCommand } from "../../../packages/project/markers.ts";
import { MoveTimingEditor } from './MoveTimingEditor.tsx';
import { DeviceActionEditor, deviceActionSummary } from "./DeviceActionEditor.tsx";
import { DevicePreview } from "./DevicePreview.tsx";
import { pedroProgramName } from "../../../packages/export-pedro/naming.ts";
import { pedroRouteCompatibility } from "../../../packages/export-pedro/profile.ts";
import { usePedroSetupProfile } from "./PedroSetupProfile.tsx";
import { useProgramTitles } from "./programTitles.ts";
import { browserOnly, exportProject, loadServerProject, previewProject } from "./services.ts";
import { MAX_PROJECT_BYTES, projectFile, readDraft, saveDraft, type DraftState } from "./drafts.ts";
import { NumberInput, SelectInput } from "./fields.tsx";
import { ProblemsPanel } from "./ProblemsPanel.tsx";
import {
  CountBadge, describeIssue, errorText, IssueCallout, IssueContext, revealPath, sortIssues,
  type DescribedIssue, type RobotSection,
} from "./issues.tsx";
import "./style.css";

const draftKey = `ftc-autonomous-planner:draft:v1:${import.meta.env.BASE_URL}`;

type NoticeKind = "success" | "error" | "info";
interface Notice { text: string; kind: NoticeKind; details?: string[]; id: number }

function download(name: string, content: BlobPart, type: string) {
  const url = URL.createObjectURL(new Blob([content], { type }));
  const link = document.createElement("a");
  link.href = url;
  link.download = name;
  link.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

const STEP_ICONS: Record<Step["type"], string> = { line: "↗", turn: "↺", wait: "◷", device: "⚙", bezier: "∿", spline: "∿" };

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
  const programs = useProgramTitles();
  const setup = usePedroSetupProfile();
  const programName = isPedro ? pedroProgramName(project.name, programs.titles) : undefined;
  const setupIssues = useMemo(() => isPedro ? pedroRouteCompatibility(project, setup.profile) : [], [isPedro, project, setup.profile]);
  const devices = actionTargets(project);
  const previewLabel = browserOnly ? "Browser path preview" : isPedro ? "Pedro path preview" : "Road Runner trajectory preview";
  const draftBaseline = useRef(startupDraft.raw);
  const [draftPaused, setDraftPaused] = useState(!!startupDraft.problem);
  const [draftStatus, setDraftStatus] = useState(startupDraft.problem ?? (startupDraft.project ? 'Restored the draft saved in this browser.' : 'Drafts stay in this browser.'));
  const [storageInfoOpen, setStorageInfoOpen] = useState(false);
  const [tab, setTab] = useState<"route" | "robot">("route");
  const [robotSection, setRobotSection] = useState<RobotSection>("hardware");
  const [robotFocus, setRobotFocus] = useState<RobotFocus>();
  const [reveal, setReveal] = useState<{ path: string; nonce: number }>();
  const [problemsOpen, setProblemsOpen] = useState(false);
  const [selected, setSelected] = useState(-1);
  const [selectedMarkerId,setSelectedMarkerId]=useState<string>();
  const selectedMarker=pathMarkers(project).find(({marker})=>marker.id===selectedMarkerId);
  const [placingMarker,setPlacingMarker]=useState(false);
  const [placingActionIndex,setPlacingActionIndex]=useState<number>();
  const [result, setResult] = useState<CompilationResult>();
  const [status, setStatus] = useState("Compiling motion preview…");
  const [previewFailed, setPreviewFailed] = useState(false);
  const [notice, setNotice] = useState<Notice>();
  const [time, setTime] = useState(0);
  const [playing, setPlaying] = useState(false);
  const [adding, setAdding] = useState(false);
  const revision = projectHash(project);
  const generation = useRef(0);
  const loadInput = useRef<HTMLInputElement>(null);
  const currentResult =
    result?.projectRevision === revision ? result : undefined;
  const issues: Issue[] = [
    ...validateProject(project, "export"),
    ...(currentResult?.warnings ?? []).map(message => ({ severity: 'warning' as const, path: 'preview', message })),
  ];
  const described = sortIssues(issues.map(issue => describeIssue(issue, project)));
  const errors = issues.filter((issue) => issue.severity === "error");
  const issuesUnder = (prefix: string) => issues.filter(issue => issue.path === prefix || issue.path.startsWith(prefix + "."));
  const pose =
    poseAt(currentResult?.samples ?? [], time) ?? project.routine.start;

  const notify = (text: string, kind: NoticeKind = "info", details?: string[]) =>
    setNotice({ text, kind, details, id: Date.now() });
  const notifyError = (error: unknown, title?: string) => {
    if (error instanceof ProjectFormatError) {
      const list = error.issues.map(issue => {
        const where = describeIssue(issue, project);
        return `${where.location === issue.path ? issue.path : where.location}${where.setting ? ` · ${where.setting}` : ''}: ${issue.message}`;
      });
      notify(title ?? 'The project file is not valid.', 'error', list.slice(0, 6).concat(list.length > 6 ? [`…and ${list.length - 6} more`] : []));
    } else notify(title ? `${title} ${errorText(error)}` : errorText(error), 'error');
  };
  useEffect(() => {
    if (!notice || notice.kind === 'error') return;
    const timer = setTimeout(() => setNotice(current => current?.id === notice.id ? undefined : current), 7000);
    return () => clearTimeout(timer);
  }, [notice]);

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
  const fix = (issue: DescribedIssue) => {
    const target = issue.target;
    if (!target) return;
    const nonce = Date.now();
    if (target.tab) setTab(target.tab);
    if (target.tab === 'robot') {
      if (target.section) setRobotSection(target.section);
      setRobotFocus({ ...target, nonce });
    }
    if (target.tab === 'route' && target.step !== undefined) {
      setSelected(target.step);
      setSelectedMarkerId(target.markerId);
    }
    setReveal({ path: target.path, nonce });
    setProblemsOpen(false);
  };
  useEffect(() => {
    if (!reveal) return;
    const timer = setTimeout(() => revealPath(reveal.path), 80);
    return () => clearTimeout(timer);
  }, [reveal]);
  useEffect(() => {
    if (!issues.length) setProblemsOpen(false);
  }, [issues.length]);
  useEffect(() => {
    if (browserOnly) {
      if (startupDraft.project?.exportTarget === 'pedro-3.0') programs.remember(startupDraft.project.name);
      return;
    }
    let active = true;
    loadServerProject()
      .then((value) => {
        if (!active) return;
        setHistory({ past: [], present: value, future: [] });
        if (value.exportTarget === 'pedro-3.0') programs.remember(value.name);
      })
      .catch((error) => notifyError(error, 'The local project could not be opened.'));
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
      setDraftStatus(error instanceof DOMException ? 'Browser storage is full or unavailable. Use Save project to keep a file.' : errorText(error));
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
      setStatus(errorText(error));
      setPreviewFailed(true);
      return;
    }
    setStatus("Compiling motion preview…");
    setPreviewFailed(false);
    const timer = setTimeout(async () => {
      try {
        const value = await previewProject(project, controller.signal);
        if (token === generation.current && matchingResult(request, value)) {
          setResult(value);
          setStatus(previewLabel);
        }
      } catch (error) {
        if (!controller.signal.aborted && token === generation.current) {
          setStatus(errorText(error));
          setPreviewFailed(true);
        }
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
  const validForExport = () => {
    if (errors.length) {
      setProblemsOpen(true);
      notify(`Fix ${errors.length} error${errors.length === 1 ? '' : 's'} listed under Problems before exporting Java.`, 'error');
      return false;
    }
    return true;
  };

  const exportRoute = async () => {
    if (!validForExport()) return;
    if (setupIssues.length) {
      notify('Update the selected robot setup before exporting this route.', 'error', setupIssues);
      return;
    }
    try {
      const { exportPedroProgram } = await import("../../../packages/export-pedro/core.ts");
      const startDownload = () => {
        const file = exportPedroProgram(project, project.name, programs.knownTitles(), setup.profile);
        const conflict = programs.remember(project.name);
        if (conflict) throw new Error(conflict);
        download(file.filename, file.source, 'text/x-java-source;charset=utf-8');
        notify(file.filename + ' exported. Place it beside PlannedPedroAuto.java in TeamCode.', 'success');
      };
      if (navigator.locks) await navigator.locks.request(draftKey + ':program-export', startDownload);
      else startDownload();
    } catch (error) {
      notifyError(error, 'Route export failed.');
    }
  };

  const exportSetup = async () => {
    if (!validForExport()) return;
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
      if (isPedro) setup.rememberExport(project);
      notify(
        "Java bundle exported. See INTEGRATION.md for the pinned FTC template and tuning requirements.",
        "success",
      );
    } catch (error) {
      notifyError(error, 'Export failed.');
    }
  };
  const distance = (value: number) =>
    displayDistance(value, project.ui.distanceUnit);
  const angle = (value: number) => displayAngle(value, project.ui.angleUnit);
  const step = project.routine.steps[selected];
  const robotIssues = described.filter(issue => ['Hardware', 'Mechanisms', 'Drivetrain', 'Localization', 'Tuning'].includes(issue.area));
  const routeIssues = described.filter(issue => issue.area === 'Route' || issue.area === 'Field');
  const deviceLabel = (id: string) => devices.find(device=>device.id===id)?.label ?? 'Missing device';
  const markerIndex = selectedMarker ? (() => { const s = project.routine.steps[selectedMarker.stepIndex]; return 'x' in s ? (s.markers ?? []).indexOf(selectedMarker.marker) : -1; })() : -1;
  const previewState = currentResult ? 'ready' : previewFailed ? 'failed' : 'pending';
  return (
    <IssueContext.Provider value={issues}>
    <div className="app">
      <header>
        <div className="brand">
          <span className="brand-mark" aria-hidden="true">↗</span>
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
                if (isPedro) programs.remember(project.name);
                notify('Project file download started. Open project restores this file on any device.', 'success');
              } catch (error) { notifyError(error, 'The project could not be saved.'); }
            }}
          >
            Save project
          </button>
          {isPedro && <button onClick={exportSetup} aria-disabled={errors.length > 0}
            title="Download the shared Java runtime, hardware configuration and setup guide">
            Export full robot setup
          </button>}
          <div className="primary-export">
            <button className="primary"
              aria-disabled={errors.length > 0 || !!programName?.error || setupIssues.length > 0}
              aria-describedby={isPedro ? 'pedro-export-details' : undefined}
              onClick={isPedro ? exportRoute : exportSetup}>
              {isPedro ? 'Export Pedro route (.java)' : 'Export Java ↗'}
            </button>
          </div>
        </div>
      </header>
      <input
        ref={loadInput}
        type="file"
        accept=".json"
        hidden
        aria-label="Load project file"
        onChange={async (event) => {
          const file = event.target.files?.[0];
          try {
            if (file) {
              if (file.size > MAX_PROJECT_BYTES) throw new Error('Choose a project file smaller than 20 MB.');
              const loaded = parseProject(await file.text());
              projectFile(loaded);
              replace(loaded);
              if (loaded.exportTarget === 'pedro-3.0') programs.remember(loaded.name);
              notify(`Loaded ${file.name}`, 'success');
            }
          } catch (error) {
            notifyError(error, `Couldn’t open ${file?.name ?? 'the file'}.`);
          }
          event.target.value = "";
        }}
      />
      <div className="project-bar">
        <div className="program-title">
          {isPedro && <label className="program-title-label" htmlFor="project-title">Program title</label>}
          <input
            id="project-title" className="project-name"
            aria-label={isPedro ? "Program title" : "Project name"}
            data-path="name"
            aria-invalid={!!programName?.error || issues.some(issue => issue.path === 'name') || undefined}
            placeholder={isPedro ? "Enter the autonomous menu title" : "Name this project"}
            value={project.name}
            onChange={(event) =>
              change((draft) => {
                draft.name = event.target.value;
              })
            }
          />
          {programName?.filename && programName.className !== project.name &&
            <span className="export-filename" title="Java file downloaded by Export Pedro route">exports <code>{programName.filename}</code></span>}
        </div>
        <span className="project-meta">
          <span className="chip">Mecanum</span>
          <span className="chip">{project.robot.localization.type === "drive-encoders" ? "Drive encoders + IMU" : "Tracking wheels + IMU"}</span>
          <span className="chip accent">{isPedro ? "Pedro 3.0.2" : "Road Runner 1.0.1"}</span>
        </span>
        {browserOnly && <button type="button" className={`storage-chip${draftPaused ? ' paused' : ''}`} aria-expanded={storageInfoOpen}
          title="About browser drafts" onClick={() => setStorageInfoOpen(!storageInfoOpen)}>
          <span className="status-dot" aria-hidden="true" /><span>{draftPaused ? 'Draft paused' : draftStatus}</span>
        </button>}
        <div className="history">
          <button disabled={!history.past.length} onClick={undo} title="Undo (⌘/Ctrl+Z)">
            Undo
          </button>
          <button disabled={!history.future.length} onClick={redo} title="Redo (⌘/Ctrl+Shift+Z)">
            Redo
          </button>
        </div>
      </div>
      {isPedro && <div id="pedro-export-details" className="route-export-details" aria-live="polite">
        {programName?.error && <p className="route-export-problem">{programName.error}</p>}
        {setupIssues.length > 0 && <>
          <ul className="route-export-problem">{setupIssues.map(message => <li key={message}>{message}</li>)}</ul>
          <button className="text-button" onClick={() => {
            setTab('robot'); setRobotSection('hardware');
            setReveal({path: 'pedroSetup', nonce: Date.now()});
          }}>Review robot setup</button>
        </>}
      </div>}
      {browserOnly && (storageInfoOpen || draftPaused) && <div className={`browser-storage${draftPaused ? ' paused' : ''}`} role="status">
        <div><strong>{draftStatus}</strong><p>Use <b>Save project</b> for a backup or to move between devices. Files are opened and exported on your device; project data is not uploaded. Clearing browser data removes the draft.</p></div>
        {draftPaused && <div className="storage-actions">
          <button onClick={() => {
            try {
              const raw = window.localStorage.getItem(draftKey);
              if (raw === null) notify('There is no saved browser draft to download.', 'info');
              else download('saved-draft.ftcplan.json', raw, 'application/json');
            } catch { notify('Browser storage is unavailable. Save project downloads the current project.', 'error'); }
          }}>Download saved draft</button>
          <button onClick={() => {
            try {
              const current = window.localStorage.getItem(draftKey);
              draftBaseline.current = saveDraft(window.localStorage, draftKey, project, current);
              setDraftPaused(false);
              setDraftStatus('Draft saved in this browser.');
            } catch { notify('The browser draft could not be saved. Use Save project to keep a file.', 'error'); }
          }}>Use current project as draft</button>
        </div>}
      </div>}
      <main className={tab === 'robot' ? 'robot-mode' : undefined}>
        <aside className="panel inspector">
          <nav aria-label="Editor sections">
            <button
              className={tab === "route" ? "active" : ""}
              aria-pressed={tab === "route"}
              aria-label="Autonomous route"
              onClick={() => setTab("route")}
            >
              Autonomous route<CountBadge issues={routeIssues} label="Route" />
            </button>
            <button
              className={tab === "robot" ? "active" : ""}
              aria-pressed={tab === "robot"}
              aria-label="Robot inspector"
              onClick={() => setTab("robot")}
            >
              Robot inspector<CountBadge issues={robotIssues} label="Robot" />
            </button>
          </nav>
          {tab === "robot" ? (
            <RobotInspector project={project} pedroSetup={setup} onChange={change} section={robotSection} onSectionChange={setRobotSection}
              focus={robotFocus} onNotify={notify} />
          ) : (
            <>
              <section className="section">
                <SelectInput label="Motion library" value={project.exportTarget} onChange={value=>{
                  const target = value as Project['exportTarget'];
                  change(draft=>{draft.exportTarget=target;if(target==='pedro-3.0'&&!draft.pedroCalibration)draft.pedroCalibration=withPedroAssumptions(draft).pedroCalibration;});
                  if(target==='pedro-3.0')notify('Pedro uses its own tuning. Review the example values under Robot inspector → Tuning. Legacy spline tangents convert to cubic Bezier handles.', 'info');
                }}><option value="pedro-3.0">Pedro 3.0.2</option><option value="roadrunner-1.0">Road Runner 1.0.1</option></SelectInput>
              </section>
              <section className="section">
                <div className="section-title">
                  <h2>Starting pose</h2>
                  <button
                    className={`text-button${selected === -1 ? ' active' : ''}`}
                    onClick={() => selectStep(-1)}
                    title="Highlight the start point on the field"
                  >
                    {selected === -1 ? 'Selected' : 'Select'}
                  </button>
                </div>
                <IssueCallout paths={['routine.start']} />
                <div className="fields three">
                  <NumberInput
                    decimals={4}
                    label={`Start X (${project.ui.distanceUnit})`}
                    value={distance(project.routine.start.x)}
                    onChange={(value) =>
                      change((draft) => {
                        moveRoutePoint(draft, -1, storedDistance(value, project.ui.distanceUnit), draft.routine.start.y);
                      })
                    }
                  />
                  <NumberInput
                    decimals={4}
                    label={`Start Y (${project.ui.distanceUnit})`}
                    value={distance(project.routine.start.y)}
                    onChange={(value) =>
                      change((draft) => {
                        moveRoutePoint(draft, -1, draft.routine.start.x, storedDistance(value, project.ui.distanceUnit));
                      })
                    }
                  />
                  <NumberInput
                    decimals={4}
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
                <div className="section-title">
                  <h2>Sequence <span className="count">{project.routine.steps.length}</span></h2>
                </div>
                {!project.routine.steps.length && <p className="empty-state">No steps yet. Add a move below or click <b>Place line on field</b>.</p>}
                <div className="step-list">
                  {project.routine.steps.map((item, index) => {
                    const stepIssues = issuesUnder(`routine.steps.${index}`).filter(issue => !issue.path.includes('.markers.'));
                    const state = stepIssues.some(issue => issue.severity === 'error') ? ' has-error' : stepIssues.length ? ' has-warning' : '';
                    return (<React.Fragment key={index}>
                    <button
                      className={`step ${selected === index && !selectedMarkerId ? "selected" : ""}${state}`}
                      onClick={() => selectStep(index)}
                    >
                      <span className="step-symbol" aria-hidden="true">{STEP_ICONS[item.type]}</span>
                      <span className="step-text">
                        {item.type === "line"
                          ? "Straight move"
                          : item.type === "turn"
                            ? "Turn in place"
                            : item.type === "wait"
                              ? "Wait"
                              : item.type === 'device' ? `Device: ${deviceLabel(item.deviceId)}` : item.type === "bezier" ? "Bezier curve" : "Spline"}
                        <small>
                          {item.type === "line" || item.type === "spline" || item.type === "bezier"
                            ? `${distance(item.x).toFixed(1)}, ${distance(item.y).toFixed(1)} ${project.ui.distanceUnit}`
                            : item.type === "turn"
                              ? `${angle(item.angle).toFixed(1)} ${project.ui.angleUnit}`
                              : item.type === 'device' ? deviceActionSummary(item, devices.some(device => device.id === item.deviceId && device.kind === 'group')) : `${item.seconds} s`}
                          {'x' in item && item.timing && (item.timing.mode === 'duration'
                            ? ` · ${item.timing.seconds} s target`
                            : ` · ${Number(distance(item.timing.speed).toFixed(2))} ${project.ui.distanceUnit}/s`)}
                        </small>
                      </span>
                      <CountBadge issues={stepIssues} label={`Step ${index + 1}`} />
                      <span className="step-index">{index + 1}</span>
                    </button>
                    {'x' in item && [...(item.markers ?? [])].sort((a,b)=>a.progress-b.progress).map(marker=>{
                      const markerIssues = issuesUnder(`routine.steps.${index}.markers.${(item.markers ?? []).indexOf(marker)}`);
                      return <button
                      key={marker.id} className={`path-marker-step ${selectedMarkerId===marker.id?'selected':''}${markerIssues.some(issue=>issue.severity==='error') ? ' has-error' : markerIssues.length ? ' has-warning' : ''}`}
                      aria-label={`Path action: ${deviceLabel(marker.deviceId)} at ${Number((marker.progress*100).toFixed(1))}% of move ${index+1}`}
                      onClick={()=>{setSelected(index);setSelectedMarkerId(marker.id);}}>
                      <span>◈ {deviceLabel(marker.deviceId)}</span>
                      <small>{Number((marker.progress*100).toFixed(1))}% · {deviceActionSummary({type:'device',...marker}, devices.some(device => device.id === marker.deviceId && device.kind === 'group'))}</small>
                      <CountBadge issues={markerIssues} />
                    </button>;})}
                  </React.Fragment>);})}
                </div>
                <div className="add-actions" role="group" aria-label="Add a step">
                  {isPedro && <button title="Add a cubic Bezier curve from the end of the route" onClick={()=>{
                    const end=positionAtEnd();
                    const relative=(forward:number,left:number)=>({x:end.x+forward*Math.cos(end.heading)-left*Math.sin(end.heading),y:end.y+forward*Math.sin(end.heading)+left*Math.cos(end.heading)});
                    add({type:'bezier',...relative(36,24),control1:relative(12,0),control2:relative(24,24),headingMode:'constant'});
                    setHistory(state=>{const present=structuredClone(state.present);smoothBezierJoin(present,present.routine.steps.length-1);return {...state,present};});
                  }}>+ Bezier</button>}
                  <button
                    title="Add a 24-inch straight move ahead of the route end"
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
                    title="Add a 90° turn in place"
                    onClick={() => add({ type: "turn", angle: Math.PI / 2 })}
                  >
                    + Turn
                  </button>
                  <button title="Add a one-second pause" onClick={() => add({ type: "wait", seconds: 1 })}>
                    + Wait
                  </button>
                  <button className="device-step-button" disabled={!devices.length} title={devices.length ? 'Insert a mechanism command after the selected step' : 'Add a mechanism under Robot inspector → Hardware first'} onClick={()=>{
                    const device = devices.find(device=>device.enabled) ?? devices[0];
                    if (!device) return;
                    const index = Math.min(selected+1, project.routine.steps.length);
                    change(draft=>draft.routine.steps.splice(index,0,defaultDeviceCommand(device)));
                    setSelected(index);
                    setSelectedMarkerId(undefined);
                  }}>+ Device action</button>
                </div>
                <p className="muted">{devices.length ? 'Device actions are inserted after the selected step, or at the start.' : 'No mechanisms yet — add an intake, flywheel or servo to schedule device actions.'} <button className="text-button inline" onClick={()=>{setTab('robot');setRobotSection('hardware');}}>{devices.length ? 'Manage devices' : 'Add a mechanism'}</button></p>
              </section>
              {selectedMarker && <section className="section editor-section">
                <div className="section-title"><h2>Device action on path</h2><button className="danger-text" onClick={()=>{
                  change(draft=>{
                    for(const step of draft.routine.steps)if('x' in step)step.markers=step.markers?.filter(marker=>marker.id!==selectedMarker.marker.id);
                  });setSelectedMarkerId(undefined);
                }}>Delete path action</button></div>
                <div className="fields">
                  <SelectInput label="Attached move" value={selectedMarker.stepIndex} onChange={value=>{
                    const index=Number(value);
                    change(draft=>movePathMarker(draft,selectedMarker.marker.id,index,selectedMarker.marker.progress));setSelected(index);
                  }}>{project.routine.steps.flatMap((step,index)=>'x' in step ? [<option key={index} value={index}>Move {index+1} · {step.type==='bezier'?'Bezier curve':step.type==='spline'?'Spline':'Straight move'}</option>] : [])}</SelectInput>
                  <NumberInput decimals={4} label="Position along move (%)" value={selectedMarker.marker.progress*100}
                    path={markerIndex >= 0 ? `routine.steps.${selectedMarker.stepIndex}.markers.${markerIndex}.progress` : undefined}
                    onChange={value=>change(draft=>movePathMarker(draft,selectedMarker.marker.id,selectedMarker.stepIndex,value/100))}/>
                </div>
                <p className="muted">Drag the diamond along a path. Position is measured by distance along its attached move and follows curve edits.</p>
                <DeviceActionEditor key={selectedMarker.marker.id} project={project} step={{type:'device',...selectedMarker.marker}} trigger="path"
                  path={markerIndex >= 0 ? `routine.steps.${selectedMarker.stepIndex}.markers.${markerIndex}` : undefined}
                  onChange={action=>change(draft=>{
                    const found=pathMarkers(draft).find(({marker})=>marker.id===selectedMarker.marker.id);
                    if(found)updatePathMarkerCommand(found.marker,action);
                  })}/>
              </section>}
              {step && !selectedMarker && (
                <section className="section editor-section">
                  <div className="section-title">
                    <h2>Edit step {selected + 1}</h2>
                    <button
                      className="danger-text"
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
                  <IssueCallout paths={[`routine.steps.${selected}`]} />
                  <div className="add-actions reorder">
                    {([-1,1] as const).map(direction=><button key={direction}
                      disabled={selected+direction<0 || selected+direction>=project.routine.steps.length}
                      onClick={()=>{change(draft=>{
                        const [moving]=draft.routine.steps.splice(selected,1);
                        draft.routine.steps.splice(selected+direction,0,moving);
                      });setSelected(selected+direction);}}>{direction===-1?'Move earlier':'Move later'}</button>)}
                  </div>
                  {step.type==='device' && <DeviceActionEditor key={`${selected}-${step.deviceId}-${step.command}`} project={project} step={step}
                    path={`routine.steps.${selected}`}
                    onChange={next=>change(draft=>{draft.routine.steps[selected]=next;})}/>}
                  {step.type==='device' && <button disabled={!project.routine.steps.some(item=>'x' in item)} onClick={()=>{
                    setPlacingActionIndex(selected);setPlacingMarker(true);setAdding(false);
                  }}>Place on path instead</button>}
                  <div className="fields">
                    {(step.type === "line" || step.type === "spline" || step.type === "bezier") &&
                      (["x", "y"] as const).map((axis) => (
                        <NumberInput
                          decimals={4}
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
                      {(['control1','control2'] as const).flatMap((control,ci)=>(['x','y'] as const).map(axis=><NumberInput decimals={4} key={control+axis} path={axis==='x' ? `routine.steps.${selected}.${control}` : undefined} label={`Control ${ci+1} ${axis.toUpperCase()} (${project.ui.distanceUnit})`} value={distance(step[control][axis])} onChange={value=>change(draft=>{const item=draft.routine.steps[selected];if(item.type==='bezier')item[control][axis]=storedDistance(value,project.ui.distanceUnit);})}/>))}
                      <SelectInput label="Heading interpolation" value={step.headingMode} onChange={value=>change(draft=>{const item=draft.routine.steps[selected];if(item.type==='bezier'){item.headingMode=value as typeof item.headingMode;if(item.headingMode==='linear'&&item.endHeading===undefined)item.endHeading=draft.routine.start.heading;}})}
                        hint={step.headingMode==='constant'?'Keeps the starting heading':step.headingMode==='linear'?'Rotates evenly to the end heading':'Faces along the curve'}><option value="constant">Constant</option><option value="linear">Linear</option><option value="tangent">Tangent</option></SelectInput>
                      {step.headingMode==='linear'&&<NumberInput decimals={4} label={`End heading (${project.ui.angleUnit})`} path={`routine.steps.${selected}.endHeading`} value={angle(step.endHeading??0)} onChange={value=>change(draft=>{const item=draft.routine.steps[selected];if(item.type==='bezier')item.endHeading=storedAngle(value,project.ui.angleUnit);})}/>}
                    </>}
                    {step.type === "turn" && (
                      <NumberInput
                        decimals={4}
                        label={`Turn angle (${project.ui.angleUnit})`}
                        path={`routine.steps.${selected}.angle`}
                        hint="Positive turns counterclockwise. Angles beyond 360° keep the full turn."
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
                      <NumberInput
                        decimals={4}
                        label="Wait duration (s)"
                        path={`routine.steps.${selected}.seconds`}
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
                        <NumberInput
                          decimals={4}
                          key={key}
                          label={`${key === 'startTangent' ? 'Start tangent' : 'End tangent'} (${project.ui.angleUnit})`}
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
                  {step.type === 'bezier' && <div className="inline-action">
                    <button onClick={()=>change(draft=>smoothBezierJoin(draft,selected))} title="Align this curve’s first handle with the preceding move">Smooth join</button>
                    <span className="muted">Aligns C1 with the preceding move’s ending direction.</span>
                  </div>}
                  {'x' in step && <MoveTimingEditor project={project} index={selected} change={change} />}
                </section>
              )}
              <details className="section" data-path="field">
                <summary>Field & display <CountBadge issues={issuesUnder('field')} /></summary>
                <IssueCallout paths={['field']} />
                <SelectInput label="Field map" value={project.field.layout??'grid'} onChange={value=>change(draft=>{draft.field.layout=value as 'grid'|'biobuzz-2026';if(draft.field.layout==='biobuzz-2026'){draft.field.width=144;draft.field.height=144;}})}><option value="biobuzz-2026">BIOBUZZ 2026–27 schematic</option><option value="grid">Plain grid</option></SelectInput>
                <div className="fields">
                  {(["width", "height", "grid"] as const).map((key) => (
                    <NumberInput
                      decimals={4}
                      key={key}
                      label={`Field ${key} (${project.ui.distanceUnit})`}
                      path={`field.${key}`}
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
                  <SelectInput label="Distance units" value={project.ui.distanceUnit} onChange={value =>
                    change((draft) => { draft.ui.distanceUnit = value as "in" | "mm"; })}>
                    <option value="in">Inches</option>
                    <option value="mm">Millimeters</option>
                  </SelectInput>
                  <SelectInput label="Angle units" value={project.ui.angleUnit} onChange={value =>
                    change((draft) => { draft.ui.angleUnit = value as "deg" | "rad"; })}>
                    <option value="deg">Degrees</option>
                    <option value="rad">Radians</option>
                  </SelectInput>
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
              title={!devices.length ? 'Add a mechanism under Robot inspector → Hardware first' : !project.routine.steps.some(step=>'x' in step) ? 'Add a move first' : 'Click a path to run a mechanism while driving'}
              className={placingMarker?'active':''} onClick={()=>{setPlacingMarker(!placingMarker);setPlacingActionIndex(undefined);setAdding(false);}}>
              {placingMarker?'Click path to place action':'Place device action'}
            </button><button
              className={adding ? "active" : ""}
              onClick={() => {setAdding(!adding);setPlacingMarker(false);setPlacingActionIndex(undefined);}}
            >
              {adding ? "Click field to place endpoint" : "Place line on field"}
            </button></div>
          </div>
          {(adding || placingMarker) && <p className="mode-banner" role="status">
            {adding ? 'Click anywhere on the field to add a straight move ending there.' : 'Click a path to attach a device action at that point.'}
            <button className="text-button" onClick={()=>{setAdding(false);setPlacingMarker(false);setPlacingActionIndex(undefined);}}>Cancel (Esc)</button>
          </p>}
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
            <button type="button" className={`text-button calibration-link ${isPedro ? pedroCalibrationStatus(project) : calibrationStatus(project)}`}
              onClick={()=>{setTab('robot');setRobotSection('tuning');}} title="Open tuning">
              Calibration {isPedro ? pedroCalibrationStatus(project) : calibrationStatus(project)}
            </button>
          </div>
          {project.field.layout === 'biobuzz-2026' && <p className="muted field-note">BIOBUZZ schematic · Review clearance on the physical field. No automatic obstacle avoidance.</p>}
          <div className="transport">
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
            <div className={`trajectory-status ${previewState}`} role="status">
              <span className={`status-dot ${previewState}`} aria-hidden="true" />
              <div>
                <strong>
                  <span>{currentResult
                    ? previewLabel
                    : "Geometric preview"}</span>
                  {previewState === 'failed' && <span className="status-tag">Preview unavailable</span>}
                </strong>
                {previewState === 'failed' && errors.length > 0 ? <>
                  <small className="status-help">
                    The preview can’t compile while there {errors.length === 1 ? 'is 1 error' : `are ${errors.length} errors`}. Fix {errors.length === 1 ? 'it' : 'them'} under <button className="text-button inline" onClick={()=>setProblemsOpen(true)}>Problems</button>; the dashed path stays editable and saving still works.
                  </small>
                  <details className="status-details"><summary>Details</summary><small>{status}</small></details>
                </> : <small>
                  {currentResult
                    ? (browserOnly ? "Estimated timing · use the local app for library-generated preview" : isPedro ? "Estimated playback timing · Pedro controls motion on the robot" : "Commanded timing · physical tracking requires robot testing")
                    : status}
                </small>}
                {previewState === 'failed' && errors.length === 0 && <small className="status-help">
                  The dashed path is still editable, and saving and export still work.
                </small>}
              </div>
              <span className="pose-readout">
                X {distance(pose.x).toFixed(1)} · Y {distance(pose.y).toFixed(1)}{" "}
                · {angle(pose.heading).toFixed(1)} {project.ui.angleUnit}
              </span>
            </div>
          </div>
          <DevicePreview project={project} result={currentResult} time={time}/>
        </section>
      </main>
      {notice && (
        <div className={`notice ${notice.kind}`} role={notice.kind === 'error' ? 'alert' : 'status'} key={notice.id}>
          <span className="notice-icon" aria-hidden="true">{notice.kind === 'error' ? '!' : notice.kind === 'success' ? '✓' : 'i'}</span>
          <div className="notice-body">
            <span>{notice.text}</span>
            {notice.details && <ul>{notice.details.map((line, index) => <li key={index}>{line}</li>)}</ul>}
          </div>
          <button onClick={() => setNotice(undefined)} aria-label="Dismiss message">
            ×
          </button>
        </div>
      )}
      <ProblemsPanel issues={described} open={problemsOpen} onToggle={setProblemsOpen} onFix={fix} />
    </div>
    </IssueContext.Provider>
  );
}
createRoot(document.getElementById("root")!).render(<App />);
