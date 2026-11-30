import { useEffect, useMemo, useRef, useState, type PointerEvent } from "react";
import type { Project, Pose, Point } from "../../../packages/project/index.ts";
import {
  bodyToField,
  chassisToBody,
  footprint,
} from "../../../packages/geometry/index.ts";
import { BIOBUZZ_FIELD } from "../../../packages/geometry/field.ts";
import { moveRoutePoint } from "../../../packages/geometry/curves.ts";
import { markerPaths, nearestPathPoint, pathMarkerPosition, type PathLocation } from "../../../packages/geometry/markers.ts";
import { actionTargets } from "../../../packages/project/devices.ts";
import { pathMarkers } from "../../../packages/project/markers.ts";
import type { CompilationResult } from "../../../packages/planning/index.ts";

type Control = "control1" | "control2";
type Drag = Point & { index: number; control?: Control };
type MarkerDrag = {
  fromStepIndex: number;
  markerId: string;
  originalProgress: number;
  target: PathLocation;
  pointerStart: Point;
  grabOffset: Point;
  moved: boolean;
};
type Props = {
  project: Project;
  result?: CompilationResult;
  pose: Pose;
  selected: number;
  onSelect: (index: number) => void;
  onMove: (index: number, x: number, y: number) => void;
  onControlMove?: (index: number, control: Control, x: number, y: number) => void;
  onAdd: (x: number, y: number) => void;
  adding: boolean;
  selectedMarker?: { stepIndex: number; markerId: string };
  placingMarker?: boolean;
  onMarkerSelect?: (stepIndex: number, markerId: string) => void;
  onMarkerPlace?: (stepIndex: number, progress: number) => void;
  onMarkerMove?: (fromStepIndex: number, markerId: string, toStepIndex: number, progress: number) => void;
  onMarkerCancel?: () => void;
};

function drawBiobuzz(
  context: CanvasRenderingContext2D,
  screen: (x: number, y: number) => Point,
  scale: number,
) {
  const alliance = { red: "#ed7885", blue: "#7eaaff" };
  const rectangle = (shape: Point & { width: number; height: number }, color: string, fill: boolean) => {
    const p = screen(shape.x - shape.width / 2, shape.y + shape.height / 2);
    context.strokeStyle = color;
    context.fillStyle = `${color}20`;
    context.lineWidth = 2;
    if (fill) context.fillRect(p.x, p.y, shape.width * scale, shape.height * scale);
    context.strokeRect(p.x, p.y, shape.width * scale, shape.height * scale);
  };
  const label = (text: string, point: Point, color: string) => {
    const p = screen(point.x, point.y);
    context.font = "12px system-ui";
    context.textAlign = "center";
    context.fillStyle = color;
    context.fillText(text, p.x, p.y);
  };
  for (const zone of BIOBUZZ_FIELD.loadingZones) {
    rectangle(zone, alliance[zone.alliance], true);
    const p = screen(zone.x, zone.y);
    context.save();
    context.translate(p.x, p.y);
    context.rotate(-Math.PI / 2);
    context.textAlign = "center";
    context.fillStyle = alliance[zone.alliance];
    context.font = "11px system-ui";
    context.fillText("LOADING", 0, 4);
    context.restore();
  }
  for (const garden of BIOBUZZ_FIELD.gardens) {
    rectangle(garden, alliance[garden.alliance], true);
    label("GARDEN", { x: garden.x, y: garden.y > 0 ? garden.y - 5 : garden.y + 4 }, alliance[garden.alliance]);
  }
  context.setLineDash([6, 4]);
  rectangle(BIOBUZZ_FIELD.frame, "#9aabba", false);
  context.setLineDash([]);
  label("HIVE FRAME", { x: 0, y: 24 }, "#aab8c6");
  BIOBUZZ_FIELD.hiveCenters.forEach((hive, index) => {
    const p = screen(hive.x, hive.y);
    const color = index === 0 ? alliance.red : alliance.blue;
    context.strokeStyle = color;
    context.fillStyle = `${color}15`;
    context.beginPath();
    context.arc(p.x, p.y, 5 * scale, 0, 2 * Math.PI);
    context.fill();
    context.stroke();
    label(index === 0 ? "RED" : "BLUE", { x: hive.x, y: hive.y - 1 }, color);
  });
  for (const flower of BIOBUZZ_FIELD.flowers) {
    const p = screen(flower.x, flower.y);
    context.beginPath();
    context.arc(p.x, p.y, BIOBUZZ_FIELD.flowerOpeningDiameter * scale / 2, 0, 2 * Math.PI);
    context.fillStyle = "#e6c86155";
    context.strokeStyle = "#e6c861";
    context.fill();
    context.stroke();
  }
  label("AUDIENCE", { x: 0, y: -79 }, "#95a6b8");
  label("BIOBUZZ 2026–27 · nominal reference", { x: 0, y: 79 }, "#95a6b8");
  context.textAlign = "left";
}

export function Field({
  project,
  result,
  pose,
  selected,
  onSelect,
  onMove,
  onControlMove,
  onAdd,
  adding,
  selectedMarker,
  placingMarker,
  onMarkerSelect,
  onMarkerPlace,
  onMarkerMove,
  onMarkerCancel,
}: Props) {
  const canvas = useRef<HTMLCanvasElement>(null);
  const [canvasWidth, setCanvasWidth] = useState(800);
  const [drag, setDrag] = useState<Drag>();
  const [markerDrag, setMarkerDrag] = useState<MarkerDrag>();
  const [markerHover, setMarkerHover] = useState<PathLocation>();
  const width = project.field.width > 0 ? project.field.width : 144;
  const height = project.field.height > 0 ? project.field.height : 144;
  const scale = 680 / Math.max(width, height);
  const canvasUnitsPerPixel = 800 / Math.max(1, canvasWidth);
  const markerLift = Math.max(22, 16 * canvasUnitsPerPixel);
  const markerHitRadius = Math.max(13, 14 * canvasUnitsPerPixel);
  const placementRadius = Math.max(24, 18 * canvasUnitsPerPixel);
  useEffect(() => {
    const element = canvas.current;
    if (!element) return;
    const observer = new ResizeObserver(() => setCanvasWidth(element.getBoundingClientRect().width));
    observer.observe(element);
    return () => observer.disconnect();
  }, []);
  useEffect(() => { if (!placingMarker) setMarkerHover(undefined); }, [placingMarker]);
  const points = [
    { ...project.routine.start, index: -1 },
    ...project.routine.steps.flatMap((step, index) =>
      step.type === "line" || step.type === "spline" || step.type === "bezier"
        ? [{ x: step.x, y: step.y, index }]
        : [],
    ),
  ];
  const screen = (x: number, y: number) => ({ x: 400 + x * scale, y: 400 - y * scale });
  const paths = useMemo(() => {
    if (!drag) return markerPaths(project, result?.motionPaths);
    const preview = structuredClone(project);
    if (drag.control) {
      const step = preview.routine.steps[drag.index];
      if (step.type === "bezier") step[drag.control] = { x: drag.x, y: drag.y };
    } else moveRoutePoint(preview, drag.index, drag.x, drag.y);
    return markerPaths(preview);
  }, [project, result, drag]);
  const targets = new Map(actionTargets(project).map(target => [target.id, target.label]));
  const markers = pathMarkers(project).flatMap(({ stepIndex, marker }) => {
    const dragging = markerDrag?.markerId === marker.id ? markerDrag : undefined;
    const position = dragging?.target ?? pathMarkerPosition(paths, stepIndex, marker.progress);
    if (!position) return [];
    return [{ stepIndex, marker, position, point: screen(position.x, position.y),
      deviceName: targets.get(marker.deviceId) ?? marker.deviceId }];
  });
  // Lift marker handles off the route so a marker at 0% or 100% never hides a waypoint.
  const markerHandles = markers.map((entry, index) => {
    const stack = markers.slice(0, index).filter(other => Math.hypot(other.point.x - entry.point.x, other.point.y - entry.point.y) < markerLift).length;
    return { ...entry, handle: { x: entry.point.x, y: entry.point.y - markerLift * (1 + stack) } };
  });
  const approximateMarkers = (placingMarker || markers.length > 0) && paths.some(path => path.approximate);
  const endpoint = (point: Point, index: number): Point =>
    drag && !drag.control && drag.index === index ? drag : point;
  const previousPoint = (index: number) =>
    points.filter(point => point.index < index).at(-1)!;
  const controlPoint = (index: number, control: Control): Point => {
    const step = project.routine.steps[index];
    if (step.type !== "bezier") throw new Error("Control handles require a Bezier curve.");
    if (!drag) return step[control];
    if (drag.index === index && drag.control === control) return drag;
    const anchor = control === "control1" ? previousPoint(index) : { ...step, index };
    if (!drag.control && drag.index === anchor.index) {
      return { x: step[control].x + drag.x - anchor.x, y: step[control].y + drag.y - anchor.y };
    }
    return step[control];
  };
  useEffect(() => {
    const context = canvas.current?.getContext("2d");
    if (!context) return;
    context.clearRect(0, 0, 800, 800);
    context.fillStyle = "#17212c";
    context.fillRect(400 - width * scale / 2, 400 - height * scale / 2, width * scale, height * scale);
    const requestedGrid = project.field.grid > 0 ? project.field.grid : 12;
    const grid = requestedGrid * Math.max(1, Math.ceil(Math.max(width, height) / requestedGrid / 200));
    context.lineWidth = 1;
    for (let x = -Math.floor(width / 2 / grid) * grid; x <= width / 2; x += grid) {
      const a = screen(x, -height / 2), b = screen(x, height / 2);
      context.strokeStyle = x === 0 ? "#526375" : "#2a3744";
      context.beginPath();
      context.moveTo(a.x, a.y);
      context.lineTo(b.x, b.y);
      context.stroke();
    }
    for (let y = -Math.floor(height / 2 / grid) * grid; y <= height / 2; y += grid) {
      const a = screen(-width / 2, y), b = screen(width / 2, y);
      context.strokeStyle = y === 0 ? "#526375" : "#2a3744";
      context.beginPath();
      context.moveTo(a.x, a.y);
      context.lineTo(b.x, b.y);
      context.stroke();
    }
    if (project.field.layout === "biobuzz-2026") drawBiobuzz(context, screen, scale);
    context.fillStyle = "#95a6b8";
    context.font = "14px monospace";
    context.fillText("+Y", 410, 62);
    context.fillText("+X", 755, 390);

    const compiled = result && !drag;
    context.strokeStyle = compiled ? "#5ee5b9" : "#d7ae6c";
    context.lineWidth = 3;
    context.setLineDash(compiled ? [] : [7, 7]);
    context.beginPath();
    if (compiled) {
      result.samples.forEach((point, index) => {
        const p = screen(point.x, point.y);
        if (index === 0) context.moveTo(p.x, p.y);
        else context.lineTo(p.x, p.y);
      });
    } else {
      paths.forEach(path => path.samples.forEach((point, index) => {
        const p = screen(point.x, point.y);
        if (index === 0) context.moveTo(p.x, p.y);
        else context.lineTo(p.x, p.y);
      }));
    }
    context.stroke();
    context.setLineDash([]);

    const selectedStep = project.routine.steps[selected];
    if (selectedStep?.type === "bezier") {
      const start = previousPoint(selected);
      const anchors = { control1: endpoint(start, start.index), control2: endpoint(selectedStep, selected) };
      for (const control of ["control1", "control2"] as const) {
        const point = controlPoint(selected, control);
        const p = screen(point.x, point.y), anchor = screen(anchors[control].x, anchors[control].y);
        context.beginPath();
        context.moveTo(anchor.x, anchor.y);
        context.lineTo(p.x, p.y);
        context.strokeStyle = "#d7ae6c";
        context.lineWidth = 1.5;
        context.setLineDash([4, 4]);
        context.stroke();
        context.setLineDash([]);
        context.fillStyle = "#17212c";
        context.fillRect(p.x - 6, p.y - 6, 12, 12);
        context.strokeRect(p.x - 6, p.y - 6, 12, 12);
        context.fillStyle = "#e9c689";
        context.font = "12px monospace";
        context.fillText(control === "control1" ? "C1" : "C2", p.x + 11, p.y + 16);
      }
    }
    points.forEach((point) => {
      const actual = endpoint(point, point.index);
      const p = screen(actual.x, actual.y);
      context.beginPath();
      context.arc(p.x, p.y, selected === point.index ? 9 : 6, 0, Math.PI * 2);
      context.fillStyle = selected === point.index ? "#ffffff" : "#5ee5b9";
      context.fill();
      context.fillStyle = "#d2dce6";
      context.font = "13px monospace";
      context.fillText(point.index === -1 ? "START" : String(point.index + 1), p.x + 13, p.y - 12);
    });
    const corners = footprint(project.robot.geometry, pose).map(point => screen(point.x, point.y));
    context.beginPath();
    corners.forEach((p, index) => index === 0 ? context.moveTo(p.x, p.y) : context.lineTo(p.x, p.y));
    context.closePath();
    context.fillStyle = "#5ee5b925";
    context.fill();
    context.strokeStyle = "#8df7d4";
    context.lineWidth = 2;
    context.stroke();
    const center = screen(pose.x, pose.y);
    const nose = bodyToField(chassisToBody({ x: project.robot.geometry.length / 2, y: 0 }, project.robot.geometry.poseOrigin), pose);
    const front = screen(nose.x, nose.y);
    context.beginPath();
    context.moveTo(center.x, center.y);
    context.lineTo(front.x, front.y);
    context.stroke();
    context.beginPath();
    context.arc(center.x, center.y, 3, 0, 2 * Math.PI);
    context.fillStyle = "#fff";
    context.fill();
    const drawMarker = (anchor: Point, handle: Point, label: string, active: boolean, ghost = false) => {
      const radius = Math.max(8, 6 * canvasUnitsPerPixel);
      context.strokeStyle = active ? "#ffffff" : "#d9a8ff";
      context.lineWidth = Math.max(active ? 2.5 : 1.5, canvasUnitsPerPixel);
      context.setLineDash(ghost ? [3, 3] : []);
      context.beginPath();
      context.moveTo(anchor.x, anchor.y);
      context.lineTo(handle.x, handle.y);
      context.stroke();
      context.beginPath();
      context.moveTo(handle.x, handle.y - radius);
      context.lineTo(handle.x + radius, handle.y);
      context.lineTo(handle.x, handle.y + radius);
      context.lineTo(handle.x - radius, handle.y);
      context.closePath();
      context.fillStyle = active ? "#8954b8" : "#38284b";
      context.fill();
      context.stroke();
      context.setLineDash([]);
      const fontSize = Math.max(12, 11 * canvasUnitsPerPixel);
      context.font = `${active ? "600 " : ""}${fontSize}px system-ui`;
      const gap = radius + 7, available = Math.max(handle.x, 800 - handle.x) - gap - 8;
      let text = label;
      while (text.length > 2 && context.measureText(text).width > available) text = `${text.slice(0, -2)}…`;
      const labelWidth = context.measureText(text).width;
      const labelX = handle.x + gap + labelWidth > 795 ? handle.x - gap - labelWidth : handle.x + gap;
      context.fillStyle = "#17212ce8";
      context.fillRect(labelX - 3, handle.y - fontSize * .75, labelWidth + 6, fontSize * 1.4);
      context.fillStyle = active ? "#ffffff" : "#e7c7ff";
      context.fillText(text, labelX, handle.y + fontSize * .25);
    };
    [...markerHandles].sort((a, b) => Number(a.marker.id === selectedMarker?.markerId) - Number(b.marker.id === selectedMarker?.markerId))
      .forEach(entry => {
        const active = selectedMarker?.markerId === entry.marker.id;
        const progress = markerDrag?.markerId === entry.marker.id ? markerDrag.target.progress : entry.marker.progress;
        drawMarker(entry.point, entry.handle, `${entry.deviceName} · ${Math.round(progress * 100)}%`, active);
      });
    if (placingMarker && markerHover) {
      const point = screen(markerHover.x, markerHover.y);
      drawMarker(point, { x: point.x, y: point.y - markerLift }, `Place action · ${Math.round(markerHover.progress * 100)}%`, true, true);
    }
  }, [project, result, pose, selected, drag, markerDrag, markerHover, selectedMarker, placingMarker, paths, width, height, scale, canvasUnitsPerPixel, markerLift]);
  const coordinates = (event: PointerEvent<HTMLCanvasElement>) => {
    const rect = event.currentTarget.getBoundingClientRect();
    return {
      x: (((event.clientX - rect.left) * 800) / rect.width - 400) / scale,
      y: (400 - ((event.clientY - rect.top) * 800) / rect.height) / scale,
    };
  };
  return <>
    <canvas
      ref={canvas}
      width={800}
      height={800}
      aria-label="Autonomous field editor"
      role="img"
      tabIndex={0}
      aria-description="Device actions appear as purple diamonds above the path. Drag a diamond along a path or use its action editor. With an action selected, use arrow keys to adjust its position, Shift for larger steps, or Home and End."
      className={adding || placingMarker ? "field-canvas adding" : "field-canvas"}
      onPointerDown={(event) => {
        if (event.button !== 0) return;
        const p = coordinates(event);
        event.currentTarget.focus({ preventScroll: true });
        if (placingMarker) {
          const nearest = nearestPathPoint(paths, p, { stepIndex: markerHover?.stepIndex ?? selectedMarker?.stepIndex ?? selected, progress: markerHover?.progress });
          if (nearest && nearest.distance * scale < placementRadius) onMarkerPlace?.(nearest.stepIndex, nearest.progress);
          setMarkerHover(undefined);
          return;
        }
        if (adding) { onAdd(p.x, p.y); return; }
        const pointer = screen(p.x, p.y);
        const marker = [...markerHandles].reverse().sort((a, b) => Number(b.marker.id === selectedMarker?.markerId) - Number(a.marker.id === selectedMarker?.markerId))
          .find(entry => Math.hypot(entry.handle.x - pointer.x, entry.handle.y - pointer.y) < markerHitRadius);
        if (marker) {
          onMarkerSelect?.(marker.stepIndex, marker.marker.id);
          if (onMarkerMove) {
            setMarkerDrag({ fromStepIndex: marker.stepIndex, markerId: marker.marker.id, originalProgress: marker.marker.progress,
              target: { ...marker.position, stepIndex: marker.stepIndex, progress: marker.marker.progress, distance: 0 },
              pointerStart: p, grabOffset: { x: p.x - marker.position.x, y: p.y - marker.position.y }, moved: false });
            event.currentTarget.setPointerCapture(event.pointerId);
          }
          return;
        }
        const step = project.routine.steps[selected];
        if (step?.type === "bezier" && onControlMove) {
          for (const control of ["control1", "control2"] as const) {
            if (Math.hypot(step[control].x - p.x, step[control].y - p.y) * scale < 14) {
              setDrag({ index: selected, control, ...step[control] });
              event.currentTarget.setPointerCapture(event.pointerId);
              return;
            }
          }
        }
        const nearby = points.find(point => Math.hypot(point.x - p.x, point.y - p.y) * scale < 18);
        if (!nearby) return;
        onSelect(nearby.index);
        setDrag({ index: nearby.index, x: nearby.x, y: nearby.y });
        event.currentTarget.setPointerCapture(event.pointerId);
      }}
      onPointerMove={(event) => {
        const point = coordinates(event);
        if (drag) setDrag({ ...drag, ...point });
        else if (markerDrag) {
          const target = nearestPathPoint(paths, { x: point.x - markerDrag.grabOffset.x, y: point.y - markerDrag.grabOffset.y }, markerDrag.target);
          if (target) setMarkerDrag({ ...markerDrag, target,
            moved: markerDrag.moved || Math.hypot(point.x - markerDrag.pointerStart.x, point.y - markerDrag.pointerStart.y) * scale > 3 });
        } else if (placingMarker) {
          const target = nearestPathPoint(paths, point, { stepIndex: markerHover?.stepIndex ?? selected, progress: markerHover?.progress });
          setMarkerHover(target && target.distance * scale < placementRadius ? target : undefined);
        }
      }}
      onPointerUp={() => {
        if (markerDrag) {
          if (markerDrag.moved && (markerDrag.fromStepIndex !== markerDrag.target.stepIndex || Math.abs(markerDrag.originalProgress - markerDrag.target.progress) > 1e-8)) {
            onMarkerMove?.(markerDrag.fromStepIndex, markerDrag.markerId, markerDrag.target.stepIndex, markerDrag.target.progress);
          }
          setMarkerDrag(undefined);
          return;
        }
        if (!drag) return;
        const x = Math.round(drag.x * 100) / 100, y = Math.round(drag.y * 100) / 100;
        if (drag.control) onControlMove?.(drag.index, drag.control, x, y);
        else onMove(drag.index, x, y);
        setDrag(undefined);
      }}
      onPointerCancel={() => { setDrag(undefined); setMarkerDrag(undefined); }}
      onPointerLeave={() => { if (!markerDrag) setMarkerHover(undefined); }}
      onKeyDown={(event) => {
        if (event.key === "Escape") {
          setDrag(undefined); setMarkerDrag(undefined); setMarkerHover(undefined); onMarkerCancel?.();
          return;
        }
        if (!selectedMarker || !onMarkerMove || markerDrag || drag) return;
        const entry = markers.find(entry => entry.marker.id === selectedMarker.markerId);
        if (!entry) return;
        const direction = { ArrowRight: 1, ArrowUp: 1, ArrowLeft: -1, ArrowDown: -1 }[event.key];
        const next = event.key === "Home" ? 0 : event.key === "End" ? 1 : direction
          ? entry.marker.progress + direction * (event.shiftKey ? 0.05 : 0.01) : undefined;
        if (next === undefined) return;
        event.preventDefault();
        const progress = Math.max(0, Math.min(1, next));
        if (progress !== entry.marker.progress) onMarkerMove(entry.stepIndex, entry.marker.id, entry.stepIndex, progress);
      }}
    />
    {approximateMarkers && <p className="field-marker-note">Curve marker positions are approximate until a fresh preview is available.</p>}
  </>;
}
