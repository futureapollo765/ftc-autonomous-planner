import { useEffect, useRef, useState, type PointerEvent } from "react";
import type { Project, Pose, Point } from "../../../packages/project/index.ts";
import {
  bodyToField,
  chassisToBody,
  footprint,
} from "../../../packages/geometry/index.ts";
import { BIOBUZZ_FIELD } from "../../../packages/geometry/field.ts";
import type { CompilationResult } from "../../../packages/planning/index.ts";

type Control = "control1" | "control2";
type Drag = Point & { index: number; control?: Control };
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
}: Props) {
  const canvas = useRef<HTMLCanvasElement>(null);
  const [drag, setDrag] = useState<Drag>();
  const width = project.field.width > 0 ? project.field.width : 144;
  const height = project.field.height > 0 ? project.field.height : 144;
  const scale = 680 / Math.max(width, height);
  const points = [
    { ...project.routine.start, index: -1 },
    ...project.routine.steps.flatMap((step, index) =>
      step.type === "line" || step.type === "spline" || step.type === "bezier"
        ? [{ x: step.x, y: step.y, index }]
        : [],
    ),
  ];
  const screen = (x: number, y: number) => ({ x: 400 + x * scale, y: 400 - y * scale });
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
      const start = endpoint(project.routine.start, -1);
      const first = screen(start.x, start.y);
      context.moveTo(first.x, first.y);
      project.routine.steps.forEach((step, index) => {
        if (step.type !== "line" && step.type !== "spline" && step.type !== "bezier") return;
        const end = endpoint(step, index);
        const p = screen(end.x, end.y);
        if (step.type === "bezier") {
          const a = controlPoint(index, "control1"), b = controlPoint(index, "control2");
          const c1 = screen(a.x, a.y), c2 = screen(b.x, b.y);
          context.bezierCurveTo(c1.x, c1.y, c2.x, c2.y, p.x, p.y);
        } else context.lineTo(p.x, p.y);
      });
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
  }, [project, result, pose, selected, drag, width, height, scale]);
  const coordinates = (event: PointerEvent<HTMLCanvasElement>) => {
    const rect = event.currentTarget.getBoundingClientRect();
    return {
      x: (((event.clientX - rect.left) * 800) / rect.width - 400) / scale,
      y: (400 - ((event.clientY - rect.top) * 800) / rect.height) / scale,
    };
  };
  return (
    <canvas
      ref={canvas}
      width={800}
      height={800}
      aria-label="Autonomous field editor"
      role="img"
      className={adding ? "field-canvas adding" : "field-canvas"}
      onPointerDown={(event) => {
        const p = coordinates(event);
        if (adding) { onAdd(p.x, p.y); return; }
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
      onPointerMove={(event) => { if (drag) setDrag({ ...drag, ...coordinates(event) }); }}
      onPointerUp={() => {
        if (!drag) return;
        const x = Math.round(drag.x * 100) / 100, y = Math.round(drag.y * 100) / 100;
        if (drag.control) onControlMove?.(drag.index, drag.control, x, y);
        else onMove(drag.index, x, y);
        setDrag(undefined);
      }}
      onPointerCancel={() => setDrag(undefined)}
    />
  );
}
