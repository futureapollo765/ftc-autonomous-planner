import { useEffect, useRef, useState, type PointerEvent } from "react";
import type { Project, Pose } from "../../../packages/project/index.ts";
import {
  bodyToField,
  chassisToBody,
  footprint,
} from "../../../packages/geometry/index.ts";
import type { CompilationResult } from "../../../packages/planning/index.ts";

type Props = {
  project: Project;
  result?: CompilationResult;
  pose: Pose;
  selected: number;
  onSelect: (index: number) => void;
  onMove: (index: number, x: number, y: number) => void;
  onAdd: (x: number, y: number) => void;
  adding: boolean;
};
export function Field({
  project,
  result,
  pose,
  selected,
  onSelect,
  onMove,
  onAdd,
  adding,
}: Props) {
  const canvas = useRef<HTMLCanvasElement>(null);
  const [drag, setDrag] = useState<{ index: number; x: number; y: number }>();
  const width = project.field.width > 0 ? project.field.width : 144;
  const height = project.field.height > 0 ? project.field.height : 144;
  const scale = 680 / Math.max(width, height);
  const points = [
    project.routine.start,
    ...project.routine.steps.flatMap((step, index) =>
      step.type === "line" || step.type === "spline"
        ? [{ ...step, index }]
        : [],
    ),
  ];
  const screen = (x: number, y: number) => ({
    x: 400 + x * scale,
    y: 400 - y * scale,
  });
  useEffect(() => {
    const context = canvas.current?.getContext("2d");
    if (!context) return;
    context.clearRect(0, 0, 800, 800);
    context.fillStyle = "#17212c";
    context.fillRect(
      400 - (width * scale) / 2,
      400 - (height * scale) / 2,
      width * scale,
      height * scale,
    );
    const requestedGrid = project.field.grid > 0 ? project.field.grid : 12;
    const grid =
      requestedGrid *
      Math.max(1, Math.ceil(Math.max(width, height) / requestedGrid / 200));
    context.lineWidth = 1;
    for (
      let x = -Math.floor(width / 2 / grid) * grid;
      x <= width / 2;
      x += grid
    ) {
      const a = screen(x, -height / 2),
        b = screen(x, height / 2);
      context.strokeStyle = x === 0 ? "#526375" : "#2a3744";
      context.beginPath();
      context.moveTo(a.x, a.y);
      context.lineTo(b.x, b.y);
      context.stroke();
    }
    for (
      let y = -Math.floor(height / 2 / grid) * grid;
      y <= height / 2;
      y += grid
    ) {
      const a = screen(-width / 2, y),
        b = screen(width / 2, y);
      context.strokeStyle = y === 0 ? "#526375" : "#2a3744";
      context.beginPath();
      context.moveTo(a.x, a.y);
      context.lineTo(b.x, b.y);
      context.stroke();
    }
    context.fillStyle = "#95a6b8";
    context.font = "14px monospace";
    context.fillText("+Y", 410, 38);
    context.fillText("+X", 755, 390);
    const vertices = drag
      ? points.map((point, index) => {
          const stepIndex =
            index === 0 ? -1 : (point as { index: number }).index;
          return stepIndex === drag.index ? drag : point;
        })
      : (result?.samples ?? points);
    context.strokeStyle = result && !drag ? "#5ee5b9" : "#d7ae6c";
    context.lineWidth = 3;
    context.setLineDash(result && !drag ? [] : [7, 7]);
    context.beginPath();
    vertices.forEach((point, index) => {
      const p = screen(point.x, point.y);
      if (index === 0) context.moveTo(p.x, p.y);
      else context.lineTo(p.x, p.y);
    });
    context.stroke();
    context.setLineDash([]);
    points.forEach((point, position) => {
      const index = position === 0 ? -1 : (point as { index: number }).index;
      const p = screen(
        drag?.index === index ? drag.x : point.x,
        drag?.index === index ? drag.y : point.y,
      );
      context.beginPath();
      context.arc(p.x, p.y, selected === index ? 9 : 6, 0, Math.PI * 2);
      context.fillStyle = selected === index ? "#ffffff" : "#5ee5b9";
      context.fill();
      context.fillStyle = "#d2dce6";
      context.font = "13px monospace";
      context.fillText(
        index === -1 ? "START" : String(index + 1),
        p.x + 13,
        p.y - 12,
      );
    });
    const corners = footprint(project.robot.geometry, pose).map((point) =>
      screen(point.x, point.y),
    );
    context.beginPath();
    corners.forEach((p, index) =>
      index === 0 ? context.moveTo(p.x, p.y) : context.lineTo(p.x, p.y),
    );
    context.closePath();
    context.fillStyle = "#5ee5b925";
    context.fill();
    context.strokeStyle = "#8df7d4";
    context.lineWidth = 2;
    context.stroke();
    const center = screen(pose.x, pose.y);
    const nose = bodyToField(
      chassisToBody(
        { x: project.robot.geometry.length / 2, y: 0 },
        project.robot.geometry.poseOrigin,
      ),
      pose,
    );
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
        if (adding) {
          onAdd(p.x, p.y);
          return;
        }
        const nearby = points.findIndex(
          (point) => Math.hypot(point.x - p.x, point.y - p.y) * scale < 18,
        );
        if (nearby < 0) return;
        const index =
          nearby === 0 ? -1 : (points[nearby] as { index: number }).index;
        onSelect(index);
        setDrag({ index, ...p });
        event.currentTarget.setPointerCapture(event.pointerId);
      }}
      onPointerMove={(event) => {
        if (drag) setDrag({ ...drag, ...coordinates(event) });
      }}
      onPointerUp={() => {
        if (drag) {
          onMove(
            drag.index,
            Math.round(drag.x * 100) / 100,
            Math.round(drag.y * 100) / 100,
          );
          setDrag(undefined);
        }
      }}
      onPointerCancel={() => setDrag(undefined)}
    />
  );
}
