import type { IncomingMessage, ServerResponse } from "node:http";
import { readFile } from "node:fs/promises";
import { pedroExampleProject, parseProject } from "../../packages/project/index.ts";
import { resolveForBackend } from "../../packages/planning/select.ts";
import { compileMotion } from "../../packages/planning/worker.ts";
import { exportBundle } from "../../packages/export/index.ts";

export async function bridge(
  request: IncomingMessage,
  response: ServerResponse,
  next: () => void,
) {
  if (!request.url?.startsWith("/api/")) return next();
  response.setHeader("Content-Type", "application/json");
  response.setHeader("Cache-Control", "no-store");
  const reply = (status: number, result: unknown) => {
    response.statusCode = status;
    response.end(JSON.stringify(result));
  };
  try {
    if (
      request.headers.origin &&
      new URL(request.headers.origin).host !== request.headers.host
    )
      return reply(403, { error: "Use the local editor origin." });
    if (request.method === "GET" && request.url === "/api/project") {
      const project = process.env.FTC_PLAN_PATH
        ? parseProject(await readFile(process.env.FTC_PLAN_PATH, "utf8"))
        : pedroExampleProject();
      return reply(200, project);
    }
    if (request.method !== "POST")
      return reply(405, {
        error: "POST a project to /api/preview or /api/export.",
      });
    const chunks: Buffer[] = [];
    let size = 0;
    for await (const chunk of request) {
      size += chunk.length;
      if (size > 2_000_000)
        return reply(413, { error: "Project exceeds the 2 MB limit." });
      chunks.push(chunk);
    }
    const project = parseProject(Buffer.concat(chunks).toString("utf8"));
    if (request.url === "/api/preview") {
      const controller = new AbortController();
      response.on("close", () => {
        if (!response.writableEnded) controller.abort();
      });
      return reply(
        200,
        await compileMotion(resolveForBackend(project), controller.signal),
      );
    }
    if (request.url === "/api/export")
      return reply(200, await exportBundle(project));
    reply(404, { error: "Unknown planner endpoint." });
  } catch (error) {
    reply(400, {
      error: error instanceof Error ? error.message : String(error),
    });
  }
}
