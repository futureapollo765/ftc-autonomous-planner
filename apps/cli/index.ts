import { readFile, mkdir, writeFile, rename, rm } from "node:fs/promises";
import { resolve, dirname } from "node:path";
import { fileURLToPath } from "node:url";
import { parseProject, validateProject } from "../../packages/project/index.ts";
import { resolveForBackend } from "../../packages/planning/select.ts";
import { compileMotion } from "../../packages/planning/worker.ts";
import { exportBundle } from "../../packages/export/index.ts";
import { writePedroRoute } from "./pedro-route.ts";
import { readPedroSetupManifest } from "../../packages/export-pedro/profile.ts";

async function main() {
  const [command, filename, output, option, manifest, ...extra] = process.argv.slice(2);
  if (!command || command === "help") {
    console.log(
      "Usage: npm run planner -- open [project.ftcplan.json]\n       npm run planner -- validate <project> [project|preview|export]\n       npm run planner -- preview <project> [samples.json]\n       npm run planner -- export <project> <output-directory> [--setup-manifest <manifest.json>]\n       npm run planner -- export-setup <project> <new-output-directory>",
    );
    return;
  }
  if (command === "open") {
    if (filename) process.env.FTC_PLAN_PATH = resolve(filename);
    const { createServer } = await import("vite");
    const server = await createServer({
      configFile: fileURLToPath(
        new URL("../editor/vite.config.ts", import.meta.url),
      ),
    });
    await server.listen();
    server.printUrls();
    return;
  }
  if (!filename)
    throw new Error(
      "Specify a project file. Run npm run planner -- help for commands.",
    );
  const project = parseProject(await readFile(resolve(filename), "utf8"));
  if (command === "validate") {
    const purpose = output ?? "export";
    if (!["project", "preview", "export"].includes(purpose))
      throw new Error(
        "Validation purpose must be project, preview, or export.",
      );
    const issues = validateProject(
      project,
      purpose as "project" | "preview" | "export",
    );
    console.log(JSON.stringify(issues, null, 2));
    if (issues.some((issue) => issue.severity === "error"))
      process.exitCode = 1;
    return;
  }
  if (command === "preview") {
    const result =
      JSON.stringify(await compileMotion(resolveForBackend(project)), null, 2) +
      "\n";
    if (output) {
      await mkdir(dirname(resolve(output)), { recursive: true });
      await writeFile(resolve(output), result);
    } else process.stdout.write(result);
    return;
  }
  if (command === "export" || command === "export-setup") {
    if (option && (command !== "export" || project.exportTarget !== "pedro-3.0" || option !== "--setup-manifest" || !manifest || extra.length)) {
      throw new Error("Use --setup-manifest <manifest.json> with a single-file Pedro export.");
    }
    if (!output) throw new Error("Specify an output directory.");
    if (command === "export" && project.exportTarget === "pedro-3.0") {
      const profile = manifest ? readPedroSetupManifest(await readFile(resolve(manifest), "utf8")) : undefined;
      const file = await writePedroRoute(project, resolve(output), profile);
      console.log(`Exported ${file} for FTC menu “${project.name}”`);
      return;
    }
    const bundle = await exportBundle(project);
    const destination = resolve(output);
    // Reserve a fresh output directory, so failed retries cannot mix old and new bundles.
    await mkdir(dirname(destination), { recursive: true });
    await mkdir(destination);
    try {
      for (const [path, content] of Object.entries(bundle)) {
        const target = resolve(destination, path);
        await mkdir(dirname(target), { recursive: true });
        await writeFile(target + ".tmp", content);
        await rename(target + ".tmp", target);
      }
    } catch (error) {
      await rm(destination, { recursive: true, force: true });
      throw error;
    }
    console.log(
      `Exported ${Object.keys(bundle).length} files to ${destination}`,
    );
    return;
  }
  throw new Error(`Unknown command ${command}. Run npm run planner -- help.`);
}
main().catch((error) => {
  console.error(error instanceof Error ? error.message : error);
  process.exitCode = 1;
});
