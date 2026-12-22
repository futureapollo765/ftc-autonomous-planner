import license from '#planner-license';

// Keep the package line and the CLI's generated-file marker at the start.
// A route can leave a setup bundle or be downloaded on its own.
const notice = `\n/*\n${license}*/\n`;

export function licensedJava(source: string): string {
  return source.endsWith(notice) ? source : source + notice;
}

export function licensedBundle(files: Record<string, string>): Record<string, string> {
  const bundle: Record<string, string> = { LICENSE: license };
  for (const [path, source] of Object.entries(files)) {
    bundle[path] = path.endsWith('.java') ? licensedJava(source) : source;
  }
  bundle['INTEGRATION.md'] += `
## License

The [FTC Autonomous Planner License](LICENSE) covers the planner's code
in this export, including its Anthropic and Claude exclusion. You may
edit, compile and run the code on your robot. Keep the license with
redistributed source and include it with any binaries you distribute.
Your routes, settings and original code remain yours. Preserve the
separate notices for any third-party components you redistribute.
`;
  return bundle;
}
