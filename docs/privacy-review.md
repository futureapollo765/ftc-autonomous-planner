# Public-release privacy review

Reviewed November 16, 2026 against the merged initial implementation and the privacy fixes on this branch.

## Scope and findings

Reviewed all tracked files, all 42 historical file blobs reachable from the fetched branches, commit author and committer metadata, repository metadata, and the initial pull request description and comments. GitHub reported no releases or Actions runs. The sample project contains example geometry and hardware names. Screenshots, test traces, generated exports, dependency caches, and build products are ignored.

Gitleaks 8.30.1 reported zero findings across all reachable Git history and the working directory. A separate historical-content check found no personal home-directory paths, personal names, private network addresses, or email addresses in file contents. Commit identities use the repository owner's GitHub handle and GitHub noreply addresses. The repository URL identifies that same account.

The editor loaded Google Fonts from an external service. Removing that import eliminates those font-service requests and uses installed fonts with system fallbacks. A browser regression test verifies that editor startup and the completed Road Runner preview request only the local application origin.

API responses now carry `Cache-Control: no-store` to limit persistence of loaded robot configurations and generated bundles in HTTP caches. Ignore patterns cover environment files, private-key and signing-key formats, and local `*.ftcplan.json` projects. Versioned examples remain allowed under `examples/`.

The current verification guide uses portable SDK setup instructions. Earlier commits retain generic temporary SDK/cache directory names from the verification environment. Those paths contain no personal username or credentials. Existing commit history is preserved.

## Data flow and release notes

Projects are sent from the browser to the loopback Node bridge for local JVM compilation and export. Java export deliberately includes the complete project, hardware names, wiring notes, and calibration. Review those project values when sharing a generated bundle. Installation, initial JVM dependency resolution, and Android fixture verification contact the documented package registries and upstream GitHub repository.

Public visibility exposes the GitHub handle, noreply commit metadata, and existing history. Privacy fixes are delivered for review before changing visibility. Automated scanning and the source review cover the inspected repository content and metadata and cannot establish that every possible secret format would be detected.

## Verification

- All 21 automated tests passed, including a check of the API cache-control header.
- TypeScript validation and the Vite production build passed.
- Five Chrome browser scenarios passed, including local-only network requests and the existing configuration, route, save/load, and export workflows.
- Ignore rules exclude sample credential filenames and local project saves while allowing the checked-in example.
- Gitleaks history and working-directory scans reported zero findings.

## GitHub Pages edition

The November 16, 2026 Pages update publishes only the built HTML, CSS and
JavaScript assets. The source repository remains private while the website is
public. The deployed files include example configuration, the shared project
schema and Java templates; user-created projects are never part of deployment.

Online preview and Java generation run in the browser. Opening a project does
not upload it, and saving or exporting creates a local download. A browser
draft is stored under a project-specific key when storage is available. Drafts
are not cloud backups; clearing browser data removes them. Damaged drafts can
be downloaded before replacement, and conflicting updates from another tab
pause autosaving.

The static build contains no local API endpoints, Node runtime dependencies,
home-directory paths, credentials or personal/device identifiers found by the
publication scan. Requests for the website's files still reach GitHub Pages;
GitHub records visitor IP addresses for security, as described in
[GitHub's Pages documentation](https://docs.github.com/en/pages/getting-started-with-github-pages/what-is-github-pages#data-collection).
The local edition continues using the loopback bridge described above.
