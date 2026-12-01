# GitHub Pages hosting

The online edition builds to static files in `dist/`. Its editor, project-file
handling, preview calculations and Java generation run in the visitor's
browser. It does not require a server, Java installation, account or API key.
The default project-site address is
[futureapollo765.github.io/ftc-autonomous-planner](https://futureapollo765.github.io/ftc-autonomous-planner/).
The repository's Pages settings provide the authoritative address if a custom
domain is configured.

## Static hosting compatibility

GitHub Pages serves HTML, CSS and JavaScript; it cannot run the local Node bridge
or JVM workers. The Pages build selects browser services and includes the Java
templates and dependency pins as build assets. Both editions use the same Java
generators, validation and project format. Only the online preview calculation
changes: its timing is an estimate, not the real JVM trajectory or robot
follower. The editor labels that distinction. Use the local edition when exact
Road Runner commanded timing or real Pedro library sampling is needed.
[GitHub Pages hosting model](https://docs.github.com/en/pages/getting-started-with-github-pages/what-is-github-pages)

The published artifact contains `index.html` at its root and the referenced
static assets. The workflow uploads only `dist/`, excluding repository history,
development files, robot project downloads, credentials and local build
caches. The deployed application needs no server routes or server-side file
writes at runtime; the build generates `dist/` before publication.
The Vite base path defaults to `/ftc-autonomous-planner/`; CI obtains it from
Pages metadata so a repository rename or custom domain uses the correct asset
URLs. [Vite's Pages deployment guide](https://vite.dev/guide/static-deploy)

The planner is an educational robot-configuration tool without payments,
password handling or commercial transactions. Its static architecture fits
Pages hosting. Site owners remain responsible for GitHub's usage terms and
traffic limits. A published site may be up to 1 GB, deployment has a 10-minute
limit, and the soft bandwidth allowance is 100 GB/month. The usual 10-builds/hour
soft limit does not apply to this custom Actions workflow.
[GitHub Pages limits](https://docs.github.com/en/pages/getting-started-with-github-pages/github-pages-limits)

## Project files and browser drafts

**Save project** downloads a portable `.ftcplan.json` file. Save it somewhere
durable, and use **Open project** to continue on this or another device. Opening
a file reads it in the browser; it is not uploaded to GitHub. **Export Pedro route (.java)** downloads one named autonomous program.
**Export full robot setup** downloads the shared Pedro runtime, bindings and
manifest. The Road Runner **Export Java** action downloads its full ZIP.

The browser also keeps a local working draft when storage is available. This
draft belongs to the site's address and this browser profile. It is not cloud
storage, is not shared across devices, and can disappear when site data is
cleared, private browsing ends or the browser removes stored data. The editor
reports storage failures; downloading a project remains the durable backup.
Saving uses a download rather than permission to rewrite an existing file on
the visitor's device, so another save may create another copy according to the
browser's download settings.

Browser drafts are limited to 2 MB; portable project files support up to 20 MB.
Larger-than-draft projects can still be downloaded and reopened. Invalid or
oversized files leave the current project intact. An unreadable saved draft can
be downloaded before replacement; updates from another tab pause autosaving
instead of silently overwriting that tab's work.

Project contents stay in the browser in the online edition. Loading the site
still makes ordinary requests to GitHub's hosting service; GitHub documents
security logging of visitor IP addresses.
[GitHub Pages data collection](https://docs.github.com/en/pages/getting-started-with-github-pages/what-is-github-pages#data-collection)

## Deployment setup

1. Enable GitHub Pages for this repository and choose **GitHub Actions** as the
   publishing source under **Settings → Pages**.
2. Keep the `github-pages` deployment environment restricted to `main`.
3. Push the reviewed source to `main`, or run **Deploy GitHub Pages** from the
   Actions tab. The workflow installs locked dependencies, builds the Pages
   edition and publishes `dist/` after the build succeeds.
4. Check the workflow's deployment URL, open the published page, edit a route,
   save and reopen a project, and download a Java export. Confirm the page makes
   no requests to `/api/` or a local development server.

The workflow uses GitHub's built-in token and short-lived deployment identity.
Only the deployment job has `pages: write` and `id-token: write`; the build has
read access. Actions are pinned to verified commits. Deployment jobs wait for
the build artifact, and concurrency prevents overlapping publication.
[GitHub custom Pages workflows](https://docs.github.com/en/pages/getting-started-with-github-pages/using-custom-workflows-with-github-pages)

GitHub Free supports Pages from public repositories. Publishing from a private
repository requires an eligible GitHub plan. The website can be public while
the source repository stays private; private repository visibility does not
make the website private. This workflow does not change repository visibility.
[Pages availability and public-site behavior](https://docs.github.com/en/pages/getting-started-with-github-pages/creating-a-github-pages-site)

## Build locally

```sh
npm ci
npm run build:pages
```

Serve the generated directory with a static web server at the configured base
path to test the same files that Pages receives. For deployment at a different
path, set `VITE_BASE_PATH` when building, for example `/` for a root-level host.
Opening `dist/index.html` through a `file://` URL is not the supported preview
because browser module and asset loading expects HTTP(S).

The desktop workflow remains available with `npm run dev` and a JDK. It uses
the local bridge and real pinned Java libraries for motion preview. Project
files move between the online and local editions without conversion.
