import { useRef, useState } from 'react';
import { strFromU8, unzipSync } from 'fflate';
import type { Project } from '../../../packages/project/index.ts';
import {
  createPedroSetupProfile, readPedroSetupManifest, readPedroSetupProfile, type PedroSetupProfile,
} from '../../../packages/export-pedro/profile.ts';

type Selection = 'project' | 'exported' | 'imported';
interface Setups { selected: Selection; exported?: PedroSetupProfile; imported?: PedroSetupProfile }
const key = 'ftc-planner:pedro-setups:v1:' + import.meta.env.BASE_URL;

function restore(): Setups {
  try {
    const raw = window.localStorage.getItem(key);
    if (raw) {
      const value = JSON.parse(raw);
      const selected = ['project', 'exported', 'imported'].includes(value.selected) ? value.selected : 'project';
      return {selected, exported: value.exported && readPedroSetupProfile(value.exported),
        imported: value.imported && readPedroSetupProfile(value.imported)};
    }
  } catch { /* Storage is optional. An imported manifest is also usable in memory. */ }
  return {selected:'project'};
}

export function usePedroSetupProfile() {
  const [state, setState] = useState<Setups>(restore);
  function update(next: Setups) {
    setState(next);
    try { window.localStorage.setItem(key, JSON.stringify(next)); } catch { /* Usable for this session. */ }
  }
  return {
    state, profile: state.selected === 'project' ? undefined : state[state.selected],
    select(selected: Selection) { update({...state, selected}); },
    rememberExport(project: Project) {
      update({...state, selected: state.selected === 'imported' ? 'imported' : 'exported', exported:createPedroSetupProfile(project)});
    },
    importProfile(imported: PedroSetupProfile) { update({...state, selected:'imported', imported}); },
  };
}

export function PedroSetupProfilePanel({setup}: {setup: ReturnType<typeof usePedroSetupProfile>}) {
  const input = useRef<HTMLInputElement>(null);
  const [error, setError] = useState('');
  async function open(file: File) {
    try {
      if (file.size > 20_000_000) throw new Error('Choose a full setup ZIP or manifest smaller than 20 MB.');
      let text: string;
      if (file.name.toLowerCase().endsWith('.zip')) {
        const files = unzipSync(new Uint8Array(await file.arrayBuffer()), {
          filter: entry => entry.name === 'manifest.json' && entry.originalSize <= 2_000_000,
        });
        if (!files['manifest.json']) throw new Error('The ZIP must contain a Pedro manifest.json smaller than 2 MB.');
        text = strFromU8(files['manifest.json']);
      } else {
        if (file.size > 2_000_000) throw new Error('Choose a setup manifest smaller than 2 MB.');
        text = await file.text();
      }
      setup.importProfile(readPedroSetupManifest(text));
      setError('');
    } catch (cause) { setError(cause instanceof Error ? cause.message : 'Unable to read this setup.'); }
  }
  return <fieldset className="card setup-compat" id="pedro-route-setup" data-path="pedroSetup">
    <legend>Single-file route compatibility</legend>
    <p className="muted robot-note">Select the setup installed in TeamCode. Import its full setup ZIP or manifest.json to check runner features and device bindings.</p>
    <div className="setup-compat-row">
      <label className="field">Compare routes with
        <select value={setup.state.selected} onChange={e => {setup.select(e.target.value as Selection); setError('');}}>
          <option value="project">Current project configuration</option>
          {setup.state.exported && <option value="exported">Last exported setup · {setup.state.exported.name}</option>}
          {setup.state.imported && <option value="imported">Imported robot setup · {setup.state.imported.name}</option>}
        </select>
      </label>
      <button type="button" className="button" onClick={() => input.current?.click()}>Import robot setup</button>
    </div>
    <input hidden ref={input} type="file" aria-label="Load Pedro setup manifest or ZIP" accept=".json,.zip"
      onChange={e => {const f = e.target.files?.[0]; e.target.value = ''; if (f) void open(f);}} />
    {error && <p role="alert" className="setup-compat-error">{error}</p>}
  </fieldset>;
}
