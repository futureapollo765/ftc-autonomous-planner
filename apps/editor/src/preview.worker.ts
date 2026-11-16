import { compileBrowserMotion } from '../../../packages/planning/browser.ts';

self.onmessage = event => {
  try { self.postMessage({ result: compileBrowserMotion(event.data) }); }
  catch (error) { self.postMessage({ error: error instanceof Error ? error.message : String(error) }); }
};
