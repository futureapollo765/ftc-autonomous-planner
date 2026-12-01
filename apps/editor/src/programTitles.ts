import { useEffect, useRef, useState } from 'react';
import { pedroProgramName } from '../../../packages/export-pedro/naming.ts';

const key = 'ftc-autonomous-planner:pedro-programs:v1:' + import.meta.env.BASE_URL;

function storedTitles(): string[] {
  try {
    const value: unknown = JSON.parse(localStorage.getItem(key) ?? '[]');
    return Array.isArray(value) ? value.filter((title): title is string => typeof title === 'string') : [];
  } catch {
    return [];
  }
}

/** Keep title claims when a different project opens, including claims made in other tabs. */
export function useProgramTitles() {
  const [titles, setTitles] = useState(storedTitles);
  const memory = useRef(titles);
  function knownTitles() {
    return [...new Set([...storedTitles(), ...memory.current])];
  }
  function remember(title: string) {
    const known = knownTitles();
    const name = pedroProgramName(title, known);
    if (name.error) return name.error;
    if (!known.includes(title)) known.push(title);
    memory.current = known;
    setTitles(known);
    try { localStorage.setItem(key, JSON.stringify(known)); }
    catch { /* Saving and exporting remain available with this tab's in-memory list. */ }
  }
  useEffect(() => {
    const refresh = (event: StorageEvent) => {
      if (event.key === key || event.key === null) {
        memory.current = storedTitles();
        setTitles(memory.current);
      }
    };
    window.addEventListener('storage', refresh);
    return () => window.removeEventListener('storage', refresh);
  }, []);
  return { titles, knownTitles, remember };
}
