import { readFileSync } from 'node:fs';

export default readFileSync(new URL('../../LICENSE', import.meta.url), 'utf8');
