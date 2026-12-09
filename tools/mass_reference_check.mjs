// Checks the committed tools/mass_reference.json against the closed forms ported to JS (tools/oracles/mass_closed.mjs).
// usage: node tools/mass_reference_check.mjs     exit 1 when a ported value disagrees with the JSON (relative 1e-10)
import { readFileSync } from 'node:fs';
import { closed } from './oracles/mass_closed.mjs';
const ref = JSON.parse(readFileSync(new URL('./mass_reference.json', import.meta.url), 'utf8'));
const near = (a, b) => Math.abs(a - b) <= 1e-10 * (1 + Math.abs(b));
let bad = 0, n = 0;
for (const [name, c] of Object.entries(closed)) {
  const r = ref.parts[name];
  if (!r || r.bucket !== "independent") { console.log(`MISSING ${name}`); bad++; continue; }
  for (const k of ['volume', 'area', 'com']) {
    if (c[k] === undefined) continue;
    const q = r[k];
    if (!q || q.source?.startsWith('original')) { console.log(`${name}.${k}: no stored closed-form value`); bad++; continue; }
    const ok = k === 'com' ? c.com.every((x, i) => near(x, q.value[i])) : near(c[k], q.value);
    n++; if (!ok) { console.log(`MISMATCH ${name}.${k}: ported ${JSON.stringify(c[k])} stored ${JSON.stringify(q.value)}`); bad++; }
  }
}
console.log(`${n} ported values checked, ${bad} problem(s)`);
process.exit(bad ? 1 : 0);
