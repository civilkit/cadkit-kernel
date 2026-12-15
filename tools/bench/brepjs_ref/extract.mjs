// Extract each example's code string from the (untrusted) playground source by text, then strip TS.
import { readFileSync, writeFileSync, mkdirSync } from 'node:fs';
import { transform } from 'sucrase';
import path from 'node:path';
// BREPJS_SRC: the brepjs clone; BREPJS_RUN: the run dir (default: the current dir, where these files are copied)
const RUN = process.env.BREPJS_RUN ?? process.cwd();
const SRC = process.env.BREPJS_SRC ?? path.join(RUN, '..', 'brepjs-src');
mkdirSync(path.join(RUN, 'ex'), { recursive: true });
const src = readFileSync(path.join(SRC, 'apps/playground/src/lib/examples/mechanical.ts'), 'utf8');
const re = /\n    id: '([^']+)',\n    label: '((?:[^'\\]|\\.)*)',\n    description:\s*(?:'|")((?:[^'"\\]|\\.|["'])*?)(?:'|"),\n    code: `([\s\S]*?)`,\n  \},/g;
const list = [];
let m;
while ((m = re.exec(src))) {
  const code = m[4].replace(/\\`/g, '`').replace(/\\\$\{/g, '${').replace(/\\\\/g, '\\');
  list.push({ id: m[1], label: m[2], description: m[3], lines: code.split('\n').length });
  const dir = path.join(RUN, 'ex') + path.sep;
  writeFileSync(`${dir}${m[1]}.ts`, code);
  let js = transform(code, { transforms: ['typescript'] }).code;
  js = js.replace(/import \{ color \} from 'brepjs\/playground';/, "const color = (shape, c) => ({ __color: c, shape });");
  writeFileSync(`${dir}${m[1]}.mjs`, js);
}
writeFileSync(path.join(RUN, 'examples.json'), JSON.stringify(list, null, 1));
console.log(list.length, 'examples');
console.log(list.map((e) => `${e.id} ${e.lines}`).join('\n'));
