import crypto from 'node:crypto';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { transformWithEsbuild } from 'vite';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(__dirname, '..');
const dist = path.resolve(webRoot, 'dist');
const data = path.resolve(webRoot, '../RX_FSK/data');

if (!fs.existsSync(dist)) {
  console.error('web/dist missing — run vite build first');
  process.exit(1);
}

/** Remove previous app bundles (stable or hashed). */
for (const name of fs.readdirSync(data)) {
  if (/^app(\.[a-zA-Z0-9_-]+)?\.(js|css)$/.test(name)) {
    fs.unlinkSync(path.join(data, name));
  }
}

function shortHash(filePath) {
  const buf = fs.readFileSync(filePath);
  return crypto.createHash('sha256').update(buf).digest('hex').slice(0, 8);
}

const jsSrc = path.join(dist, 'app.js');
const cssSrc = path.join(dist, 'app.css');
if (!fs.existsSync(jsSrc) || !fs.existsSync(cssSrc)) {
  console.error('expected dist/app.js and dist/app.css (stable names)');
  process.exit(1);
}

fs.copyFileSync(jsSrc, path.join(data, 'app.js'));
fs.copyFileSync(cssSrc, path.join(data, 'app.css'));
const jsHash = shortHash(jsSrc);
const cssHash = shortHash(cssSrc);
const jsRef = `app.${jsHash}.js`;
const cssRef = `app.${cssHash}.css`;
console.log('copied app.js / app.css');
console.log('cache-bust refs', jsRef, cssRef);

/** Minified code of a classic script or stylesheet. Top-level names stay, pages use them. */
async function minify(code, name) {
  const out = await transformWithEsbuild(code, name, { minify: true, target: 'es2018', sourcemap: false });
  return out.code.trim();
}

/** livemap.js: copied minified, referenced as livemap.<hash>.js. */
const livemapJs = path.join(data, 'livemap.js');
fs.writeFileSync(livemapJs, await minify(fs.readFileSync(path.join(webRoot, 'src/livemap.js'), 'utf8'), 'livemap.js'));
const livemapRef = `livemap.${shortHash(livemapJs)}.js`;
console.log('copied livemap.js →', livemapRef);

/** Hashed names for cache busting. Only the exact 'livemap.js' is replaced, see livemap.html. */
function rewriteRefs(html) {
  return html
    .replace(/(\.?\/)?app(?:\.[a-zA-Z0-9_-]+)?\.js/g, `./${jsRef}`)
    .replace(/(\.?\/)?app(?:\.[a-zA-Z0-9_-]+)?\.css/g, `./${cssRef}`)
    .replace(/(["'])livemap\.js\1/g, `$1${livemapRef}$1`);
}

/** Drops comments and indentation, minifies inline <script> and <style>. */
async function minifyHtml(html) {
  const parts = html.replace(/<!--[\s\S]*?-->/g, '').split(/(<(?:script|style)>[\s\S]*?<\/(?:script|style)>)/);
  for (let i = 0; i < parts.length; i++) {
    const m = /^<(script|style)>([\s\S]*)<\/\1>$/.exec(parts[i]);
    parts[i] = m
      ? `<${m[1]}>${await minify(m[2], m[1] === 'script' ? 'inline.js' : 'inline.css')}</${m[1]}>`
      : parts[i].replace(/\s*\n\s*/g, '\n');
  }
  return parts.join('').trim() + '\n';
}

/** index.html comes from Vite, the standalone pages from web/. */
async function copyPage(src) {
  const file = path.basename(src);
  if (!fs.existsSync(src)) {
    console.error('missing', src);
    process.exit(1);
  }
  const html = await minifyHtml(rewriteRefs(fs.readFileSync(src, 'utf8')));
  fs.writeFileSync(path.join(data, file), html);
  console.log('copied', file);
}

await copyPage(path.join(dist, 'index.html'));
for (const file of ['upd.html', 'login.html', 'files.html', 'edit.html', 'livemap.html']) {
  await copyPage(path.join(webRoot, file));
}

console.log('RX_FSK/data updated');
