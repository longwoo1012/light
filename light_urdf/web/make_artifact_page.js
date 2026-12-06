#!/usr/bin/env node
/**
 * Builds artifact_page.html: the single-file, share-ready version of the viewer.
 *
 * Differences from viewer.html:
 *  - No <html>/<head>/<body> wrapper (the artifact host supplies the skeleton).
 *  - three.js + OrbitControls load from the pinned jsDelivr CDN (artifact CSP).
 *  - robot_data.js and viewer.js are inlined, so the page is one file.
 *  - Works from any origin; no local files are required at runtime.
 *
 *   node light_urdf/web/make_artifact_page.js
 */
'use strict';

const fs = require('fs');
const path = require('path');
const dir = __dirname;

const html = fs.readFileSync(path.join(dir, 'viewer.html'), 'utf8');
const titleMatch = html.match(/<title>([\s\S]*?)<\/title>/);
const title = titleMatch ? titleMatch[1].trim() : 'Light Arm Studio';
const styles = [...html.matchAll(/<style[^>]*>([\s\S]*?)<\/style>/g)].map(m => m[1]).join('\n');
const bodyMatch = html.match(/<body[^>]*>([\s\S]*?)<\/body>/);
if (!bodyMatch) throw new Error('viewer.html has no <body>');
let body = bodyMatch[1];

// The artifact is a static, shareable build: live joint-data controls depend on
// a bridge served beside the page, so omit that section from the artifact.
body = body.replace(/<section class="section source"[\s\S]*?<\/section>\s*/, '');

// Drop the relative script tags; they are replaced below.
body = body
  .replace(/<script\s+src="vendor\/three\.min\.js"[^>]*>\s*<\/script>\s*/g, '')
  .replace(/<script\s+src="vendor\/OrbitControls\.js"[^>]*>\s*<\/script>\s*/g, '')
  .replace(/<script\s+src="robot_data\.js"[^>]*>\s*<\/script>\s*/g, '')
  .replace(/<script\s+src="viewer\.js"[^>]*>\s*<\/script>\s*/g, '');

const robotData = fs.readFileSync(path.join(dir, 'robot_data.js'), 'utf8');
const viewer = fs.readFileSync(path.join(dir, 'viewer.js'), 'utf8');
const safeInline = s => s.replace(/<\/script/gi, '<\\/script');

const page = [
  `<title>${title}</title>`,
  '<meta name="claude:viewport-fit-sides" content="cover">',
  `<style>\n${styles}\n</style>`,
  body.trim(),
  '<script src="https://cdn.jsdelivr.net/npm/three@0.147.0/build/three.min.js"></script>',
  '<script src="https://cdn.jsdelivr.net/npm/three@0.147.0/examples/js/controls/OrbitControls.js"></script>',
  `<script>\n${safeInline(robotData)}</script>`,
  `<script>\n${safeInline(viewer)}</script>`,
  '',
].join('\n');

const outPath = path.join(dir, 'artifact_page.html');
fs.writeFileSync(outPath, page);
const size = fs.statSync(outPath).size;
console.log(`artifact_page.html written: ${(size / 1048576).toFixed(2)} MB`);
console.log(`  title: ${title}`);
console.log(`  inlined robot data: ${(robotData.length / 1048576).toFixed(2)} MB`);
