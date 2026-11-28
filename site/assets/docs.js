// Renders the Markdown tutorials of the repository (copied to the site by site/build.sh) so the docs have one source.
import { marked } from "../vendor/marked/marked.esm.js";

const REPO = "https://github.com/verlab/holodex/blob/main/";
const DOCS = {
  robot_description: { title: "Robot description", path: "docs/robot_description.md" },
  sim_mujoco: { title: "Simulate in MuJoCo", path: "docs/sim_mujoco.md" },
  sim_genesis: { title: "Simulate in Genesis", path: "docs/sim_genesis.md" },
  sim_gazebo: { title: "Simulate in Gazebo with ROS 2", path: "docs/sim_gazebo.md" },
  hardware: { title: "Build the November 2026 upgrade", path: "hardware/upgrade-2026-11/README.md" },
};
const ON_SITE = /^docs\/media\//;   // files published with the site; everything else links to GitHub

const params = new URLSearchParams(location.search);
const key = DOCS[params.get("doc")] ? params.get("doc") : "robot_description";
const list = document.getElementById("doc-list");
for (const [k, d] of Object.entries(DOCS)) {
  const li = document.createElement("li");
  li.innerHTML = `<a href="docs.html?doc=${k}"${k === key ? ' aria-current="page"' : ""}>${d.title}</a>`;
  list.appendChild(li);
}

function resolve(href, base) {
  if (/^([a-z]+:|#|mailto:)/i.test(href)) return href;
  const u = new URL(href, "https://x/" + base);
  const path = u.pathname.slice(1);
  const doc = Object.entries(DOCS).find(([, d]) => d.path === path);
  if (doc) return `docs.html?doc=${doc[0]}${u.hash}`;
  if (ON_SITE.test(path)) return path + u.hash;
  return REPO + path + u.hash;
}

const out = document.getElementById("doc");
try {
  const d = DOCS[key];
  const res = await fetch(d.path);
  if (!res.ok) throw new Error(`${d.path}: HTTP ${res.status}`);
  out.innerHTML = marked.parse(await res.text());
  document.title = `${d.title} · HoloDex`;
  out.querySelectorAll("a[href]").forEach((a) => (a.href = resolve(a.getAttribute("href"), d.path)));
  out.querySelectorAll("img[src]").forEach((i) => {
    i.src = resolve(i.getAttribute("src"), d.path);
    i.loading = "lazy";
  });
  // a linked .mp4 becomes a player
  out.querySelectorAll('a[href$=".mp4"]').forEach((a) => {
    const v = Object.assign(document.createElement("video"), { src: a.href, controls: true, muted: true, playsInline: true, preload: "none" });
    a.closest("p")?.after(v);
  });
  const blocks = out.querySelectorAll("pre code.language-mermaid");
  if (blocks.length) {
    try {   // diagrams are optional: if the CDN is unreachable the source stays visible as code
      const { default: mermaid } = await import("https://cdn.jsdelivr.net/npm/mermaid@11/dist/mermaid.esm.min.mjs");
      blocks.forEach((c) => { const div = document.createElement("div"); div.className = "mermaid"; div.textContent = c.textContent; c.parentElement.replaceWith(div); });
      mermaid.initialize({ startOnLoad: false, theme: "neutral" });
      await mermaid.run();
    } catch (err) { console.warn("mermaid not available:", err); }
  }
  if (location.hash) document.getElementById(location.hash.slice(1))?.scrollIntoView();
} catch (e) {
  out.innerHTML = `<h1>Tutorial not found</h1><p>${e.message}. Open it on <a href="${REPO}${DOCS[key].path}">GitHub</a>.</p>`;
}
