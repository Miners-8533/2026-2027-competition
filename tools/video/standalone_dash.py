"""Build the cycle-analysis dashboard as ONE html file that opens offline (USB stick, e-mail attachment).

The dashboard on claude.ai is a page (index.html) drawn by the dashboard's own runtime (`dash`) from attached CSVs.
This packs the same page, the CSVs it reads, d3 and a small stand-in for `dash` into a single file: no server,
no network, no install. Open it with any current browser. The data is a fixed copy from the day it was built.

    python tools/video/standalone_dash.py
    python tools/video/standalone_dash.py --out D:/8533_cycle_analysis.html

Reads  --page   the dashboard page (default robot-logs/events/_combined/video/dash/index.html)
       --data   folders of CSVs, later ones win (default: the combined dash folder and every event's review/dash)
       tools/video/vendor/d3.min.js (d3 v7, ISC licence)
Writes --out    (default robot-logs/events/_combined/8533_cycle_analysis.html)
"""
import argparse, datetime, json, re
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
EVENTS = REPO / "robot-logs" / "events"

CSS = r"""
  :root {
    --color-fg: #1f1e1c; --color-fg-muted: #6b6a66; --color-bg: #faf9f6; --color-panel: #ffffff; --color-border-line: #dedcd5;
    --color-ok: #2e7d4f; --color-warn: #a86a00; --color-bad: #c0392b;
    --font-anthropic-sans: system-ui, -apple-system, "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
    --font-anthropic-serif: Georgia, "Times New Roman", serif;
    --cds-font-size-caption: 12.5px; --cds-font-size-body: 14px; --cds-font-size-heading: 17px; --cds-font-size-title: 30px; --cds-font-weight-medium: 600;
    --cds-gap-xs: 4px; --cds-gap-sm: 8px; --cds-gap-md: 14px; --cds-gap-lg: 22px; --cds-gap-xl: 34px; --cds-pad-md: 12px; --cds-pad-lg: 16px; --cds-radius: 8px;
    --cds-chart-muted: #c8c6be; --cds-chart-status-critical: #c0392b; --cds-chart-grid: #e9e7e0; --cds-chart-axis: #b9b7af; --cds-chart-reference: #6b6a66;
    --cds-text-secondary: #6b6a66; --cds-surface-popover: #ffffff; --cds-border: #dedcd5; --cds-shadow-popover: 0 4px 16px rgba(0, 0, 0, .14);
    --c0: #3b6fd4; --c1: #e08a2c; --c2: #2f9e8f; --c3: #9a5fc9; --c4: #c9506a;
  }
  @media (prefers-color-scheme: dark) {
    :root {
      --color-fg: #eceae4; --color-fg-muted: #a3a19a; --color-bg: #1c1b19; --color-panel: #262523; --color-border-line: #3c3b37;
      --color-ok: #5fbf85; --color-warn: #e0a84a; --color-bad: #ef7b6d;
      --cds-chart-muted: #5a5853; --cds-chart-status-critical: #ef7b6d; --cds-chart-grid: #32312e; --cds-chart-axis: #5a5853; --cds-chart-reference: #a3a19a;
      --cds-text-secondary: #a3a19a; --cds-surface-popover: #2e2d2a; --cds-border: #45443f; --cds-shadow-popover: 0 4px 16px rgba(0, 0, 0, .5);
      --c0: #6f9bf0; --c1: #f0a554; --c2: #56c2b2; --c3: #b88ae0; --c4: #e57a92;
    }
  }
  html { background: var(--color-bg); }
  body { margin: 0; padding: 24px 16px 40px; background: var(--color-bg); color: var(--color-fg); font-family: var(--font-anthropic-sans); font-size: var(--cds-font-size-body); line-height: 1.4; }
  #dash-root { max-width: 1240px; margin: 0 auto; }
  [hidden] { display: none !important; }
  .dash-select { font: inherit; color: var(--color-fg); border: 1px solid var(--color-border-line); border-radius: var(--cds-radius); padding: 5px 8px; }
  .dash-foot { max-width: 1240px; margin: 28px auto 0; font-size: var(--cds-font-size-caption); color: var(--color-fg-muted); }
  @media print { body { padding: 0; } details { display: block; } }
"""

# A stand-in for the dashboard runtime: the parts of `dash` the page uses, fed from the CSVs packed into this file.
SHIM = r"""
(() => {
  const parse = (text) => {   // CSV to rows of text cells, an empty cell null, as the dashboard hands them over
    const rows = []; let row = [], cell = '', q = false;
    for (let i = 0; i < text.length; i++) {
      const c = text[i];
      if (q) { if (c === '"') { if (text[i + 1] === '"') { cell += '"'; i++; } else q = false; } else cell += c; }
      else if (c === '"') q = true;
      else if (c === ',') { row.push(cell); cell = ''; }
      else if (c === '\n') { row.push(cell); rows.push(row); row = []; cell = ''; }
      else if (c !== '\r') cell += c;
    }
    if (cell || row.length) { row.push(cell); rows.push(row); }
    const h = rows.shift() || [];
    const out = rows.map((r) => Object.fromEntries(h.map((k, i) => [k, r[i] === '' || r[i] === undefined ? null : r[i]])));
    out.columns = h;
    return out;
  };
  const packed = JSON.parse(document.getElementById('dash-packed').textContent);
  const raw = {}; Object.keys(packed.data).forEach((id) => { raw[id] = parse(packed.data[id]); });
  const calcs = {}, cache = new Map(), draws = {}, made = new WeakMap(), listeners = [];
  let params = { ...packed.params }, started = false, queued = false;
  const report = (what, e) => { if (window.console) console.error('dashboard: ' + what, e); };
  const runOne = (name) => {
    const d = draws[name]; if (!d) return;
    document.querySelectorAll('[data-draw="' + name + '"]').forEach((el) => {
      if (el.closest('[hidden]')) return;   // nothing draws under a hidden part until it shows
      try {
        if (typeof d === 'function') return void d(el);
        if (!made.has(el)) { el.replaceChildren(); made.set(el, d.mount ? d.mount(el) : undefined); }
        if (d.update) d.update(el, made.get(el));
      } catch (e) { report(name, e); }
    });
  };
  const runAll = () => {
    queued = false;
    listeners.forEach((fn) => { try { fn(); } catch (e) { report('onData', e); } });
    Object.keys(draws).forEach(runOne);
  };
  const later = () => { if (started && !queued) { queued = true; requestAnimationFrame(runAll); } };
  window.dash = {
    colors: ['var(--c0)', 'var(--c1)', 'var(--c2)', 'var(--c3)', 'var(--c4)'],
    calc: (id, c) => { calcs[id] = c; cache.delete(id); },
    loader: () => {},
    params: () => ({ ...params }),
    setParams: (p) => { Object.keys(p || {}).forEach((k) => { if (p[k] === null || p[k] === undefined) delete params[k]; else params[k] = p[k]; }); cache.clear(); later(); },
    resetParams: () => { params = { ...packed.params }; cache.clear(); later(); },
    data: (id) => {
      if (raw[id]) return { status: 'ok', data: raw[id], columns: raw[id].columns, refreshing: false, truncated: false, meta: null };
      if (!calcs[id]) return { status: 'missing', data: [], message: 'no source ' + id };
      if (!cache.has(id)) {
        try { cache.set(id, { status: 'ok', data: calcs[id].fn(...(calcs[id].inputs || []).map((i) => window.dash.data(i).data)), refreshing: false, truncated: false }); }
        catch (e) { report('calc ' + id, e); cache.set(id, { status: 'error', data: null, message: String(e) }); }
      }
      return cache.get(id);
    },
    onData: (fn) => { listeners.push(fn); try { fn(); } catch (e) { report('onData', e); } },
    draw: (name, fn) => { if (fn) draws[name] = fn; else if (started) runOne(name); },
    refresh: () => {}, setLink: () => {},
  };
  window.dashStart = () => {
    started = true; runAll();
    let w = document.documentElement.clientWidth;
    window.addEventListener('resize', () => { const n = document.documentElement.clientWidth; if (n !== w) { w = n; later(); } });
  };
})();
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--page", default=str(EVENTS / "_combined" / "video" / "dash" / "index.html"))
    ap.add_argument("--data", nargs="*", default=None)
    ap.add_argument("--out", default=str(EVENTS / "_combined" / "8533_cycle_analysis.html"))
    ap.add_argument("--title", default="8533 Cycle Analysis")
    ap.add_argument("--params", default='{"event": "all"}', help="the page's filters as it opens (dash/params on the dashboard)")
    a = ap.parse_args()

    page = Path(a.page).read_text(encoding="utf-8")
    dirs = [Path(d) for d in a.data] if a.data else [EVENTS / "_combined" / "video" / "dash", *sorted(EVENTS.glob("*/review/dash"))]
    data = {}
    for d in dirs:
        for f in sorted(d.glob("*.csv")):
            if re.search(r"['\" ]%s['\" ]" % re.escape(f.stem), page):   # only the sources the page names
                data[f.stem] = f.read_text(encoding="utf-8-sig")
    named = set(re.findall(r"data-source=\"([^\"]+)\"", page))
    calcs = set(re.findall(r"dash\.calc\('([^']+)'", page))
    missing = sorted({s for n in named for s in n.split()} - calcs - set(data))
    if missing:
        raise SystemExit(f"the page names sources with no CSV in {[str(d) for d in dirs]}: {missing}")

    # each of the page's scripts runs in its own scope on the dashboard; here that is a function of its own
    n_scripts = len(re.findall(r"<script>", page))
    body = re.sub(r"<script>([\s\S]*?)</script>", lambda m: "<script>(() => {" + m.group(1) + "\n})();</script>", page)
    assert "<script src" not in page and n_scripts, "the page loads another file, which this packer does not carry"

    d3 = (Path(__file__).parent / "vendor" / "d3.min.js").read_text(encoding="utf-8")
    packed = json.dumps({"data": data, "params": json.loads(a.params)}, ensure_ascii=False).replace("<", "\\u003c")
    made = datetime.date.today().isoformat()
    html = f"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>{a.title}</title>
<style>{CSS}</style>
<script type="application/json" id="dash-packed">{packed}</script>
<script>{d3.replace("</script", "<\\/script")}</script>
<script>{SHIM}</script>
</head>
<body>
<div id="dash-root">
{body}
</div>
<p class="dash-foot">Offline copy made {made}. The data is a fixed copy packed into this file ({", ".join(sorted(data))}); nothing here updates or needs a network.</p>
<script>dashStart();</script>
</body>
</html>
"""
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(html, encoding="utf-8", newline="\n")
    print(f"{out}  {out.stat().st_size / 1024:.0f} KB, {len(data)} sources: {', '.join(sorted(data))}")


if __name__ == "__main__":
    main()
