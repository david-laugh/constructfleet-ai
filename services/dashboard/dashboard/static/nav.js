// ConstructFleet AI - shared top tabs for the existing dashboard pages (no framework, no build step).
(function () {
  const TABS = [
    ["Mission Control", "/mission"],
    ["World Map", "/"],
    ["Cameras & Perception", "/cameras"],
    ["Robots", "/mission#robots-tab"],
    ["AI Infrastructure", "/infra"],
    ["Runs & Logs", "/mission#runs-tab"],
  ];
  const here = location.pathname + location.hash;
  const bar = document.createElement("nav");
  bar.id = "cf-tabs";
  bar.setAttribute("aria-label", "ConstructFleet AI");
  bar.innerHTML = '<b class="cf-brand">ConstructFleet AI</b>' + TABS.map(([t, u]) => {
    const on = (u === here) || (u === location.pathname && !location.hash && !u.includes("#"));
    return `<a href="${u}"${on ? ' aria-current="page"' : ""}>${t}</a>`;
  }).join("");
  const css = document.createElement("style");
  css.textContent = `#cf-tabs{display:flex;flex-wrap:wrap;gap:4px;align-items:center;padding:6px 12px;
    background:#1f2733;font:13px system-ui,sans-serif;position:sticky;top:0;z-index:50}
    #cf-tabs .cf-brand{color:#fff;margin-right:10px;white-space:nowrap}
    #cf-tabs a{color:#c9d4e2;text-decoration:none;padding:5px 10px;border-radius:6px;white-space:nowrap}
    #cf-tabs a:hover{background:#2e3a4a}#cf-tabs a[aria-current]{background:#3d6fb6;color:#fff}`;
  document.head.appendChild(css);
  document.body.insertBefore(bar, document.body.firstChild);
})();
