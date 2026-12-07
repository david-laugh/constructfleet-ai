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
  // 색·글자는 tokens.css 토큰 (네 페이지 공통, 12-02). 토큰이 없는 페이지에서도 보이도록 대체값을 둔다.
  css.textContent = `#cf-tabs{display:flex;flex-wrap:nowrap;overflow-x:auto;scrollbar-width:none;gap:2px;align-items:center;
    padding:6px var(--gutter,16px);background:var(--surface,#fff);border-bottom:1px solid var(--border,#E3E7EC);
    font:500 var(--fs-small,13px)/1.4 var(--font,system-ui,sans-serif)}
    #cf-tabs::-webkit-scrollbar{display:none}
    #cf-tabs .cf-brand{color:var(--text,#303944);font-weight:600;margin-right:var(--s3,12px);white-space:nowrap}
    #cf-tabs a{color:var(--text-2,#737D89);text-decoration:none;padding:6px 10px;border-radius:var(--r-sm,8px);white-space:nowrap}
    #cf-tabs a:hover{color:var(--text,#303944);background:var(--surface-2,#EEF1F4)}
    #cf-tabs a[aria-current]{color:var(--primary-ink,#4F6F92);background:var(--primary-soft,#E4EBF4)}`;
  document.head.appendChild(css);
  document.body.insertBefore(bar, document.body.firstChild);
})();
