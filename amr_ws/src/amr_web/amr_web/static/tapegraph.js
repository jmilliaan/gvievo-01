// Tape graph over the map (2026-10-24): the taught legs (or, before a graph is published, the
// newest recorded pass), the junction anchors, the stations and the marks - drawn only on the
// map revision they were taught on. Read-only: /api/line/graph, polled every 5 s while visible.
let tapeGraph = null;
// Speed area kinds (amr_line.tape_graph_store.AREA_KINDS): HIGH 0.85 m/s, NORMAL+ 0.65 m/s.
// RELEASE (contract v1.6 section 13): the traffic zone CLUSTER, not a speed area.
const areaInk = kind => kind === 'plus' ? { name: 'NORMAL+', fill: INK.route, line: INK.route }
                      : kind === 'slow' ? { name: 'SLOW', fill: INK.ink3, line: INK.ink3 }
                      : kind === 'release' ? { name: 'RELEASE', fill: INK.accent, line: INK.accent }
                                           : { name: 'HIGH', fill: INK.preview, line: INK.turn };
function graphOverlay(view) {
  view.overlays.push((c, v) => {
    const g = tapeGraph;
    if (!g || !g.available || !v.meta) return;
    if (v.meta.map_id !== g.map_id || +v.meta.revision !== +g.map_revision) return;
    // Dynamic areas of the map revision (trolleys, racks): the localization monitor leaves their
    // beams out. Read-only here, drawn under everything else.
    (g.dynamic || []).forEach(a => {
      c.setLineDash([4, 3]);
      v.fillPolygon(a.polygon, alpha(INK.ink3, 0.10), INK.ink3);
      c.setLineDash([]);
    });
    if ((g.dynamic || []).length) v.text(g.dynamic[0].polygon[0][0], g.dynamic[0].polygon[0][1], 'DYNAMIC', INK.ink3);
    // Speed areas: HIGH first, NORMAL+ over it - where they overlap the slower wins (trip_route).
    [...(g.areas || [])].sort((a, b) => (a.kind === 'plus') - (b.kind === 'plus')).forEach(a => {
      const ink = areaInk(a.kind);
      v.fillPolygon(a.polygon, alpha(ink.fill, 0.18), ink.line);
      v.text(a.polygon[0][0], a.polygon[0][1], `${ink.name} ${a.id}`, ink.line);
    });
    g.legs.forEach(l => v.polyline(l.pts, alpha(INK.route, 0.85), 3));
    if (g.pass) { c.setLineDash([6, 4]); v.polyline(g.pass.pts, alpha(INK.route, 0.85), 3); c.setLineDash([]); }
    g.anchors.forEach(a => { v.dot(a.x, a.y, INK.turn, 5); v.text(a.x, a.y, a.id, INK.turn); });
    g.stations.forEach(s => { v.dot(s.x, s.y, INK.accent, 6); v.text(s.x, s.y, s.id, INK.accent); });
    g.marks.forEach(m => { v.dot(m.x, m.y, INK.preview, 5); v.text(m.x, m.y, m.label ? `${m.id} ${m.label}` : m.id, INK.ink3); });
    const what = g.legs.length ? `TAPE GRAPH g${g.graph_revision}` : (g.pass ? `PASS ${g.pass.name}` : '');
    if (what) v.label(`${what} · ${g.marks.length} marks`, INK.ink3, 3);
  });
}
function pollGraph(view) {
  let last = '';
  every(5000, async () => {  // a failed fetch keeps the last drawing
    const { status, data } = await apiGet('/api/line/graph');
    if (status === 200) {
      const key = JSON.stringify(data);
      if (key !== last) { last = key; tapeGraph = data; view.draw(); }
    }
  }, { visibleOnly: true });
}
