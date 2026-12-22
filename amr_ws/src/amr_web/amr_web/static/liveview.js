// Live pose + scan overlay and the bounded pollers (unified plan §6.4).
// liveOverlay(view): draws the vehicle pose and the current scan in the view's
// frame only when the frames match; stale (> 1 s) data is drawn dimmed, and a
// generation mismatch draws nothing. pollLive(view, {map, hz}) polls
// /api/live/pose at 5 Hz and, while `map` is set (or returns true), /api/live/map at 1 Hz,
// only while the page is visible - hidden pages request nothing.
let livePose = null;
let rearFields = null;  // {turning: [[x, y]..], straight: ..} in the vehicle frame, asked for once
// Vehicle-frame points at a pose, in the map frame.
function atPose(p, pts) {
  const c = Math.cos(p.yaw), s = Math.sin(p.yaw);
  return pts.map(q => [p.x + c * q[0] - s * q[1], p.y + s * q[0] + c * q[1]]);
}
// The rear lidar: its points and the active software field, filled while it is occupied.
function drawRear(v, p) {
  const r = livePose.rear;
  if (!r) return;
  const f = lastState && lastState.rear_field, shape = f && f.data_ok && rearFields && rearFields[f.field];
  if (shape) v.fillPolygon(atPose(p, shape), f.occupied ? alpha(INK.preview, 0.35) : null, INK.turn);
  v.points(atPose(p, r.points), ageSince(r) > 1.0 ? alpha(INK.ink3, 0.5) : INK.rear);
}
function liveOverlay(view) {
  view.overlays.push((c, v) => {
    if (!livePose || !v.meta) return;
    const mode = lastState && lastState.mode;
    const gen = mode ? mode.generation : null;
    if (gen !== null && livePose.generation !== gen) return;
    // every map calls its frame "map": a saved map is only comparable if AMCL runs on it (R12) -
    // the navigation map, or in LINE the tape-localization map (state.loc_map)
    const lm = lastState && lastState.loc_map;
    if (v.meta.map_id !== undefined && !(lm && lm.map_id === v.meta.map_id && +lm.map_revision === +v.meta.revision)) return;
    const frame = v.meta.frame_id || 'map';
    const s = livePose.scan;
    let row = 0;
    if (s && s.frame === frame) {
      const age = ageSince(s), stale = age > 1.0;
      v.points(s.points, stale ? alpha(INK.ink3, 0.5) : INK.scan);
      if (stale) v.label(`STALE SCAN ${age.toFixed(1)} s`, INK.stop, row++);
    }
    const p = livePose.pose;
    if (p && p.frame === frame) {
      const age = ageSince(p), stale = age > 1.0;
      if (!stale) drawRear(v, p);
      v.arrow(p.x, p.y, p.yaw, 0.6, stale ? INK.ink3 : INK.pose);
      if (stale) v.label(`STALE POSE ${age.toFixed(1)} s`, INK.stop, row++);
    }
  });
}
// Ages shown are the server's age_s at receipt PLUS the browser time elapsed since (Q11): a
// sample that stops being replaced keeps ageing on screen instead of staying "fresh".
function ageSince(sample) { return sample ? sample.age_s + (Date.now() - livePose._received) / 1000 : Infinity; }
function pollLive(view, opts) {
  const o = Object.assign({ map: false, poseHz: 5, mapHz: 1 }, opts || {});
  let tPose = 0, tMap = 0, failures = 0;
  async function tick() {
    try {
      if (!document.hidden) {
        const now = Date.now();
        if (now - tPose >= 1000 / o.poseHz) {
          tPose = now;
          const { status, data } = await apiGet('/api/live/pose');
          if (status === 200) { data._received = Date.now(); livePose = data; failures = 0; }
          if (status === 200 && data.rear && !rearFields) {
            const f = await apiGet('/api/live/rear_fields');
            rearFields = f.status === 200 ? f.data : null;
          }
          view.draw();
        }
        if ((typeof o.map === 'function' ? o.map() : o.map) && now - tMap >= 1000 / o.mapHz) {
          tMap = now;
          const { status, data } = await apiGet('/api/live/map');
          if (status === 200) { if (data.available) await view.loadLive(data); else if (view._liveSnapshot) view.clearLive(); }
        }
      }
    } catch (e) {
      failures += 1; view.draw();  // redraw so the retained sample ages visibly
    } finally {
      setTimeout(tick, Math.min(100 * Math.pow(2, Math.min(failures, 5)), 3000));  // never stop polling
    }
  }
  tick();
}
