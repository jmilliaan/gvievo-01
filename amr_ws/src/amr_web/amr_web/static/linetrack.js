// The MLS line strip (_line_track.html): Manual, Run and Home's live tiles, so the rail's
// shared amr.js does not reference ids other pages lack.
// An MLS reading older than 1 s is no reading.
const lineFresh = t => !!t && t.age_s <= 1.0;
// LCP1..3 dots on a bar scaled to sensor_max_mm; a dot shows only while live and valid.
function placeLcpDots(dots, t, live, max) {
  dots.forEach(d => {
    const i = +d.dataset.i, on = live && t.valid[i];
    d.hidden = !on;
    if (on) d.style.left = `${50 + 50 * Math.max(-1, Math.min(1, t.lcp_mm[i] / max))}%`;
  });
}
function lineTrack(t) {
  const box = document.getElementById('line-track');
  const live = lineFresh(t);
  box.classList.toggle('stale', !live);
  const max = (t && t.sensor_max_mm) || 100;
  document.getElementById('lt-min').textContent = `−${max}`;
  document.getElementById('lt-max').textContent = `+${max}`;
  document.getElementById('lt-status').textContent = !t ? 'no reading (drive_node not publishing)'
    : !live ? `stale ${t.age_s.toFixed(1)} s`
    : `${t.nlcp_label} · level ${t.track_level}/7 · ${t.line_good ? 'good' : 'weak'} · ${t.polarity}` + (t.marker ? ` · marker ${t.marker}` : '');
  placeLcpDots(box.querySelectorAll('.lt-dot'), t, live, max);
  document.getElementById('lt-lcps').innerHTML = [0, 1, 2].map(i => {
    const on = live && t.valid[i];
    return `<span class="${on ? '' : 'muted'}">LCP${i + 1} <b>${on ? (t.lcp_mm[i] > 0 ? '+' : '') + t.lcp_mm[i] + ' mm' : '–'}</b></span>`;
  }).join('');
}

// MLS markers (mls-marker-plan 6.1): the "up / reading now / last" rule for Home's
// Marker tile. A marker passes under the sensor in ~0.2 s, so the code stays MK_HOLD_S.
const MK_HOLD_S = 2.0;
function markerReading(m) {
  const link = m && m.link, events = (m && m.events) || [];
  const up = !!link && link.age_s <= 2.5 && link.markers_ok;
  const last = events[0];
  const code = up && !!last && last.age_s <= MK_HOLD_S ? last.code : null;
  const status = link ? link.status || '' : '';
  const misconfigured = status.startsWith('misconfigured') || status.startsWith('unverified');
  const why = !link ? 'no marker data' : link.age_s > 2.5 ? `marker stream silent ${link.age_s.toFixed(1)} s`
    : misconfigured ? 'sensor not set up: read_mls set-markers'
    : status === 'no stream (sdo)' ? 'MLS on SDO fallback: markers not read'
    : status === 'off' ? 'markers off in the profile' : status || 'markers down';
  return { link, events, up, last, code, misconfigured, why };
}
