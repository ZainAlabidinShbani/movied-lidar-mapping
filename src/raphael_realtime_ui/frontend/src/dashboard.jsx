import React, { useEffect, useMemo, useRef, useState } from 'react';
import { createRoot } from 'react-dom/client';
import './style.css';

function yaw(q) {
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2));
}

function FloorPlan({ map, pose, obstacles }) {
  const ref = useRef(null);
  const background = useMemo(() => {
    if (!map?.info?.origin) return null;
    const { width, height } = map.info;
    const pixels = new ImageData(width, height);
    for (let row = 0; row < height; row += 1) {
      for (let col = 0; col < width; col += 1) {
        const value = map.data[row * width + col];
        const shade = value < 0 ? 190 : value >= 65 ? 26 : 250;
        const pixel = ((height - row - 1) * width + col) * 4;
        pixels.data[pixel] = shade;
        pixels.data[pixel + 1] = shade;
        pixels.data[pixel + 2] = shade;
        pixels.data[pixel + 3] = 255;
      }
    }
    return pixels;
  }, [map]);
  useEffect(() => {
    if (!background || !map?.header) return;
    const { width, height, resolution, origin } = map.info;
    if (!(resolution > 0) || !origin.orientation || !origin.position) return;
    const canvas = ref.current;
    if (canvas.width !== width) canvas.width = width;
    if (canvas.height !== height) canvas.height = height;
    const ctx = canvas.getContext('2d');
    ctx.putImageData(background, 0, 0);
    const rotation = yaw(origin.orientation);
    function project(point) {
      const dx = point.x - origin.position.x;
      const dy = point.y - origin.position.y;
      return [(Math.cos(rotation) * dx + Math.sin(rotation) * dy) / resolution,
        height - (-Math.sin(rotation) * dx + Math.cos(rotation) * dy) / resolution];
    }
    for (const box of obstacles?.markers ?? []) {
      if (box?.header?.frame_id !== map.header.frame_id || box.type !== 1 || box.action !== 0
        || !box.pose?.position || !box.pose?.orientation || !box.scale) continue;
      const [x, y] = project(box.pose.position);
      ctx.save();
      ctx.translate(x, y);
      ctx.rotate(rotation - yaw(box.pose.orientation));
      ctx.strokeStyle = '#b32916';
      ctx.lineWidth = Math.max(1, 0.1 / resolution);
      const w = box.scale.x / resolution;
      const h = box.scale.y / resolution;
      ctx.strokeRect(-w / 2, -h / 2, w, h);
      ctx.restore();
    }
    if (pose?.header?.frame_id === map.header.frame_id && pose.pose?.orientation && pose.pose.position) {
      const [x, y] = project(pose.pose.position);
      const radius = Math.max(3, 0.22 / resolution);
      ctx.save();
      ctx.translate(x, y);
      ctx.rotate(rotation - yaw(pose.pose.orientation));
      ctx.fillStyle = '#00554a';
      ctx.beginPath();
      ctx.moveTo(radius * 1.5, 0);
      ctx.lineTo(-radius, radius);
      ctx.lineTo(-radius, -radius);
      ctx.fill();
      ctx.restore();
    }
  }, [map, background, pose, obstacles]);

  return map ? <canvas ref={ref} aria-label="Occupancy floor plan with robot pose and dynamic obstacles" />
    : <p className="empty">Waiting for the survey map.</p>;
}

function Cloud({ message }) {
  const ref = useRef(null);
  useEffect(() => {
    const ctx = ref.current?.getContext('2d');
    if (!ctx) return;
    ctx.clearRect(0, 0, 600, 260);
    const points = message?.points ?? [];
    let extent = 1;
    for (const p of points) {
      if ([p.x, p.y, p.z].every(Number.isFinite)) {
        extent = Math.max(extent, Math.abs(p.x), Math.abs(p.y), Math.abs(p.z));
      }
    }
    for (const p of points) {
      if (![p.x, p.y, p.z].every(Number.isFinite)) continue;
      const x = 300 + 125 * (p.x - p.y) / extent;
      const y = 130 + (65 * (p.x + p.y) - 125 * p.z) / extent;
      ctx.fillStyle = p.z < 0.25 ? '#7c887f' : '#057461';
      ctx.fillRect(x, y, 2, 2);
    }
  }, [message]);
  return message ? <canvas ref={ref} width="600" height="260" aria-label="Isometric view of valid 3D returns" />
    : <p className="empty">Waiting for a downsampled cloud.</p>;
}

function EvidenceCrop({ url }) {
  if (typeof url !== 'string' || !/^\/evidence\/[a-zA-Z0-9_-]+\.(jpg|jpeg|png)$/.test(url)) return null;
  return <img className="crop" src={url} alt="Camera evidence for the finding" loading="lazy" />;
}

function Dashboard() {
  const [transport, setTransport] = useState(false);
  const [events, setEvents] = useState({});
  const [findings, setFindings] = useState([]);
  useEffect(() => {
    let socket;
    let retry;
    let closed = false;
    function open() {
      const scheme = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
      socket = new WebSocket(`${scheme}//${window.location.host}/telemetry`);
      socket.onopen = () => setTransport(true);
      socket.onmessage = ({ data }) => {
        let batch;
        try { batch = JSON.parse(data); } catch { return; }
        if (!Array.isArray(batch)) return;
        const updates = {};
        const newFindings = [];
        for (const event of batch) {
          if (event.kind === 'finding') newFindings.push(event.message);
          else updates[event.kind] = event.message;
        }
        setEvents(previous => ({ ...previous, ...updates }));
        if (newFindings.length) {
          setFindings(previous => {
            const batch = newFindings.at(-1)?.audit_batch;
            const byId = new Map(previous.filter(row => !batch || row.audit_batch === batch)
              .map(row => [row.finding_id, row]));
            for (const row of newFindings) {
              if (batch && row.audit_batch !== batch) continue;
              byId.delete(row.finding_id);
              byId.set(row.finding_id, row);
            }
            return [...byId.values()].slice(-100);
          });
        }
      };
      socket.onclose = () => {
        if (closed) return;
        setTransport(false);
        retry = setTimeout(open, 1500);
      };
    }
    open();
    return () => { closed = true; clearTimeout(retry); socket?.close(); };
  }, []);
  const online = transport && events.connection?.online;
  return <main>
    <header>
      <h1>MoviEd Survey</h1>
      <p role="status">{online ? 'Live telemetry' : 'Telemetry disconnected'}<span aria-hidden="true"> · </span>
        {events.health?.status?.[0]?.message ?? 'Awaiting robot health'}</p>
    </header>
    <div className="workspace">
      <section><h2>Floor plan</h2><FloorPlan map={events.audit_map ?? events.map} pose={events.pose} obstacles={events.obstacles} /></section>
      <section><h2>3D returns</h2><Cloud message={events.cloud} /></section>
    </div>
    <section>
      <h2>Accessibility findings</h2>
      {!findings.length ? <p className="empty">No findings received.</p>
        : <ul>{[...findings].reverse().map(finding => <li key={finding.finding_id}>
          <div><strong>{String(finding.metric ?? 'Finding').replaceAll('_', ' ')}</strong>
            <p>{finding.value == null ? 'Awaiting measurement' : `${finding.value} ${finding.unit ?? ''}`}
              {finding.u95 == null ? '' : ` ± ${finding.u95}`}</p>
            {finding.details?.door_state && <p>Door leaf {finding.details.door_state}</p>}
          </div>
          <EvidenceCrop url={finding.photo_url} />
          <span className={`status ${finding.status}`}>{finding.status.replaceAll('_', ' ')}</span>
        </li>)}</ul>}
    </section>
  </main>;
}

createRoot(document.getElementById('root')).render(<Dashboard />);
