// All geometry is drawn in the runtime's 16 × 8 horizontal frame.
const $ = (id) => document.getElementById(id);
const canvas = document.querySelector('canvas');
const ctx = canvas.getContext('2d');
const tabs = [...document.querySelectorAll('nav button')];
const mint = '#65e6c3',
  blue = '#81b6ff',
  gold = '#ffbd72',
  red = '#fc817b';
const scenes = [
  [
    'Docking & boarding',
    'Change admission while the crew crosses the moving gangplank.',
    [
      ['Crew', mint],
      ['Ship', blue],
      ['Link', gold],
    ],
  ],
  [
    'Free placement',
    'Click to place a box. Click it again to remove it. Try the center seam.',
    [
      ['Route', mint],
      ['Seam', blue],
      ['Obstacle', gold],
    ],
  ],
  [
    'Breach & rollback',
    'Open the wall, inspect the directed portals, then rewind the world.',
    [
      ['Route', mint],
      ['Portal', blue],
      ['Wall', gold],
    ],
  ],
  [
    'Narrow doorway',
    'Watch two opposing groups share one opening. Switch the wall convention.',
    [
      ['East', mint],
      ['West', blue],
      ['Wall', gold],
    ],
  ],
];
let sim,
  scene = 0,
  running = true,
  state,
  last = 0,
  accumulator = 0;

function line(points, stroke, width = 0.025, fill = '', dash = []) {
  if (!points.length) return;
  ctx.beginPath();
  for (const [x, y] of points) ctx.lineTo(x, y);
  if (fill) {
    ctx.closePath();
    ctx.fillStyle = fill;
    ctx.fill();
  }
  ctx.setLineDash(dash);
  ctx.lineWidth = width;
  ctx.strokeStyle = stroke;
  ctx.stroke();
  ctx.setLineDash([]);
}
function box(x, y, w, h, fill, stroke) {
  line(
    [
      [x, y],
      [x + w, y],
      [x + w, y + h],
      [x, y + h],
    ],
    stroke,
    0.026,
    fill,
  );
}
function disc([x, y], r, color, border = '#0d1c28') {
  ctx.beginPath();
  ctx.arc(x, y, r, 0, Math.PI * 2);
  ctx.fillStyle = color;
  ctx.fill();
  ctx.lineWidth = 0.035;
  ctx.strokeStyle = border;
  ctx.stroke();
}
function text(x, y, value, color = '#b6c8df') {
  ctx.font = 'bold 0.245px monospace';
  ctx.textAlign = 'center';
  ctx.fillStyle = color;
  ctx.fillText(value, x, y);
}
function crew(p, color) {
  disc(p, 0.29, color + '33', 'transparent');
  disc(p, 0.19, color);
  disc(p, 0.05, '#132636', 'transparent');
}
function harbor(s) {
  // A fixed pier and the transformed corners of the actual moving deck.
  for (let i = 0; i < 45; i++) {
    const x = ((i * 3.83 + s.tick / 90) % 17) - 1,
      y = (i * 2.43) % 8;
    line(
      [
        [x, y],
        [x + 0.32, y],
      ],
      '#2c4b68',
      0.02,
    );
  }
  box(-0.1, 1.5, 6.6, 5, '#243849', '#54738b');
  for (let x = 0.2; x < 6.5; x += 0.4)
    line(
      [
        [x, 1.54],
        [x, 6.46],
      ],
      '#314858',
    );
  for (const y of [1.62, 6.12]) {
    for (let x = 0.3; x < 6.5; x += 1.35) box(x, y, 0.24, 0.24, '#132234', '#668092');
  }
  const [a, b] = s.deck;
  ctx.save();
  ctx.translate(...a);
  ctx.rotate(Math.atan2(b[1] - a[1], b[0] - a[0]));
  line(
    [
      [-0.13, -0.13],
      [5.48, -0.13],
      [6.05, 1.85],
      [5.48, 3.83],
      [-0.13, 3.83],
    ],
    blue,
    0.05,
    '#183559',
  );
  box(0, 0, 5.5, 3.7, '#214571', '#598ac9');
  for (const y of [0.23, 3.26]) {
    for (let x = 0.22; x < 5.4; x += 0.34) box(x, y, 0.18, 0.18, '#142940', '#4b7095');
  }
  line(
    [
      [0.4, 1.85],
      [4.94, 1.85],
    ],
    '#78a4cf',
    0.025,
    '',
    [0.12, 0.11],
  );
  ctx.restore();
  const color = s.gate === 'Closed' ? red : gold;
  line(s.plank, '#17212b', 0.66);
  line(s.plank, color, 0.51);
  line(s.plank, '#5d492e', 0.42);
  line(s.plank, color, 0.042, '', [0.14, 0.14]);
  s.plank.forEach((p) => disc(p, 0.15, color));
  text(2.65, 1.05, 'PIER  /  00');
  text(12.3, 1.05, 'SHIP  /  01', blue);
  text(8, 7.35, 'GANGPLANK  ·  ' + s.gate.toUpperCase(), color);
  s.agents.forEach((p) => crew(p, mint));
}
function yard(s) {
  for (const tri of s.mesh) line(tri, '#416285', 0.016, '#24476977');
  for (const tri of s.masks) line(tri, '#b8785f', 0.02, '#a4553444');
  for (const [a, b] of s.spans)
    line(
      [
        [8, a],
        [8, b],
      ],
      blue,
      0.095,
    );
  if (scene === 2 && !s.variant) {
    for (let i = 0; i < 16; i++) box(7.5, i / 2 + 0.025, 0.5, 0.45, '#684b31', gold);
  }
  for (const [x, y] of s.boxes) {
    box(x - 0.75, y - 0.75, 1.5, 1.5, '#eea44c19', '#b37e4a');
    box(x - 0.5, y - 0.5, 1, 1, '#6b492d', gold);
    for (const d of [-0.4, 0.4])
      line(
        [
          [x + d, y - 0.4],
          [x - d, y + 0.4],
        ],
        gold,
      );
  }
  line(s.route, mint, 0.065);
  for (const p of s.route) disc(p, 0.095, mint);
  disc([1.5, 4], 0.19, mint);
  disc([14.5, 4], 0.2, '#112634', mint);
  text(1.5, 3.48, 'START');
  text(14.5, 3.48, 'GOAL');
  text(2.1, 0.65, 'TILE  /  00');
  text(13.9, 0.65, 'TILE  /  01');
}
function crowd(s) {
  for (const wall of s.walls) line(wall, gold, s.eroded ? 0.045 : 0.12);
  for (const d of [-1, 1]) {
    const x = 8 + 4 * d;
    const color = d < 0 ? mint : blue;
    text(x, 0.88, d < 0 ? 'EASTBOUND' : 'WESTBOUND', color);
    line(
      [
        [x + d, 7.25],
        [x - d, 7.25],
        [x - 0.72 * d, 7],
        [x - d, 7.25],
        [x - 0.72 * d, 7.5],
      ],
      color,
      0.05,
    );
  }
  s.agents.forEach((p, i) => crew(p, i % 2 ? blue : mint));
}
function draw(s) {
  const scale = canvas.width / 16;
  ctx.setTransform(scale, 0, 0, scale, 0, 0);
  ctx.fillStyle = '#0c1521';
  ctx.fillRect(0, 0, 16, 8);
  ctx.lineJoin = 'round';
  for (let i = 0; i <= 16; i++) {
    line(
      [
        [i, 0],
        [i, 8],
      ],
      '#1a2a3c',
      0.015,
    );
    if (i <= 8)
      line(
        [
          [0, i],
          [16, i],
        ],
        '#1a2a3c',
        0.015,
      );
  }
  [harbor, yard, yard, crowd][scene](s);
}
function inspect(s) {
  switch (scene) {
    case 0:
      return [
        s.gate,
        [
          ['Boarded', `${s.boarded} / 6`],
          [
            'Link length',
            Math.hypot(s.plank[1][0] - s.plank[0][0], s.plank[1][1] - s.plank[0][1]).toFixed(2) +
              ' m',
          ],
        ],
        { Open: 'Drain gangplank', DrainOnly: 'Close gangplank', Closed: 'Open gangplank' }[s.gate],
        {
          Open: 'Open admits new crossings. Drain lets the current travelers finish.',
          DrainOnly: 'Only committed crossings continue. Closing returns travelers to the pier.',
          Closed: 'No crossings admitted. The crew waits on the pier.',
        }[s.gate],
      ];
    case 1:
      return [
        s.phase,
        [
          ['Boxes', `${s.boxes.length} / 12`],
          ['Masked faces', s.masks.length],
          ['Open intervals', s.spans.length],
        ],
        s.boxes.some(([x, y]) => Math.abs(x - 8) <= 0.6 && Math.abs(y - 4) <= 0.6)
          ? 'Remove center box'
          : 'Place center box',
        s.phase === 'Deferred'
          ? 'The mask is still active. Remove a box to retry.'
          : s.boxes.length === 12
            ? 'Box limit reached. Click a box to remove it.'
            : 'A mask blocks affected faces until the coupled tiles publish together.',
      ];
    case 2:
      return [
        s.variant ? 'Breached' : 'Sealed',
        [
          ['Tile variant', s.variant],
          ['Route', s.route.length ? 'Complete' : 'Blocked'],
          ['PortalDelta', s.delta.length],
        ],
        s.variant ? 'Repair wall' : 'Breach wall',
        s.delta.join('\n') || 'Breach the wall to register a crossing in both directions.',
      ];
    case 3:
      return [
        'ORCA',
        [
          ['Crossed', `${s.crossed} / 30`],
          ['Fallbacks', s.fallback],
          ['Boundary', s.eroded ? 'Eroded' : 'Solid'],
        ],
        s.eroded ? 'Use solid boundary' : 'Use eroded boundary',
        s.eroded
          ? 'ErodedAgentCenter walls include the agent radius.'
          : 'SolidBoundary walls let the solver apply the agent radius.',
      ];
  }
}
function refresh() {
  const s = (state = JSON.parse(sim.render_state_json()));
  draw(s);
  const [status, metrics, action, detail] = inspect(s);
  $('tick').textContent = `TICK ${String(s.tick).padStart(6, '0')}`;
  $('status').textContent = status;
  $('action').textContent = action;
  $('detail').textContent = detail;
  metrics.forEach(([key, value], i) => {
    let row = $('metrics').children[i];
    if (!row) {
      row = document.createElement('div');
      row.className = 'row';
      row.append(document.createElement('span'), document.createElement('b'));
      $('metrics').append(row);
    }
    row.firstChild.textContent = key;
    row.lastChild.textContent = value;
  });
  $('saved').textContent = 'Tick ' + s.savedTick;
  $('hashes').hidden = !s.digest;
  $('digest').textContent = s.digest;
  $('match').textContent = s.digest === s.savedDigest ? 'Matches saved digest' : 'Saved digest';
  $('prior').hidden = s.digest === s.savedDigest;
  $('prior').textContent = s.savedDigest;
  $('pause').textContent = running ? 'Pause' : 'Resume';
}
function select(i) {
  scene = i;
  sim.set_scenario(i);
  running = true;
  accumulator = 0;
  tabs.forEach((tab, j) => tab.setAttribute('aria-pressed', i === j));
  const [title, hint, legend] = scenes[i];
  $('title').textContent = title;
  $('hint').textContent = hint;
  $('metrics').replaceChildren();
  $('event').textContent = 'Rollback pauses at the saved tick.';
  document.querySelector('.legend').replaceChildren(
    ...legend.map(([label, color]) => {
      const item = document.createElement('i');
      item.textContent = label;
      item.style.color = color;
      return item;
    }),
  );
  canvas.style.cursor = i === 1 ? 'crosshair' : 'default';
  refresh();
}
function frame(now) {
  if (running) {
    accumulator += Math.min(150, now - last);
    if (accumulator >= 1000 / 30) {
      while (accumulator >= 1000 / 30) {
        sim.step();
        accumulator -= 1000 / 30;
      }
      refresh();
    }
  }
  last = now;
  requestAnimationFrame(frame);
}
async function start() {
  const { default: init, SandboxSim } = await import('./pkg/hodox_sandbox.js');
  await init();
  sim = new SandboxSim();
  $('runtime').textContent = 'WASM32';
  tabs.forEach((tab, i) => (tab.onclick = () => select(i)));
  $('reset').onclick = () => select(scene);
  $('pause').onclick = () => {
    running = !running;
    refresh();
  };
  $('step').onclick = () => {
    running = false;
    sim.step();
    refresh();
  };
  $('capture').onclick = () => {
    sim.capture_snapshot();
    $('event').textContent = 'Saved tick ' + state.tick + '.';
    refresh();
  };
  $('restore').onclick = () => {
    running = false;
    sim.restore_snapshot();
    $('event').textContent = 'Restored tick ' + state.savedTick + '. Paused.';
    refresh();
  };
  $('action').onclick = () => {
    [
      () => sim.toggle_gate(),
      () => sim.toggle_obstacle(8, 4),
      () => sim.toggle_breach(),
      () => sim.toggle_clearance(),
    ][scene]();
    refresh();
  };
  canvas.onclick = (e) => {
    if (scene !== 1) return;
    const r = canvas.getBoundingClientRect();
    sim.toggle_obstacle(
      ((e.clientX - r.left) * 16) / r.width,
      ((e.clientY - r.top) * 8) / r.height,
    );
    refresh();
  };
  new ResizeObserver(() => {
    canvas.width = Math.round(canvas.clientWidth * devicePixelRatio);
    canvas.height = Math.round(canvas.width / 2);
    if (state) draw(state);
  }).observe(canvas);
  select(0);
  requestAnimationFrame(frame);
}
start().catch((error) => {
  $('runtime').textContent = 'Offline';
  $('title').textContent = 'Could not load the simulation';
  $('hint').textContent =
    'Build the WebAssembly bindings and serve the demo as described in the README.';
  console.error(error);
});
