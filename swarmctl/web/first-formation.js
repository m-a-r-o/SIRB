/* Swarm onboarding. This module has no command transport or fleet state. */
'use strict';
function createSwarmGuide(load = async shape => {
  const response = await fetch('/practice/first-formation/' + shape);
  if (!response.ok) throw new Error('Practice unavailable');
  return response.json();
}) {
  const seenKey = 'sirb-swarm-intro-v1';
  const help = document.getElementById('swHelp');
  const trial = document.getElementById('swTry');
  const dlg = document.createElement('dialog');
  dlg.id = 'swLesson';
  dlg.setAttribute('aria-labelledby', 'swTitle');
  dlg.innerHTML = `
    <header><span id="swKicker">SIRB &nbsp; / &nbsp; SWARM</span>
      <button type="button" aria-label="Close guide" aria-keyshortcuts="Escape" id="swClose">Close · Esc &nbsp;×</button></header>
    <h2 id="swTitle" tabindex="-1"></h2>
    <div id="swWelcome">
      <p>Use Swarm to coordinate how a group of drones moves together. The behavior you choose determines how they work together.</p>
      <section class="sw-note">
        <b>Work down the steps</b>
        <p>The Swarm tab lists the tasks in order, from connecting drones to landing. A tick means a step is done.</p>
        <b>Plan on the ground</b>
        <p>Choose drones and preview a formation before takeoff. Editing the setup won’t move them.</p>
        <b>Start in the air</b>
        <p>For this first formation, the followers must be airborne. Use Check to see what still needs attention.</p>
      </section>
      <details id="swInstructions">
        <summary>Show steps and one-minute video</summary>
        <ol>
          <li>Choose <b>Try 3 simulated drones</b> for a separate exercise. Pick V or Line, then follow the prompts to run the square.</li>
          <li>For an editable fleet, use <b>Simulate</b>, then return to Swarm. <b>Step 2</b> sets the members and the leader.</li>
          <li><b>Step 3</b> sets the shape. In Fast, use <b>Add square</b> or <b>Draw route</b>. Click points in order, drag to adjust and choose <b>Close loop</b> to return to point 1. Select <b>Done drawing</b>.</li>
          <li><b>Step 4</b> takes off the members that are still on the ground, after you confirm them.</li>
          <li><b>Step 5</b> checks the formation and starts it. <b>Step 6</b> follows it. A planned route starts after the formation settles. For manual movement use <b>Fly leader here…</b> instead.</li>
          <li>Stop formation ends coordination. <b>Step 7</b> brings the drones down. End simulation removes the virtual fleet.</li>
        </ol>
        <p>The video was recorded with the earlier layout, so its tabs and button names differ. Follow the steps above.</p>
        <video id="swVideo" controls preload="none" aria-label="One-minute Swarm tutorial with captions"></video>
        <p id="swNoVideo" hidden>Video unavailable. You can still follow the steps above.</p>
      </details>
      <footer><button id="swSkip">Continue to Swarm</button>
        <button id="swBegin" class="primary">Try 3 simulated drones</button></footer>
    </div>
    <div id="swPractice" hidden>
      <p>Three simulated drones. This exercise is separate from your fleet.</p>
      <div class="sw-stage">
        <svg id="swPlot" viewBox="0 0 330 270" role="img" aria-label="Simulated formation">
          <defs><pattern id="swDots" width="14" height="14" patternUnits="userSpaceOnUse">
            <circle cx="7" cy="7" r="1" fill="currentColor" opacity=".17"/></pattern></defs>
          <rect width="330" height="270" fill="url(#swDots)"/>
          <g id="swPath"></g>
          <g id="swMarkers"></g>
        </svg>
        <div class="sw-roster">
          <label for="swShape">Formation</label>
          <select id="swShape"><option value="v">V formation</option><option value="line">Line abreast</option></select>
          <div><b>1 &nbsp; Leader</b><span>Drone 1</span></div>
          <div><b>2 &nbsp; Follower</b><span>Drone 2</span></div>
          <div><b>3 &nbsp; Follower</b><span>Drone 3</span></div>
        </div>
      </div>
      <div class="sw-state" role="status"><strong id="swStep"></strong><p id="swHint"></p></div>
      <footer><button id="swReset">Reset</button>
        <button id="swNext" class="primary"></button></footer>
    </div>`;
  document.body.append(dlg);
  const el = id => dlg.querySelector('#sw' + id);
  const next = el('Next'), shape = el('Shape');
  const video = el('Video');
  el('Instructions').ontoggle = () => {
    if (!el('Instructions').open) video.pause();
    else if (!video.hasAttribute('src')) video.src = 'SIRB-Swarm-workflow.mp4';
  };
  video.onerror = () => { video.hidden = true; el('NoVideo').hidden = false; };
  dlg.addEventListener('close', () => {
    video.pause();
    el('Instructions').open = false;
  });
  let seen = false, busy = false, generation = 0, animation = 0, data, stage;
  try { seen = localStorage.getItem(seenKey) === 'yes'; } catch {}
  function cancel() {
    generation++;
    cancelAnimationFrame(animation);
  }
  function close() {
    cancel();
    dlg.close();
  }
  function open(practice) {
    if (busy || (!dlg.open && document.querySelector('dialog[open]'))) return;
    video.pause();
    el('Instructions').open = false;
    el('Welcome').hidden = practice;
    el('Practice').hidden = !practice;
    el('Title').textContent = practice ? 'First formation' : 'Getting started with Swarm';
    el('Kicker').textContent = practice ? 'FAST SIMULATOR  /  PRACTICE' : 'SIRB  /  SWARM';
    if (!dlg.open) dlg.showModal();
    el('Title').focus({preventScroll:true});
    dlg.scrollTop = 0;
    seen = true;
    try { localStorage.setItem(seenKey, 'yes'); } catch {}
    if (practice) {
      shape.value = 'v';
      reset();
    }
  }
  function message(title, hint, action) {
    el('Step').textContent = title;
    el('Hint').textContent = hint;
    next.disabled = !action;
    next.textContent = action || 'Simulating…';
  }
  // The lesson uses relative metres only. No map coordinates or connected IDs.
  function point(x, y, loop) {
    return loop ? [101 + x * 4, 206 - y * 4] : [165 + x * 7, 113 - y * 7];
  }
  function plot(frame, loop = false) {
    const dots = frame.map(([x,y]) => point(x,y,loop));
    const lines = [1,2].map(i => `<path d="M${dots[0]} L${dots[i]}" stroke="currentColor" stroke-dasharray="4 4" opacity=".4"/>`).join('');
    el('Markers').innerHTML = lines + dots.map(([x,y],i) => `
      <g transform="translate(${x},${y})">
        <circle r="15" fill="${['#006da8','#146658','#87501b'][i]}" stroke="white" stroke-width="2"/>
        <text y="5" text-anchor="middle" font-size="14" font-weight="700" fill="white">${i+1}</text>
      </g>`).join('');
    el('Plot').setAttribute('aria-label', (loop ? 'Four-corner loop. ' : '') +
      shape.selectedOptions[0].textContent + '. Drone 1 leads, drones 2 and 3 follow.');
  }
  function showRoute() {
    const corners = data.corners.map(([x,y]) => point(x,y,true));
    el('Path').innerHTML = `<polygon points="${corners.join(' ')}" fill="none" stroke="var(--accent)" stroke-width="2" stroke-dasharray="6 4"/>` +
      corners.map(([x,y],i) => `<g transform="translate(${x},${y})">
        <circle r="4" fill="var(--accent)"/>
        <text x="0" y="${i===1||i===2 ? -24 : 24}" text-anchor="middle" fill="currentColor" font-size="12">${'ABCD'[i]}</text>
      </g>`).join('');
    plot(data.join.at(-1), true);
  }
  async function reset() {
    cancel();
    const id = generation;
    stage = 'loading';
    shape.disabled = false;
    el('Path').replaceChildren();
    el('Markers').replaceChildren();
    message('Preparing practice…', '', null);
    try {
      const sample = await load(shape.value);
      if (generation !== id) return;
      data = sample;
      stage = 'ground';
      plot(data.join.at(-1));
      message('1 of 3  ·  Preview on the ground', 'Choose a shape. The diagram shows the planned positions. Your drones stay on the ground until you start the simulation.', 'Simulate takeoff');
    } catch {
      if (id !== generation) return;
      stage = 'error';
      message('Practice could not load', 'Check the connection to SIRB and try again.', 'Try again');
    }
  }
  function play(frames, done, loop = false) {
    const id = generation, started = performance.now();
    const reduced = matchMedia('(prefers-reduced-motion: reduce)').matches;
    let leg = -1;
    function draw(now) {
      if (id !== generation || !dlg.open) return;
      const elapsed = Math.max(0, now - started);
      const i = reduced ? frames.length - 1 : Math.min(frames.length - 1, Math.floor(elapsed / 40));
      const frame = frames[i];
      plot(frame, loop);
      if (loop) {
        const n = data.arrivals.filter(k => k <= i).length;
        if (leg !== n) {
          leg = n;
          el('Step').textContent = n === 4 ? 'Back at A' : 'Leg ' + (n + 1) + ' of 4  ·  ' + 'ABCD'[n] + ' → ' + 'BCDA'[n];
        }
      } else if (frames === data.takeoff) {
        el('Hint').textContent = 'Three simulated drones climbing together · ' + Math.round(frame[0][2]) + ' m';
      }
      if (i === frames.length-1) done();
      else animation = requestAnimationFrame(draw);
    }
    draw(started);
  }
  next.onclick = () => {
    switch (stage) {
      case 'error': return reset();
      case 'ground':
        shape.disabled = true;
        message('Simulated takeoff', '', null);
        play(data.takeoff, () => {
          stage = 'air';
          message('2 of 3  ·  All three are airborne', 'Drone 1 leads. Watch drones 2 and 3 move from their starting positions into the selected shape.', 'Start practice formation');
        });
        break;
      case 'air':
        message('Joining the formation', 'The leader stays in place while both followers move.', null);
        play(data.join, () => {
          stage = 'formed';
          message('3 of 3  ·  Formation in position', 'Now preview a sample route. The leader will visit four corners and return to the first.', 'Preview square');
        });
        break;
      case 'formed':
        stage = 'preview';
        showRoute();
        message('Square route  ·  A → B → C → D → A', 'The dotted line is the leader’s route. The formation stays oriented north. This example cannot be uploaded.', 'Run simulated loop');
        break;
      case 'preview':
        message('Following the square', 'The two followers move with the leader. Watch all three return to the start.', null);
        play(data.route, () => {
          stage = 'done';
          message('Practice complete  ·  4 of 4 legs', 'All three simulated drones are back in formation. Reset to try a different shape.', 'Finish practice');
        }, true);
        break;
      case 'done': close();
    }
  };
  el('Reset').onclick = shape.onchange = reset;
  el('Begin').onclick = trial.onclick = () => open(true);
  help.onclick = () => open(false);
  el('Close').onclick = el('Skip').onclick = close;
  dlg.addEventListener('cancel', cancel);
  return {
    visit() { if (!seen) open(false); },
    monitor(active) {
      busy = active;
      if (active && dlg.open) close();
      trial.disabled = active;
      help.disabled = active;
      help.title = active ? 'Practice is unavailable during a flight or active formation.' : '';
      trial.title = help.title;
    }
  };
}
