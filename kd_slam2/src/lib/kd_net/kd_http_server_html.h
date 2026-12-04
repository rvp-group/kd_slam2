#include <string>

static const std::string static_page_body=R"HTML(
<button onclick="fetch('/start',{method:'POST'})">Start</button>
<button onclick="fetch('/stop',{method:'POST'})">Stop</button>
<style>
.hud   { margin:2px 0; }
.hud b { font-family:monospace; font-size:small; }
.hud pre { margin:0; padding:2px 4px; border:1px solid #888;
           white-space:pre-wrap; font-size:small; }
</style>
<div id=huds></div>
<pre id=log style="height:70vh; overflow-y:auto; border:1px solid #888"></pre>
<script>
const HUD_KINDS = [['frame','Frame'], ['odom','Odometry'], ['vel_pred','Velocity pred'], ['vel_corr','Velocity corr'], ['tree','Tree'],
                   ['proc','Processed'], ['mop','Mop'], ['other','Other']];
const huds = document.getElementById('huds');
const log  = document.getElementById('log');
const es   = new EventSource('/events');
const MAX_LINES = 500;
let lines   = [];
let hudPre  = {};
let hudText = {};
let pending = false;

for (const [kind, title] of HUD_KINDS) {
    const div = document.createElement('div');
    div.className = 'hud';
    div.innerHTML = '<b>' + title + '</b><pre></pre>';
    huds.appendChild(div);
    hudPre[kind] = div.querySelector('pre');
    hudText[kind] = '';
    es.addEventListener('hud_' + kind, e => {
        hudText[kind] = e.data;
        schedule();
    });
}

function draw() {
    pending = false;
    for (const kind in hudPre) hudPre[kind].textContent = hudText[kind];
    log.textContent = lines.join('\n');
    log.scrollTop = log.scrollHeight;
}

function schedule() {
    if (pending) return;
    pending = true;
    requestAnimationFrame(draw);
}

es.addEventListener('log', e => {
    for (const l of e.data.split('\n')) lines.push(l);
    if (lines.length > MAX_LINES) lines = lines.slice(-MAX_LINES);
    schedule();
});
</script>
)HTML";
