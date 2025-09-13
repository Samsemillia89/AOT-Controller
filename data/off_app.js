/* -----------------------------
   Offroad WebUI – off_app.js (clean, unified)
   - Page switching / light toggles
   - Live status via SSE (fallback to polling)
   - Theme from ESP (bg + accent)
   - TPMS polling
   - Collapsible cards
--------------------------------*/
// Höhe offener Karten neu berechnen (wenn die Seite sichtbar wird)
function recalcOpenLightCards() {
    document
        .querySelectorAll('#relayPage .light-card:not(.collapsed) .light-body')
        .forEach(body => {
            body.style.maxHeight = 'none';           // kurz freigeben
            const h = body.scrollHeight || 0;
            body.style.maxHeight = h + 'px';         // genaue Höhe setzen
        });
}

// ---------- Page switching ----------
function switchPage(pageId) {
    document.querySelectorAll('.page').forEach(p => p.classList.remove('active'));
    const page = document.getElementById(pageId);
    if (page) page.classList.add('active');

    // bottom nav icons (optional)
    const set = (id, src) => { const el = document.getElementById(id); if (el) el.src = src; };
    set("icon-status", "images/menu/MBB.png");
    set("icon-battery", "images/menu/BBB.png");
    set("icon-relay", "images/menu/LBB.png");
    set("icon-settings", "images/menu/SBB.png");

    if (pageId === "statusPage") set("icon-status", "images/menu/MBL.png");
    else if (pageId === "batteryPage") set("icon-battery", "images/menu/BBL.png");
    else if (pageId === "relayPage") {
        document.getElementById("icon-relay").src = "images/menu/LBL.png"; syncLightUIFromState();

        // WICHTIG: jetzt ist die Seite sichtbar -> Höhen neu messen
        recalcOpenLightCards();
        // zur Sicherheit nach einem Frame nochmal (Layout-Flush)
        requestAnimationFrame(recalcOpenLightCards);
    }
    else if (pageId === "settingsPage") set("icon-settings", "images/menu/SBL.png");
}

// ---------- Light toggles ----------
const lightsState = {
    front_left: false, front_right: false, spot_light: false, flood_light: false,
    rear_left: false, rear_right: false, tail_light: false, tent: false, awning: false, rear_work: false
};

function toggleLight(button) {
    const img = button.querySelector('img');
    const stateElem = document.getElementById('state-' + button.dataset.key);
    const isOn = button.classList.toggle('active');
    const imgOn = button.dataset.imgOn || (img && img.src);
    const imgOff = button.dataset.imgOff || (img && img.src);
    if (img) img.src = isOn ? imgOn : imgOff;
    if (stateElem) stateElem.textContent = isOn ? 'AN' : 'AUS';
    // Optional: zum ESP melden
    // fetch(`/toggle?light=${encodeURIComponent(button.dataset.key)}&state=${isOn?1:0}`).catch(()=>{});
}

function syncLightUIFromState() {
    Object.keys(lightsState).forEach(key => {
        const btn = document.querySelector(`.light-toggle[data-key="${key}"]`);
        if (!btn) return;
        const img = btn.querySelector('img');
        const stateEl = document.getElementById(`state-${key}`);
        const imgOn = btn.dataset.imgOn || (img && img.src);
        const imgOff = btn.dataset.imgOff || (img && img.src);
        if (lightsState[key]) {
            btn.classList.add('active');
            if (img && imgOn) img.src = imgOn;
            if (stateEl) stateEl.textContent = 'AN';
        } else {
            btn.classList.remove('active');
            if (img && imgOff) img.src = imgOff;
            if (stateEl) stateEl.textContent = 'AUS';
        }
    });
}

// ---------- Collapsible helper ----------
function ensureOpenHeight(el) {
    el.style.maxHeight = 'none';
    const h = el.scrollHeight;
    el.style.maxHeight = h + 'px';
}

function initCollapsibles() {
    document.querySelectorAll('.light-card').forEach(card => {
        const btn = card.querySelector('.card-toggle');
        const body = card.querySelector('.light-body');
        if (!btn || !body) return;

        const cardKey = (card.dataset.card || '').toLowerCase(); // "car"|"accessory"|...
        const storageKey = 'card-collapsed-' + cardKey;
        const saved = localStorage.getItem(storageKey);
        let shouldCollapse = saved === 'true' ? true : saved === 'false' ? false : (cardKey === 'accessory');

        if (shouldCollapse) {
            card.classList.add('collapsed');
            btn.setAttribute('aria-expanded', 'false');
            body.style.maxHeight = '0px';
        } else {
            card.classList.remove('collapsed');
            btn.setAttribute('aria-expanded', 'true');
            ensureOpenHeight(body);
        }

        body.querySelectorAll('img').forEach(img => {
            if (!img.complete) {
                img.addEventListener('load', () => { if (!card.classList.contains('collapsed')) ensureOpenHeight(body); });
            }
        });

        btn.addEventListener('click', () => {
            const isCollapsed = card.classList.toggle('collapsed');
            btn.setAttribute('aria-expanded', String(!isCollapsed));
            if (isCollapsed) {
                body.style.maxHeight = body.scrollHeight + 'px';
                requestAnimationFrame(() => { body.style.maxHeight = '0px'; });
            } else {
                ensureOpenHeight(body);
            }
            localStorage.setItem(storageKey, String(isCollapsed));
        });

        window.addEventListener('resize', () => { if (!card.classList.contains('collapsed')) ensureOpenHeight(body); });
    });
}

// ---------- Utilities ----------
const $ = id => document.getElementById(id);
const pad2 = n => (n < 10 ? "0" + n : "" + n);
const setText = (id, v) => { const el = $(id); if (el) el.textContent = v; };
const setSrc = (id, src) => { const el = $(id); if (el && el.getAttribute('src') !== src) el.setAttribute('src', src); };

// ---------- SINGLETON EventSource ----------
function getES() {
    if (!('EventSource' in window)) return null;
    if (!window.__offroad_es) {
        try { window.__offroad_es = new EventSource('/events'); } catch (e) { window.__offroad_es = null; }
    }
    return window.__offroad_es;
}

// ---------- Live Status (SSE + fallback) ----------
(function () {
    let lastPitchFrame = -1, lastRollFrame = -1;
    let pollTimer = null, lastMsg = 0;

    // Winkel sowohl für "neue" (…ValNum/…ValUnit) als auch "alte" (…Val) IDs setzen
    function setAngleBlock(prefix, val) {
        if (typeof val !== 'number' || !isFinite(val)) return;
        const n = Math.round(val);
        const num = document.getElementById(prefix + 'ValNum');   // neuer Split (Zahl)
        const comb = document.getElementById(prefix + 'Val');      // alter, kombinierter Text
        if (num) num.textContent = n;
        if (comb) comb.innerHTML = n + '<span class="unit accent">°</span>';
    }

    // sorge dafür, dass alle Unit-Spans die Akzentklasse haben
    function ensureAccentUnits() {
        [
            'flPU', 'frPU', 'rlPU', 'rrPU',   // Druck-Einheit
            'flTU', 'frTU', 'rlTU', 'rrTU'    // Temp-Einheit
        ].forEach(id => document.getElementById(id)?.classList.add('unit', 'accent'));
    }
    document.addEventListener('DOMContentLoaded', ensureAccentUnits);

    function applyStatus(s) {
        if (!s) return;
        if (s.angles) {
            setAngleBlock('pitch', s.angles.pitch);
            setAngleBlock('roll', s.angles.roll);
            if (typeof s.angles.pitch === 'number') {
                const v = Math.round(s.angles.pitch);
                setText('pitchValNum', v);
                const old = $('pitchVal'); if (old) old.textContent = v + '°'; // Fallback für altes HTML
            }
            if (typeof s.angles.roll === 'number') {
                const v = Math.round(s.angles.roll);
                setText('rollValNum', v);
                const old = $('rollVal'); if (old) old.textContent = v + '°';
            }
            const pn = $('pitchNeedle'), rn = $('rollNeedle');
            if (pn) pn.style.transform = `rotate(${s.angles.pitch}deg)`;
            if (rn) rn.style.transform = `rotate(${s.angles.roll}deg)`;
        }
        if (typeof s.pitchFrame === 'number' && s.pitchFrame !== lastPitchFrame) {
            setSrc('pitchImg', `images/pitch/PITCH_${pad2(s.pitchFrame)}.png`);
            lastPitchFrame = s.pitchFrame;
        }
        if (typeof s.rollFrame === 'number' && s.rollFrame !== lastRollFrame) {
            setSrc('rollImg', `images/roll/ROLL_${pad2(s.rollFrame)}.png`);
            lastRollFrame = s.rollFrame;
        }
        if (s.batteries) {
            if (isFinite(s.batteries.mainV)) setText('mainV', s.batteries.mainV.toFixed(2));
            if (isFinite(s.batteries.auxV)) setText('auxV', s.batteries.auxV.toFixed(2));
        }
    }

    function startPolling() {
        if (pollTimer) return; // already polling
        const poll = async () => { try { const r = await fetch('/api/status', { cache: 'no-store' }); applyStatus(await r.json()); } catch { } };
        poll(); pollTimer = setInterval(poll, 200); // 5 Hz
    }

    function preload(dir, base, from, to) {
        for (let i = from; i <= to; i++) { const im = new Image(); im.src = `${dir}/${base}_${pad2(i)}.png`; }
    }

    document.addEventListener('DOMContentLoaded', () => {
        // Frames vorladen
        preload('images/pitch', 'PITCH', 27, 45);
        preload('images/roll', 'ROLL', 8, 26);

        const es = getES();
        if (es) {
            es.addEventListener('status', e => { lastMsg = Date.now(); try { applyStatus(JSON.parse(e.data)); } catch { } });
            // wenn Events ausbleiben -> Poll starten
            setTimeout(() => { if (!lastMsg) startPolling(); }, 1500);
            setInterval(() => { if (lastMsg && Date.now() - lastMsg > 1500) startPolling(); }, 1000);
        } else {
            startPolling();
        }
    });
})();

// ---------- Theme (from ESP) ----------
(function () {
    const setVar = (k, v) => document.documentElement.style.setProperty(k, v);
    function shade(hex, p) {
        if (!hex || hex[0] !== '#' || (hex.length !== 7 && hex.length !== 4)) return hex;
        const h = hex.length === 7 ? hex : '#' + [hex[1], hex[1], hex[2], hex[2], hex[3], hex[3]].join('');
        const n = parseInt(h.slice(1), 16);
        let r = (n >> 16) & 255, g = (n >> 8) & 255, b = n & 255;
        const t = p < 0 ? 0 : 255, f = Math.abs(p);
        r = Math.round((t - r) * f + r);
        g = Math.round((t - g) * f + g);
        b = Math.round((t - b) * f + b);
        return '#' + ((1 << 24) + (r << 16) + (g << 8) + b).toString(16).slice(1).toUpperCase();
    }
    function applyTheme(t) {
        if (!t) return;
        if (t.bg) setVar('--bg', t.bg);
        if (t.accent) setVar('--accent', t.accent);
        // abgeleitete Töne (opt.)
        const bg = t.bg || getComputedStyle(document.documentElement).getPropertyValue('--bg').trim() || '#10131A';
        setVar('--card', shade(bg, +0.06));
        setVar('--border', shade(bg, +0.12));
        setVar('--text', '#E6EDF3');
    }
    document.addEventListener('DOMContentLoaded', () => {
        fetch('/api/theme', { cache: 'no-store' }).then(r => r.json()).then(applyTheme).catch(() => { });
        const es = getES();
        if (es) es.addEventListener('theme', e => { try { applyTheme(JSON.parse(e.data)); } catch { } });
    });
})();

// ---------- TPMS (poll 1 Hz) ----------
(function () {
    function set(id, v) { const el = document.getElementById(id); if (el) el.textContent = v; }
    function fill(prefix, o) {
        if (!o) { return; }
        if (typeof o.pressure === 'number') set(prefix + 'P', o.pressure.toFixed(o.p_unit === 'bar' ? 2 : 1));
        if (o.p_unit) set(prefix + 'PU', o.p_unit);
        if (typeof o.temp === 'number') set(prefix + 'T', o.temp.toFixed(1));
        if (o.t_unit) set(prefix + 'TU', o.t_unit);
        if (typeof o.voltage === 'number') set(prefix + 'V', o.voltage.toFixed(2));
    }
    async function poll() {
        try {
            const r = await fetch('/api/tpms', { cache: 'no-store' });
            const t = await r.json();
            fill('fl', t.fl); fill('fr', t.fr); fill('rl', t.rl); fill('rr', t.rr);
        } catch { }
    }
    document.addEventListener('DOMContentLoaded', () => { poll(); setInterval(poll, 1000); });
})();

// ---------- Collapsibles init on load ----------
document.addEventListener('DOMContentLoaded', initCollapsibles);
