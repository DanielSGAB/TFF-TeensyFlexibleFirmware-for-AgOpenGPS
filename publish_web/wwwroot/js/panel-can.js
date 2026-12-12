// panel-can.js — the CAN tab (port of MainForm.Strip.cs, CanEngage, CanSniff, CanPress).
// Steering brand, tractor engage button, listen mode ($PCSNIF through the host as 'cansniff' messages) and the press test.
// The press test runs here in the page (it only evaluates the listen-mode data); the sniff table is merged per id from the sentences.
(function () {
  var root = document.getElementById('tab-can');
  var banner = el('div', { class: 'banner muted' });
  var body = el('fieldset');
  root.appendChild(banner); root.appendChild(body);
  function has(v) { return v !== null && v !== undefined; }
  function say(lbl, text, cls) { lbl.textContent = text; lbl.className = 'line ' + (cls || ''); lbl.hidden = !text; }
  function hex(v, n) { var s = Number(v).toString(16).toUpperCase(); while (s.length < (n || 0)) s = '0' + s; return s; }
  var ce = { avail: false, synced: false, updating: false, storedId: -1, storedOn: false, steerOnCan3: false, tabTicked: false };
  var sn = { listening: false, rateNow: 250, stoppedAt: 0, entries: {}, selected: null };
  var last = null;

  // --- visibility of the CAN tab: CAN valve, the check box on the Vehicle tab, a stored engage button or listening -------------------
  window.updateCanTab = function () {
    var v = window.vehicleState || {};
    tabs.setVisible('can', v.motorSel === 2 || !!v.canTab || ce.storedOn || sn.listening);
  };

  // --- steering brand -------------------------------------------------------------------------------------------------------------
  var BRANDS = [[8, 'No CAN - classic PWM/relay'], [0, 'Claas'], [1, 'Valtra / Massey Ferguson'], [2, 'Case IH / New Holland'], [3, 'Fendt'], [4, 'JCB'], [5, 'FendtOne'], [6, 'Lindner'], [7, 'AgOpenGPS - PWM/external valve (CAN active in background)']];
  var brand = RadioGroup('STEERING BRAND  -  select tractor / output mode (one at a time)', BRANDS.map(function (b) { return b[0] + ' - ' + b[1]; }), function (i) { sendCmd('SETBRAND:' + BRANDS[i][0]); });
  brand.tagReboot();   // Steg 67: the CAN filters are set at start-up
  var note = el('div', { class: 'line muted', text: 'CAN  -  the steering brand below is used only when Motor / valve drive = CAN on the Vehicle tab. The engage button and listen panels work with any motor / valve drive, but need the AIO v4.5 Micro (from its schematic): one CAN transceiver, Ampseal pins 16 (CAN-H) / 17 (CAN-L) = CAN3 on the Teensy; the tractor-side buses K-Bus (CAN1) and ISO-Bus (CAN2) have no connection on that board, so brand functions that need them (e.g. Fendt armrest, Case IH engage on K-Bus, rear hitch) cannot work on that board. The board has a 120 ohm termination resistor behind jumper JP2: keep it open when you tap an already terminated tractor bus, closed only on your own two-node bus (e.g. to a Keya motor).' });

  // --- tractor engage button ----------------------------------------------------------------------------------------------------------
  var PRESETS = [
    ['(custom)', 0, 0, 0, false],
    ['New Holland combine - engage', 0x18FFB588, 2, 0x04, false], ['Case Puma CVX 160 2015 - button behind joystick', 0x18FFB306, 2, 0x10, false],
    ['Case Puma CVX 160 2015 - armrest button', 0x18FFB031, 2, 0x10, false],
    ['(unverified) Case Puma CVX 165 2022 - armrest (byte 2, 0xC1)', 0x14FF7706, 2, 0xC1, true], ['(unverified) Case Puma CVX 165 2022 - armrest (byte 2, 0xC4)', 0x14FF7706, 2, 0xC4, true],
    ['(unverified) Case Puma CVX 165 2022 - armrest (byte 0, 0x82)', 0x14FF7706, 0, 0x82, true], ['(unverified) Case Puma CVX 165 2022 - armrest (byte 0, 0xB2)', 0x14FF7706, 0, 0xB2, true],
    ['New Holland - joystick button', 0x18FF1A03, 2, 0x15, false], ['Massey Ferguson - headland button', 0x45A, 1, 0x04, false],
    ['Massey Ferguson S-series - steering engage', 0xCFF2621, 3, 0x04, false], ['Massey Ferguson 7720 - headland button', 0x210, 1, 0x20, false],
    ['(unverified, upstream code differs) Fendt - armrest button', 0x613, 1, 0x04, false],
    ['(unverified) FendtOne - engage (whole byte; 500 kbit/s K-Bus, not CAN3)', 0xCFFD899, 3, 0xF6, true],
    ['(unverified, upstream code differs) Claas Arion - engage', 0x18EF1CD2, 2, 0xC4, false], ['(unverified) Claas Lexion - engage', 0x10374D4C, 2, 0xC4, false],
    ['(unverified, upstream code differs) Valtra - engage', 0x18EF1C32, 2, 0x01, false], ['(unverified, upstream code differs) Valtra - engage (alternative)', 0x18EF1C00, 2, 0xC4, false],
    ['(unverified, upstream code differs) JCB - engage', 0x18EFAB27, 2, 0x01, false], ['(unverified, upstream code differs) Caterpillar MT - engage', 0x18EF1CF0, 0, 0x0F, false],
    ['(unverified) McCormick - joystick', 0x18FF8306, 5, 0x08, false], ['(unverified) Case IH - engage (V-Bus)', 0x18FFBB03, 0, 0x04, false]];
  var cbOn = el('input', { type: 'checkbox' });
  var selPre = el('select', { class: 'wide' }, PRESETS.map(function (p, i) { return el('option', { value: String(i), text: p[0] }); }));
  var txtId = el('input', { type: 'text', size: '10' }), numByte = el('input', { type: 'number', min: '0', max: '7', step: '1', value: '0', style: 'width:4em' });
  var txtMask = el('input', { type: 'text', size: '5' }), cbWhole = el('input', { type: 'checkbox' });
  function toCustom() { if (!ce.updating) selPre.value = '0'; }
  selPre.addEventListener('change', function () {
    var p = PRESETS[+selPre.value]; if (!p || p[1] === 0) return;
    ce.updating = true; txtId.value = hex(p[1]); numByte.value = p[2]; txtMask.value = hex(p[3], 2); cbWhole.checked = p[4]; ce.updating = false;
  });
  txtId.addEventListener('input', toCustom); txtMask.addEventListener('input', toCustom); numByte.addEventListener('input', toCustom); cbWhole.addEventListener('change', toCustom);
  var lblCeStatus = el('div', { class: 'line' }); lblCeStatus.hidden = true;
  var lblCeLive = el('div', { class: 'line pre muted', text: 'Button frames seen: --' });
  // Steg 94: the lamp that lights up green while the tractor's engage button is pressed (the same rule as CanEngageLamp.cs in TeensyTool.Protocol).
  var CE_HELD_MS = 2500, ceLamp = { lastPresses: -1, latchUntil: -1 };
  var lampDot = el('span', { class: 'lamp', id: 'ceLamp', title: 'off' });
  var lampRow = el('div', { class: 'line' }, [lampDot, document.createTextNode(' Should light up green when your CAN connected activation button is pressed')]);
  function ceLampUpdate(d) {
    var on = false;
    if (has(d.CeOn) && d.CeOn === 1) {
      var presses = d.CePresses || 0, now = Date.now();
      if (ceLamp.lastPresses >= 0 && presses > ceLamp.lastPresses) ceLamp.latchUntil = now + CE_HELD_MS;   // a tap between two PDIAG packets is still shown
      ceLamp.lastPresses = presses;
      var held = has(d.CeLastVal) && d.CeLastVal >= 0 && has(d.CeAgeMs) && d.CeAgeMs >= 0 && d.CeAgeMs < CE_HELD_MS &&
        (d.CeMode === 1 ? d.CeLastVal === (d.CeMask || 0) : (d.CeLastVal & (d.CeMask || 0)) !== 0);
      on = held || now < ceLamp.latchUntil;
    } else { ceLamp.lastPresses = -1; ceLamp.latchUntil = -1; }
    lampDot.className = 'lamp' + (on ? ' on' : ''); lampDot.title = on ? 'pressed' : 'off';
  }
  var bSend = el('button', { type: 'button', text: 'Send to Teensy' });
  bSend.addEventListener('click', function () {
    if (!ce.avail) { say(lblCeStatus, 'No data from the Teensy (not connected, or firmware older than kin31) - not sent.', 'warn'); return; }
    var idT = txtId.value.trim().replace(/^0x/i, ''), mT = txtMask.value.trim().replace(/^0x/i, '');
    var id = /^[0-9a-fA-F]+$/.test(idT) ? parseInt(idT, 16) : NaN, mask = /^[0-9a-fA-F]+$/.test(mT) ? parseInt(mT, 16) : NaN;
    if (isNaN(id) || id === 0 || id > 0x1FFFFFFF) { say(lblCeStatus, 'CAN id must be hex, 1 - 1FFFFFFF.', 'bad'); return; }
    if (isNaN(mask) || mask === 0 || mask > 0xFF) { say(lblCeStatus, 'Mask must be hex, 01 - FF.', 'bad'); return; }
    var by = Math.max(0, Math.min(7, parseInt(numByte.value, 10) || 0));
    sendCmds(['SETCANENGID:' + hex(id), 'SETCANENGBYTE:' + by, 'SETCANENGMASK:' + hex(mask), 'SETCANENGMODE:' + (cbWhole.checked ? '1' : '0'), 'SETCANENG:' + (cbOn.checked ? '1' : '0')], 80);
    say(lblCeStatus, 'Sent. Restart the Teensy for the change to apply.', 'muted');
  });
  function fillEngage(id, by, mask) {   // from "Use selected" / "Use selected result": a changed bit is a mask bit, so "any bit" mode
    cbWhole.checked = false; txtId.value = hex(id); numByte.value = by; txtMask.value = hex(mask, 2); toCustom();
  }
  var engagePanel = el('fieldset', { class: 'group' }, [el('legend', { text: 'TRACTOR ENGAGE BUTTON  -  start / stop steering from a CAN button (CAN3)' }),
    el('div', { class: 'line muted', text: 'Listens on the steering CAN bus (CAN3) for one button frame. A press toggles steering on / off, as if the steer button had been pressed. Independent of the steering brand and of the motor drive (also works with Keya). In AgOpenGPS the steer input must be set to BUTTON (momentary): a steer SWITCH type reads the input pin and overrides this, and with no steer button the on-screen button decides. Changes take effect after the Teensy is restarted. NOT tested on hardware.' }),
    el('label', null, [cbOn, document.createTextNode(' Use a CAN button to engage / release steering'), RebootTag()]),
    el('div', { class: 'numRow' }, [el('span', { text: 'Preset:' }), selPre]),
    el('div', { class: 'numRow' }, [el('span', { text: 'CAN id (hex):' }), txtId, RebootTag(), el('span', { text: 'Data byte (0-7):' }), numByte, el('span', { text: 'Mask (hex):' }), txtMask]),
    el('label', null, [cbWhole, document.createTextNode(' Whole byte: pressed when the byte EQUALS the mask (otherwise: any mask bit is set)')]),
    el('div', { class: 'btnRow' }, [bSend]), lblCeStatus, lblCeLive, lampRow,
    el('div', { class: 'line muted', text: 'Mask: the button counts as pressed when (data byte AND mask) is not zero, or - with \'Whole byte\' - when the byte equals the mask. The steering toggles when the button goes from not pressed to pressed (a held button does not toggle again); presses closer than 1 s are ignored. Some tractors need several bytes to match; that cannot be set here (use the listen mode to find a single byte that changes). The live line shows whether frames with this id arrive and what the byte holds - use it to check the id / byte / mask (press the button, \'seen\' must count up). The presets are collected values; only the New Holland combine one is known to work, and entries marked (unverified) are marked as not validated in the preset name.' })]);

  // --- listen mode -------------------------------------------------------------------------------------------------------------------------
  var RATES = [125, 250, 500, 1000];
  var selRate = el('select', null, ['125 kbit/s', '250 kbit/s  (most common)', '500 kbit/s', '1000 kbit/s'].map(function (t, i) { return el('option', { value: String(i), text: t }); }));
  selRate.value = '1'; var rateUpdating = false;
  selRate.addEventListener('change', function () { if (rateUpdating) return; if (sn.listening) { sendCmd('SETCANSNIFFRATE:' + RATES[+selRate.value]); clearList(); } });
  var bStart = el('button', { type: 'button', text: 'Start listening' }), bAuto = el('button', { type: 'button', class: 'secondary', text: 'Auto-detect' });
  var bClear = el('button', { type: 'button', class: 'secondary', text: 'Clear' }), cbFreeze = el('input', { type: 'checkbox' });
  var lblSn = el('div', { class: 'line muted', text: 'Not listening.' });
  var tbody = el('tbody');
  var table = el('table', { class: 'can' }, [el('thead', null, [el('tr', null, ['ID (hex)', 'Type', 'Frames', 'Data (8 bytes)', 'Changed bits', 'Age [s]', 'Note'].map(function (h) { return el('th', { text: h }); }))]), tbody]);
  var tableWrap = el('div', { class: 'tableWrap' }, [table]);
  var bUse = el('button', { type: 'button', class: 'secondary', text: 'Use selected' });
  var keepAlive = null;
  function setListening(on) {
    sn.listening = on; bStart.textContent = on ? 'Stop listening' : 'Start listening';
    if (on && !keepAlive) keepAlive = setInterval(function () { if (sn.listening) sendCmd('SETCANSNIFF:1'); }, 20000);
    if (!on && keepAlive) { clearInterval(keepAlive); keepAlive = null; }
    window.updateCanTab();
  }
  function clearList() { sn.entries = {}; sn.selected = null; renderList(true); }
  bStart.addEventListener('click', function () {
    if (sn.listening) { sendCmd('SETCANSNIFF:0'); sn.stoppedAt = Date.now(); setListening(false); say(lblSn, 'Not listening.', 'muted'); return; }
    sendCmds(['SETCANSNIFFRATE:' + RATES[+selRate.value], 'SETCANSNIFF:1'], 80); setListening(true); say(lblSn, 'Starting ...', 'muted');
  });
  bAuto.addEventListener('click', function () { clearList(); sendCmd('SETCANSNIFFAUTO:1'); setListening(true); say(lblSn, 'Auto-detect: trying 250, 500, 125 and 1000 kbit/s ...', 'muted'); });
  bClear.addEventListener('click', function () { clearList(); if (sn.listening) sendCmd('SETCANSNIFFCLR:1'); });
  cbFreeze.addEventListener('change', function () { if (!cbFreeze.checked) renderList(true); });
  window.addEventListener('beforeunload', function () { if (sn.listening) { try { transport.send('cmd|SETCANSNIFF:0'); } catch (e) { /* closing anyway */ } } });

  function bytesHex(a) { return a.map(function (b) { return hex(b, 2); }).join(' '); }
  function renderList(force) {
    if (cbFreeze.checked && !force) return;
    var keys = Object.keys(sn.entries).sort(function (a, b) { return sn.entries[a].id - sn.entries[b].id; });
    tbody.textContent = '';
    keys.forEach(function (k) {
      var en = sn.entries[k], stored = ce.storedId >= 0 && en.id === ce.storedId && en.ext === (en.id > 0x7FF);
      var changed = en.changed.some(function (b) { return b !== 0; });
      var tr = el('tr', { class: (changed ? 'chg ' : '') + (stored ? 'stored ' : '') + (sn.selected === k ? 'sel' : '') }, [
        el('td', { text: hex(en.id) }), el('td', { text: en.ext ? 'EXT' : 'STD' }), el('td', { text: String(en.count) }), el('td', { class: 'mono', text: bytesHex(en.data) }),
        el('td', { class: 'mono', text: bytesHex(en.changed) }), el('td', { text: (en.age / 1000).toFixed(1) }), el('td', { text: stored ? (ce.storedOn ? 'stored button' : 'stored button (off)') : '' })]);
      tr.addEventListener('click', function () { sn.selected = k; renderList(true); });
      tbody.appendChild(tr);
    });
  }
  bUse.addEventListener('click', function () {
    if (!sn.selected || !sn.entries[sn.selected]) { say(lblSn, 'Select a row first.', 'warn'); return; }
    var en = sn.entries[sn.selected];
    if (sn.rateNow !== 250) { say(lblSn, ce.steerOnCan3 ? 'Different bitrate between steering and button. Not supported.' : 'This bitrate (' + sn.rateNow + ' kbit/s) is not supported for the engage button yet.', 'bad'); return; }
    var idx = -1; for (var i = 0; i < 8; i++) if (en.changed[i] !== 0) { idx = i; break; }
    if (idx < 0) { say(lblSn, 'No bit has changed in that row. Press Clear, press the button a few times, then select the row that turns red.', 'warn'); return; }
    var bytes = en.changed.filter(function (b) { return b !== 0; }).length;
    fillEngage(en.id, idx, en.changed[idx]);
    say(lblSn, 'Filled in: id ' + txtId.value + ', byte ' + idx + ', mask ' + txtMask.value + (bytes > 1 ? '   (' + bytes + ' bytes changed - the first is used; check that it is the right one)' : '') + '. Press \'Send to Teensy\' above, then restart the Teensy.', 'ok');
  });

  transport.on('cansniff', function (e) {
    if (e.state === 0 || e.state === 5) {
      if (sn.listening || e.state === 5) {
        setListening(false);
        say(lblSn, e.state === 5 ? 'The Teensy did not start listening: steering is engaged. Release steering and try again.' : 'The Teensy stopped listening (steering was engaged, or the link was lost).', 'warn');
      }
      return;
    }
    if (!sn.listening) { if (Date.now() - sn.stoppedAt < 2000) return; setListening(true); }
    sn.rateNow = e.rate;
    var ri = RATES.indexOf(e.rate);
    if (ri >= 0 && String(ri) !== selRate.value && e.state !== 2) { rateUpdating = true; selRate.value = String(ri); rateUpdating = false; }
    var txt, cls = 'muted';
    if (e.state === 2) txt = 'Auto-detect: trying ' + e.rate + ' kbit/s ...';
    else if (e.state === 3) { txt = 'Auto-detect: bus found at ' + e.rate + ' kbit/s.'; cls = 'ok'; }
    else if (e.state === 4) { txt = 'Auto-detect: no valid frames at any bitrate. Check the CAN cable, which bus it is connected to, and that the CAN chip is fitted.'; cls = 'warn'; }
    else txt = 'Listening at ' + e.rate + ' kbit/s.';
    say(lblSn, txt + '   Frames: ' + e.total + '   Different ids: ' + e.used + (e.used >= 96 ? ' (table full - new ids are not listed; press Clear and try again)' : ''), cls);
    lblSn.className += ' pre';
    if (e.state === 2 && e.total === 0) { sn.entries = {}; sn.selected = null; }
    e.entries.forEach(function (en) { sn.entries[hex(en.id) + (en.ext ? 'E' : 'S')] = en; });
    pressSample(e.entries);
    renderList(false);
  });

  // --- press test ------------------------------------------------------------------------------------------------------------------------------
  var PRESS_S = 5, pr = { phase: 0, end: 0, rel: {}, prs: {}, cands: [], timer: null, sel: -1 };
  var bPr1 = el('button', { type: 'button', class: 'secondary', text: '1. Record: not pressed' }), bPr2 = el('button', { type: 'button', class: 'secondary', text: '2. Record: HOLD the button' });
  var lblPr = el('div', { class: 'line muted', text: 'Start listening first.' });
  var prBody = el('tbody'), prTable = el('table', { class: 'can' }, [el('thead', null, [el('tr', null, ['ID (hex)', 'Byte', 'Changed bits', 'Not pressed', 'Held'].map(function (h) { return el('th', { text: h }); }))]), prBody]);
  var bPrUse = el('button', { type: 'button', class: 'secondary', text: 'Use selected result' });
  function prStart(phase) {
    if (!sn.listening) { say(lblPr, 'Start listening first (Start listening or Auto-detect).', 'warn'); return; }
    if (phase === 2 && !Object.keys(pr.rel).length) { say(lblPr, 'Do step 1 first.', 'warn'); return; }
    if (phase === 1) { pr.rel = {}; prBody.textContent = ''; pr.cands = []; pr.sel = -1; } else pr.prs = {};
    pr.phase = phase; pr.end = Date.now() + PRESS_S * 1000; bPr1.disabled = bPr2.disabled = true;
    pr.timer = setInterval(prTick, 250); prTick();
  }
  function prTick() {
    var left = (pr.end - Date.now()) / 1000;
    if (pr.phase !== 0 && left > 0) { say(lblPr, (pr.phase === 1 ? 'Do NOT touch the button ... ' : 'HOLD the button down ... ') + Math.ceil(left) + ' s', pr.phase === 2 ? 'bad' : 'muted'); return; }
    clearInterval(pr.timer); var done = pr.phase; pr.phase = 0; bPr1.disabled = bPr2.disabled = false;
    if (done === 1) say(lblPr, 'Step 1 done (' + Object.keys(pr.rel).length + ' ids recorded). Now press step 2 and hold the button for the whole time.', 'ok');
    else if (done === 2) prResult();
  }
  function pressSample(entries) {
    if (pr.phase === 0) return;
    var d = pr.phase === 1 ? pr.rel : pr.prs;
    entries.forEach(function (en) {
      if (!en.data || en.data.length < 8) return;
      var key = hex(en.id) + (en.ext ? 'E' : 'S'), r = d[key];
      if (!r) r = d[key] = { last: null, noise: [0, 0, 0, 0, 0, 0, 0, 0], samples: 0 };
      if (r.last) for (var i = 0; i < 8; i++) r.noise[i] |= (r.last[i] ^ en.data[i]);   // bits that changed between two reports = moving data
      r.last = en.data.slice(); r.samples++;
    });
  }
  function prResult() {
    pr.cands = []; prBody.textContent = ''; pr.sel = -1; var compared = 0;
    Object.keys(pr.rel).forEach(function (k) {
      var a = pr.rel[k], b = pr.prs[k]; if (!b || a.samples < 2 || b.samples < 2) return;
      compared++; var id = parseInt(k.slice(0, -1), 16);
      for (var i = 0; i < 8; i++) {
        var diff = (a.last[i] ^ b.last[i]) & ~a.noise[i] & ~b.noise[i] & 0xFF;
        if (diff) pr.cands.push({ id: id, idx: i, mask: diff, rel: a.last[i], prs: b.last[i] });
      }
    });
    pr.cands.sort(function (x, y) { return x.id - y.id || x.idx - y.idx; });
    pr.cands.forEach(function (c, n) {
      var tr = el('tr', null, [el('td', { text: hex(c.id) }), el('td', { text: String(c.idx) }), el('td', { text: hex(c.mask, 2) }), el('td', { text: hex(c.rel, 2) }), el('td', { text: hex(c.prs, 2) })]);
      tr.addEventListener('click', function () { pr.sel = n; Array.prototype.forEach.call(prBody.children, function (r, m) { r.classList.toggle('sel', m === n); }); });
      prBody.appendChild(tr);
    });
    if (!pr.cands.length) say(lblPr, compared === 0 ? 'Too few reports were received to compare (' + Object.keys(pr.rel).length + ' ids in step 1, ' + Object.keys(pr.prs).length + ' in step 2). Try again.'
      : 'Nothing differs between the two steps (' + compared + ' ids compared). The button is probably not on this bus, or it sends only while some function is active.', 'warn');
    else say(lblPr, pr.cands.length + ' candidate(s). One row (or very few) is expected: select it and press \'Use selected result\'. Many rows mean that something else changed too (steering, speed, a second press): repeat both steps.', 'ok');
  }
  bPr1.addEventListener('click', function () { prStart(1); }); bPr2.addEventListener('click', function () { prStart(2); });
  bPrUse.addEventListener('click', function () {
    if (pr.sel < 0) { say(lblPr, 'Select a result row first.', 'warn'); return; }
    var c = pr.cands[pr.sel];
    if (sn.rateNow !== 250) { say(lblPr, 'This bitrate (' + sn.rateNow + ' kbit/s) is not supported for the engage button yet.', 'bad'); return; }
    fillEngage(c.id, c.idx, c.mask);
    say(lblPr, 'Filled in: id ' + txtId.value + ', byte ' + c.idx + ', mask ' + txtMask.value + '. Press \'Send to Teensy\' above, then restart the Teensy.', 'ok');
  });

  var sniffPanel = el('fieldset', { class: 'group' }, [el('legend', { text: 'LISTEN FOR A BUTTON  -  find the CAN id of a button in the tractor (CAN3)' }),
    el('div', { class: 'line muted', text: 'Listens passively (the Teensy cannot send anything while listening) to everything on the CAN connection and lists every id. 1) Choose the bitrate - or press Auto-detect - and Start listening.  2) Use the PRESS TEST below (recommended: it filters out the data that changes all the time), or press Clear and press the button in the tractor a few times - rows where bits changed turn red; select the row of the button and press \'Use selected\'. Either way id, byte and mask are filled in above. Tip: \'Freeze list\' keeps the list still so it can be scrolled. Steering must be off while listening, and the normal CAN functions (valve, Keya, engage button) pause. Stops by itself if the tool stops talking to the Teensy.' }),
    el('div', { class: 'numRow' }, [el('span', { text: 'Bitrate:' }), selRate, bAuto, bStart, bClear, el('label', null, [cbFreeze, document.createTextNode(' Freeze list')])]),
    lblSn, tableWrap, el('div', { class: 'btnRow' }, [bUse]),
    el('div', { class: 'line muted', text: 'PRESS TEST - finds the button among the moving data. Step 1: do NOT touch the button while it records ' + PRESS_S + ' s. Step 2: HOLD the button down while it records ' + PRESS_S + ' s. Only bits that are steady in both steps and differ between them are listed.' }),
    el('div', { class: 'btnRow' }, [bPr1, bPr2]), lblPr, el('div', { class: 'tableWrap short' }, [prTable]), el('div', { class: 'btnRow' }, [bPrUse]),
    el('div', { class: 'line muted', text: 'Note: the engage button in this firmware is read at 250 kbit/s. A button found at another bitrate cannot be used for the engage button yet. \'Changed bits\' = bits that have differed since Clear; counters and other moving data change all the time - the button row is the one that changes only when you press. Nothing found at any bitrate usually means the CAN cable sits on the wrong bus in the tractor or the CAN chip is not fitted on the board.' })]);

  [note, brand.root, engagePanel, AdvancedBox([sniffPanel], 'can')].forEach(function (n) { body.appendChild(n); });

  function gate() {
    body.disabled = !hostStatus.commandsAllowed;
    banner.textContent = hostStatus.commandsAllowed ? '' : 'Commands are off: values are shown, nothing can be changed (the host was started with --read-only).';
    banner.hidden = banner.textContent === '';
  }
  transport.on('status', gate);
  transport.on('pdiag', function (m) {
    var d = m.d; last = d; gate();
    var BO = [8, 0, 1, 2, 3, 4, 5, 6, 7];
    if (has(d.Brand)) { var bi = BO.indexOf(d.Brand); if (bi >= 0) brand.check(bi); }
    brand.setAllEnabled(((window.vehicleState || {}).motorSel === 2) || !has(d.MotorDriveType));

    ce.avail = has(d.CeOn); ce.storedOn = has(d.CeOn) && d.CeOn === 1;
    if (ce.storedOn && !ce.tabTicked && window.vehicleState) { ce.tabTicked = true; window.vehicleState.setCanTab(true); }
    ce.storedId = has(d.CeId) ? d.CeId >>> 0 : -1;
    ce.steerOnCan3 = (has(d.Brand) && d.Brand !== 8) || (has(d.MotorDriveType) && d.MotorDriveType === 2);
    window.updateCanTab();
    ceLampUpdate(d);
    if (!ce.avail) { lblCeLive.textContent = 'Button frames seen: -- (no data from the Teensy)'; return; }
    if (!ce.synced && has(d.CeId) && has(d.CeByte) && has(d.CeMask)) {
      ce.synced = true; ce.updating = true;
      cbOn.checked = d.CeOn === 1; txtId.value = hex(d.CeId >>> 0); numByte.value = Math.max(0, Math.min(7, d.CeByte)); txtMask.value = hex(d.CeMask, 2); cbWhole.checked = d.CeMode === 1;
      selPre.value = '0';
      for (var i = 1; i < PRESETS.length; i++)
        if (PRESETS[i][1] === (d.CeId >>> 0) && PRESETS[i][2] === d.CeByte && PRESETS[i][3] === d.CeMask && PRESETS[i][4] === (d.CeMode === 1)) { selPre.value = String(i); break; }
      ce.updating = false;
    }
    if (d.CeOn !== 1) { lblCeLive.textContent = 'Active in the Teensy: no'; return; }
    var age = (has(d.CeAgeMs) && d.CeAgeMs >= 0) ? (d.CeAgeMs / 1000).toFixed(1) + ' s ago' : 'never';
    var val = (has(d.CeLastVal) && d.CeLastVal >= 0) ? '0x' + hex(d.CeLastVal, 2) : '--';
    lblCeLive.textContent = 'Active in the Teensy: yes    Frames seen: ' + (d.CeFrames || 0) + ' (last ' + age + ')    Byte value: ' + val + '    Presses: ' + (d.CePresses || 0);
  });
  gate();
})();
