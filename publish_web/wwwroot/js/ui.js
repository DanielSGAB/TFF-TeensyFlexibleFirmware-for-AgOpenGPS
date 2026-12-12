// ui.js — small building blocks shared by the panels (Steg 39).
//   el(tag, attrs, children)    create an element
//   sendCmd(text)               one command to the host (answers arrive as 'ack', see commands.js)
//   sendCmds(list, ms)          several, spaced out (the WinForms app waits 80 ms between them)
//   RadioGroup(title, labels, onClick)    a group of radio buttons that follows the Teensy's value
//   NumSetting(opts)            the web twin of NumericSettingControl: "Current", entry, Set
function el(tag, attrs, children) {
  var e = document.createElement(tag);
  if (attrs) Object.keys(attrs).forEach(function (k) {
    if (k === 'text') e.textContent = attrs[k];
    else if (k === 'class') e.className = attrs[k];
    else e.setAttribute(k, attrs[k]);
  });
  (children || []).forEach(function (c) { if (c) e.appendChild(c); });
  return e;
}

// Steg 92: a collapsible "Advanced settings" box, closed by default (the settings that are normally left at their defaults). The open / closed state is remembered per key
// (browser storage, a light convenience only). Mandatory settings and the ones used often stay outside it. Twin of UiKit.AddAdvanced in the Windows app.
function AdvancedBox(children, key, title) {
  var d = el('details', { class: 'advbox' }, [el('summary', { text: title || 'Advanced settings' })]);
  (children || []).forEach(function (n) { if (n) d.appendChild(n); });
  try { if (key && localStorage.getItem('adv_' + key) === '1') d.open = true; } catch (e) { }
  d.addEventListener('toggle', function () { try { if (key) localStorage.setItem('adv_' + key, d.open ? '1' : '0'); } catch (e) { } });
  return d;
}

function sendCmd(text) {
  if (!transport.send('cmd|' + text)) logEvent('not connected to the host: ' + text);
}
function sendCmds(list, ms) {
  var i = 0;
  (function next() {
    if (i >= list.length) return;
    sendCmd(list[i++]);
    setTimeout(next, ms === undefined ? 80 : ms);
  })();
}

// Steg 67: settings that the firmware only reads while it starts (CAN filters, serial ports, GNSS source ...) take effect
// after a restart of the Teensy. The tool marks them with this tag next to the setting (list: ANDRINGAR_Steg67.md).
var REBOOT_TEXT = '\u21BB Restart Teensy to apply';
function RebootTag(text) { return el('span', { class: 'reboot', title: 'The Teensy reads this setting only at start-up', text: text || REBOOT_TEXT }); }

// Steg 74: a choice the Teensy does not take. After a pick, if the Teensy still reports another value after 2.5 s, the group says so under itself
// ("The Teensy did not take X: it reports Y", or, for a setting read only at start-up, "... it reads this only when it restarts"). The note stays until the
// value matches or the user picks again (60 s at most). setReason(function (wanted, got) -> text) lets a panel add the known cause (e.g. Keya auto-detect).
// Used by RadioGroup and DropGroup; the WinForms twin is in PortBox.cs / MainForm.RevertWatch.cs.
function RevertWatch(labels, line, isTagged) {
  var pick = -1, t0 = 0, reason = null;
  line.hidden = true;
  return {
    setReason: function (f) { reason = f; },
    picked: function (i) { pick = i; t0 = Date.now(); line.hidden = true; line.textContent = ''; },
    seen: function (i) {
      if (pick < 0 || i < 0) return;
      var age = Date.now() - t0;
      if (i === pick || age > 60000) { pick = -1; line.hidden = true; return; }
      if (age < 2500) return;
      var txt = isTagged(pick)
        ? 'Sent "' + labels[pick] + '". The Teensy still reports "' + labels[i] + '" - it reads this setting only when it restarts.'
        : 'The Teensy did not take "' + labels[pick] + '": it reports "' + labels[i] + '".';
      var extra = reason ? reason(pick, i) : '';
      line.textContent = txt + (extra ? ' ' + extra : ''); line.hidden = false;
    }
  };
}

var radioGroupCounter = 0;
function RadioGroup(title, labels, onClick) {
  var name = 'rg' + (radioGroupCounter++), inputs = [], items = [];
  var box = el('fieldset', { class: 'group' }, [el('legend', { text: title })]);
  var tagged = {}, revertLine = el('div', { class: 'line warn' });
  var watch = RevertWatch(labels, revertLine, function (k) { return !!tagged[k]; });
  labels.forEach(function (text, i) {
    var inp = el('input', { type: 'radio', name: name });
    inp.addEventListener('click', function () { watch.picked(i); onClick(i); });
    var lab = el('label', null, [inp, document.createTextNode(' ' + text)]);
    box.appendChild(lab); inputs.push(inp); items.push(lab);
  });
  box.appendChild(revertLine);
  return {
    root: box, setRevertReason: watch.setReason,
    selected: function () { for (var k = 0; k < inputs.length; k++) if (inputs[k].checked) return k; return -1; },
    // index -1 clears the group (as the WinForms AioCheck does)
    check: function (i) { watch.seen(i); inputs.forEach(function (inp, k) { var want = (k === i); if (inp.checked !== want) inp.checked = want; }); },
    setEnabled: function (i, on) { if (inputs[i]) inputs[i].disabled = !on; items[i].classList.toggle('dim', !on); },
    // Steg 67: tag one option (index) or the whole group (no index / -1: next to the title) as "needs a restart of the Teensy"
    tagReboot: function (i, text) {
      if (i === undefined || i < 0) box.firstChild.appendChild(RebootTag(text));
      else if (items[i]) { tagged[i] = true; items[i].appendChild(RebootTag(text)); }
    },
    setAllEnabled: function (on) { box.disabled = !on; }
  };
}

// Steg 73: one port of the AIO board as a box with a drop-down: only the chosen value is shown. Same methods as RadioGroup (check / setEnabled / tagReboot /
// setAllEnabled / selected), so the AIO rules stay the same. setEnabled(i, on, reason): an option that is off stays in the list (dimmed) and the reason is written
// under the box. A change the user makes is kept (orange border) for 3 s even if the next $PDIAG still shows the old value; after that the Teensy's value wins.
function DropGroup(title, labels, onChange, pins) {
  var box = el('fieldset', { class: 'group portbox' }, [el('legend', { text: title })]);
  if (pins) box.appendChild(el('div', { class: 'pins', text: pins }));
  var sel = el('select', { class: 'portsel', 'aria-label': title });
  labels.forEach(function (t) { sel.appendChild(el('option', { text: t })); });
  var tagHolder = el('span');
  var note = el('div', { class: 'line muted' }); note.hidden = true;
  var warn = el('div', { class: 'line warn' }); warn.hidden = true;   // a rule that is broken (setWarn)
  var revertLine = el('div', { class: 'line warn' });
  box.appendChild(el('div', { class: 'selrow' }, [sel, tagHolder])); box.appendChild(warn); box.appendChild(revertLine); box.appendChild(note);
  var rebootIdx = {}, rebootText = {}, reasons = {}, pendingUntil = 0;
  var watch = RevertWatch(labels, revertLine, function (k) { return !!rebootIdx[k]; });
  function refresh() {
    tagHolder.textContent = '';
    var i = sel.selectedIndex;
    if (rebootIdx[i]) tagHolder.appendChild(RebootTag(rebootText[i]));
    var why = [];
    Object.keys(reasons).forEach(function (k) { if (reasons[k]) why.push(reasons[k]); });
    note.textContent = why.join(' '); note.hidden = why.length === 0;
  }
  sel.addEventListener('change', function () { watch.picked(sel.selectedIndex); pendingUntil = Date.now() + 3000; sel.classList.add('pending'); refresh(); onChange(sel.selectedIndex); });
  return {
    root: box, note: note, setRevertReason: watch.setReason,
    setWarn: function (text) { warn.textContent = text || ''; warn.hidden = !text; sel.classList.toggle('bad', !!text); },
    selected: function () { return sel.selectedIndex; },
    // index -1 clears the group (nothing shown)
    check: function (i) {
      watch.seen(i);
      if (sel.selectedIndex !== i) {
        if (Date.now() < pendingUntil) return;            // the user's own change, not yet in $PDIAG
        sel.selectedIndex = i;
      }
      sel.classList.remove('pending'); pendingUntil = 0; refresh();
    },
    setEnabled: function (i, on, reason) { if (sel.options[i]) sel.options[i].disabled = !on; reasons[i] = on ? '' : (reason || ''); refresh(); },
    tagReboot: function (i, text) {
      if (i === undefined || i < 0) box.firstChild.appendChild(RebootTag(text));   // the whole group: next to the title
      else { rebootIdx[i] = true; rebootText[i] = text; refresh(); }
    },
    setAllEnabled: function (on, reason) { sel.disabled = !on; box.classList.toggle('off', !on); reasons[-1] = on ? '' : (reason || ''); refresh(); }
  };
}

// Same rules as NumericSettingControl: the entry starts empty, is filled ONCE from the Teensy's
// value (syncOnce) and never overwritten after that, so typing is not disturbed; an entry that
// differs from the Teensy's value is orange (pending); Set checks the range.
// ---- number pad (Steg 46): the web twin of NumericKeypadForm / NumKeypad. Tapping a number field opens it; OK checks the range, fills the field AND sends
// (as the Windows app: ValueSubmitted). First digit replaces the old value. Keys: 0-9 . - Backspace Enter Esc also work on a physical keyboard.
var keypadOn = true;
try { if (localStorage.getItem('keypadOff') === '1') keypadOn = false; } catch (e) { }
var keypadListeners = [];
function setKeypadOn(on) {
  keypadOn = !!on;
  try { localStorage.setItem('keypadOff', on ? '0' : '1'); } catch (e) { }
  keypadListeners.forEach(function (f) { f(); });
}
var numPad = (function () {
  var built = false, ov, disp, lMin, lMax, onOk, lo, hi, first;
  function build() {
    built = true;
    disp = el('div', { class: 'kpDisp', id: 'kpDisp' });
    lMin = el('span'); lMax = el('span');
    var grid = el('div', { class: 'kpGrid' });
    function key(t, k, cls) { var b = el('button', { type: 'button', class: 'kpKey ' + (cls || ''), text: t }); b.addEventListener('click', function () { press(k); }); grid.appendChild(b); }
    ['7', '8', '9', '4', '5', '6', '1', '2', '3'].forEach(function (d) { key(d, d); });
    key('+/-', '-'); key('0', '0'); key('.', '.'); key('C', 'C'); key('CE', 'B'); key('Cancel', 'X', 'kpCancel'); key('OK', 'K', 'kpOk');
    var box = el('div', { class: 'kpBox', role: 'dialog', 'aria-label': 'Enter value' }, [disp, el('div', { class: 'kpRange' }, [lMin, lMax]), grid]);
    ov = el('div', { id: 'kpOverlay', hidden: '' }, [box]);
    ov.addEventListener('mousedown', function (e) { if (e.target === ov) press('X'); });
    document.body.appendChild(ov);
    document.addEventListener('keydown', function (e) {
      if (ov.hidden) return;
      var k = e.key, m = null;
      if (/^[0-9]$/.test(k) || k === '.') m = k; else if (k === '-') m = 'M'; else if (k === ',') m = '.';
      else if (k === 'Backspace') m = 'B'; else if (k === 'Enter') m = 'K'; else if (k === 'Escape') m = 'X'; else if (k === 'Delete') m = 'C';
      if (m !== null) { e.preventDefault(); e.stopPropagation(); press(m); }
    }, true);
  }
  function close() { ov.hidden = true; onOk = null; }
  function press(k) {
    var t = disp.textContent;
    if (/^[0-9]$/.test(k)) { if (first) { t = ''; first = false; } disp.textContent = t + k; }
    else if (k === 'B') disp.textContent = t.slice(0, -1);
    else if (k === '.') { if (first) { t = ''; first = false; } if (t.indexOf('.') < 0) { t += '.'; if (t.indexOf('.') === 0) t = '0' + t; disp.textContent = t; } }
    else if (k === '-') { if (first && t === '') first = false; disp.textContent = t.charAt(0) === '-' ? t.slice(1) : '-' + t; }
    else if (k === 'M') { if (first) { disp.textContent = '-'; first = false; } else press('-'); }   // the minus key of a keyboard starts a new negative number
    else if (k === 'C') { disp.textContent = ''; first = true; }
    else if (k === 'X') close();
    else if (k === 'K') {
      var v = parseFloat(t.replace(',', '.'));
      if (t.trim() === '' || isNaN(v)) { disp.textContent = 'Not a number.'; first = true; lMin.className = lMax.className = 'bad'; return; }
      if (v < lo || v > hi) { disp.textContent = 'Must be between ' + lo + ' and ' + hi + '.'; first = true; lMin.className = lMax.className = 'bad'; return; }
      var f = onOk; close(); if (f) f(v);
    }
  }
  return {
    open: function (min, max, current, cb) {
      if (!built) build();
      lo = min; hi = max; onOk = cb; first = true;
      disp.textContent = String(+Number(isNaN(current) ? min : current).toFixed(4));
      lMin.textContent = 'Min: ' + min; lMax.textContent = 'Max: ' + max; lMin.className = lMax.className = '';
      ov.hidden = false;
    },
    isOpen: function () { return built && !ov.hidden; }
  };
})();

var numSettings = [];   // every NumSetting made, for resyncNumSettings()
function resyncNumSettings() { numSettings.forEach(function (n) { n.resetSync(); }); }
function NumSetting(o) {
  var lblCur = el('span', { class: 'cur', text: 'Current: –' });
  var inp = el('input', { type: 'text', inputmode: 'decimal', size: '7', autocomplete: 'off' });
  var btn = el('button', { type: 'button', text: 'Set' });
  var err = el('div', { class: 'err' });
  var cur = null, syncedOnce = false, userTouched = false;
  var root = el('div', { class: 'num' }, [
    el('div', { class: 'numName', text: o.label }),
    el('div', { class: 'numRow' }, [lblCur, inp, btn]), err]);

  function fmt(v) { return String(+Number(v).toFixed(o.dec === undefined ? 4 : o.dec)); }
  function pending() {
    var v = parseFloat(inp.value.replace(',', '.'));
    if (inp.classList.contains('grey')) { inp.classList.remove('pending'); return; }   // a start default is not a pending change
    var diff = inp.value.trim() !== '' && (cur === null || isNaN(v) || Math.abs(v - cur) > 1e-9);
    inp.classList.toggle('pending', diff);
  }
  function set() {
    var v = parseFloat(inp.value.replace(',', '.'));
    if (isNaN(v)) { err.textContent = 'Not a number.'; return; }
    if (v < o.lo || v > o.hi) { err.textContent = 'Must be between ' + o.lo + ' and ' + o.hi + '.'; return; }
    err.textContent = '';
    if (o.guard && !o.guard()) return;   // the panel says itself why nothing is sent (no data from the Teensy)
    sendCmd(o.command + fmt(v));
  }
  btn.addEventListener('click', set);
  function applyKeypadMode() { if (keypadOn) inp.setAttribute('inputmode', 'none'); else inp.setAttribute('inputmode', 'decimal'); }
  applyKeypadMode(); keypadListeners.push(applyKeypadMode);
  function openPad() {
    if (!keypadOn || inp.disabled) return;
    var c = parseFloat(inp.value.replace(',', '.'));
    inp.blur();
    numPad.open(o.lo, o.hi, c, function (v) {
      inp.classList.remove('grey'); inp.value = fmt(v); userTouched = true; pending(); err.textContent = '';
      set();   // as the Windows app: OK on the pad submits
    });
  }
  inp.addEventListener('click', openPad);
  inp.addEventListener('keydown', function (e) { if (e.key === 'Enter') set(); });
  inp.addEventListener('input', function () { userTouched = true; inp.classList.remove('grey'); pending(); });
  var api = {
    root: root,
    resetSync: function () { syncedOnce = false; userTouched = false; },   // after a settings file was loaded: show the stored values again (ResyncEntries)
    update: function (v) { if (v === null || v === undefined) return; cur = Number(v); lblCur.textContent = 'Current: ' + fmt(v); pending(); },
    syncOnce: function (v) {
      if (syncedOnce || v === null || v === undefined) return;
      syncedOnce = true;
      inp.classList.remove('grey');
      if (!userTouched) inp.value = fmt(v);
      pending();
    },
    setEnabled: function (on) { inp.disabled = !on; btn.disabled = !on; root.classList.toggle('dim', !on); },
    // Steg 45: the firmware's start value in grey until the first Teensy value (or the user) replaces it (ShowStartDefault)
    showStartDefault: function (v) { if (syncedOnce || userTouched) return; inp.value = fmt(v); inp.classList.add('grey'); },
    entry: function () { return inp.value; },
    load: function (v) { inp.classList.remove('grey'); inp.value = fmt(v); userTouched = true; pending(); },   // "Load default": fills the entry only
    command: function (v) { return o.command + fmt(v); }
  };
  numSettings.push(api);
  return api;
}

// The two default buttons of MakeDefaultButtons (MainForm.Defaults.cs): "Load default values (fields only)" fills the entries,
// "Load and set default values" asks first, then sends every command 80 ms apart.
//   getItems() -> [{ctl, value, cmd}] (ctl may be null for switches) or null when the panel has already said why not
function DefaultButtons(getItems, confirmText, statusEl, fieldsButton) {
  function say(t, cls) { if (statusEl) { statusEl.className = 'line ' + (cls || ''); statusEl.textContent = t; statusEl.hidden = !t; } }
  var bFill = el('button', { type: 'button', class: 'secondary', text: 'Load default values (fields only)' });
  bFill.addEventListener('click', function () {
    var l = getItems(); if (!l) return;
    var n = 0; l.forEach(function (d) { if (d.ctl) { d.ctl.load(d.value); n++; } });
    say('Default values filled in (' + n + ' fields). Press Set per row.', 'ok');
  });
  var bSet = el('button', { type: 'button', class: 'secondary', text: 'Load and set default values' });
  bSet.addEventListener('click', function () {
    if (!hostStatus.connected) { say('No Teensy connected - nothing sent.', 'warn'); return; }
    var l = getItems(); if (!l) return;
    if (!window.confirm(confirmText + '\n\nContinue?')) return;
    l.forEach(function (d) { if (d.ctl) d.ctl.load(d.value); });
    sendCmds(l.map(function (d) { return d.cmd; }), 80);
    say('Default values filled in and sent (' + l.length + ' settings).', 'ok');
  });
  return el('div', { class: 'btnRow' }, fieldsButton === false ? [bSet] : [bFill, bSet]);
}

// Steg 46: the Keypad switch in the status bar (remembered in this browser; on = tapping a number field opens the number pad)
(function () {
  var cb = document.getElementById('kpToggle');
  cb.checked = keypadOn;
  cb.addEventListener('change', function () { setKeypadOn(cb.checked); });
})();
