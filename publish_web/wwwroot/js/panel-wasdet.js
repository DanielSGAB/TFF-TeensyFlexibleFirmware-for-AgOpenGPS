// panel-wasdet.js — the "WAS disengage" tab (Steg 100, firmware kin51): the virtual turn sensor. Shown only when the option is ticked on the Vehicle tab.
// Idea: bricbric (AOG forum, "Virtual turn sensor for electric motor"), setpoint guard: CQuick. OFF by default, not tested on a vehicle.
(function () {
  var root = document.getElementById('tab-wasdet');
  var banner = el('div', { class: 'banner muted' });
  var body = el('fieldset');
  root.appendChild(banner); root.appendChild(body);
  function has(v) { return v !== null && v !== undefined; }
  var avail = false;
  var lblAvail = el('div', { class: 'line' });
  function guard() { if (!avail) { lblAvail.textContent = 'No data from the Teensy (not connected, or firmware older than kin51) - setting not sent.'; lblAvail.className = 'line warn'; return false; } return true; }
  function num(label, lo, hi, cmd, dflt) { var n = NumSetting({ label: label, lo: lo, hi: hi, dec: 0, command: cmd, guard: guard }); n.showStartDefault(dflt); return n; }
  var DEF = { thr: 40, err: 15, add: 5, delay: 15, spd: 10, sp: 10 };
  var numThr = num('Release level of the index (10-250)', 10, 250, 'SETWDTHR:', DEF.thr);
  var numErr = num('Smallest error that counts [0.1 deg] (15 = 1.5 deg)', 0, 100, 'SETWDERR:', DEF.err);
  var numAdd = num('Index added per loop while the error is not shrinking (1-20)', 1, 20, 'SETWDADD:', DEF.add);
  var numDelay = num('No counting after engaging [0.1 s] (15 = 1.5 s)', 0, 100, 'SETWDDELAY:', DEF.delay);
  var numSpd = num('No counting below this speed [0.1 km/h] (10 = 1 km/h)', 0, 100, 'SETWDSPD:', DEF.spd);
  var numSp = num('Setpoint step per loop that halves the index [0.1 deg] (10 = 1 deg)', 1, 100, 'SETWDSP:', DEF.sp);
  var lblNow = el('div', { class: 'line pre', text: 'Index: --    Highest: --' });
  var lblTrips = el('div', { class: 'line pre', text: 'Releases so far: --    Would have released (counted while off): --' });
  var bClear = el('button', { type: 'button', class: 'secondary', text: 'Clear counters' });
  bClear.addEventListener('click', function () { if (guard()) sendCmd('SETWDCLR'); });
  var stDef = el('div', { class: 'line' }); stDef.hidden = true;
  var group = el('fieldset', { class: 'group' }, [el('legend', { text: 'WAS DISENGAGE  -  release steering when the driver turns the wheel (virtual turn sensor)' }), lblAvail,
    el('div', { class: 'line muted' }, [document.createTextNode('Reference (AOG forum): bricbric, '), el('a', { href: 'https://discourse.agopengps.com/t/virtual-turn-sensor-for-electric-motor/15265', target: '_blank', rel: 'noopener noreferrer', text: 'Virtual turn sensor for electric motor' }), document.createTextNode('; CQuick, '), el('a', { href: 'https://discourse.agopengps.com/t/fight-detection-in-software/9898', target: '_blank', rel: 'noopener noreferrer', text: 'Fight detection in software' }), document.createTextNode('.')]),
    el('div', { class: 'line muted', text: 'For setups without a Keya encoder / motor current and without a pressure or turn sensor. Every steering loop (40 Hz) the firmware looks at the wheel-angle error: while it keeps growing (or stays above the smallest error) an index goes up, otherwise it is halved. When the index reaches the release level, steering is released. Nothing is counted for a start delay after engaging, below a minimum speed, and while the setpoint moves fast (line acquired, U-turn). The values are the starting values of the forum posts and are NOT tested on a vehicle: raise the release level if it releases by itself, lower it if turning the wheel does not release.' }),
    lblNow, lblTrips, el('div', { class: 'btnRow' }, [bClear]),
    numThr.root, numErr.root, numAdd.root, numDelay.root, numSpd.root, numSp.root,
    DefaultButtons(function () {
      return [{ ctl: numThr, value: DEF.thr, cmd: 'SETWDTHR:' + DEF.thr }, { ctl: numErr, value: DEF.err, cmd: 'SETWDERR:' + DEF.err }, { ctl: numAdd, value: DEF.add, cmd: 'SETWDADD:' + DEF.add },
              { ctl: numDelay, value: DEF.delay, cmd: 'SETWDDELAY:' + DEF.delay }, { ctl: numSpd, value: DEF.spd, cmd: 'SETWDSPD:' + DEF.spd }, { ctl: numSp, value: DEF.sp, cmd: 'SETWDSP:' + DEF.sp }];
    }, 'Send the default WAS disengage settings to the Teensy?\n\nRelease level 40, smallest error 1.5 deg, index added 5, start delay 1.5 s, minimum speed 1 km/h, setpoint step 1 deg.\nThis overwrites the stored values. The on/off option on the Vehicle tab is not touched.', stDef), stDef]);
  body.appendChild(el('div', { class: 'line muted', text: 'WAS DISENGAGE  -  switch the function off on the Vehicle tab ("Detect manual steering from WAS error"); the tab then disappears.' }));
  body.appendChild(group);

  function gate() {
    body.disabled = !hostStatus.commandsAllowed;
    banner.textContent = hostStatus.commandsAllowed ? '' : 'Commands are off: values are shown, nothing can be changed (the host was started with --read-only).';
    banner.hidden = banner.textContent === '';
  }
  transport.on('status', gate);
  transport.on('pdiag', function (m) {
    var d = m.d; gate();
    avail = has(d.WdOn);
    if (!avail) { lblAvail.textContent = 'No data from the Teensy (not connected, or firmware older than kin51) - settings are not sent.'; lblAvail.className = 'line warn'; return; }
    lblAvail.textContent = d.WdOn === 1 ? 'Release is ON.' : 'Release is OFF: the detector only counts "would have released".'; lblAvail.className = 'line ' + (d.WdOn === 1 ? 'ok' : 'muted');
    lblNow.textContent = 'Index: ' + d.WdIndex + '    Highest since engaging / last clear: ' + d.WdMaxIndex + '    (release at ' + d.WdThr + ')';
    lblTrips.textContent = 'Releases so far: ' + d.WdTrips + '    Would have released (counted while off): ' + d.WdWould;
    [[numThr, d.WdThr], [numErr, d.WdErr10], [numAdd, d.WdAdd], [numDelay, d.WdDelay10], [numSpd, d.WdSpd10], [numSp, d.WdSp10]].forEach(function (p) { if (has(p[1])) { p[0].update(p[1]); p[0].syncOnce(p[1]); } });
  });
  gate();
})();
