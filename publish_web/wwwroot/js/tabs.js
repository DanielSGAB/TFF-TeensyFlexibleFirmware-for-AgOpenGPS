// tabs.js — the tab bar. A tab is a <section class="tab" id="tab-NAME"> and a button with data-tab="NAME".
var tabs = (function () {
  var buttons = document.querySelectorAll('#tabBar button');
  function show(name) {
    buttons.forEach(function (b) { b.classList.toggle('active', b.getAttribute('data-tab') === name); });
    document.querySelectorAll('.tab').forEach(function (t) { t.hidden = (t.id !== 'tab-' + name); });
    try { sessionStorage.setItem('tab', name); } catch (e) { /* storage may be blocked */ }
  }
  buttons.forEach(function (b) { b.addEventListener('click', function () { show(b.getAttribute('data-tab')); }); });
  var start = 'files';
  try { start = sessionStorage.getItem('tab') || start; } catch (e) { }
  var sb = document.querySelector('#tabBar button[data-tab="' + start + '"]');
  show(document.getElementById('tab-' + start) && sb && !sb.hidden ? start : 'files');
  // Optional tabs (Keya only with the Keya motor, Incremental WAS only with Keya encoder / Knuckle IMU as WAS source)
  function setVisible(name, on) {
    var b = document.querySelector('#tabBar button[data-tab="' + name + '"]');
    if (!b || b.hidden === !on) return;
    b.hidden = !on;
    if (!on && b.classList.contains('active')) show('files');
  }
  return { show: show, setVisible: setVisible };
})();
