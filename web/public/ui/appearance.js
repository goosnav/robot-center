(() => {
  'use strict';
  const root = document.documentElement;
  const tones = Object.freeze({ phthalo: 'Phthalo', spruce: 'Spruce', pine: 'Pine', ink: 'Ink blue', oxblood: 'Oxblood' });
  const mobile = matchMedia('(max-width: 600px), (max-width: 1024px) and (pointer: coarse)');
  const defaults = { edition: 'standard', tone: 'phthalo', size: 'compact', texture: 'plain', device: 'auto', strip: 'auto', cursor: 'red-arrow', pointerMark: 'x', workspace: 'web', wallpaper: 'on', popup: 'gray', palette: 'gray' };
  const choices = {
    edition: ['standard', 'heraldic'], tone: Object.keys(tones), size: ['compact', 'large'], texture: ['plain', 'dots', 'crosses'],
    device: ['auto', 'desktop', 'mobile'], strip: ['auto', 'on', 'off'], cursor: ['red-arrow', 'fieldwork', 'system'], pointerMark: ['x', 'half-x', 'ring'],
    workspace: ['web', 'computer'], wallpaper: ['off', 'on'], popup: ['gray', 'accent'], palette: ['gray', 'white', 'vellum']
  };
  const prefs = { ...defaults };
  const stripKey = 'fieldwork.strip.' + (root.dataset.app || 'app');
  const keyFor = name => name === 'strip' ? stripKey : 'fieldwork.' + name;
  const nativeClose = () => typeof window.FieldworkHost?.closeWindow === 'function';
  function apply() {
    const layout = prefs.device === 'auto' ? (mobile.matches ? 'mobile' : 'desktop') : prefs.device;
    const canClose = nativeClose() || (prefs.workspace === 'computer' && root.dataset.windowKind === 'workspace');
    const strip = prefs.strip === 'auto' ? layout === 'desktop' && canClose : prefs.strip === 'on';
    Object.assign(root.dataset, {
      edition: prefs.edition, theme: prefs.tone, size: prefs.size, texture: prefs.texture,
      device: prefs.device, layout, workspace: prefs.workspace, wallpaper: prefs.wallpaper, popup: prefs.popup, palette: prefs.palette, stripPreference: prefs.strip, strip: strip ? 'on' : 'off', cursor: prefs.cursor, pointerMark: prefs.pointerMark, nativeClose: String(nativeClose())
    });
    syncEditionButtons();
    window.dispatchEvent(new Event('fieldworkappearance'));
  }
  function syncEditionButtons() {
    for (const button of document.querySelectorAll('[data-edition-choice]')) {
      button.setAttribute('aria-pressed', String(button.dataset.editionChoice === prefs.edition));
    }
  }
  const linkedEdition = () => new URLSearchParams(location.search).get('edition');
  function refresh() {
    try {
      for (const name of Object.keys(defaults)) {
        let value = localStorage.getItem(keyFor(name));
        // Older releases saved one strip choice. Carry it forward for the Explorer only.
        if (name === 'strip' && value === null && root.dataset.app === 'photo-explorer') value = localStorage.getItem('fieldwork.strip');
        prefs[name] = choices[name].includes(value) ? value : defaults[name];
      }
    } catch { /* Keep the current session usable when browser storage is unavailable. */ }
    const edition = linkedEdition();
    if (choices.edition.includes(edition)) prefs.edition = edition;
    apply();
  }
  function set(name, value) {
    if (!choices[name].includes(value)) return;
    prefs[name] = value;
    try { localStorage.setItem(keyFor(name), value); } catch { /* Preferences still apply to this session. */ }
    apply();
  }
  function setEdition(edition) {
    if (!choices.edition.includes(edition) || prefs.edition === edition) return;
    const url = new URL(location.href);
    try {
      if (!choices.edition.includes(linkedEdition())) {
        url.searchParams.set('edition', prefs.edition);
        history.replaceState(history.state, '', url);
      }
      url.searchParams.set('edition', edition);
      history.pushState(null, '', url);
    } catch { /* Local file previews may disallow changes to the URL. */ }
    set('edition', edition);
  }
  function restoreEdition() {
    refresh();
    if (choices.edition.includes(linkedEdition())) {
      try { localStorage.setItem(keyFor('edition'), prefs.edition); } catch { /* Session only. */ }
    }
  }
  window.FieldworkAppearance = Object.freeze({
    tones, apply, refresh, setEdition,
    get edition() { return prefs.edition; },
    get tone() { return prefs.tone; }, get size() { return prefs.size; },
    get strip() { return root.dataset.strip === 'on'; }, get stripPreference() { return prefs.strip; },
    get device() { return prefs.device; }, get layout() { return root.dataset.layout; },
    get texture() { return prefs.texture; }, get cursor() { return prefs.cursor; },
    get pointerMark() { return prefs.pointerMark; }, setPointerMark(value) { set('pointerMark', value); },
    get palette() { return prefs.palette; }, setPalette(value) { set('palette', value); },
    get popup() { return prefs.popup; }, setPopup(value) { set('popup', value); },
    get workspace() { return prefs.workspace; }, get wallpaper() { return prefs.wallpaper === 'on'; },
    setWorkspace(value) { set('workspace', value); }, setWallpaper(on) { set('wallpaper', on ? 'on' : 'off'); },
    setTone(value) { set('tone', value); }, setSize(value) { set('size', value); },
    setStrip(value) { set('strip', typeof value === 'boolean' ? (value ? 'on' : 'off') : value); },
    setDevice(value) { set('device', value); }, setTexture(value) { set('texture', value); },
    setCursor(value) { set('cursor', value); }
  });
  document.addEventListener('click', e => {
    const button = e.target.closest('[data-edition-choice]');
    if (button) setEdition(button.dataset.editionChoice);
    if (e.target.closest('[data-host-close]') && nativeClose()) window.FieldworkHost.closeWindow();
  });
  mobile.addEventListener('change', apply);
  window.addEventListener('fieldworkhostchange', apply);
  document.addEventListener('DOMContentLoaded', syncEditionButtons);
  window.addEventListener('pageshow', restoreEdition);
  window.addEventListener('popstate', restoreEdition);
  window.addEventListener('storage', e => {
    if (!e.key || Object.keys(defaults).some(name => e.key === keyFor(name)) || e.key === 'fieldwork.strip') refresh();
  });
  restoreEdition();
})();
