// v47 offline play (service worker). Network first: with a signal you always get the newest files (and they are copied into the
// cache); with no signal the last good copies are served, so the game starts and runs on a plane. version.json is never cached.
const CACHE = 'tanks-offline-1';
const CORE = ['./', 'index.html', 'game.js', 'three.module.min.js', 'manifest.webmanifest', 'icons/icon-180.png', 'icons/icon-192.png', 'icons/icon-512.png'];
self.addEventListener('install', e => { e.waitUntil(caches.open(CACHE).then(c => c.addAll(CORE)).catch(() => { }).then(() => self.skipWaiting())); });
self.addEventListener('activate', e => { e.waitUntil(caches.keys().then(ks => Promise.all(ks.filter(k => k !== CACHE).map(k => caches.delete(k)))).then(() => self.clients.claim())); });
self.addEventListener('fetch', e => {
  const req = e.request, url = new URL(req.url);
  if (req.method !== 'GET' || url.origin !== location.origin || url.pathname.endsWith('version.json')) return;
  const key = url.origin + url.pathname;   // one copy per file, whatever ?v= / ?map= query it was loaded with
  e.respondWith(fetch(req).then(res => { if (res && res.ok) { const copy = res.clone(); caches.open(CACHE).then(c => c.put(key, copy)); } return res; })
    .catch(() => caches.match(key).then(m => m || (req.mode === 'navigate' ? caches.match(new URL('./', location.href).href).then(x => x || caches.match(new URL('index.html', location.href).href)) : Response.error()))));
});
