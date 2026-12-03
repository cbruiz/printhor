// Printhor Studio service worker: offline app shell, runtime cache, controlled updates.
//
// The post_build hook of Trunk (pwa-precache.sh) replaces the two placeholders below. In a
// `trunk serve` session they are replaced too, so the worker behaves the same in development.
const VERSION = "__VERSION__";
const PRECACHE = __PRECACHE__;
// The caches of this app, by scope: the stable app (`/printhor/studio/`) and the beta
// (`/printhor/studio/beta/`) share the origin, so the Cache Storage too, and must never drop
// each other's caches. index.html (its recovery) names them the same way
const CACHE_PREFIX = `printhor-studio@${new URL(self.registration.scope).pathname}#`;
const CACHE = `${CACHE_PREFIX}${VERSION}`;
// The caches of the versions before the scoped names (`printhor-studio-<version>`)
const LEGACY_CACHE = /^printhor-studio-\d+$/;

// Cross-origin isolation (COOP/COEP) for the in-browser toolchain (phase 7): static hosting cannot
// set headers, so the worker adds them to its responses. Off until the toolchain needs it.
const CROSS_ORIGIN_ISOLATION = false;

self.addEventListener("install", (event) => {
  event.waitUntil(
    caches.open(CACHE).then((cache) => cache.addAll(PRECACHE.map((url) => new Request(url, { cache: "reload" }))))
  );
  // No skipWaiting here: the app asks the user before switching to a new version
});

self.addEventListener("activate", (event) => {
  event.waitUntil(
    caches
      .keys()
      .then((keys) =>
        Promise.all(keys.filter((k) => (k.startsWith(CACHE_PREFIX) && k !== CACHE) || LEGACY_CACHE.test(k)).map((k) => caches.delete(k)))
      )
      .then(() => self.clients.claim())
  );
});

self.addEventListener("message", (event) => {
  if (event.data === "SKIP_WAITING") {
    self.skipWaiting();
  }
});

function isolate(response) {
  if (!CROSS_ORIGIN_ISOLATION || response.status === 0) {
    return response;
  }
  const headers = new Headers(response.headers);
  headers.set("Cross-Origin-Opener-Policy", "same-origin");
  headers.set("Cross-Origin-Embedder-Policy", "require-corp");
  return new Response(response.body, { status: response.status, statusText: response.statusText, headers });
}

async function networkFirst(request) {
  const cache = await caches.open(CACHE);
  try {
    // Revalidated with the server: the HTTP cache must not hand back a stale page either
    const response = await fetch(request, { cache: "no-cache" });
    if (response.ok) {
      cache.put(request, response.clone());
    }
    return response;
  } catch (error) {
    const cached = (await cache.match(request)) || (request.mode === "navigate" ? await cache.match("./") : undefined);
    if (cached) {
      return cached;
    }
    throw error;
  }
}

async function cacheFirst(request) {
  const cache = await caches.open(CACHE);
  const cached = await cache.match(request);
  if (cached) {
    return cached;
  }
  const response = await fetch(request);
  if (response.ok) {
    cache.put(request, response.clone());
  }
  return response;
}

// The files Trunk names after their contents (`studio-web-<16 hex>.js`, `…_bg.wasm`, `style-….css`):
// a new build gives new names, so a cached copy is always right. Anything else may change under
// the same name, the wasm-bindgen snippets above all (`snippets/<crate>-<hash>/js/glue.js`: the hash
// is the crate's, not the file's), and must not be served stale to a new build
const CONTENT_HASHED = /^[^/]+-[0-9a-f]{16}(_bg)?\.(js|wasm|css)$/;

function isContentHashed(url) {
  const scope = new URL(self.registration.scope);
  const path = url.pathname.startsWith(scope.pathname) ? url.pathname.slice(scope.pathname.length) : url.pathname;
  return CONTENT_HASHED.test(path);
}

// A nested app (the beta under the stable app) has a worker of its own, more specific: its pages
// are not this worker's business, not even before that worker is installed
const NESTED = ["beta/"];

function isNested(url) {
  const scope = new URL(self.registration.scope).pathname;
  return url.pathname.startsWith(scope) && NESTED.some((dir) => url.pathname.slice(scope.length).startsWith(dir));
}

self.addEventListener("fetch", (event) => {
  const request = event.request;
  const url = new URL(request.url);
  // Only this origin's GETs: the local helper (127.0.0.1) and anything else go to the network
  if (request.method !== "GET" || url.origin !== self.location.origin || isNested(url)) {
    return;
  }
  // Content-hashed files from the cache; the rest (the page, the snippets, the catalog, the icons)
  // fresh when online, cached when offline
  event.respondWith((isContentHashed(url) ? cacheFirst(request) : networkFirst(request)).then(isolate));
});
