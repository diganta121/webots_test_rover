// Shared-token support (SECURITY in GUI_SPLIT.md). Open the dashboard once as  http://<rover>:8765/?token=<token>  : the token is kept in
// sessionStorage (this tab only), removed from the address bar, and added to every request of the page: fetch (Authorization header),
// EventSource, picture sources and download links (?token=). Nothing happens when no token was given (loopback / no authentication).
(function () {
  let tok = '';
  try {
    const u = new URL(location.href);
    const t = u.searchParams.get('token');
    if (t) { sessionStorage.setItem('caterpillar_token', t); u.searchParams.delete('token'); history.replaceState(null, '', u.pathname + u.search + u.hash); }
    tok = sessionStorage.getItem('caterpillar_token') || '';
  } catch (e) { /* storage blocked: no token */ }
  if (!tok) return;
  const local = u => typeof u === 'string' && u.charAt(0) === '/' && u.charAt(1) !== '/';
  const tk = u => local(u) ? u + (u.indexOf('?') < 0 ? '?' : '&') + 'token=' + encodeURIComponent(tok) : u;
  const f0 = window.fetch;
  window.fetch = (u, o) => {
    if (!local(u)) return f0(u, o);
    o = Object.assign({}, o); o.headers = Object.assign({}, o.headers || {}, {Authorization: 'Bearer ' + tok});
    return f0(u, o);
  };
  const ES = window.EventSource;
  if (ES) window.EventSource = function (u, c) { return new ES(tk(u), c); };
  const d = Object.getOwnPropertyDescriptor(HTMLImageElement.prototype, 'src');
  if (d && d.set) Object.defineProperty(HTMLImageElement.prototype, 'src', {get: d.get, set(v) { d.set.call(this, tk(v)); }, configurable: true});
  document.addEventListener('DOMContentLoaded', () => document.querySelectorAll('a[href^="/api/"]').forEach(a => a.setAttribute('href', tk(a.getAttribute('href')))));
})();
