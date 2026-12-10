/* =====================================================================
   Cloudflare Worker  -  the bridge between your dashboard and ThingsBoard
   ---------------------------------------------------------------------
   Why it exists:
     * ThingsBoard's REST API sends no CORS headers -> a browser cannot
       call it directly from GitHub Pages.
     * We never want the ThingsBoard password or the device token in the
       browser, so login happens here and the browser only gets a
       short-lived signed session token.

   Required secrets (set them in the Cloudflare dashboard or wrangler):
     TB_URL          e.g. https://thingsboard.cloud   (or https://demo.thingsboard.io)
     TB_USER         your ThingsBoard account e-mail
     TB_PASS         your ThingsBoard password
     APP_PASSWORD    password you type in the dashboard login screen
     SESSION_SECRET  any long random string (e.g. openssl rand -hex 32)

   Routes:
     POST /api/login      { password }                -> { token }
     GET  /api/telemetry?device=vehicle-01            -> { lat:[{ts,value}], ... }
     GET  /api/attributes?device=vehicle-01           -> [{key,value}, ...]
     POST /api/attributes { device, attributes:{...} } -> { ok:true }
     POST /api/rpc        { device, method, params }  -> { ok:true }
     GET  /api/health                                 -> { ok:true, tb:"up" }
   ===================================================================== */

const CORS = {
  "Access-Control-Allow-Origin": "*",
  "Access-Control-Allow-Methods": "GET,POST,OPTIONS",
  "Access-Control-Allow-Headers": "Content-Type,Authorization",
  "Access-Control-Max-Age": "86400"
};

const TELEMETRY_KEYS = "lat,lon,speed_kmh,g_total,battery_v,event,sats";

const json = (data, status = 200) =>
  new Response(JSON.stringify(data), {
    status,
    headers: { "Content-Type": "application/json", ...CORS }
  });

/* ------------------------------------------------------------ session */
const enc = new TextEncoder();

async function hmac(data, secret) {
  const key = await crypto.subtle.importKey(
    "raw", enc.encode(secret), { name: "HMAC", hash: "SHA-256" }, false, ["sign"]
  );
  const sig = await crypto.subtle.sign("HMAC", key, enc.encode(data));
  return btoa(String.fromCharCode(...new Uint8Array(sig)))
    .replace(/\+/g, "-").replace(/\//g, "_").replace(/=+$/, "");
}

async function issueToken(secret, hours = 12) {
  const exp = Date.now() + hours * 3600 * 1000;
  return `${exp}.${await hmac(String(exp), secret)}`;
}

async function verifyToken(request, secret) {
  const auth = request.headers.get("Authorization") || "";
  const token = auth.replace(/^Bearer\s+/i, "");
  if (!token || !token.includes(".")) return false;
  const [exp, sig] = token.split(".");
  if (Number(exp) < Date.now()) return false;
  return (await hmac(exp, secret)) === sig;
}

/* --------------------------------------------------------- thingsboard */
let tbCache = { token: null, exp: 0 };

async function tbToken(env) {
  const now = Date.now();
  if (tbCache.token && tbCache.exp > now + 60000) return tbCache.token;

  const res = await fetch(`${env.TB_URL}/api/auth/login`, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ username: env.TB_USER, password: env.TB_PASS })
  });
  if (!res.ok) throw new Error(`ThingsBoard login failed (${res.status})`);

  const data = await res.json();
  let exp = now + 30 * 60000;
  try {
    const payload = JSON.parse(atob(data.token.split(".")[1]));
    if (payload.exp) exp = payload.exp * 1000;
  } catch (_) { /* keep the default */ }

  tbCache = { token: data.token, exp };
  return data.token;
}

async function tbGet(env, path) {
  const token = await tbToken(env);
  const res = await fetch(`${env.TB_URL}${path}`, {
    headers: { "X-Authorization": `Bearer ${token}` }
  });
  if (!res.ok) throw new Error(`ThingsBoard GET ${path} -> ${res.status}`);
  return res.json();
}

async function deviceId(env, name) {
  const data = await tbGet(
    env, `/api/tenant/devices?deviceName=${encodeURIComponent(name)}`
  );
  if (!data || !data.id || !data.id.id) throw new Error(`device "${name}" not found`);
  return data.id.id;
}

/* -------------------------------------------------------------- routes */
export default {
  async fetch(request, env) {
    const url = new URL(request.url);
    const path = url.pathname.replace(/\/+$/, "") || "/";

    if (request.method === "OPTIONS") return new Response(null, { headers: CORS });

    try {
      /* ---------------- login ---------------- */
      if (path === "/api/login" && request.method === "POST") {
        if (!env.APP_PASSWORD) return json({ error: "APP_PASSWORD secret not set" }, 500);
        const body = await request.json().catch(() => ({}));
        if ((body.password || "") !== env.APP_PASSWORD) {
          return json({ error: "wrong password" }, 401);
        }
        return json({ token: await issueToken(env.SESSION_SECRET || "dev-secret") });
      }

      /* ---------------- health ---------------- */
      if (path === "/api/health") {
        let tb = "down";
        try { await tbToken(env); tb = "up"; } catch (_) {}
        return json({ ok: true, tb });
      }

      /* ---------------- everything else needs a session ------------ */
      if (!(await verifyToken(request, env.SESSION_SECRET || "dev-secret"))) {
        return json({ error: "unauthorized" }, 401);
      }

      /* ---------------- telemetry ---------------- */
      if (path === "/api/telemetry" && request.method === "GET") {
        const name = url.searchParams.get("device") || "vehicle-01";
        const id = await deviceId(env, name);
        const data = await tbGet(
          env,
          `/api/plugins/telemetry/DEVICE/${id}/values/timeseries?keys=${TELEMETRY_KEYS}`
        );
        return json(data);
      }

      /* ---------------- shared attributes (settings from the app) ------- */
      if (path === "/api/attributes" && request.method === "GET") {
        const name = url.searchParams.get("device") || "vehicle-01";
        const id = await deviceId(env, name);
        const data = await tbGet(
          env,
          `/api/plugins/telemetry/DEVICE/${id}/values/attributes/SHARED_SCOPE`
        );
        return json(data);          // [{key,value,lastUpdateTs}, ...]
      }

      if (path === "/api/attributes" && request.method === "POST") {
        const body = await request.json();
        const id = await deviceId(env, body.device || "vehicle-01");
        const token = await tbToken(env);

        const res = await fetch(
          `${env.TB_URL}/api/plugins/telemetry/DEVICE/${id}/SHARED_SCOPE`,
          {
            method: "POST",
            headers: {
              "Content-Type": "application/json",
              "X-Authorization": `Bearer ${token}`
            },
            body: JSON.stringify(body.attributes || {})
          }
        );
        return json({ ok: res.ok, status: res.status });
      }

      /* ---------------- RPC (motor cut-off / SOS reset) ---------------- */
      if (path === "/api/rpc" && request.method === "POST") {
        const body = await request.json();
        const id = await deviceId(env, body.device || "vehicle-01");
        const token = await tbToken(env);

        const res = await fetch(`${env.TB_URL}/api/rpc/twoway/${id}?timeout=8000`, {
          method: "POST",
          headers: {
            "Content-Type": "application/json",
            "X-Authorization": `Bearer ${token}`
          },
          body: JSON.stringify({
            method: body.method,
            params: body.params,
            timeout: 8000
          })
        });
        const text = await res.text();
        return json({ ok: res.ok, status: res.status, result: text });
      }

      return json({ error: "not found", path }, 404);
    } catch (err) {
      return json({ error: String(err.message || err) }, 500);
    }
  }
};
