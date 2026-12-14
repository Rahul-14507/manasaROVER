"""Hospital pharmacy catalog, nurse NFC registry, order lifecycle, and ESP32 bay Wi-Fi client."""

import json
import os
import secrets
import socket
import threading
import time
import urllib.error
import urllib.parse
import urllib.request


def _atomic_write_json(path: str, payload):
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2)
    os.replace(tmp, path)


DEFAULT_CATALOG = [
    {"id": "MED01", "name": "Paracetamol 500mg", "category": "Analgesic", "unit": "Strip (10 tabs)"},
    {"id": "MED02", "name": "Amoxicillin 500mg", "category": "Antibiotic", "unit": "Strip (10 caps)"},
    {"id": "MED03", "name": "Normal Saline 0.9%", "category": "IV Fluid", "unit": "500 ml Bottle"},
    {"id": "MED04", "name": "Ringer Lactate", "category": "IV Fluid", "unit": "500 ml Bottle"},
    {"id": "MED05", "name": "Ondansetron 4mg", "category": "Antiemetic", "unit": "Ampoule (2 ml)"},
    {"id": "MED06", "name": "Insulin Regular", "category": "Endocrine", "unit": "10 ml Vial"},
    {"id": "MED07", "name": "Disposable Syringe 5ml", "category": "Consumable", "unit": "Pack of 5"},
    {"id": "MED08", "name": "Sterile Gauze & Bandage", "category": "Dressing", "unit": "Sterile Pack"},
    {"id": "MED09", "name": "ORS Electrolyte Sachet", "category": "Hydration", "unit": "Pack of 5"},
    {"id": "MED10", "name": "Surgical Gloves (M)", "category": "PPE", "unit": "Sterile Pair"},
]


class ESP32BoxClient:
    """Thread-safe HTTP JSON client for the ESP32 smart medicine bay."""

    def __init__(self, config_path: str, default_url: str = "http://rover-box.local"):
        self.config_path = config_path
        self._lock = threading.RLock()
        self.base_url = self._load_url(default_url)
        self._resolved_host = None
        self._resolved_ip = None
        self._last_dns_try = 0.0
        self.online = False
        self.last_error = "Not checked yet"
        self.last_poll_time = 0.0
        self.last_status = {
            "state": "UNKNOWN",
            "locked": True,
            "emp_id": "",
            "room": "",
            "expected_uid": "",
            "unlocked_by": "",
            "last_uid": "",
            "last_uid_age_ms": 0,
            "last_denied": False,
            "pickup_done": False,
            "oled_ready": False,
            "rfid_ready": False,
        }

    @staticmethod
    def _normalize_url(url: str) -> str:
        u = (url or "").strip().rstrip("/")
        if not u:
            return "http://rover-box.local"
        if not (u.startswith("http://") or u.startswith("https://")):
            u = "http://" + u
        return u

    def _load_url(self, default_url: str) -> str:
        env_url = os.environ.get("ESP32_BOX_URL")
        if os.path.exists(self.config_path):
            try:
                with open(self.config_path, "r", encoding="utf-8") as f:
                    data = json.load(f)
                if data.get("base_url"):
                    return self._normalize_url(str(data["base_url"]))
            except (OSError, json.JSONDecodeError):
                pass
        return self._normalize_url(env_url or default_url)

    def set_url(self, url: str) -> str:
        with self._lock:
            self.base_url = self._normalize_url(url)
            self._resolved_host = None
            self._resolved_ip = None
            self._last_dns_try = 0.0
            try:
                _atomic_write_json(self.config_path, {"base_url": self.base_url})
            except OSError:
                pass
            return self.base_url

    def _effective_url(self, path: str):
        with self._lock:
            base = self.base_url
            r_host = self._resolved_host
            r_ip = self._resolved_ip
            last_try = self._last_dns_try
        parsed = urllib.parse.urlsplit(base)
        host = parsed.hostname or ""
        if host.endswith(".local"):
            if r_host == host and r_ip:
                netloc = r_ip + (f":{parsed.port}" if parsed.port else "")
                return urllib.parse.urlunsplit((parsed.scheme, netloc, parsed.path + path, "", "")), host
            now = time.monotonic()
            if now - last_try < 15.0:
                return None, host
            try:
                ip = socket.gethostbyname(host)
                with self._lock:
                    self._resolved_host = host
                    self._resolved_ip = ip
                    self._last_dns_try = now
                netloc = ip + (f":{parsed.port}" if parsed.port else "")
                return urllib.parse.urlunsplit((parsed.scheme, netloc, parsed.path + path, "", "")), host
            except OSError:
                with self._lock:
                    self._last_dns_try = now
                return None, host
        return f"{base}{path}", host

    def _request(self, method: str, path: str, payload=None, timeout: float = 1.4):
        url, host = self._effective_url(path)
        if url is None:
            with self._lock:
                self.online = False
                self.last_error = f"Cannot resolve {host} — set ESP32 IP on dashboard"
            return False, {"ok": False, "error": f"Cannot resolve {host}"}
        body = json.dumps(payload).encode("utf-8") if payload is not None else None
        headers = {"Content-Type": "application/json"} if body is not None else {}
        req = urllib.request.Request(url, data=body, headers=headers, method=method)
        try:
            with urllib.request.urlopen(req, timeout=timeout) as resp:
                raw = resp.read().decode("utf-8")
                data = json.loads(raw) if raw else {}
            with self._lock:
                self.online = True
                self.last_error = ""
                self.last_poll_time = time.monotonic()
                if isinstance(data, dict) and "state" in data:
                    self.last_status = data
            return True, data
        except (urllib.error.URLError, OSError, json.JSONDecodeError) as exc:
            with self._lock:
                self.online = False
                self.last_error = str(exc)
            return False, {"ok": False, "error": str(exc)}

    def fetch_status(self):
        return self._request("GET", "/status", timeout=0.9)

    def arm(self, emp_id: str, uid: str, room: str):
        return self._request("POST", "/arm", {"emp_id": emp_id, "uid": uid or "", "room": room})

    def lock(self):
        return self._request("POST", "/lock", {})

    def arrived(self):
        return self._request("POST", "/arrived", {})

    def unlock(self):
        return self._request("POST", "/unlock", {})

    def reset(self):
        return self._request("POST", "/reset", {})

    def snapshot(self) -> dict:
        with self._lock:
            st = dict(self.last_status)
            age_ms = st.get("last_uid_age_ms")
            uid = st.get("last_uid") or ""
            uid_fresh = bool(self.online and uid and isinstance(age_ms, (int, float)) and age_ms < 20000)
            return {
                "base_url": self.base_url,
                "online": self.online,
                "last_error": self.last_error,
                "poll_age_s": round(time.monotonic() - self.last_poll_time, 2) if self.last_poll_time else None,
                "uid_fresh": uid_fresh,
                **st,
            }


class NurseRegistry:
    """Persistent Employee ID <-> NFC Card UID directory."""

    def __init__(self, path: str):
        self.path = path
        self.lock = threading.RLock()
        self.nurses = {}
        self.load()

    def load(self):
        with self.lock:
            if not os.path.exists(self.path):
                self.nurses = {}
                _atomic_write_json(self.path, self.nurses)
                return
            try:
                with open(self.path, "r", encoding="utf-8") as f:
                    data = json.load(f)
                self.nurses = data if isinstance(data, dict) else {}
            except (OSError, json.JSONDecodeError):
                self.nurses = {}

    def save(self):
        with self.lock:
            _atomic_write_json(self.path, self.nurses)

    def lookup(self, emp_id: str):
        key = (emp_id or "").strip().upper()
        if not key:
            return None
        with self.lock:
            rec = self.nurses.get(key)
            return dict(rec) if rec else None

    def register(self, emp_id: str, name: str = "", nfc_uid: str = ""):
        key = (emp_id or "").strip().upper()
        if not key:
            return False, "Employee ID is required", None
        uid = (nfc_uid or "").strip().upper()
        clean_name = (name or "").strip() or f"Nurse {key}"
        with self.lock:
            if uid:
                for other_id, other in self.nurses.items():
                    if other_id != key and (other.get("nfc_uid") or "").upper() == uid:
                        return False, f"NFC card {uid} is already linked to {other_id}", None
            self.nurses[key] = {
                "emp_id": key,
                "name": clean_name,
                "nfc_uid": uid,
            }
            self.save()
            return True, f"Registered {clean_name} ({key})", dict(self.nurses[key])

    def delete(self, emp_id: str):
        key = (emp_id or "").strip().upper()
        with self.lock:
            removed = self.nurses.pop(key, None) is not None
            if removed:
                self.save()
            return removed

    def list_all(self) -> list:
        with self.lock:
            return sorted((dict(v) for v in self.nurses.values()), key=lambda n: n["emp_id"])


class MedicineCatalog:
    """Thread-safe searchable pharmacy inventory."""

    def __init__(self, path: str):
        self.path = path
        self.lock = threading.RLock()
        self.items = []
        self.load()

    def load(self):
        with self.lock:
            if not os.path.exists(self.path):
                self.items = [dict(x) for x in DEFAULT_CATALOG]
                _atomic_write_json(self.path, self.items)
                return
            try:
                with open(self.path, "r", encoding="utf-8") as f:
                    data = json.load(f)
                self.items = data if isinstance(data, list) else [dict(x) for x in DEFAULT_CATALOG]
            except (OSError, json.JSONDecodeError):
                self.items = [dict(x) for x in DEFAULT_CATALOG]

    def search(self, query: str = "") -> list:
        q = (query or "").strip().lower()
        with self.lock:
            if not q:
                return [dict(x) for x in self.items]
            return [
                dict(x)
                for x in self.items
                if q in x["name"].lower() or q in x.get("category", "").lower() or q in x["id"].lower()
            ]


class OrderManager:
    """Tracks the active medicine delivery order and recent order history."""

    def __init__(self):
        self.lock = threading.RLock()
        self.active = None
        self.history = []

    def create(self, emp_id: str, nurse_name: str, nfc_uid: str, dest_tag: int, dest_name: str, items: list) -> dict:
        with self.lock:
            pin = f"{secrets.randbelow(9000) + 1000}"
            order_id = f"ORD-{secrets.randbelow(9000) + 1000}"
            self.active = {
                "order_id": order_id,
                "emp_id": emp_id.strip().upper(),
                "nurse_name": nurse_name,
                "nfc_uid": (nfc_uid or "").strip().upper(),
                "dest_tag": int(dest_tag),
                "dest_name": dest_name,
                "items": list(items),
                "pin": pin,
                "phase": "DOCKING_BASE",
                "note": f"Docking at Tag 0 for {dest_name}",
                "unlocked_by": None,
                "created_at": time.monotonic(),
                "load_started_at": 0.0,
            }
            return dict(self.active)

    def get_active(self):
        with self.lock:
            return dict(self.active) if self.active else None

    def public_active(self):
        """Return active order metadata safe for public /status (secret PIN stripped)."""
        with self.lock:
            if not self.active:
                return None
            pub = {k: v for k, v in self.active.items() if k != "pin"}
            pub["requires_nfc"] = bool(self.active.get("nfc_uid"))
            pub["age_s"] = round(time.monotonic() - self.active["created_at"], 1)
            return pub

    def update(self, **fields):
        with self.lock:
            if not self.active:
                return None
            self.active.update(fields)
            return dict(self.active)

    def verify_pin(self, candidate: str):
        with self.lock:
            if not self.active:
                return False, "No active delivery order"
            if self.active["phase"] not in ("AWAITING_PICKUP", "OPEN_PICKUP"):
                return False, f"Cannot unlock yet (order phase: {self.active['phase']})"
            if str(candidate or "").strip() != str(self.active["pin"]):
                return False, "Incorrect 4-digit PIN"
            return True, "PIN verified"

    def finish(self, final_phase: str, note: str = ""):
        with self.lock:
            if not self.active:
                return
            rec = {k: v for k, v in self.active.items() if k != "pin"}
            rec["phase"] = final_phase
            if note:
                rec["note"] = note
            self.history.insert(0, rec)
            self.history = self.history[:20]
            self.active = None

    def public_history(self) -> list:
        with self.lock:
            return [dict(x) for x in self.history]


NURSE_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>ROVER IIIT-B - Nurse Delivery Portal</title>
  <style>
    :root {
      --bg: #111315;
      --panel: #1b1e23;
      --well: #141619;
      --border: #2e343d;
      --text: #eef1f4;
      --muted: #939ba6;
      --ok: #22c55e;
      --warn: #f59e0b;
      --bad: #ef4444;
      --cyan: #0ea5e9;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      padding: 14px;
      font-family: system-ui, -apple-system, Segoe UI, Roboto, sans-serif;
      background: var(--bg);
      color: var(--text);
    }
    .topbar {
      display: flex;
      justify-content: space-between;
      align-items: center;
      flex-wrap: wrap;
      gap: 8px;
      background: var(--panel);
      border: 1px solid var(--border);
      border-radius: 10px;
      padding: 10px 14px;
      margin-bottom: 12px;
    }
    .brand { font-weight: 800; font-size: 1rem; letter-spacing: 0.04em; }
    .brand span { color: var(--warn); }
    .pills { display: flex; gap: 6px; flex-wrap: wrap; align-items: center; }
    .pill {
      padding: 4px 10px;
      border-radius: 6px;
      font-size: 0.74rem;
      font-weight: 700;
      background: var(--well);
      border: 1px solid var(--border);
      color: var(--muted);
    }
    .pill.ok { color: #86efac; border-color: #166534; }
    .pill.warn { color: #fde68a; border-color: #92400e; }
    .pill.bad { color: #fca5a5; border-color: #991b1b; }
    a.nav-link {
      color: #7dd3fc;
      text-decoration: none;
      font-size: 0.8rem;
      font-weight: 700;
      padding: 5px 10px;
      border: 1px solid #0369a1;
      border-radius: 6px;
      background: #0c4a6e33;
    }
    .grid {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(320px, 1fr));
      gap: 12px;
      align-items: start;
    }
    .panel {
      background: var(--panel);
      border: 1px solid var(--border);
      border-radius: 10px;
      padding: 14px;
    }
    .panel h2 {
      margin: 0 0 10px;
      font-size: 0.82rem;
      text-transform: uppercase;
      letter-spacing: 0.06em;
      color: var(--muted);
    }
    label { display: block; font-size: 0.76rem; color: var(--muted); margin-bottom: 4px; font-weight: 700; }
    input, select {
      width: 100%;
      background: var(--well);
      color: var(--text);
      border: 1px solid var(--border);
      border-radius: 6px;
      padding: 8px 10px;
      font-size: 0.86rem;
      font-weight: 600;
    }
    .row { display: flex; gap: 8px; flex-wrap: wrap; align-items: center; margin-top: 8px; }
    button {
      background: #282d35;
      color: var(--text);
      border: 1px solid #3c434f;
      border-radius: 7px;
      padding: 8px 12px;
      font-size: 0.82rem;
      font-weight: 700;
      cursor: pointer;
    }
    button:hover:not(:disabled) { background: #343b46; }
    button:disabled { opacity: 0.4; cursor: not-allowed; }
    button.go { background: #15803d; border-color: #22c55e; }
    button.blue { background: #0369a1; border-color: #0ea5e9; }
    button.amber { background: #b45309; border-color: #f59e0b; }
    button.stop { background: #b91c1c; border-color: #ef4444; }
    .med-list {
      max-height: 220px;
      overflow-y: auto;
      margin-top: 8px;
      border: 1px solid var(--border);
      border-radius: 7px;
      background: var(--well);
    }
    .med-item {
      display: flex;
      justify-content: space-between;
      align-items: center;
      padding: 7px 10px;
      border-bottom: 1px solid #232830;
      font-size: 0.82rem;
    }
    .med-item:last-child { border-bottom: none; }
    .small { font-size: 0.76rem; color: var(--muted); }
    .pin-ticket {
      background: #0c4a6e33;
      border: 1px solid #0ea5e9;
      border-radius: 8px;
      padding: 10px 12px;
      margin-top: 10px;
    }
    .pin-big {
      font-family: ui-monospace, Consolas, monospace;
      font-size: 1.5rem;
      font-weight: 800;
      letter-spacing: 0.18em;
      color: #7dd3fc;
    }
    .status-box {
      background: var(--well);
      border: 1px solid var(--border);
      border-radius: 8px;
      padding: 10px 12px;
    }
    .table-row {
      display: flex;
      justify-content: space-between;
      align-items: center;
      padding: 6px 0;
      border-bottom: 1px solid #242932;
      font-size: 0.8rem;
    }
    .table-row:last-child { border-bottom: none; }
  </style>
</head>
<body>
  <div class="topbar">
    <div class="brand">ROVER IIIT-B <span>//</span> NURSE DELIVERY PORTAL</div>
    <div class="pills">
      <span id="p-rover" class="pill">ROVER: --</span>
      <span id="p-esp" class="pill">BAY ESP32: --</span>
      <span id="p-box" class="pill">BOX: --</span>
      <a class="nav-link" href="/">RC &amp; Map Console</a>
    </div>
  </div>

  <div class="grid">
    <!-- ORDER FORM -->
    <div class="panel">
      <h2>1. Place Medicine Order</h2>
      <div>
        <label>Nurse Employee ID</label>
        <input id="ord_emp" placeholder="e.g. N104" oninput="lookupNurse()" />
        <div id="ord_emp_info" class="small" style="margin-top:4px;">Enter your Employee ID.</div>
      </div>

      <div style="margin-top:10px;">
        <label>Search &amp; Select Items</label>
        <input id="med_search" placeholder="Search medicines or consumables..." oninput="loadCatalog()" />
        <div id="med_results" class="med-list"></div>
      </div>

      <div style="margin-top:10px;">
        <label>Selected Items (<span id="cart_count">0</span>)</label>
        <div id="cart_list" class="status-box small">No items selected.</div>
      </div>

      <div style="margin-top:10px;">
        <label>Delivery Room</label>
        <select id="ord_room"></select>
      </div>

      <div class="row" style="margin-top:12px;">
        <button id="btn_order" class="go" style="flex:1;" onclick="submitOrder()">REQUEST DELIVERY</button>
      </div>
    </div>

    <!-- ACTIVE ORDER + PIN / PICKUP -->
    <div class="panel">
      <h2>2. Active Order &amp; Bay Control</h2>
      <div id="order_status_box" class="status-box">
        <div class="small">No active medicine delivery right now.</div>
      </div>

      <div id="pin_receipt_box" class="pin-ticket" style="display:none;">
        <div class="small" style="color:#bae6fd;">YOUR PRIVATE PICKUP PIN (keep private - not shown on rover OLED)</div>
        <div class="row" style="justify-content:space-between; margin-top:4px;">
          <span id="receipt_pin" class="pin-big">----</span>
          <span id="receipt_meta" class="small"></span>
        </div>
      </div>

      <div id="pharmacy_actions" style="display:none; margin-top:10px;">
        <div class="small" style="color:var(--warn); margin-bottom:6px;">
          Rover is docked &amp; open at Base (Tag 0). Load items into the bay, then dispatch:
        </div>
        <button class="amber" style="width:100%;" onclick="dispatchOrder()">PHARMACY: LOCK &amp; DISPATCH TO ROOM</button>
      </div>

      <div id="pickup_actions" style="display:none; margin-top:10px;">
        <div class="small" style="color:#86efac; margin-bottom:6px;">
          Rover arrived! Tap your NFC ID card on the rover OR enter your 4-digit PIN:
        </div>
        <div class="row" style="margin-top:0;">
          <input id="pickup_pin" type="password" inputmode="numeric" maxlength="6" placeholder="4-digit PIN" style="flex:1;" />
          <button class="blue" onclick="verifyPickupPin()">UNLOCK BAY</button>
        </div>
      </div>

      <div id="open_actions" style="display:none; margin-top:10px;">
        <div class="small" style="color:#fde68a; margin-bottom:6px;">
          Compartment unlocked. Collect items and close the door (auto-locks in 20 s):
        </div>
        <button class="go" style="width:100%;" onclick="completePickup()">DONE - LOCK &amp; RETURN TO BASE</button>
      </div>

      <div id="cancel_row" class="row" style="display:none; margin-top:10px;">
        <button class="stop" style="width:100%;" onclick="cancelOrder()">CANCEL ACTIVE ORDER</button>
      </div>
    </div>

    <!-- TAP TO REGISTER NFC -->
    <div class="panel">
      <h2>3. Tap-to-Register NFC Card</h2>
      <div class="status-box" style="margin-bottom:10px;">
        <div class="small">Latest NFC Card Tapped on Rover ESP32:</div>
        <div id="tap_uid_readout" style="font-family:ui-monospace,Consolas,monospace; font-weight:800; font-size:1rem; margin-top:4px; color:#7dd3fc;">
          Waiting for tap...
        </div>
      </div>
      <div class="row" style="margin-top:0;">
        <div style="flex:1; min-width:110px;">
          <label>Employee ID</label>
          <input id="reg_emp" placeholder="N104" />
        </div>
        <div style="flex:1; min-width:130px;">
          <label>Nurse Name</label>
          <input id="reg_name" placeholder="Ananya" />
        </div>
      </div>
      <div class="row">
        <button id="btn_reg_tap" class="blue" style="width:100%;" onclick="registerTappedCard()">LINK TAPPED CARD &amp; REGISTER</button>
      </div>
      <div id="reg_msg" class="small" style="margin-top:6px;"></div>

      <h2 style="margin-top:14px;">Registered Nurses</h2>
      <div id="nurse_list" style="max-height:190px; overflow-y:auto;"></div>
    </div>
  </div>

  <script>
    const cart = {};
    let latestCatalog = [];
    let latestMapSig = "";
    let latestNursesSig = "";

    async function api(url, method = "GET", body = null) {
      const opts = { method };
      if (body !== null) {
        opts.headers = { "Content-Type": "application/json" };
        opts.body = JSON.stringify(body);
      }
      const r = await fetch(url, opts);
      return await r.json();
    }

    async function loadCatalog() {
      const q = document.getElementById("med_search").value.trim();
      const res = await api(`/api/catalog?q=${encodeURIComponent(q)}`);
      if (!res.ok) return;
      latestCatalog = res.items || [];
      const el = document.getElementById("med_results");
      el.innerHTML = latestCatalog.length
        ? latestCatalog.map((m) =>
            `<div class="med-item">` +
            `<div><strong>${m.name}</strong><div class="small">${m.category} &bull; ${m.unit}</div></div>` +
            `<button class="blue" onclick="addCart('${m.id}', '${m.name.replace(/'/g, "\\'")}', '${m.unit.replace(/'/g, "\\'")}')">+ Add</button>` +
            `</div>`
          ).join("")
        : `<div class="med-item small">No matching items.</div>`;
    }

    function addCart(id, name, unit) {
      if (!cart[id]) cart[id] = { id, name, unit, qty: 0 };
      cart[id].qty += 1;
      renderCart();
    }

    function chgQty(id, delta) {
      if (!cart[id]) return;
      cart[id].qty += delta;
      if (cart[id].qty <= 0) delete cart[id];
      renderCart();
    }

    function renderCart() {
      const items = Object.values(cart);
      document.getElementById("cart_count").textContent = items.reduce((a, b) => a + b.qty, 0);
      const el = document.getElementById("cart_list");
      if (!items.length) {
        el.innerHTML = `<span class="small">No items selected.</span>`;
        return;
      }
      el.innerHTML = items.map((it) =>
        `<div class="table-row">` +
        `<span><strong>${it.name}</strong> x${it.qty}</span>` +
        `<span><button onclick="chgQty('${it.id}', -1)" style="padding:2px 8px;">-</button> <button onclick="chgQty('${it.id}', 1)" style="padding:2px 8px;">+</button></span>` +
        `</div>`
      ).join("");
    }

    async function lookupNurse() {
      const emp = document.getElementById("ord_emp").value.trim();
      const info = document.getElementById("ord_emp_info");
      if (!emp) { info.textContent = "Enter your Employee ID."; info.style.color = "var(--muted)"; return; }
      const res = await api(`/api/nurses?emp_id=${encodeURIComponent(emp)}`);
      if (res.nurse) {
        if (res.nurse.nfc_uid) {
          info.textContent = `Verified: ${res.nurse.name} (NFC Linked: ${res.nurse.nfc_uid})`;
          info.style.color = "#86efac";
        } else {
          info.textContent = `Verified: ${res.nurse.name} (PIN pickup mode - no NFC linked)`;
          info.style.color = "#fde68a";
        }
      } else {
        info.textContent = "Unregistered ID - delivery will use a 4-digit PIN on pickup.";
        info.style.color = "#fde68a";
      }
    }

    async function submitOrder() {
      const emp_id = document.getElementById("ord_emp").value.trim();
      const dest_tag = document.getElementById("ord_room").value;
      const items = Object.values(cart);
      if (!emp_id) return alert("Enter Nurse Employee ID.");
      if (!items.length) return alert("Select at least one medicine item.");
      if (dest_tag === "") return alert("No delivery room route recorded yet.");
      const res = await api("/api/orders/create", "POST", { emp_id, dest_tag: Number(dest_tag), items });
      if (!res.ok) return alert(res.error || "Failed to submit order");
      sessionStorage.setItem("rover_order_pin", JSON.stringify({ order_id: res.order_id, pin: res.pin, emp_id: res.emp_id, room: res.dest_name }));
      showReceipt(res.order_id, res.pin, `${res.emp_id} -> ${res.dest_name}`);
      Object.keys(cart).forEach((k) => delete cart[k]);
      renderCart();
      poll();
    }

    function showReceipt(orderId, pin, meta) {
      document.getElementById("pin_receipt_box").style.display = "block";
      document.getElementById("receipt_pin").textContent = pin;
      document.getElementById("receipt_meta").textContent = `${orderId} | ${meta}`;
    }

    async function dispatchOrder() {
      const res = await api("/api/orders/dispatch", "POST", {});
      if (!res.ok) alert(res.error || "Dispatch failed");
      poll();
    }

    async function verifyPickupPin() {
      const pin = document.getElementById("pickup_pin").value.trim();
      if (!pin) return alert("Enter your 4-digit PIN");
      const res = await api("/api/orders/verify_pin", "POST", { pin });
      if (!res.ok) return alert(res.error || "Invalid PIN");
      document.getElementById("pickup_pin").value = "";
      poll();
    }

    async function completePickup() {
      const res = await api("/api/orders/complete_pickup", "POST", {});
      if (!res.ok) alert(res.error || "Failed to finish pickup");
      poll();
    }

    async function cancelOrder() {
      if (!confirm("Cancel the active medicine order?")) return;
      await api("/api/orders/cancel", "POST", {});
      poll();
    }

    async function registerTappedCard() {
      const emp_id = document.getElementById("reg_emp").value.trim();
      const name = document.getElementById("reg_name").value.trim();
      const msg = document.getElementById("reg_msg");
      if (!emp_id) return alert("Enter Employee ID.");
      const res = await api("/api/nurses/register_tap", "POST", { emp_id, name });
      msg.textContent = res.ok ? res.message : (res.error || "Registration failed");
      msg.style.color = res.ok ? "#86efac" : "#fca5a5";
      if (res.ok) {
        document.getElementById("reg_emp").value = "";
        document.getElementById("reg_name").value = "";
        refreshNurses();
        lookupNurse();
      }
    }

    async function deleteNurse(emp_id) {
      await api("/api/nurses/delete", "POST", { emp_id });
      refreshNurses();
      lookupNurse();
    }

    async function refreshNurses() {
      const res = await api("/api/nurses");
      if (!res.ok) return;
      const sig = JSON.stringify(res.nurses);
      if (sig === latestNursesSig) return;
      latestNursesSig = sig;
      const el = document.getElementById("nurse_list");
      el.innerHTML = (res.nurses || []).length
        ? res.nurses.map((n) =>
            `<div class="table-row">` +
            `<span><strong>${n.emp_id}</strong> &bull; ${n.name} <span class="small">[${n.nfc_uid || "NO NFC"}]</span></span>` +
            `<button onclick="deleteNurse('${n.emp_id}')" style="padding:2px 7px;font-size:0.72rem;">Del</button>` +
            `</div>`
          ).join("")
        : `<div class="small">No nurses registered yet.</div>`;
    }

    function renderRooms(mapData) {
      const sig = JSON.stringify(mapData?.nodes || []);
      if (sig === latestMapSig) return;
      latestMapSig = sig;
      const sel = document.getElementById("ord_room");
      const prev = sel.value;
      const rooms = (mapData?.nodes || []).filter((n) => n.is_room || n.tag_id !== 0);
      sel.innerHTML = rooms.length
        ? rooms.map((n) => `<option value="${n.tag_id}">${n.name} (Tag ${n.tag_id})</option>`).join("")
        : `<option value="">-- Record a room on RC Console first --</option>`;
      if (prev && [...sel.options].some((o) => o.value === prev)) sel.value = prev;
    }

    async function poll() {
      const ctrl = new AbortController();
      const timer = setTimeout(() => ctrl.abort(), 1800);
      try {
        const r = await fetch("/status", { cache: "no-store", signal: ctrl.signal });
        const d = await r.json();
        const pRover = document.getElementById("p-rover");
        pRover.textContent = `ROVER: ${d.mode}`;
        pRover.className = "pill " + (d.mode === "MANUAL" ? "ok" : "warn");

        const esp = d.esp32 || {};
        const pEsp = document.getElementById("p-esp");
        pEsp.textContent = esp.online ? `BAY ESP32: ${esp.state}` : "BAY ESP32: OFFLINE";
        pEsp.className = "pill " + (esp.online ? "ok" : "bad");

        const pBox = document.getElementById("p-box");
        pBox.textContent = `BOX: ${d.lock_locked ? "LOCKED" : "OPEN"}`;
        pBox.className = "pill " + (d.lock_locked ? "ok" : "warn");

        const tapEl = document.getElementById("tap_uid_readout");
        if (esp.last_uid) {
          const ageS = ((esp.last_uid_age_ms || 0) / 1000).toFixed(0);
          tapEl.textContent = esp.uid_fresh
            ? `${esp.last_uid} (READY - tapped ${ageS}s ago)`
            : `${esp.last_uid} (stale ${ageS}s ago - tap again)`;
          tapEl.style.color = esp.uid_fresh ? "#86efac" : "var(--muted)";
        } else {
          tapEl.textContent = esp.online ? "Waiting for NFC tap on rover..." : "ESP32 offline (check Wi-Fi/IP on RC Console)";
          tapEl.style.color = esp.online ? "#7dd3fc" : "#fca5a5";
        }

        if (d.map) renderRooms(d.map);

        const ord = d.active_order;
        const box = document.getElementById("order_status_box");
        const phDiv = document.getElementById("pharmacy_actions");
        const pkDiv = document.getElementById("pickup_actions");
        const opDiv = document.getElementById("open_actions");
        const cnDiv = document.getElementById("cancel_row");
        document.getElementById("btn_order").disabled = Boolean(ord) || d.mode !== "MANUAL";

        if (!ord) {
          box.innerHTML = `<div class="small">No active order. Last status: <strong>${d.delivery_status || "IDLE"}</strong></div>`;
          phDiv.style.display = "none";
          pkDiv.style.display = "none";
          opDiv.style.display = "none";
          cnDiv.style.display = "none";
        } else {
          const itemsStr = (ord.items || []).map((i) => `${i.name} x${i.qty}`).join(", ");
          box.innerHTML =
            `<div><strong>${ord.order_id}</strong> &mdash; <span style="color:#fde68a;">${ord.phase}</span></div>` +
            `<div class="small" style="margin-top:4px;">For: <strong>${ord.nurse_name} (${ord.emp_id})</strong> &rarr; <strong>${ord.dest_name}</strong></div>` +
            `<div class="small" style="margin-top:4px;">Items: ${itemsStr}</div>` +
            `<div class="small" style="margin-top:4px; color:#7dd3fc;">${ord.note || ""}</div>`;
          phDiv.style.display = ord.phase === "PHARMACY_LOAD" ? "block" : "none";
          pkDiv.style.display = ord.phase === "AWAITING_PICKUP" ? "block" : "none";
          opDiv.style.display = ord.phase === "OPEN_PICKUP" ? "block" : "none";
          cnDiv.style.display = "block";

          const saved = sessionStorage.getItem("rover_order_pin");
          if (saved) {
            try {
              const parsed = JSON.parse(saved);
              if (parsed.order_id === ord.order_id) {
                showReceipt(parsed.order_id, parsed.pin, `${ord.emp_id} -> ${ord.dest_name}`);
              }
            } catch {}
          }
        }
      } catch (e) {
      } finally {
        clearTimeout(timer);
        setTimeout(poll, 800);
      }
    }

    loadCatalog();
    refreshNurses();
    poll();
    setInterval(refreshNurses, 4000);
  </script>
</body>
</html>
"""

