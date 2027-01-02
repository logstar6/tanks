import * as THREE from './three.module.min.js';
// ==== 00_util.js ====
'use strict';
// ===== util =====
const DEG = Math.PI / 180;
function clamp(v, a, b) { return v < a ? a : v > b ? b : v; }
function lerp(a, b, t) { return a + (b - a) * t; }
function angNorm(a) { a = (a + Math.PI) % (2 * Math.PI); if (a < 0) a += 2 * Math.PI; return a - Math.PI; }
function angStep(cur, target, maxStep) { const d = angNorm(target - cur); if (Math.abs(d) <= maxStep) return angNorm(target); return angNorm(cur + Math.sign(d) * maxStep); }
function approach(v, target, step) { if (v < target) return Math.min(target, v + step); return Math.max(target, v - step); }
function mulberry32(a) { return function () { a |= 0; a = a + 0x6D2B79F5 | 0; let t = Math.imul(a ^ a >>> 15, 1 | a); t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296; }; }
// approx standard normal (sum of 6 uniforms)
function randn(rng) { let u = 0; for (let i = 0; i < 6; i++) u += rng(); return (u - 3) / Math.SQRT1_2; }
// WoT-style +/-25% roll: normal, sd 12.5%, clipped at +/-25%
function spreadRoll(rng) { return 1 + clamp(randn(rng) * 0.125, -0.25, 0.25); }
function normCdf(z) { const t = 1 / (1 + 0.2316419 * Math.abs(z)); const d = 0.3989423 * Math.exp(-z * z / 2); const p = d * t * (0.3193815 + t * (-0.3565638 + t * (1.781478 + t * (-1.821256 + t * 1.330274)))); return z > 0 ? 1 - p : p; }
function boxDist(b, x, y) { const dx = Math.max(b.x0 - x, 0, x - b.x1), dy = Math.max(b.y0 - y, 0, y - b.y1); return Math.sqrt(dx * dx + dy * dy); }
// segment (x0,y0)->(x1,y1) vs AABB {x0,y0,x1,y1}; returns entry t in [0,1] or -1
function segAabb(x0, y0, x1, y1, b) {
  const dx = x1 - x0, dy = y1 - y0; let tmin = 0, tmax = 1;
  if (Math.abs(dx) < 1e-9) { if (x0 < b.x0 || x0 > b.x1) return -1; }
  else { let t1 = (b.x0 - x0) / dx, t2 = (b.x1 - x0) / dx; if (t1 > t2) { const s = t1; t1 = t2; t2 = s; } if (t1 > tmin) tmin = t1; if (t2 < tmax) tmax = t2; if (tmin > tmax) return -1; }
  if (Math.abs(dy) < 1e-9) { if (y0 < b.y0 || y0 > b.y1) return -1; }
  else { let t1 = (b.y0 - y0) / dy, t2 = (b.y1 - y0) / dy; if (t1 > t2) { const s = t1; t1 = t2; t2 = s; } if (t1 > tmin) tmin = t1; if (t2 < tmax) tmax = t2; if (tmin > tmax) return -1; }
  return tmin;
}
// segment vs circle: entry t or -1
function segCircle(x0, y0, x1, y1, cx, cy, r) {
  const dx = x1 - x0, dy = y1 - y0, fx = x0 - cx, fy = y0 - cy;
  const a = dx * dx + dy * dy, b = 2 * (fx * dx + fy * dy), c = fx * fx + fy * fy - r * r;
  if (c <= 0) return 0; if (a < 1e-12) return -1;
  const disc = b * b - 4 * a * c; if (disc < 0) return -1;
  const t = (-b - Math.sqrt(disc)) / (2 * a); return t >= 0 && t <= 1 ? t : -1;
}
function pointSegDist(px, py, x0, y0, x1, y1) { const dx = x1 - x0, dy = y1 - y0; const L = dx * dx + dy * dy; let t = L > 0 ? ((px - x0) * dx + (py - y0) * dy) / L : 0; t = clamp(t, 0, 1); const qx = x0 + dx * t - px, qy = y0 + dy * t - py; return Math.sqrt(qx * qx + qy * qy); }
// segment vs oriented box (tank). Local +x = forward. Returns {t, face:'front'|'side'|'rear', cosH} or null
function segObb(x0, y0, x1, y1, cx, cy, ang, hl, hw) {
  const c = Math.cos(ang), s = Math.sin(ang);
  const ax = x0 - cx, ay = y0 - cy, bx = x1 - cx, by = y1 - cy;
  const lx0 = ax * c + ay * s, ly0 = -ax * s + ay * c, lx1 = bx * c + by * s, ly1 = -bx * s + by * c;
  const dx = lx1 - lx0, dy = ly1 - ly0; let tmin = 0, tmax = 1, face = null;
  if (Math.abs(dx) < 1e-9) { if (lx0 < -hl || lx0 > hl) return null; }
  else { let t1 = (-hl - lx0) / dx, t2 = (hl - lx0) / dx, f1 = 'rear'; if (t1 > t2) { const q = t1; t1 = t2; t2 = q; f1 = 'front'; } if (t1 > tmin) { tmin = t1; face = f1; } if (t2 < tmax) tmax = t2; if (tmin > tmax) return null; }
  if (Math.abs(dy) < 1e-9) { if (ly0 < -hw || ly0 > hw) return null; }
  else { let t1 = (-hw - ly0) / dy, t2 = (hw - ly0) / dy; if (t1 > t2) { const q = t1; t1 = t2; t2 = q; } if (t1 > tmin) { tmin = t1; face = 'side'; } if (t2 < tmax) tmax = t2; if (tmin > tmax) return null; }
  const L = Math.sqrt(dx * dx + dy * dy) || 1;
  if (face === null) { // started inside: use direction of travel
    face = Math.abs(dx) / hl > Math.abs(dy) / hw ? (dx < 0 ? 'front' : 'rear') : 'side';
  }
  const cosH = face === 'front' ? -dx / L : face === 'rear' ? dx / L : Math.abs(dy) / L;
  return { t: tmin, face: face, cosH: clamp(cosH, 0, 1) };
}
function shuffle(a, rng) { for (let i = a.length - 1; i > 0; i--) { const j = (rng() * (i + 1)) | 0; const t = a[i]; a[i] = a[j]; a[j] = t; } return a; }

// ==== 01_data.js ====
// ===== data: WoT stats (tanks.gg API, top modules, AP shell) + arcade scaling =====
const VERSION = 'v70';
const CFG = {
  W: 135, H: 180,          // v3: another 25% smaller each way
  distScale: 0.3,          // WoT metres -> game metres (view range, pen drop-off distance)
  speedScale: 0.55 / 3.6,  // WoT km/h -> game m/s
  wreckDrag: 1.6,   // v63: a wreck (tracks locked) resists a push like a free body 1.6x its weight
  wreckFric: 6,     // v63: a shoved wreck slides and slows by this much a second (m/s per s)
  travScale: 1.35,         // hull + turret traverse multiplier (arcade)
  reloadScale: 1 / 1.3,    // v21: reloads 1.3x FASTER than WoT (was 1.3x slower)
  playerBrake: 25,         // v31: braking decel (m/s^2) for the tank you drive; bots use 10
  hpScale: 0.75,           // v24: 25% less HP across the board (on top of the per-tier/class median HP)
  aimScale: 0.6,           // aim-time multiplier (arcade)
  dispScale: 2.5,          // angular dispersion multiplier (map is compressed, tanks are not)
  dispMoveScale: 0.5,      // movement bloom multiplier
  lightGrip: 0,            // lights' sideways grip in m/s2 (0 = unlimited); see moveTank. v44 had 6 (heavy beat a 13 m circler 44% instead
                           // of 18%); v45 (Logan): back to 0 - lights must not slow in turns
  shellSpeedScale: 0.106,  // v4: 2x faster than v3   // shell velocity multiplier (visible tracers)
  shellRange: 75,
  proxSpot: 10,            // always spotted inside this range
  viewHalfW: 28.5,           // v2: everyone's view box = the screen (metres either side, east-west)
  viewHalfH: 59.5,           //     ... and north-south. Camo shrinks the box toward proxSpot.
  spotLinger: 8.0,         // v5: stays lit 8 s after losing spot
  mapMemory: 6,            // seconds last-known marker stays on minimap
  matchTime: 300,
  teamSize: 6,
  bushCamo: 0.5,           // camo added while in/behind a bush
  heavyBush: 0,            // v22: fraction of bush camo a heavy gets (Logan: bushes useless on heavies)
  fireBushKeep: 0.2,       // fraction of bush camo kept after firing
  fireCamoTime: 4,         // seconds the firing penalty lasts
  turretHitChance: 0.33,    // chance a shot whose line crosses the turret hits the turret
  sixthSenseDelay: 0,
  viewWidth: 56,           // metres visible across the screen
  penScale: 1.0,           // v20: WoT pen (tier 6-7 guns vs real heavy armor); per-tank balance via bal.pen
  ricochet: 70, normalization: 5,
};
// armor: t = nominal mm, s = vertical slope from vertical (deg). Line-of-sight = t / cos(s); horizontal angling stacks on top.
// v20: GENERATED by test/data/gen.mjs from tanks.gg data (WoT values, fully upgraded). Edit gen.mjs / bal.json, not this block.
const TANKS = {
  e8: {"key":"e8","name":"E8 Sherman","nation":"USA","cls":"medium","tier":6,"hp":1000,"len":6.3,"wid":3,"hullH":1.95,"hull":{"front":{"t":63.5,"s":47},"side":{"t":38.1,"s":0},"rear":{"t":38.1,"s":10}},"turret":{"front":{"t":63.5,"s":10},"side":{"t":63.5,"s":5},"rear":{"t":63.5,"s":0},"off":0.1,"len":2.6,"wid":2.4},"speed":48,"reverse":18,"hullTrav":54,"turTrav":39,"vr":370,"camoStill":0.215,"camoMove":0.161,"accel":4.33,"pw":38.4,"mass":30.2,"disp":{"move":0.16,"hullRot":0.16,"tur":0.12},"gun":{"name":"76 mm Gun M1A2E8","cal":76,"pen":143,"minPen":126,"dmg":115,"reload":3.3,"aim":1.9,"disp":0.38,"shellV":792,"firePen":0.323,"barrel":3.6},"bal":{"pen":1,"reload":1},"model":{"hull":"sherman","tur":"round","mant":1},"note":"Quick-firing 76 mm and good gun handling. Thin flat sides."},
  t3485: {"key":"t3485","name":"T-34-85","nation":"USSR","cls":"medium","tier":6,"hp":950,"len":6.1,"wid":3,"hullH":1.55,"hull":{"front":{"t":45,"s":60},"side":{"t":45,"s":25},"rear":{"t":40,"s":47}},"turret":{"front":{"t":90,"s":20},"side":{"t":75,"s":20},"rear":{"t":52,"s":10},"off":0.4,"len":2.7,"wid":2.4},"speed":54,"reverse":20,"hullTrav":47,"turTrav":46,"vr":360,"camoStill":0.245,"camoMove":0.184,"accel":4.54,"pw":43,"mass":33.6,"disp":{"move":0.22,"hullRot":0.22,"tur":0.14},"gun":{"name":"85 mm D-5T-85BM","cal":85,"pen":144,"minPen":125,"dmg":180,"reload":6,"aim":2.3,"disp":0.37,"shellV":950,"firePen":0.368,"barrel":3.6},"bal":{"pen":1,"reload":0.9},"model":{"hull":"t34","tur":"round"},"note":"Fast and well sloped. Big 180 damage hits, slow-ish reload."},
  pz4s: {"key":"pz4s","name":"Pz. IV S","nation":"Germany","cls":"medium","tier":6,"hp":820,"len":5.9,"wid":2.9,"hullH":1.7,"hull":{"front":{"t":80,"s":12},"side":{"t":30,"s":0},"rear":{"t":20,"s":10}},"turret":{"front":{"t":120,"s":20},"side":{"t":60,"s":25},"rear":{"t":60,"s":15},"off":0,"len":2.5,"wid":2.2},"speed":48,"reverse":18,"hullTrav":36,"turTrav":24,"vr":370,"camoStill":0.227,"camoMove":0.171,"accel":3.81,"pw":26.9,"mass":29.9,"disp":{"move":0.15,"hullRot":0.15,"tur":0.11},"gun":{"name":"7,5 cm Kw.K. 44/1 L/70","cal":75,"pen":150,"minPen":132,"dmg":135,"reload":4.2,"aim":2.3,"disp":0.32,"shellV":925,"firePen":0.341,"barrel":4.2},"bal":{"pen":1,"reload":1.1},"model":{"hull":"pz4","tur":"box","skirts":1,"brake":1},"note":"Accurate, high-pen L/70 and a strong turret. Paper-thin hull sides and rear."},
  t20: {"key":"t20","name":"T20","nation":"USA","cls":"medium","tier":7,"hp":1200,"len":5.8,"wid":3,"hullH":1.8,"hull":{"front":{"t":63.5,"s":47},"side":{"t":50.8,"s":0},"rear":{"t":38.1,"s":10}},"turret":{"front":{"t":88.9,"s":15},"side":{"t":63.5,"s":5},"rear":{"t":63.5,"s":0},"off":0.1,"len":2.6,"wid":2.4},"speed":56,"reverse":20,"hullTrav":42,"turTrav":42,"vr":390,"camoStill":0.265,"camoMove":0.199,"accel":4.56,"pw":43.6,"mass":30.8,"disp":{"move":0.2,"hullRot":0.2,"tur":0.12},"gun":{"name":"90 mm Gun M3","cal":90,"pen":160,"minPen":135,"dmg":240,"reload":9.4,"aim":2.3,"disp":0.38,"shellV":853,"firePen":0.398,"barrel":4},"bal":{"pen":1,"reload":0.8,"disp":0.7},"model":{"hull":"sherman","tur":"round","mant":1},"note":"Fast and nimble 90 mm. Long reload for a medium, modest armor."},
  t43: {"key":"t43","name":"T-43","nation":"USSR","cls":"medium","tier":7,"hp":1200,"len":6,"wid":3,"hullH":1.6,"hull":{"front":{"t":75,"s":60},"side":{"t":75,"s":0},"rear":{"t":75,"s":45}},"turret":{"front":{"t":90,"s":20},"side":{"t":90,"s":20},"rear":{"t":90,"s":10},"off":0.35,"len":2.7,"wid":2.4},"speed":55,"reverse":20,"hullTrav":50,"turTrav":46,"vr":370,"camoStill":0.263,"camoMove":0.198,"accel":4.57,"pw":43.9,"mass":34.9,"disp":{"move":0.14,"hullRot":0.14,"tur":0.08},"gun":{"name":"85 mm D-5T-85BM","cal":85,"pen":164,"minPen":149,"dmg":220,"reload":6.6,"aim":2.2,"disp":0.36,"shellV":950,"firePen":0.395,"barrel":3.6},"bal":{"pen":0.9,"reload":1.1,"trav":0.8},"model":{"hull":"t34","tur":"round"},"note":"Fast, with thick 75 mm all round. Strong sides for a medium."},
  panther: {"key":"panther","name":"Panther","nation":"Germany","cls":"medium","tier":7,"hp":1400,"len":6.9,"wid":3.3,"hullH":1.8,"hull":{"front":{"t":85,"s":55},"side":{"t":50,"s":30},"rear":{"t":40,"s":30}},"turret":{"front":{"t":120,"s":12},"side":{"t":60,"s":25},"rear":{"t":60,"s":25},"off":-0.2,"len":2.9,"wid":2.6},"speed":55,"reverse":20,"hullTrav":36,"turTrav":30,"vr":380,"camoStill":0.162,"camoMove":0.121,"accel":4.47,"pw":41.5,"mass":44.9,"disp":{"move":0.18,"hullRot":0.18,"tur":0.1},"gun":{"name":"7,5 cm Kw.K. 42 L/70 Ausf. G","cal":75,"pen":198,"minPen":184,"dmg":135,"reload":4,"aim":1.9,"disp":0.3,"shellV":945,"firePen":0.243,"barrel":4.6},"bal":{"pen":1,"reload":1},"model":{"hull":"panther","tur":"box","skirts":1,"brake":1},"note":"Sniper: 198 pen, pinpoint accuracy, quick reload. Low alpha, weak sides."},
  m6: {"key":"m6","name":"M6","nation":"USA","cls":"heavy","tier":6,"hp":1100,"len":7.5,"wid":3.1,"hullH":2.1,"hull":{"front":{"t":101.6,"s":30},"side":{"t":52.4,"s":0},"rear":{"t":46,"s":0}},"turret":{"front":{"t":190.5,"s":0},"side":{"t":82.5,"s":0},"rear":{"t":82.5,"s":0},"off":0.2,"len":3,"wid":2.7},"speed":35,"reverse":14,"hullTrav":32,"turTrav":28,"vr":360,"camoStill":0.078,"camoMove":0.039,"accel":3.87,"pw":28.1,"mass":58.4,"disp":{"move":0.2,"hullRot":0.2,"tur":0.14},"gun":{"name":"90 mm Gun M3","cal":90,"pen":160,"minPen":135,"dmg":240,"reload":8,"aim":2.2,"disp":0.4,"shellV":853,"firePen":0.117,"barrel":4},"bal":{"pen":1,"reload":1},"model":{"hull":"heavy","tur":"round","mant":1},"note":"Tall US heavy with a thick turret face. Weak lower hull, slow."},
  t150: {"key":"t150","name":"T-150","nation":"USSR","cls":"heavy","tier":6,"hp":1050,"len":6.9,"wid":3.3,"hullH":1.9,"hull":{"front":{"t":90,"s":30},"side":{"t":90,"s":0},"rear":{"t":75,"s":20}},"turret":{"front":{"t":100,"s":15},"side":{"t":100,"s":15},"rear":{"t":75,"s":15},"off":0.1,"len":2.9,"wid":2.7},"speed":35,"reverse":11,"hullTrav":28,"turTrav":24,"vr":330,"camoStill":0.125,"camoMove":0.063,"accel":3.73,"pw":25.2,"mass":54.3,"disp":{"move":0.25,"hullRot":0.25,"tur":0.14},"gun":{"name":"107 mm ZiS-6","cal":107,"pen":167,"minPen":140,"dmg":300,"reload":10.2,"aim":3.2,"disp":0.4,"shellV":830,"firePen":0.188,"barrel":3.8},"bal":{"pen":1,"reload":1},"model":{"hull":"kv","tur":"box"},"note":"KV-style brick with 90 mm all round and a 300 damage 107 mm. Slowest reload."},
  vk3601: {"key":"vk3601","name":"VK 36.01 H","nation":"Germany","cls":"heavy","tier":6,"hp":1250,"len":6.3,"wid":3.2,"hullH":1.8,"hull":{"front":{"t":100,"s":9},"side":{"t":60,"s":0},"rear":{"t":60,"s":9}},"turret":{"front":{"t":100,"s":10},"side":{"t":80,"s":0},"rear":{"t":80,"s":0},"off":0,"len":2.8,"wid":2.6},"speed":50.5,"reverse":14,"hullTrav":33,"turTrav":24,"vr":370,"camoStill":0.131,"camoMove":0.066,"accel":4.02,"pw":31.5,"mass":42,"disp":{"move":0.22,"hullRot":0.22,"tur":0.12},"gun":{"name":"8,8 cm Kw.K. 36 L/56","cal":88,"pen":145,"minPen":129,"dmg":220,"reload":6.9,"aim":2.3,"disp":0.36,"shellV":773,"firePen":0.197,"barrel":4},"bal":{"pen":1,"reload":0.9},"model":{"hull":"tiger","tur":"box","brake":1},"note":"Flat 100 mm front and an accurate 88. Mobile for a heavy."},
  t29: {"key":"t29","name":"T29","nation":"USA","cls":"heavy","tier":7,"hp":1300,"len":7.6,"wid":3.8,"hullH":2,"hull":{"front":{"t":102,"s":54},"side":{"t":76,"s":0},"rear":{"t":51,"s":0}},"turret":{"front":{"t":279.4,"s":0},"side":{"t":127,"s":0},"rear":{"t":102,"s":0},"off":0.3,"len":3.4,"wid":3.1},"speed":35,"reverse":12,"hullTrav":25,"turTrav":26,"vr":370,"camoStill":0.084,"camoMove":0.042,"accel":3.54,"pw":21,"mass":64.5,"disp":{"move":0.22,"hullRot":0.22,"tur":0.18},"gun":{"name":"105 mm Gun T5E1","cal":105,"pen":198,"minPen":175,"dmg":320,"reload":13.2,"aim":2.5,"disp":0.42,"shellV":945,"firePen":0.126,"barrel":4.4},"bal":{"pen":1,"reload":1.05},"model":{"hull":"heavy","tur":"box","mant":1},"note":"Huge 279 mm turret face and 320 damage hits; slow reload. Hull is its weak point."},
  is: {"key":"is","name":"IS","nation":"USSR","cls":"heavy","tier":7,"hp":1350,"len":6.8,"wid":3.1,"hullH":1.75,"hull":{"front":{"t":120,"s":30},"side":{"t":90,"s":15},"rear":{"t":60,"s":45}},"turret":{"front":{"t":100,"s":15},"side":{"t":90,"s":20},"rear":{"t":90,"s":30},"off":0.2,"len":2.9,"wid":2.6},"speed":34,"reverse":14,"hullTrav":42,"turTrav":28,"vr":350,"camoStill":0.139,"camoMove":0.07,"accel":4.03,"pw":31.8,"mass":46.2,"disp":{"move":0.21,"hullRot":0.21,"tur":0.16},"gun":{"name":"122 mm D-25T","cal":122,"pen":175,"minPen":152,"dmg":390,"reload":12.3,"aim":3.4,"disp":0.46,"shellV":780,"firePen":0.209,"barrel":4.4},"bal":{"pen":1.05,"reload":0.95},"model":{"hull":"is","tur":"round"},"note":"122 mm: 390 damage per hit but a 12 s reload. Well angled hull."},
  tiger: {"key":"tiger","name":"Tiger I","nation":"Germany","cls":"heavy","tier":7,"hp":1550,"len":6.3,"wid":3.6,"hullH":1.9,"hull":{"front":{"t":100,"s":9},"side":{"t":80,"s":0},"rear":{"t":80,"s":9}},"turret":{"front":{"t":100,"s":0},"side":{"t":80,"s":0},"rear":{"t":80,"s":0},"off":0,"len":3,"wid":2.9},"speed":40,"reverse":12,"hullTrav":29,"turTrav":18,"vr":380,"camoStill":0.116,"camoMove":0.058,"accel":3.95,"pw":30,"mass":57.6,"disp":{"move":0.2,"hullRot":0.2,"tur":0.12},"gun":{"name":"8.8 cm Kw.K. 43 L/71","cal":88,"pen":203,"minPen":185,"dmg":280,"reload":7.8,"aim":2.5,"disp":0.34,"shellV":1000,"firePen":0.174,"barrel":4.6},"bal":{"pen":1,"reload":1,"hand":1.09},"model":{"hull":"tiger","tur":"box","brake":1},"note":"Flat 100 mm armor and a 203 pen 88. Slow turret."},
  m26: {"key":"m26","name":"M26 Pershing","nation":"USA","cls":"medium","tier":8,"hp":1600,"len":6.3,"wid":3.5,"hullH":1.85,"hull":{"front":{"t":101.6,"s":43},"side":{"t":76.2,"s":0},"rear":{"t":50.8,"s":10}},"turret":{"front":{"t":127,"s":0},"side":{"t":76.2,"s":0},"rear":{"t":63.5,"s":0},"off":0.1,"len":2.8,"wid":2.5},"speed":48,"reverse":20,"hullTrav":50,"turTrav":38,"vr":400,"camoStill":0.226,"camoMove":0.169,"accel":4.33,"pw":38.4,"mass":42.9,"disp":{"move":0.12,"hullRot":0.12,"tur":0.1},"gun":{"name":"90 mm Gun T15E2M2","cal":90,"pen":212,"minPen":199,"dmg":280,"reload":7.6,"aim":2,"disp":0.34,"shellV":975,"firePen":0.339,"barrel":4.8},"bal":{"pen":1.04,"reload":0.94},"model":{"hull":"pershing","tur":"box","mant":1,"brake":1},"note":"Quick, accurate 90 mm with 212 pen. Armor only on the turret face."},
  t44: {"key":"t44","name":"T-44","nation":"USSR","cls":"medium","tier":8,"hp":1450,"len":6.1,"wid":3.2,"hullH":1.4,"hull":{"front":{"t":105,"s":54},"side":{"t":75,"s":0},"rear":{"t":45,"s":20}},"turret":{"front":{"t":200,"s":15},"side":{"t":130,"s":20},"rear":{"t":100,"s":20},"off":0,"len":2.8,"wid":2.5},"speed":56,"reverse":23,"hullTrav":56,"turTrav":48,"vr":380,"camoStill":0.286,"camoMove":0.215,"accel":4.79,"pw":48.7,"mass":34,"disp":{"move":0.12,"hullRot":0.12,"tur":0.12},"gun":{"name":"100 mm LB-1","cal":100,"pen":215,"minPen":193,"dmg":250,"reload":6.8,"aim":2.1,"disp":0.35,"shellV":970,"firePen":0.429,"barrel":4.4},"bal":{"pen":1.06,"reload":0.95},"model":{"hull":"t44","tur":"round","brake":1},"note":"Fast, low and steeply sloped, with a thick turret and a 100 mm gun."},
  panther2: {"key":"panther2","name":"Panther II","nation":"Germany","cls":"medium","tier":8,"hp":1650,"len":6.9,"wid":3.4,"hullH":1.85,"hull":{"front":{"t":120,"s":46},"side":{"t":80,"s":30},"rear":{"t":40,"s":30}},"turret":{"front":{"t":180,"s":20},"side":{"t":80,"s":25},"rear":{"t":80,"s":25},"off":-0.2,"len":2.6,"wid":2.2},"speed":55,"reverse":20,"hullTrav":40,"turTrav":30,"vr":390,"camoStill":0.146,"camoMove":0.109,"accel":4.01,"pw":31.4,"mass":53.9,"disp":{"move":0.16,"hullRot":0.16,"tur":0.1},"gun":{"name":"8,8 cm Kw.K. 43 L/71","cal":88,"pen":223,"minPen":200,"dmg":280,"reload":8,"aim":2.2,"disp":0.3,"shellV":1150,"firePen":0.219,"barrel":4.6},"bal":{"pen":1.03,"reload":1},"model":{"hull":"panther","tur":"kt","skirts":1,"brake":1},"note":"Thick sloped front and a 223 pen 88 mm. Slow for a medium."},
  t32: {"key":"t32","name":"T32","nation":"USA","cls":"heavy","tier":8,"hp":1650,"len":7.1,"wid":3.7,"hullH":2,"hull":{"front":{"t":127,"s":48},"side":{"t":76,"s":0},"rear":{"t":51,"s":0}},"turret":{"front":{"t":298,"s":0},"side":{"t":197,"s":0},"rear":{"t":152,"s":0},"off":0.2,"len":3.1,"wid":2.9},"speed":35,"reverse":14,"hullTrav":29,"turTrav":25,"vr":390,"camoStill":0.102,"camoMove":0.051,"accel":3.9,"pw":28.8,"mass":57.5,"disp":{"move":0.16,"hullRot":0.16,"tur":0.1},"gun":{"name":"105 mm Gun T5E1/45","cal":105,"pen":218,"minPen":208,"dmg":320,"reload":9,"aim":1.9,"disp":0.38,"shellV":945,"firePen":0.153,"barrel":4.4},"bal":{"pen":1,"reload":1.04},"model":{"hull":"t32","tur":"round","mant":1},"note":"Huge 298 mm turret face and a 105 mm gun. The hull is the weak spot."},
  is3: {"key":"is3","name":"IS-3","nation":"USSR","cls":"heavy","tier":8,"hp":1650,"len":6.7,"wid":3.2,"hullH":1.5,"hull":{"front":{"t":110,"s":55},"side":{"t":90,"s":25},"rear":{"t":60,"s":45}},"turret":{"front":{"t":249,"s":15},"side":{"t":172,"s":30},"rear":{"t":100,"s":30},"off":0,"len":2.8,"wid":2.8},"speed":45,"reverse":15,"hullTrav":36,"turTrav":26,"vr":370,"camoStill":0.122,"camoMove":0.061,"accel":4.12,"pw":33.7,"mass":49.1,"disp":{"move":0.19,"hullRot":0.19,"tur":0.08},"gun":{"name":"122 mm BL-9","cal":122,"pen":225,"minPen":204,"dmg":390,"reload":13.3,"aim":3,"disp":0.4,"shellV":1007,"firePen":0.183,"barrel":4.6},"bal":{"pen":1,"reload":0.855},"model":{"hull":"is3","tur":"dome","pike":1,"brake":1},"note":"Pike nose and dome turret. 390 damage per hit, slow reload."},
  tiger2: {"key":"tiger2","name":"Tiger II","nation":"Germany","cls":"heavy","tier":8,"hp":1800,"len":7.4,"wid":3.75,"hullH":2,"hull":{"front":{"t":160,"s":42},"side":{"t":80,"s":25},"rear":{"t":80,"s":30}},"turret":{"front":{"t":245,"s":10},"side":{"t":120,"s":20},"rear":{"t":80,"s":20},"off":-0.1,"len":3.6,"wid":2.8},"speed":38,"reverse":12,"hullTrav":32,"turTrav":27,"vr":390,"camoStill":0.075,"camoMove":0.038,"accel":3.85,"pw":27.9,"mass":70.9,"disp":{"move":0.18,"hullRot":0.18,"tur":0.1},"gun":{"name":"10.5 cm Kw.K. L/68 Ausf. B","cal":105,"pen":225,"minPen":195,"dmg":360,"reload":10.4,"aim":2.3,"disp":0.31,"shellV":1100,"firePen":0.113,"barrel":5},"bal":{"pen":0.97,"reload":1.05,"hand":1.09},"model":{"hull":"kingtiger","tur":"kt","brake":1},"note":"The thickest front in the game and a 225 pen 10.5 cm. Very slow."},
  t37: {"key":"t37","name":"T37","nation":"USA","cls":"light","tier":6,"hp":900,"len":5.5,"wid":2.9,"hullH":1.6,"hull":{"front":{"t":25.4,"s":60},"side":{"t":25.4,"s":0},"rear":{"t":19.1,"s":30}},"turret":{"front":{"t":31.8,"s":30},"side":{"t":25.4,"s":10},"rear":{"t":25.4,"s":0},"off":0.2,"len":2.3,"wid":2.2},"speed":60,"reverse":25,"hullTrav":60,"turTrav":44,"vr":380,"camoStill":0.252,"camoMove":0.252,"accel":5.3,"pw":59.9,"mass":23.4,"disp":{"move":0.11,"hullRot":0.11,"tur":0.08},"gun":{"name":"76 mm Gun T91","cal":76,"pen":151,"minPen":136,"dmg":120,"reload":3.8,"aim":1.7,"disp":0.4,"shellV":975,"firePen":0.378,"barrel":3.6},"bal":{"pen":0.85,"reload":1,"tur":0.9,"hand":1.1},"model":{"hull":"sherman","tur":"round"},"note":"Fast scout with a 151 pen 76 mm. Paper armor - keep moving."},
  mt25: {"key":"mt25","name":"MT-25","nation":"USSR","cls":"light","tier":6,"hp":800,"len":5.6,"wid":2.8,"hullH":1.5,"hull":{"front":{"t":45,"s":50},"side":{"t":40,"s":0},"rear":{"t":40,"s":30}},"turret":{"front":{"t":45,"s":20},"side":{"t":40,"s":15},"rear":{"t":40,"s":10},"off":0.3,"len":2.3,"wid":2.2},"speed":67,"reverse":23,"hullTrav":48,"turTrav":48,"vr":370,"camoStill":0.282,"camoMove":0.282,"accel":5.5,"pw":64.5,"mass":26.1,"disp":{"move":0.14,"hullRot":0.14,"tur":0.1},"gun":{"name":"76 mm S-54M","cal":76,"pen":125,"minPen":115,"dmg":115,"reload":4.5,"aim":2.3,"disp":0.42,"shellV":816,"firePen":0.423,"barrel":3.5},"bal":{"pen":1,"reload":1},"model":{"hull":"t34","tur":"round"},"note":"Fastest tank in the game. 125 pen is enough for any heavy's rear."},
  vk2801: {"key":"vk2801","name":"VK 28.01","nation":"Germany","cls":"light","tier":6,"hp":780,"len":5.3,"wid":2.9,"hullH":1.6,"hull":{"front":{"t":50,"s":35},"side":{"t":30,"s":0},"rear":{"t":30,"s":15}},"turret":{"front":{"t":50,"s":15},"side":{"t":30,"s":20},"rear":{"t":30,"s":10},"off":0,"len":2.3,"wid":2.2},"speed":64,"reverse":22,"hullTrav":58,"turTrav":44,"vr":380,"camoStill":0.25,"camoMove":0.25,"accel":5.54,"pw":65.3,"mass":26.2,"disp":{"move":0.14,"hullRot":0.14,"tur":0.12},"gun":{"name":"7,5 cm Kw.K. 40 L/48","cal":75,"pen":132,"minPen":110,"dmg":110,"reload":4,"aim":1.9,"disp":0.38,"shellV":790,"firePen":0.375,"barrel":3.7},"bal":{"pen":1,"reload":1},"model":{"hull":"pz4","tur":"box"},"note":"Agile hunter with an accurate 75 mm. Flank, shoot the rear, leave."},
};
const TANK_KEYS = ["e8","t3485","pz4s","t20","t43","panther","m6","t150","vk3601","t29","is","tiger","m26","t44","panther2","t32","is3","tiger2","t37","mt25","vk2801"];
// ---- v20 derived stats (hand-written; survives regeneration of the block above) ----
// Class changes for the small map (Logan): mediums reload 10% faster and move 10% faster; heavies reload 10% slower and
// move 30% slower (top speed, reverse, acceleration, hull traverse - not turret traverse). bal = per-tank balance knobs
// (pen and reload each within +/-10%; trav = extra traverse cut for over-armored tanks). armor = one plate per face: 75% hull + 25% turret by line-of-sight thickness,
// keeping the hull's slope (so angling/ricochet behaves like the hull).
const CLASS_MODS = { medium: { reload: 0.9, speed: 1.1, disp: 1, tur: 1.375 }, heavy: { reload: 1.1, speed: 0.7, disp: 1.33, tur: 1.375 },   // v34: mediums and heavies turn their turrets 25% faster (Logan); v39: +10% more (1.25 -> 1.375)
  light: { reload: 0.52, speed: 1.575 / 1.1, disp: 1, tur: 1.65, pen: 0.8, top: 0.9 } };   // v45: light turret traverse +10% (1.5 -> 1.65)   // v39 (Logan): lights -20% penetration, -10% top speed (forward; not acceleration or traverse)   // v30 lights: speed/accel/hull traverse 1.575x WoT (with MOBILITY; v29 1.75x -10%), turret traverse 1.5x, reload 0.52 x reloadScale (1/1.3) = WoT x 0.4   // v26: heavies' guns 33% less accurate (dispersion)
const MOBILITY = 1.1;   // v21: every tank +10% speed, reverse, acceleration and hull traverse (on top of the class change)
const TANK_ALIAS = { t34: 't3485', sherman: 'e8', pz4: 'pz4s', mt: 'mt25', vk28: 'vk2801' };   // old URLs / tests
function blendPlate(h, tu) { const c = Math.cos(h.s * DEG), los = 0.75 * h.t / c + 0.25 * tu.t / Math.cos(tu.s * DEG); return { t: +(los * c).toFixed(1), s: h.s }; }
for (const k of TANK_KEYS) {
  const t = TANKS[k], m = CLASS_MODS[t.cls] || { reload: 1, speed: 1 }, b = t.bal || { pen: 1, reload: 1 }, g = t.gun;
  t.wot = { speed: t.speed, reverse: t.reverse, hullTrav: t.hullTrav, accel: t.accel, pen: g.pen, minPen: g.minPen, reload: g.reload, disp: g.disp };
  const ms = m.speed * MOBILITY;
  t.speed = +(t.speed * ms * (m.top || 1)).toFixed(1); t.reverse = +(t.reverse * ms).toFixed(1); t.hullTrav = +(t.hullTrav * ms * (b.trav || 1)).toFixed(1); t.accel = +(t.accel * ms).toFixed(2);
  t.turTrav = +(t.turTrav * (b.trav || 1) * (b.tur || 1) * (m.tur || 1)).toFixed(1);   // v20 bal.trav: extra hull + turret traverse cut for tanks whose armor is too good; v40 bal.tur: turret only (T37 0.9, Logan)
  g.pen = Math.round(g.pen * b.pen * (m.pen || 1)); g.minPen = Math.round(g.minPen * b.pen * (m.pen || 1)); g.reload = +(g.reload * m.reload * b.reload).toFixed(2);
  g.disp = +(g.disp * (m.disp || 1) * (b.disp || 1)).toFixed(2);
  // v42 bal.hand (Logan): gun handling worse than the WoT values by this factor - aim time, base dispersion, and the accuracy lost while
  // driving, hull-turning and turret-turning. T37 1.1 (v43: 10% worse; v42 had 20%, which made it the weakest light). Replaces v41's T37-only move bloom (0.161).
  if (b.hand) { g.aim = +(g.aim * b.hand).toFixed(2); g.disp = +(g.disp * b.hand).toFixed(3); t.disp = Object.assign({}, t.disp, { move: +(t.disp.move * b.hand).toFixed(3), hullRot: +(t.disp.hullRot * b.hand).toFixed(3), tur: +(t.disp.tur * b.hand).toFixed(3) }); }   // v26: class + per-tank accuracy (bal.disp < 1 = more accurate)
  t.armor = { front: blendPlate(t.hull.front, t.turret.front), side: blendPlate(t.hull.side, t.turret.side), rear: blendPlate(t.hull.rear, t.turret.rear) };
}
function tankKey(k) { return TANKS[k] ? k : TANK_ALIAS[k] || 'e8'; }
const TANK_GROUPS = {}; for (const k of TANK_KEYS) { const t = TANKS[k], gk = t.tier + t.cls; (TANK_GROUPS[gk] = TANK_GROUPS[gk] || []).push(k); }
// v39 (Logan): players see tier 6 / 7 as tier 1 / 2 (the data keeps the WoT tiers); v59: WoT tier 8 = tier 3
function tierNo(t) { return t >= 8 ? 3 : t >= 7 ? 2 : 1; }
// v32: each nation's tanks - l (light), m6/h6 (tier 6 medium/heavy), m7/h7, v59 m8/h8. Campaign forces are built from these.
const NATIONS = {}; for (const k of TANK_KEYS) { const t = TANKS[k], n = NATIONS[t.nation] || (NATIONS[t.nation] = { name: t.nation }); n[t.cls === 'light' ? 'l' : t.cls[0] + t.tier] = k; }
for (const n in NATIONS) NATIONS[n].tanks = ['l', 'm6', 'h6', 'm7', 'h7', 'm8', 'h8'].map(s => NATIONS[n][s]);
// v25: one HP per tier (mediums and heavies equal) = the median WoT HP of the tier's six tanks (T6 1025, T7 1325)
// v30: mediums keep the tier median (over mediums + heavies), heavies get +10%, lights -10% (Logan)
{ const tiers = {}; for (const k of TANK_KEYS) if (TANKS[k].cls !== 'light') (tiers[TANKS[k].tier] = tiers[TANKS[k].tier] || []).push(k);
  for (const tr in tiers) { const L = tiers[tr], hs = L.map(k => TANKS[k].hp).sort((a, b) => a - b), n = hs.length, med = Math.round(n % 2 ? hs[n >> 1] : (hs[n / 2 - 1] + hs[n / 2]) / 2);
    for (const k of TANK_KEYS) if (TANKS[k].tier === +tr) { const c = TANKS[k].cls; TANKS[k].wot.hp = TANKS[k].hp; TANKS[k].hp = Math.round(med * (c === 'heavy' ? 1.1 : c === 'light' ? 0.9 : 1)); } } }
// v66 (Logan): per-tank HP changes on top of the tier HP, in in-game HP (the data HP is scaled by CFG.hpScale at spawn)
const HP_ADJ = { tiger: -50, tiger2: -30, e8: 25 };   /* v67 (Logan): Tiger II -30 (was -50), E8 +25 */ for (const k in HP_ADJ) if (TANKS[k]) TANKS[k].hp += HP_ADJ[k] / CFG.hpScale;
// v22 tank-select ratings: 1-3 bars, ranked among the tanks of the same tier in thirds (v28: tier 6 has 9 with the lights)
function tankScores(t) {
  const los = p => p.t / Math.cos(p.s * DEG), A = t.armor;
  return { mobility: t.speed / 70 + t.accel / 5.5 + t.hullTrav / 60, damage: t.gun.dmg, reload: -t.gun.reload,
    camo: t.camoStill + CFG.bushCamo * (t.cls === 'heavy' ? CFG.heavyBush : 1), armor: 0.5 * los(A.front) + 0.3 * los(A.side) + 0.2 * los(A.rear) };
}
for (const tier of [6, 7, 8]) {
  const L = TANK_KEYS.filter(k => TANKS[k].tier === tier), S = Object.fromEntries(L.map(k => [k, tankScores(TANKS[k])]));
  for (const k of L) TANKS[k].rating = {};
  for (const cat of ['mobility', 'damage', 'reload', 'camo', 'armor']) {
    const order = L.slice().sort((a, b) => S[b][cat] - S[a][cat]);
    order.forEach((k, i) => { const v = S[k][cat], first = order.findIndex(q => Math.abs(S[q][cat] - v) < 1e-9); TANKS[k].rating[cat] = first < L.length / 3 ? 3 : first < L.length * 2 / 3 ? 2 : 1; });   // ties share the better rating
  }
}

// ==== 02_armor.js ====
// ===== armor / penetration (WoT rules) =====
function penAtDistance(gun, d) { const wd = d / CFG.distScale, k = CFG.penScale; if (wd <= 100) return gun.pen * k; if (wd >= 500) return gun.minPen * k; return lerp(gun.pen, gun.minPen, (wd - 100) / 400) * k; }
// plate {t,s}, cosH = cos of horizontal angle between shell path and plate normal
function plateEval(gun, plate, cosH) {
  const imp = Math.acos(clamp(Math.cos(plate.s * DEG) * cosH, 0, 1));
  const over3 = gun.cal > 3 * plate.t, over2 = gun.cal > 2 * plate.t;
  if (!over3 && imp > CFG.ricochet * DEG) return { ric: true, imp: imp, eff: Infinity, nominal: plate.t };
  let norm = CFG.normalization * DEG; if (over2) norm = norm * 1.4 * gun.cal / (2 * plate.t);
  const a = Math.max(0, imp - norm);
  return { ric: false, imp: imp, eff: plate.t / Math.max(0.05, Math.cos(a)), nominal: plate.t };
}
function penChance(pen, ev) { if (ev.ric) return 0; if (ev.eff > pen * 1.25) return 0; if (ev.eff <= pen * 0.75) return 1; return normCdf((pen - ev.eff) / (pen * 0.125)); }
function resolveHit(gun, pen, plate, cosH, rng) {
  const ev = plateEval(gun, plate, cosH);
  if (ev.ric) return { result: 'ricochet', ev: ev, roll: 0, dmg: 0 };
  const roll = pen * spreadRoll(rng);
  if (roll >= ev.eff) return { result: 'pen', ev: ev, roll: roll, dmg: Math.round(gun.dmg * spreadRoll(rng)) };
  return { result: 'nopen', ev: ev, roll: roll, dmg: 0 };
}
function losArmor(plate) { return Math.round(plate.t / Math.cos(plate.s * DEG)); }

// ==== 03_map.js ====
// ===== v46 maps: buildMap(kind) - 'farm' (the original), 'castle', 'river'. All 135 x 180 m, mirrored about y = 90, so both teams
// get the same ground. Each map carries its bot goals (scout / overwatch / flank / aggressive / wait points, south-team coordinates).
const MAP_KINDS = ['farm', 'castle', 'river'], MAP_NAMES = { farm: 'Farmland', castle: 'Castle', river: 'Riverside' };
function buildMap(kind) { return kind === 'castle' ? buildCastle() : kind === 'river' ? buildRiver() : buildFarm(); }
// ===== map v3 (farmland): 135 x 180 m, mirrored about y = 90 =====
// West = town, middle = road corridor, east = farm. Laid out directly at this size (streets >= 10 m).
function buildFarm() {
  const W = CFG.W, H = CFG.H, rng = mulberry32(20261221);
  const S = { solids: [], walls: [], crush: [], bushes: [], zones: [] };
  const B = (x0, y0, x1, y1, o) => Object.assign({ x0: x0, y0: y0, x1: x1, y1: y1 }, o || {});
  const BCOL = ['#d9c3a0', '#c98f6b', '#b9b2a6', '#e0d6c0', '#a8795a', '#cfb08a'];
  const RCOL = ['#8b3a2e', '#6d4c41', '#5d5d6a', '#9c5b3b', '#7a4a33'];
  const bush = (x, y, r) => S.bushes.push({ x: x, y: y, r: r || (2.2 + rng() * 0.5) });
  const tree = (x, y) => S.crush.push({ k: 'tree', x: x, y: y, r: 1.0 });
  const hay = (x, y) => S.crush.push({ k: 'hay', x: x, y: y, r: 1.2 });
  const fence = (x0, y0, x1, y1) => S.crush.push(B(x0, y0, x1, y1, { k: 'fence', x: (x0 + x1) / 2, y: (y0 + y1) / 2, r: Math.max(x1 - x0, y1 - y0) / 2 }));
  const wall = (x0, y0, x1, y1, k) => S.walls.push(B(x0, y0, x1, y1, { k: k || 'wall', hp: k === 'shed' ? 300 : 230, maxHp: k === 'shed' ? 300 : 230, ht: k === 'shed' ? 3.2 : 1.4, alive: true }));
  const bld = (x0, y0, x1, y1, ht, col, roof, rcol) => S.solids.push(B(x0, y0, x1, y1, { k: 'building', ht: ht, col: col, roof: roof, rcol: rcol }));
  const rock = (x0, y0, x1, y1) => S.solids.push(B(x0, y0, x1, y1, { k: 'rock', ht: 2.2 + rng() * 1.2 }));
  const pick = a => a[(rng() * a.length) | 0];
  // v8 objects: log piles + burned-out tank wrecks (solid hard cover), hedges = rows of bushes
  const logs = (x0, y0, x1, y1) => S.solids.push(B(x0, y0, x1, y1, { k: 'logs', ht: 1.5 }));
  const wreck = (x0, y0, x1, y1) => S.solids.push(B(x0, y0, x1, y1, { k: 'wreck', ht: 2.2, rot: (rng() - 0.5) * 1.2 }));
  const hedge = (x0, y0, x1, y1, n, r) => { for (let i = 0; i < n; i++) { const k = n === 1 ? 0.5 : i / (n - 1); bush(x0 + (x1 - x0) * k, y0 + (y1 - y0) * k, r || 1.9); } };

  // ground (v9 layout: same town-west / road / farm-east plan; short cover pieces; drivable gaps >= 8 m or closed)
  S.zones.push(B(2, 24, 50, 90, { k: 'city' }));
  S.zones.push(B(2, 24, 10, 90, { k: 'street' }));     // west lane
  S.zones.push(B(22, 24, 34, 90, { k: 'street' }));    // main street
  S.zones.push(B(2, 50, 50, 60, { k: 'street' }));     // cross street
  S.zones.push(B(2, 76, 50, 90, { k: 'street' }));     // town square
  S.zones.push(B(60, 0, 72, 90, { k: 'road' }));
  S.zones.push(B(87, 22, 131, 44, { k: 'wheat' }));
  S.zones.push(B(87, 50, 106, 68, { k: 'plowed' }));
  S.zones.push(B(110, 50, 131, 68, { k: 'crops' }));
  S.zones.push(B(86, 70, 134, 90, { k: 'yard' }));

  const stone = (x0, y0, x1, y1) => S.solids.push(B(x0, y0, x1, y1, { k: 'stone', ht: 1.7 }));
  const fountain = (x0, y0, x1, y1) => S.solids.push(B(x0, y0, x1, y1, { k: 'fountain', ht: 1.0 }));
  // v10 objects (all hard cover): sandbag nests, parked truck, abandoned tractor, hay cart, stone well
  const sandbags = (x0, y0, x1, y1) => S.solids.push(B(x0, y0, x1, y1, { k: 'sandbags', ht: 1.3 }));
  const truck = (x0, y0, x1, y1) => S.solids.push(B(x0, y0, x1, y1, { k: 'truck', ht: 2.8 }));
  const tractor = (x0, y0, x1, y1) => S.solids.push(B(x0, y0, x1, y1, { k: 'tractor', ht: 2.4 }));
  const cart = (x0, y0, x1, y1) => S.solids.push(B(x0, y0, x1, y1, { k: 'cart', ht: 2.6 }));
  const well = (x0, y0, x1, y1) => S.solids.push(B(x0, y0, x1, y1, { k: 'well', ht: 1.3 }));
  // grove: n trees packed inside a radius (standing trees hide tanks like bushes; knocked-down crowns still do)
  const grove = (cx, cy, rad, n) => { const pts = []; for (let i = 0; i < 200 && pts.length < n; i++) { const a = rng() * 6.283, r = rad * Math.sqrt(rng()), x = cx + Math.cos(a) * r, y = cy + Math.sin(a) * r; if (pts.every(p => Math.hypot(p[0] - x, p[1] - y) > 3.4)) pts.push([x, y]); } for (const p of pts) tree(p[0], p[1]); };
  // v9: an isolated bush is a tank-sized clump (r 3.7 = 7.4 m across) so a parked tank fits completely inside it
  const clump = (x, y, r) => bush(x, y, r || 3.7);
  const H2 = (x0, y0, x1, y1, ht, ci, roof, ri) => bld(x0, y0, x1, y1, ht, BCOL[ci % BCOL.length], roof, RCOL[ri % RCOL.length]);

  // ---- town: 4 blocks, each a mix of houses of different heights/footprints around a yard ----
  // block A (x10-22, y26-50): L-shaped pair + yard open to the main street
  H2(10.5, 26.5, 21.5, 33.5, 8.5, 0, 'pyr', 0); H2(10.5, 33.5, 15.5, 49.5, 6, 2, 'flat', 2);
  stone(15.5, 42, 19, 43.2);
  // block B (x10-22, y60-76): long house + tall townhouse, garden wall to the square
  H2(10.5, 60.5, 21.5, 68, 7, 1, 'pyr', 1); H2(10.5, 68, 16, 75.5, 10, 3, 'flat', 2);
  stone(17, 74.3, 21.5, 75.5);
  // block C (x34-50, y26-50): big house, low house, corner house; yard with wall + log pile
  H2(34.5, 26.5, 42, 40, 9, 4, 'pyr', 3); H2(42, 26.5, 49.5, 32, 6, 5, 'pyr', 0); H2(34.5, 40, 40, 49.5, 7, 0, 'flat', 4);
  stone(45, 38.5, 49.5, 39.7); truck(42.5, 42.5, 45.1, 49);                     // supply truck parked in the yard
  // block D (x34-50, y60-76): house, shop, clock tower
  H2(34.5, 60.5, 44, 70, 8, 2, 'pyr', 4); H2(44, 60.5, 49.5, 66, 5.5, 3, 'flat', 1); H2(34.5, 70, 39.5, 75.5, 13, 5, 'pyr', 2);
  stone(44.5, 71.5, 49.5, 72.7);
  // town square (y76-104 after mirroring): fountain in the middle, a wreck on the west side, low wall on the east
  // plaza across the main street: statue fountain + planters (blocks the long view down the street); wreck across the west lane
  fountain(25, 86.6, 31, 90); stone(16.5, 88.8, 23.5, 90); stone(32.5, 88.8, 36, 90); wreck(2.5, 84, 8.5, 87); stone(41, 82, 47, 83.2);
  sandbags(22.5, 77, 26, 78.4);                                                   // sandbag nest at the street mouth, watching the plaza

  // ---- v10 layout: every object has a job ----
  // SPAWN PASTURES - staging + overwatch: a wood on each flank (bushes on its edge to hide in), a rocky knoll to shoot from
  grove(7, 14, 5.5, 6); clump(14.5, 19.5);
  grove(88, 12, 5.5, 6); clump(95, 15.5);
  rock(40, 13, 44, 16.5); rock(44, 11, 48, 14.5); rock(46, 15, 49, 18.5);          // knoll west of the road
  rock(104, 10, 108, 13); rock(106, 13, 110, 16); rock(110, 10, 113, 12.5);       // knoll in the east pasture
  stone(25, 17, 32, 18.2);                                                          // old wall at the town gate

  // ROAD - the fast flank: verge trees hide you but don't stop shells; the burned-out tank is the one hard stop;
  // the crossroads is the contested middle (sandbag roadblock, boulder with a bush, end of the plaza wall)
  for (const y of [27, 34, 41, 63, 70, 77]) { tree(57.5, y); tree(74.5, y + 3); }
  wreck(64.5, 36, 67.5, 42);
  sandbags(63.5, 88.6, 68.5, 90);
  stone(49.5, 88.8, 55.5, 90);
  rock(76.5, 87.5, 80, 90); clump(80.5, 84.5);

  // FIELDS - long-range sniping. Hedgerows on the field borders = lines to hide in while spotting;
  // stone walls with gates between the fields = hard cover; one strongpoint in each field (field barn, tractor, hay cart)
  hedge(84, 24, 84, 43, 7, 2.2);                                                    // hedgerow, road side of the wheat
  hedge(84, 51, 84, 66, 6, 2.2);                                                    // hedgerow, road side of the plowed field
  for (let x = 87; x < 130; x += 4) { if (x > 98 && x < 108) continue; fence(x, 20.8, x + 4, 21.2); }   // pasture fence (gate x99-108)
  stone(87, 46.4, 97, 47.6); stone(109, 46.4, 121, 47.6);                          // field wall, gates at x97-109 and x121-131
  hedge(108, 51, 108, 67, 6, 1.9);                                                  // hedgerow between plowed + crops
  for (const x of [92, 99, 120]) hay(x, 27); for (const x of [95, 102, 117, 124]) hay(x, 39);   // harvested rows of round bales
  wall(106, 29, 111, 35, 'shed');                                                   // wheat: field barn
  tractor(95, 57, 99.2, 59.6);                                                      // plowed: tractor abandoned mid-furrow
  cart(118, 57.4, 123, 59.8);                                                       // crops: hay cart

  // FORWARD OUTPOSTS: a rock outcrop to retreat behind with a thicket on its enemy-facing side.
  // Reached from behind the rocks/hedgerow, so you get into the bush unseen; from the bush you can spot the enemy's open approaches.
  rock(52.5, 62, 56, 65.5); rock(55, 64.5, 58, 68);  clump(54.5, 70.5);         // town edge / cross-street mouth: watches the road + enemy town edge
  rock(77, 60, 80.5, 63.5); rock(79.5, 63, 82, 66);  clump(80, 69.5);           // east verge, end of the hedgerow: watches the road + enemy plowed field
  clump(108, 70.8);                                                              // end of the mid-field hedgerow: watches the barn yard + enemy fields

  // BARN YARD - close-range strongpoint between the fields: barn + silo, shed with its woodpile, a well, yard walls
  bld(108, 72, 120, 82, 7, '#a8432f', 'pyr', '#5a3a2a');   // barn
  bld(120.5, 75, 124.5, 79, 12, '#cfc8b8', 'flat', '#8d8577');  // silo (against the barn)
  wall(95, 74, 100, 80, 'shed'); logs(89, 74.2, 93.8, 75.8); logs(89, 77.2, 93.8, 78.8);   // shed + woodpile
  // shared by both halves (placed once on the centre line, not mirrored): the yard well and a parked hay cart
  const centre = [B(99.5, 88.5, 102.5, 91.5, { k: 'well', ht: 1.3 }), B(128.8, 87.5, 131.2, 92.5, { k: 'cart', ht: 2.6 })];

  // mirror
  const M = { W: W, H: H, solids: [], walls: [], crush: [], bushes: [], zones: [], spawns: [[], []] };
  M.pois = [{ name: 'Town square', x: 28, y: H / 2 }, { name: 'Crossroads', x: 66, y: H / 2 }, { name: 'Barn yard', x: 114, y: H / 2 }];
  const mb = o => Object.assign({}, o, { y0: H - o.y1, y1: H - o.y0, y: o.y !== undefined ? H - o.y : undefined });
  for (const k of ['solids', 'walls', 'crush', 'zones']) for (const o of S[k]) { M[k].push(Object.assign({}, o)); M[k].push(mb(o)); }
  for (const b of S.bushes) { M.bushes.push(b); if (Math.abs(b.y - H / 2) > 0.5) M.bushes.push({ x: b.x, y: H - b.y, r: b.r }); }
  for (const o of M.crush) { o.crushed = false; if (o.k !== 'fence') { delete o.x0; delete o.y0; delete o.x1; delete o.y1; } }
  for (const o of centre) M.solids.push(o);
  M.walls.forEach((w, i) => { w.id = i; });
  M.crush.forEach((c, i) => { c.id = i; });
  const sp = [[14, 9], [30, 9], [52, 9], [72, 9], [96, 9], [120, 9], [62, 9], [41, 9], [84, 9]];   // v32: 7th spawn for 6 tanks + a light; v33: two more for fort tanks
  M.spawns[0] = sp.map(p => [p[0], p[1]]);
  M.spawns[1] = sp.map(p => [p[0], H - p[1]]);
  M.kind = 'farm'; M.water = []; M.bridges = [];
  return M;
}
// ---- shared builder kit for the v46 maps (same objects as the farm map, plus castle walls, towers and water) ----
function mapKit(S, rng) {
  const B = (x0, y0, x1, y1, o) => Object.assign({ x0: x0, y0: y0, x1: x1, y1: y1 }, o || {});
  const K = { B: B, rng: rng };
  K.bush = (x, y, r) => S.bushes.push({ x: x, y: y, r: r || (2.2 + rng() * 0.5) });
  K.clump = (x, y, r) => K.bush(x, y, r || 3.7);
  K.hedge = (x0, y0, x1, y1, n, r) => { for (let i = 0; i < n; i++) { const k = n === 1 ? 0.5 : i / (n - 1); K.bush(x0 + (x1 - x0) * k, y0 + (y1 - y0) * k, r || 1.9); } };
  K.tree = (x, y) => S.crush.push({ k: 'tree', x: x, y: y, r: 1.0 });
  K.hay = (x, y) => S.crush.push({ k: 'hay', x: x, y: y, r: 1.2 });
  K.fence = (x0, y0, x1, y1) => S.crush.push(B(x0, y0, x1, y1, { k: 'fence', x: (x0 + x1) / 2, y: (y0 + y1) / 2, r: Math.max(x1 - x0, y1 - y0) / 2 }));
  K.grove = (cx, cy, rad, n) => { const pts = []; for (let i = 0; i < 200 && pts.length < n; i++) { const a = rng() * 6.283, r = rad * Math.sqrt(rng()), x = cx + Math.cos(a) * r, y = cy + Math.sin(a) * r; if (pts.every(p => Math.hypot(p[0] - x, p[1] - y) > 3.4)) pts.push([x, y]); } for (const p of pts) K.tree(p[0], p[1]); };
  K.bld = (x0, y0, x1, y1, ht, col, roof, rcol) => S.solids.push(B(x0, y0, x1, y1, { k: 'building', ht: ht, col: col, roof: roof, rcol: rcol }));
  K.rock = (x0, y0, x1, y1) => S.solids.push(B(x0, y0, x1, y1, { k: 'rock', ht: 2.2 + rng() * 1.2 }));
  K.stone = (x0, y0, x1, y1) => S.solids.push(B(x0, y0, x1, y1, { k: 'stone', ht: 1.7 }));
  for (const [k, ht] of [['logs', 1.5], ['sandbags', 1.3], ['truck', 2.8], ['tractor', 2.4], ['cart', 2.6], ['well', 1.3]]) K[k] = (x0, y0, x1, y1) => S.solids.push(B(x0, y0, x1, y1, { k: k, ht: ht }));
  K.wreck = (x0, y0, x1, y1) => S.solids.push(B(x0, y0, x1, y1, { k: 'wreck', ht: 2.2, rot: (rng() - 0.5) * 1.2 }));
  K.shed = (x0, y0, x1, y1) => S.walls.push(B(x0, y0, x1, y1, { k: 'shed', hp: 300, maxHp: 300, ht: 3.2, alive: true }));
  K.zone = (x0, y0, x1, y1, k) => S.zones.push(B(x0, y0, x1, y1, { k: k }));
  K.water = (x0, y0, x1, y1) => S.water.push(B(x0, y0, x1, y1, { k: 'water' }));
  K.bridge = (x0, y0, x1, y1) => S.bridges.push(B(x0, y0, x1, y1, { k: 'bridge' }));
  return K;
}
// mirror the south half (S) onto the north, add the pieces that sit on the centre line once (C), set spawns and ids
function finishMap(S, C, sp, kind, goals, pois) {
  const W = CFG.W, H = CFG.H, M = { kind: kind, goals: goals, pois: pois, W: W, H: H, solids: [], walls: [], crush: [], bushes: [], zones: [], water: [], bridges: [], spawns: [[], []] };
  const mb = o => Object.assign({}, o, { y0: H - o.y1, y1: H - o.y0, y: o.y !== undefined ? H - o.y : undefined });
  for (const k of ['solids', 'walls', 'crush', 'zones', 'water', 'bridges']) for (const o of S[k]) { M[k].push(Object.assign({}, o)); M[k].push(mb(o)); }
  for (const b of S.bushes) { M.bushes.push(b); if (Math.abs(b.y - H / 2) > 0.5) M.bushes.push({ x: b.x, y: H - b.y, r: b.r }); }
  for (const o of M.crush) { o.crushed = false; if (o.k !== 'fence') { delete o.x0; delete o.y0; delete o.x1; delete o.y1; } }
  for (const k in C) for (const o of C[k]) M[k].push(o);
  M.walls.forEach((w, i) => { w.id = i; }); M.crush.forEach((c, i) => { c.id = i; });
  M.spawns[0] = sp.map(p => [p[0], p[1]]); M.spawns[1] = sp.map(p => [p[0], H - p[1]]);
  return M;
}
// ===== v46 CASTLE (for walled territories and capitals): a curtain wall runs across the centre of the west two-thirds with a
// gatehouse and two breaches; inside, the castle's outbuildings line the streets. The east third is open tournament ground with
// a road, a jousting stand and a ruined chapel on the centre line. =====
function buildCastle() {
  const S = { solids: [], walls: [], crush: [], bushes: [], zones: [], water: [], bridges: [] }, K = mapKit(S, mulberry32(20261224)), B = K.B;
  const GREY = ['#b9b2a6', '#a9a397', '#c4bcae'], ROOF = ['#5d5d6a', '#6d4c41', '#7a4a33'];
  // ground: cobbled castle grounds west, the road and the meadow east
  K.zone(2, 24, 88, 86, 'court'); K.zone(38, 24, 60, 86, 'street'); K.zone(92, 0, 102, 90, 'road'); K.zone(104, 24, 134, 62, 'meadow');
  // SPAWN PASTURES: a wood on each flank with a bush on its edge, a rocky knoll, the old gate wall
  K.grove(8, 13, 5.5, 6); K.clump(15.5, 19.5); K.grove(120, 12, 5.5, 6); K.clump(112, 16.5);
  K.rock(40, 13, 44, 16.5); K.rock(44, 11, 48, 14.5); K.rock(46, 15, 49, 18.5);
  K.stone(64, 17.5, 74, 18.7);
  // CASTLE GROUNDS: four building columns, streets >= 12 m lined up with the breaches and the gate
  K.bld(0, 28, 14, 40, 6, GREY[0], 'pyr', ROOF[0]);   // barracks (v48: flush with the map edge - no fake gap)
  K.bld(0, 50, 13, 62, 5.5, '#a8795a', 'pyr', ROOF[1]);   // stables
  K.bld(26, 28, 38, 39, 8, GREY[1], 'flat', '#8d8577');   // granary
  K.bld(26, 50, 34, 61, 6, GREY[2], 'pyr', ROOF[2]); K.logs(34.5, 55, 38.5, 56.6);   // smithy + woodpile
  K.bld(60, 28, 70, 40, 9, GREY[0], 'pyr', ROOF[0]);   // great hall
  K.bld(61, 50, 69, 60, 6.5, GREY[1], 'flat', '#8d8577');   // guardhouse
  K.well(47.5, 58.5, 50.5, 61.5); K.cart(52, 67, 56.6, 69.4); K.stone(40, 46, 44, 47.2);   // main street: well, cart, low wall stub
  K.cart(17.5, 66, 22.1, 68.4); K.tree(21, 56);   // breach lane: a parked cart and a tree so the gap isn't a straight shooting gallery
  // gardens (bushes near half-way): hedges in the east lane, a small orchard
  K.hedge(73, 50, 73, 62, 5, 2.0); K.grove(79, 66, 3.6, 3); K.hedge(17, 44, 24, 44, 4, 1.9);
  // THE BAILEY behind the wall: rubble beside each breach (hard cover), a thicket to watch through it, sandbags in the gateway
  // v48: the rubble lies against the wall (no dead-end slot behind it)
  K.rock(8.5, 84.6, 12.5, 88.3); K.rock(25.5, 84.6, 29, 88.3); K.clump(8.5, 76);
  K.rock(66, 84.6, 69.5, 88.3); K.rock(82.5, 84.6, 86, 88.3); K.clump(64.5, 76);
  K.sandbags(41, 80, 45, 81.4); K.sandbags(53, 80, 57, 81.4);
  // EAST: the tournament ground - a jousting stand to break the field, field walls with gaps, hay, a cottage and two outposts
  K.bld(110, 40, 127, 44, 3.6, '#a8743e', 'flat', '#7a5530');   // jousting stand
  for (const x of [107, 114, 121, 128]) K.hay(x, 34); for (const x of [110, 117, 124, 131]) K.hay(x, 54);
  K.stone(104, 58, 112, 59.2); K.stone(122, 58, 135, 59.2);   // v48: runs to the edge
  K.bld(124, 64, 135, 71, 5, '#d9c3a0', 'pyr', '#8b3a2e');   // cottage (v48: flush with the edge)
  K.rock(96, 63, 99.5, 66.5); K.rock(98.5, 65.5, 101, 69); K.clump(99, 72);   // road outpost
  K.rock(116, 74, 119.5, 77.5); K.clump(114, 79.5);   // field outpost by the chapel
  for (const y of [28, 36, 44]) K.tree(90.5, y);
  // CENTRE LINE (placed once): the curtain wall with its gaps, towers, the gatehouse, the chapel ruin, rubble on the road
  const W0 = 88.25, W1 = 91.75, cw = (x0, x1) => B(x0, W0, x1, W1, { k: 'castlewall', ht: 4.6 }), tw = (x0, y0, x1, y1) => B(x0, y0, x1, y1, { k: 'tower', ht: 7.5 });
  const C = { solids: [cw(0, 13), cw(25, 37), cw(61, 70), cw(82, 87), tw(28, 87, 34, 93), tw(37, 86, 43, 94), tw(55, 86, 61, 94), tw(86, 86.5, 92, 93.5),
    B(107, 84, 121, 96, { k: 'building', ht: 7, col: '#b9b2a6', roof: 'pyr', rcol: '#5d5d6a' }), B(97, 88, 100.5, 92, { k: 'rock', ht: 2.6 })] };
  const goals = {
    scout: { spots: [[8.5, 76], [64.5, 76], [99, 72], [114, 79.5]] },
    overwatch: { spots: [[11, 80], [27, 80], [68, 80], [84, 80], [43, 78], [55, 78], [96, 61], [118, 72], [118, 46], [36, 44], [64, 46], [107, 56], [128, 56]] },
    flank: { routes: [[[6, 30], [8, 44], [8, 66], [19, 82], [19, 100]], [[128, 30], [129, 50], [130, 74], [128, 102]]] },
    aggressive: { routes: [[[49, 30], [49, 62], [49, 84]], [[76, 30], [77, 60], [76, 82]], [[19, 30], [20, 60], [19, 82]], [[97, 30], [97, 60], [104, 84]], [[118, 30], [128, 52], [126, 82]]] },
    wait: { spots: [[15.5, 19.5], [112, 16.5], [45, 22], [30, 21], [86, 21]] } };
  return finishMap(S, C, [[14, 9], [30, 9], [52, 9], [72, 9], [96, 9], [120, 9], [62, 9], [36, 9], [84, 9]], 'castle', goals,
    [{ name: 'Gatehouse', x: 49, y: 90 }, { name: 'Chapel', x: 114, y: 90 }, { name: 'West breach', x: 19, y: 90 }, { name: 'East breach', x: 76, y: 90 }]);
}
// ===== v46 RIVERSIDE (for territories by a lake): two rivers run end to end and split the field into three lanes - wooded hills
// west, a mill village in the middle, meadows and an orchard east. Wide bridges near each base and at the centre. Shells fly over
// the water but tanks can only cross at the bridges; reeds on the banks break the long looks across. =====
function buildRiver() {
  const S = { solids: [], walls: [], crush: [], bushes: [], zones: [], water: [], bridges: [] }, K = mapKit(S, mulberry32(20261225)), B = K.B;
  // the rivers (south half; the centre bridges are gaps at y 84-96) - a jog half-way so they don't run dead straight
  // v46b: the rivers rise just past the spawn pastures (the backfields join over land) and are crossed by wide bridges at the
  // half-way jog and at the centre - lanes stay apart in the middle without cutting the teams off
  K.water(38, 22, 47, 48); K.water(40, 62, 49, 83);
  K.water(88, 22, 97, 48); K.water(86, 62, 95, 83);
  K.bridge(36, 48, 51, 62); K.bridge(84, 48, 99, 62);
  // ground: village streets in the middle lane, meadow east
  K.zone(52, 56, 82, 90, 'street'); K.zone(98, 24, 134, 62, 'meadow'); K.zone(52, 24, 84, 44, 'yard');
  // SPAWN PASTURES
  K.grove(8, 13, 5.5, 6); K.clump(16, 19.5); K.grove(121, 12, 5.5, 6); K.clump(113, 16.5);
  K.rock(58, 13, 62, 16.5); K.rock(62, 11, 66, 14.5); K.rock(64, 15, 67, 18.5);   // knoll in the middle lane
  // WEST LANE - wooded hills: two woods, a rocky hill outpost with a thicket, a log pile, reeds on the bank
  K.grove(12, 44, 6, 7); K.grove(28, 54, 4.5, 4); K.logs(24, 36, 28.8, 37.6);
  K.rock(15, 63, 18.5, 66.5); K.rock(17.5, 65.5, 20, 69); K.clump(17.5, 72);
  K.hedge(35, 30, 35, 42, 4, 1.8); K.rock(27, 79, 30.5, 82.5); K.clump(31, 75.5);
  // MIDDLE LANE - the mill village: farmhouse and barn, a shed, two outposts, houses round the square, reeds on both banks
  K.bld(54, 30, 64, 40, 7, '#d9c3a0', 'pyr', '#8b3a2e'); K.bld(72, 31, 82, 40, 6, '#a8432f', 'pyr', '#5a3a2a'); K.shed(66, 46, 71, 52);
  K.rock(55, 62, 58.5, 65.5); K.rock(57.5, 64.5, 60, 68); K.clump(57, 71);
  K.rock(75, 62, 78.5, 65.5); K.rock(77.5, 64.5, 80, 68); K.clump(77.5, 71);
  K.bld(55, 73, 61, 79, 6, '#c98f6b', 'pyr', '#6d4c41'); K.bld(74, 73, 80, 79, 6.5, '#e0d6c0', 'pyr', '#9c5b3b');   // v48: >= 6 m from the river and the mill
  K.hedge(51, 30, 51, 40, 3, 1.8); K.hedge(84, 30, 84, 40, 3, 1.8);
  // EAST LANE - meadows: an orchard, field walls with gaps, hay, a shed, an outpost, reeds on the bank
  for (const x of [104, 111, 118, 125]) { K.tree(x, 42); K.tree(x + 3.5, 48); }
  K.stone(100, 58, 110, 59.2); K.stone(120, 58, 135, 59.2); for (const x of [104, 116, 128]) K.hay(x, 54);   // v48: field wall runs to the edge
  K.shed(106, 68, 111, 74); K.rock(122, 65, 125.5, 68.5); K.rock(124.5, 67.5, 127, 71); K.clump(124.5, 74);
  K.hedge(100, 30, 100, 40, 3, 1.8); K.rock(106, 79, 109.5, 82.5); K.clump(105, 75.5);
  // BANKS + EDGES: trees on both banks break the long looks down the rivers, a rock on each outer bank, cover along the map edges
  for (const y of [14, 66, 78]) { K.tree(35.5, y); K.tree(50.5, y + 3); K.tree(84.5, y + 3); K.tree(99.5, y); }
  K.tree(33.5, 70.5); K.tree(101.5, 70.5); K.tree(35.5, 30);   // v48: bank rocks replaced by trees (they left 3-4.5 m slots) K.tree(50.5, 42); K.tree(84.5, 30); K.tree(99.5, 42);
  K.hedge(4, 36, 4, 46, 3, 1.9); K.hedge(131, 36, 131, 46, 3, 1.9);
  K.tree(5, 30); K.tree(4.5, 80); K.tree(130, 30); K.tree(130.5, 80);   // v48: edge rocks removed (looked passable, weren't)
  // CENTRE LINE (placed once): the two centre bridges, the watermill, a boulder in each outer lane
  const C = { bridges: [B(37, 83, 52, 97, { k: 'bridge' }), B(83, 83, 98, 97, { k: 'bridge' })],
    solids: [B(61, 85, 74, 95, { k: 'building', ht: 8, col: '#cfb08a', roof: 'pyr', rcol: '#6d4c41', mill: 1 }), B(15, 87, 20, 93, { k: 'rock', ht: 3 }), B(117, 87, 122, 93, { k: 'rock', ht: 3 })] };
  const goals = {
    scout: { spots: [[17.5, 72], [57, 71], [77.5, 71], [124.5, 74], [35, 36], [100, 35]] },
    overwatch: { spots: [[17, 60], [29, 77], [56, 44], [80, 44], [57, 59], [80, 59], [68, 54], [107, 56], [124, 60], [108, 77], [57, 85], [80, 85]] },
    flank: { routes: [[[6, 30], [6, 62], [6, 80], [12, 104]], [[129, 30], [130, 60], [130, 80], [124, 104]]] },
    aggressive: { routes: [[[24, 30], [23, 60], [22, 84]], [[58, 30], [56, 58], [56, 84]], [[78, 30], [80, 58], [80, 84]], [[112, 30], [112, 60], [113, 84]], [[66, 30], [67, 60], [68, 80]]] },
    wait: { spots: [[16, 19.5], [113, 16.5], [64, 22], [30, 22], [104, 22]] } };
  return finishMap(S, C, [[14, 9], [28, 9], [54, 9], [72, 9], [104, 9], [120, 9], [80, 9], [22, 9], [112, 9]], 'river', goals,
    [{ name: 'Watermill', x: 68, y: 90 }, { name: 'West bridge', x: 44, y: 90 }, { name: 'East bridge', x: 90, y: 90 }]);
}
// simple bucket grid for point-ish objects
function makeBuckets(items, cell, W, H) {
  const nx = Math.ceil(W / cell), ny = Math.ceil(H / cell), b = [];
  for (let i = 0; i < nx * ny; i++) b.push([]);
  for (const it of items) { const r = (it.r || 0) + 1; const ix0 = clamp(Math.floor((it.x - r) / cell), 0, nx - 1), ix1 = clamp(Math.floor((it.x + r) / cell), 0, nx - 1), iy0 = clamp(Math.floor((it.y - r) / cell), 0, ny - 1), iy1 = clamp(Math.floor((it.y + r) / cell), 0, ny - 1); for (let y = iy0; y <= iy1; y++) for (let x = ix0; x <= ix1; x++) b[y * nx + x].push(it); }
  return { cell: cell, nx: nx, ny: ny, b: b, at(x, y) { const ix = clamp(Math.floor(x / cell), 0, nx - 1), iy = clamp(Math.floor(y / cell), 0, ny - 1); return b[iy * nx + ix]; } };
}

// ==== 04_world.js ====
// ===== navigation grid + A* =====
class NavGrid {
  constructor(map, cell) {
    this.m = map; this.c = cell || 2; this.nx = Math.ceil(map.W / this.c); this.ny = Math.ceil(map.H / this.c); this.n = this.nx * this.ny;
    this.block = new Uint8Array(this.n); this.g = new Float32Array(this.n); this.came = new Int32Array(this.n);
    this.stamp = new Int32Array(this.n); this.closed = new Int32Array(this.n); this.gen = 0; this.clear = 2.2;
    // v46: room for every push (up to 8 per expanded cell) - with n*4 the queue filled up on long detours (river bridges) and the
    // search gave up with 'no path', leaving the tank standing
    this.heap = new Int32Array(this.n * 9); this.hf = new Float32Array(this.n * 9);
    this.rebuild(null);
  }
  rebuild(region) {
    const c = this.c, cl = this.clear, m = this.m; let ix0 = 0, iy0 = 0, ix1 = this.nx - 1, iy1 = this.ny - 1;
    if (region) { ix0 = Math.max(0, Math.floor((region.x0 - cl - 2) / c)); iy0 = Math.max(0, Math.floor((region.y0 - cl - 2) / c)); ix1 = Math.min(this.nx - 1, Math.ceil((region.x1 + cl + 2) / c)); iy1 = Math.min(this.ny - 1, Math.ceil((region.y1 + cl + 2) / c)); }
    for (let iy = iy0; iy <= iy1; iy++) for (let ix = ix0; ix <= ix1; ix++) {
      const x = (ix + 0.5) * c, y = (iy + 0.5) * c; let b = (x < cl || y < cl || x > m.W - cl || y > m.H - cl) ? 1 : 0;
      if (!b) for (const s of m.solids) { if (x < s.x0 - cl || x > s.x1 + cl || y < s.y0 - cl || y > s.y1 + cl) continue; if (boxDist(s, x, y) < cl) { b = 1; break; } }
      if (!b && m.water) for (const s of m.water) { if (x < s.x0 - cl || x > s.x1 + cl || y < s.y0 - cl || y > s.y1 + cl) continue; if (boxDist(s, x, y) < cl) { b = 1; break; } }   // v46: rivers
      if (!b && this.wrecks) for (const k of this.wrecks) { if (x < k.x0 - cl || x > k.x1 + cl || y < k.y0 - cl || y > k.y1 + cl) continue; if (boxDist(k, x, y) < cl * 0.6) { b = 1; break; } }   // v20: wrecks block driving (looser margin: AABB of a rotated hull)
      if (!b) for (const w of m.walls) { if (!w.alive) continue; if (x < w.x0 - cl || x > w.x1 + cl || y < w.y0 - cl || y > w.y1 + cl) continue; if (boxDist(w, x, y) < cl) { b = 1; break; } }
      this.block[iy * this.nx + ix] = b;
    }
  }
  cellOf(x, y) { const ix = clamp(Math.floor(x / this.c), 0, this.nx - 1), iy = clamp(Math.floor(y / this.c), 0, this.ny - 1); return iy * this.nx + ix; }
  free(x, y) { return !this.block[this.cellOf(x, y)]; }
  nearestFree(i) {
    if (!this.block[i]) return i; const nx = this.nx, cx = i % nx, cy = (i / nx) | 0;
    for (let r = 1; r < 14; r++) for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++) {
      if (Math.abs(dx) !== r && Math.abs(dy) !== r) continue; const x = cx + dx, y = cy + dy;
      if (x < 0 || y < 0 || x >= nx || y >= this.ny) continue; const j = y * nx + x; if (!this.block[j]) return j;
    }
    return -1;
  }
  center(i) { return { x: ((i % this.nx) + 0.5) * this.c, y: (((i / this.nx) | 0) + 0.5) * this.c }; }
  lineFree(ax, ay, bx, by) { const d = Math.hypot(bx - ax, by - ay), n = Math.ceil(d / (this.c * 0.5)); for (let k = 0; k <= n; k++) { const t = n ? k / n : 0; if (this.block[this.cellOf(ax + (bx - ax) * t, ay + (by - ay) * t)]) return false; } return true; }
  findPath(sx, sy, gx, gy) {
    const s = this.nearestFree(this.cellOf(sx, sy)), goal = this.nearestFree(this.cellOf(gx, gy));
    if (s < 0 || goal < 0) return null;
    const gen = ++this.gen, nx = this.nx, ny = this.ny, g = this.g, came = this.came, stamp = this.stamp, closed = this.closed, blk = this.block;
    const gxC = goal % nx, gyC = (goal / nx) | 0; const heap = this.heap, hf = this.hf; let hn = 0;
    const H = i => { const dx = Math.abs((i % nx) - gxC), dy = Math.abs(((i / nx) | 0) - gyC); return (dx + dy) + (1.4142 - 2) * Math.min(dx, dy); };
    const push = (i, f) => { let k = hn++; heap[k] = i; hf[k] = f; while (k > 0) { const p = (k - 1) >> 1; if (hf[p] <= hf[k]) break; const ti = heap[p]; heap[p] = heap[k]; heap[k] = ti; const tf = hf[p]; hf[p] = hf[k]; hf[k] = tf; k = p; } };
    const pop = () => { const top = heap[0]; hn--; if (hn > 0) { heap[0] = heap[hn]; hf[0] = hf[hn]; let k = 0; for (;;) { const l = 2 * k + 1, r = l + 1; let m = k; if (l < hn && hf[l] < hf[m]) m = l; if (r < hn && hf[r] < hf[m]) m = r; if (m === k) break; const ti = heap[m]; heap[m] = heap[k]; heap[k] = ti; const tf = hf[m]; hf[m] = hf[k]; hf[k] = tf; k = m; } } return top; };
    g[s] = 0; stamp[s] = gen; came[s] = -1; push(s, H(s)); let exp = 0, found = false;
    while (hn > 0 && hn < heap.length - 16) {
      const cur = pop(); if (closed[cur] === gen) continue; closed[cur] = gen;
      if (cur === goal) { found = true; break; } if (++exp > 40000) break;
      const cx = cur % nx, cy = (cur / nx) | 0;
      for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
        if (!dx && !dy) continue; const x = cx + dx, y = cy + dy; if (x < 0 || y < 0 || x >= nx || y >= ny) continue;
        const ni = y * nx + x; if (blk[ni] || closed[ni] === gen) continue;
        if (dx && dy && (blk[cy * nx + x] || blk[y * nx + cx])) continue;
        const ng = g[cur] + (dx && dy ? 1.4142 : 1);
        if (stamp[ni] !== gen || ng < g[ni]) { g[ni] = ng; stamp[ni] = gen; came[ni] = cur; push(ni, ng + H(ni)); }
      }
    }
    if (!found) return null;
    const cells = []; for (let i = goal; i !== -1; i = came[i]) cells.push(i); cells.reverse();
    const pts = cells.map(i => this.center(i)); pts[pts.length - 1] = this.free(gx, gy) ? { x: gx, y: gy } : pts[pts.length - 1];
    // string-pull smoothing
    const out = [pts[0]]; let i = 0;
    while (i < pts.length - 1) { let j = pts.length - 1; while (j > i + 1 && !this.lineFree(pts[i].x, pts[i].y, pts[j].x, pts[j].y)) j--; out.push(pts[j]); i = j; }
    out.shift(); return out;
  }
}

// ==== 05_sim.js ====
const TKF_SIM = (typeof globalThis !== 'undefined' && globalThis.TK_FLAGS) || {};   // test-only switches
// ===== game simulation (pure, no rendering) =====
function TK_FLAGS_SIM_HP(d) { const f = globalThis.TK_FLAGS; return f && f.lightHpMul && d.cls === 'light' ? f.lightHpMul : 1; }
class Game {
  constructor(opt) {
    opt = opt || {};
    this.seed = opt.seed || ((Math.random() * 1e9) | 0); this.colors = opt.colors || null;   // v38: { a: your team's color, b: theirs }
    this.rng = mulberry32(this.seed);
    this.map = buildMap(opt.map || 'farm');   // v46: 'farm' | 'castle' | 'river'
    this.nav = new NavGrid(this.map, 2);
    this.bushB = makeBuckets(this.map.bushes, 16, this.map.W, this.map.H);
    this.crushB = makeBuckets(this.map.crush, 16, this.map.W, this.map.H);
    this.trees = this.map.crush.filter(c => c.k === 'tree');   // standing trees hide tanks like bushes (crown radius 2.1)
    // v9 foliage = everything that hides a tank: bushes, standing tree crowns, and the crowns of knocked-down trees
    this.foliage = this.map.bushes.map(b => ({ x: b.x, y: b.y, r: b.r }));
    for (const c of this.trees) { c.fol = { x: c.x, y: c.y, r: 2.1, tree: c }; this.foliage.push(c.fol); }
    this.noise = [];   // v9: recent gunshots {x, y, t, team} - bots nearby come to help
    this.time = 0; this.tanks = []; this.shells = []; this.events = []; this.over = false; this.result = null; this.spotTimer = 0;
    this.claims = new Map(); this.playerTeam = 0;
    const pType = tankKey(opt.playerTank);
    // v20 matchmaking: both teams get the same tier/class lineup (yours: your tank + 5 random slots); tanks are random within each slot
    const gk = k => TANKS[k].tier + TANKS[k].cls, GK = Object.keys(TANK_GROUPS), pick = s => TANK_GROUPS[s][(this.rng() * TANK_GROUPS[s].length) | 0];
    // v28: exactly one light per team - yours if you picked one, otherwise in a random slot; the other slots are random medium/heavy groups
    // v54 (Logan): every medium and heavy in the match is the tier you picked (a light counts as tier 1); one light per team as before
    const tierP = TANKS[pType].tier, GN = GK.filter(s => !s.endsWith('light') && TANKS[TANK_GROUPS[s][0]].tier === tierP), GL = GK.filter(s => s.endsWith('light'));
    const lineup = [gk(pType)]; for (let i = 1; i < CFG.teamSize; i++) lineup.push(GN[(this.rng() * GN.length) | 0]);
    if (GL.length && !lineup[0].endsWith('light')) lineup[1 + ((this.rng() * (CFG.teamSize - 1)) | 0)] = GL[(this.rng() * GL.length) | 0];
    if (opt.teams) { this.setupTeams(opt.teams, opt); return; }   // v32: explicit teams of any size (campaign)
    const comp = opt.compA ? opt.compA.map(tankKey) : [pType].concat(lineup.slice(1).map(pick));
    const ecomp = opt.compB ? opt.compB.map(tankKey) : shuffle(lineup.map(pick), this.rng);
    const slots = shuffle([0, 1, 3, 4, 5], this.rng); slots.unshift(2); // player spawns centre
    // v9 bot skill tiers (0 rookie, 1 regular, 2 veteran): 2/2/2 on the enemy team, 2/2/1 + the player on ours
    let tiersA = shuffle([0, 0, 1, 1, 2], this.rng), tiersB = shuffle([0, 0, 1, 1, 2, 2], this.rng);
    if (globalThis.TK_FLAGS && globalThis.TK_FLAGS.flatTier) { tiersA = [1, 1, 1, 1, 1]; tiersB = [1, 1, 1, 1, 1, 1]; }
    if (opt.allTier != null) { tiersA = tiersA.map(() => opt.allTier); tiersB = tiersB.map(() => opt.allTier); }   // v20 balance tests
    // v32 difficulty: [veterans on your side (of 5), veterans against (of 6)], everyone else regular
    if (opt.vets) { const mk = (n, v) => shuffle(Array.from({ length: n }, (_, i) => i < v ? 2 : 1), this.rng); tiersA = mk(5, opt.vets[0]); tiersB = mk(6, opt.vets[1]); }
    // v14: start-screen override per enemy (-1/null = keep the random tier)
    if (opt.enemyTiers) for (let i = 0; i < tiersB.length; i++) { const v = opt.enemyTiers[i]; if (v === 0 || v === 1 || v === 2) tiersB[i] = v; }
    const lanesA = [2, 0, 1, 3, 4, 5], lanesB = shuffle([0, 1, 2, 3, 4, 5], this.rng);
    for (let i = 0; i < CFG.teamSize; i++) {
      const sp = this.map.spawns[0][slots[i]]; const t = this.addTank(comp[i], 0, sp, i === 0);
      if (i > 0 || opt.autoplay) t.brain = new Brain(this, t, i === 0 ? 2 : lanesA[slots[i]], i === 0 ? (opt.allTier != null ? opt.allTier : 1) : tiersA[i - 1]);
    }
    const slotsB = shuffle([0, 1, 2, 3, 4, 5], this.rng);
    for (let i = 0; i < CFG.teamSize; i++) { const t = this.addTank(ecomp[i], 1, this.map.spawns[1][slotsB[i]], false); t.brain = new Brain(this, t, lanesB[i], tiersB[i]); }
    this.player = this.tanks[0];
    if (!this.player.brain) this.player.ctrl.turnRate = 0;
  }
  // v32: teams = { a: [{ key, tier }], b: [{ key, tier }], player: index into a }. 1-9 tanks a side, any mix; every tank gets a
  // bot brain so the player can be moved to another tank before the start (setPlayer).
  setupTeams(T, opt) {
    const mk = (list, team) => {
      const NS = this.map.spawns[team].length, n = Math.min(list.length, NS), slots = shuffle(Array.from({ length: NS }, (_, i) => i), this.rng).slice(0, n).sort((a, b) => a - b);
      for (let i = 0; i < n; i++) { const e = list[i], t = this.addTank(tankKey(e.key), team, this.map.spawns[team][slots[i]], false); t.botBrain = t.brain = new Brain(this, t, [2, 0, 1, 3, 4, 5, 2, 1, 4][slots[i]], e.tier == null ? 1 : e.tier); }
    };
    mk(T.a, 0); mk(T.b, 1);
    this.player = this.tanks[Math.min(T.player || 0, Math.min(T.a.length, this.map.spawns[0].length) - 1)];
    if (!opt.autoplay) this.setPlayer(this.player);
  }
  setPlayer(t) {
    const o = this.player; if (o && o !== t) { o.isPlayer = false; o.brain = o.botBrain || o.brain;
      // v49: hand the controls back clean - a leftover turnRate 0 (manual turret, stabilised) froze the bot's gun on its spawn heading
      if (o.brain) { const c = o.ctrl; c.turnRate = null; c.aimRate = 1; c.aimAngle = o.tur; c.holdHeading = null; c.fire = false; c.drive = null; c.throttle = 0; } }
    this.player = t; t.isPlayer = true; t.brain = null; t.ctrl.turnRate = 0;
  }
  addTank(key, team, sp, isPlayer) {
    const d = TANKS[key], hpm = globalThis.TK_FLAGS && TK_FLAGS_SIM_HP(d) || 1;   // test-only light HP multiplier
    const t = {
      id: this.tanks.length, key: key, d: d, team: team, isPlayer: isPlayer, name: d.name,
      x: sp[0], y: sp[1], h: team === 0 ? Math.PI / 2 : -Math.PI / 2, v: 0, vx: 0, vy: 0, hp: Math.round(d.hp * CFG.hpScale * hpm), maxHp: Math.round(d.hp * CFG.hpScale * hpm), alive: true,
      reload: 1.5, dispF: 3, rev: false, tur: 0, hullRate: 0, turRate: 0,
      ctrl: { moveAngle: 0, throttle: 0, holdHeading: null, aimAngle: null, aimRate: 1, turnRate: null, fire: false, revIn: 155, revOut: 120 },
      lastFire: -99, spot: [-99, -99], known: [null, null], spottedSince: null, inBush: false, fullBush: false, camoNow: 0,
      lastHit: null, crushSlow: 0, deathTime: 0, killedBy: null,
      stats: { shots: 0, hits: 0, pens: 0, rics: 0, nopens: 0, dmg: 0, kills: 0, taken: 0, blocked: 0, spots: 0, pf: { front: 0, side: 0, rear: 0 } },
    };
    t.tur = t.h; t.ctrl.aimAngle = t.h; t.ctrl.moveAngle = t.h;
    this.tanks.push(t); return t;
  }
  turretPos(t) { return { x: t.x + Math.cos(t.h) * t.d.turret.off, y: t.y + Math.sin(t.h) * t.d.turret.off }; }
  circles(t) { const o = t.d.len / 2 - t.d.wid / 2, c = Math.cos(t.h), s = Math.sin(t.h), r = t.d.wid / 2 + 0.1; return [{ x: t.x + c * o, y: t.y + s * o, r: r }, { x: t.x - c * o, y: t.y - s * o, r: r }]; }
  alive(team) { let n = 0; for (const t of this.tanks) if (t.alive && t.team === team) n++; return n; }
  litBy(team, e) { return this.time - e.spot[team] <= CFG.spotLinger; }   // can that team currently see e?
  visibleTo(team, e) { return e.team === team || !e.alive || this.over || (this.time - e.spot[team] <= CFG.spotLinger); }
  // v7: nothing is destructible any more - crates/sheds block shots like any other hard cover
  losSolid(x0, y0, x1, y1) { return this.losClear(x0, y0, x1, y1); }
  // v54: the solids and standing walls overlapping a box (for many sight lines between two tanks), and a sight test against that list
  losNear(x0, y0, x1, y1) { const out = []; for (const s of this.map.solids) if (s.x1 >= x0 && s.x0 <= x1 && s.y1 >= y0 && s.y0 <= y1) out.push(s); for (const w of this.map.walls) if (w.alive && w.x1 >= x0 && w.x0 <= x1 && w.y1 >= y0 && w.y0 <= y1) out.push(w); return out; }
  losClearL(L, x0, y0, x1, y1) { for (const s of L) if (segAabb(x0, y0, x1, y1, s) >= 0) return false; return true; }
  losClear(x0, y0, x1, y1) {
    for (const s of this.map.solids) if (segAabb(x0, y0, x1, y1, s) >= 0) return false;   // v9: the statue fountain blocks sight too
    for (const w of this.map.walls) if (w.alive && segAabb(x0, y0, x1, y1, w) >= 0) return false;
    return true;
  }

  update(dt) {
    if (!(dt > 0)) return;
    this.time += dt;
    if (!this.over) for (const t of this.tanks) if (t.alive && t.brain) t.brain.update(dt);
    for (const t of this.tanks) {
      if (!t.alive) continue;
      const h0 = t.h, x0 = t.x, y0 = t.y;
      if (this.over) { t.ctrl.throttle = 0; t.ctrl.fire = false; }
      this.moveTank(t, dt);
      this.turretUpdate(t, dt, angNorm(t.h - h0));
      t.reload = Math.max(0, t.reload - dt);
      t._x0 = x0; t._y0 = y0;
    }
    if (!TKF_SIM.fixedWrecks) this.slideWrecks(dt);   // v63: pushable wrecks
    this.resolveCollisions();
    if (!TKF_SIM.fixedWrecks) this.settleWrecks();
    for (const t of this.tanks) {
      if (!t.alive) continue;
      t.vx = (t.x - t._x0) / dt; t.vy = (t.y - t._y0) / dt;
      this.dispUpdate(t, dt);
      this.crushCheck(t);
      t.inBush = this.inBush(t.x, t.y); t.fullBush = t.inBush && this.hullInFoliage(t);
      if (t.ctrl.fire) { this.tryFire(t); t.ctrl.fire = false; }
    }
    this.updateShells(dt);
    this.spotTimer -= dt; if (this.spotTimer <= 0) { this.spotTimer = 0.1; this.updateSpotting(); }
    if (!this.over) this.checkEnd();
  }

  moveTank(t, dt) {
    const d = t.d, c = t.ctrl, fwdMax = d.speed * CFG.speedScale, revMax = d.reverse * CFG.speedScale, trav = d.hullTrav * CFG.travScale * DEG, h0 = t.h;
    let targetV = 0;
    if (c.drive) {
      // v4 player: stick = the tank. up = forward, down = reverse, sideways = pivot; reversing inverts steering (back-left goes back-left)
      const fwd = c.drive.fwd, turn = c.drive.turn, dir = fwd < -0.05 ? -1 : 1;
      t.h = angNorm(t.h - turn * dir * trav * dt);
      targetV = fwd > 0 ? fwd * fwdMax : fwd * revMax;
      if (fwd !== 0) targetV *= 1 - 0.3 * Math.abs(turn);
      t.rev = fwd < 0;
    } else if (c.throttle > 0.12) {
      const ad = Math.abs(angNorm(c.moveAngle - t.h));
      // reverse only when the stick points (nearly) straight behind; otherwise turn and drive forward
      if (t.rev) { if (ad < c.revOut * DEG) t.rev = false; } else if (ad > c.revIn * DEG) t.rev = true;
      const want = t.rev ? angNorm(c.moveAngle + Math.PI) : c.moveAngle;
      const dd = Math.abs(angNorm(want - t.h));
      t.h = angStep(t.h, want, trav * dt);
      const al = Math.cos(Math.min(dd, Math.PI / 2)), f = Math.max(t.d.cls === 'light' && !t.rev ? 0.5 : 0, (al - 0.35) / 0.65);   // v28: lights carve turns at half speed or more instead of stopping to pivot
      targetV = (t.rev ? -revMax : fwdMax) * Math.min(1, c.throttle) * f;
    } else { if (t.isPlayer && !t.brain) t.rev = false; if (c.holdHeading != null) t.h = angStep(t.h, c.holdHeading, trav * dt); }
    // v44 (Logan: lights circled the last heavy forever): a light can't hold full speed through a tight turn - top speed falls with the
    // turn rate (sideways grip CFG.lightGrip m/s2: v <= grip / turn rate), so a tight circle round a heavy is slower than its hull + turret
    if (d.cls === 'light' && CFG.lightGrip && dt > 0) { const w = Math.abs(angNorm(t.h - h0)) / dt; if (w > 0.05) { const vc = CFG.lightGrip / w; if (Math.abs(targetV) > vc) targetV = Math.sign(targetV) * vc; } }
    const braking = (t.v > 0 && targetV < t.v) || (t.v < 0 && targetV > t.v);
    const brk = t.isPlayer && !t.brain ? CFG.playerBrake : 10;   // v31: the tank you drive stops ~2.5x quicker (bots unchanged)
    t.v = approach(t.v, targetV, (braking ? brk : d.accel) * dt);
    if (t.crushSlow > 0) t.crushSlow -= dt;
    const sp = t.v * (t.crushSlow > 0 ? 0.7 : 1);
    t.x += Math.cos(t.h) * sp * dt; t.y += Math.sin(t.h) * sp * dt;
    t.hullRate = dt > 0 ? Math.abs(angNorm(t.h - (t._hPrev === undefined ? t.h : t._hPrev))) / dt : 0; t._hPrev = t.h;
  }
  turretUpdate(t, dt, hullDelta) {
    const tv = t.d.turTrav * CFG.travScale * DEG;
    if (t.ctrl.turnRate != null) { t.tur = angNorm(t.tur + t.ctrl.turnRate * tv * dt); t.turRate = Math.abs(t.ctrl.turnRate) * tv; return; } // player: rate control, stabilised
    t.tur = angNorm(t.tur + hullDelta); const prev = t.tur;
    const rate = t.ctrl.aimRate == null ? 1 : t.ctrl.aimRate;
    if (t.ctrl.aimAngle != null) t.tur = angStep(t.tur, t.ctrl.aimAngle, t.d.turTrav * CFG.travScale * DEG * dt * rate);
    t.turRate = dt > 0 ? Math.abs(angNorm(t.tur - prev)) / dt : 0;
  }
  dispUpdate(t, dt) {
    const d = t.d, ms = CFG.dispMoveScale, kmh = Math.hypot(t.vx, t.vy) / CFG.speedScale;
    const hr = t.hullRate / DEG / CFG.travScale, tr = t.turRate / DEG / CFG.travScale;
    const pl = d.cls === 'light' && t.isPlayer && !t.brain ? 1.35 : 1;   // v30: player-driven lights bloom 25% more from driving / hull turning (bots unchanged); v66 (Logan): 35%
    const a = d.disp.move * kmh * ms * pl, b = d.disp.hullRot * hr * ms * pl, cc = d.disp.tur * tr * ms;   // v4: turret rotation blooms again
    const target = Math.sqrt(1 + a * a + b * b + cc * cc);
    if (target > t.dispF) t.dispF = lerp(t.dispF, target, Math.min(1, dt * 12));
    else t.dispF = Math.max(target, t.dispF * Math.exp(-dt / (d.gun.aim * CFG.aimScale)));
  }
  dispRad(t) { return t.d.gun.disp / 100 * CFG.dispScale * t.dispF; }
  tryFire(t) {
    if (!t.alive || t.reload > 0 || this.over) return false;
    const g = t.d.gun, r = this.dispRad(t);
    const a = t.tur + clamp(randn(this.rng) * 0.5, -1, 1) * r;
    const tp = this.turretPos(t);
    this.shells.push({ x: tp.x, y: tp.y, dx: Math.cos(a), dy: Math.sin(a), spd: g.shellV * CFG.shellSpeedScale, dist: 0, owner: t, g: g, alive: true, id: (this._sid = (this._sid || 0) + 1) });
    t.reload = g.reload * CFG.reloadScale; t.dispF = Math.min(t.dispF + 3, 14); t.lastFire = this.time; t.stats.shots++;
    this.noise.push({ x: t.x, y: t.y, t: this.time, team: t.team }); if (this.noise.length > 40) this.noise.splice(0, 20);
    this.events.push({ k: 'fire', t: t, x: tp.x + Math.cos(t.tur) * (g.barrel + 1.2), y: tp.y + Math.sin(t.tur) * (g.barrel + 1.2), a: t.tur });
    return true;
  }
  updateShells(dt) {
    const m = this.map;
    for (const s of this.shells) {
      if (!s.alive) continue;
      let step = s.spd * dt; const rem = CFG.shellRange - s.dist; let end = false; if (step >= rem) { step = rem; end = true; }
      const x1 = s.x + s.dx * step, y1 = s.y + s.dy * step;
      let best = 2, hit = null;
      for (const b of m.solids) { const tt = segAabb(s.x, s.y, x1, y1, b); if (tt >= 0 && tt < best) { best = tt; hit = { k: 'solid', o: b }; } }
      for (const w of m.walls) { if (!w.alive) continue; const tt = segAabb(s.x, s.y, x1, y1, w); if (tt >= 0 && tt < best) { best = tt; hit = { k: 'wall', o: w }; } }
      for (const t of this.tanks) {
        if (t === s.owner || (t.alive && t.team === s.owner.team) || t.sunk) continue;
        if (Math.abs(t.x - s.x) > step + 6 || Math.abs(t.y - s.y) > step + 6) continue;
        const r = segObb(s.x, s.y, x1, y1, t.x, t.y, t.h, t.d.len / 2, t.d.wid / 2);
        if (r && r.t < best) { best = r.t; hit = { k: t.alive ? 'tank' : 'wreck', o: t, r: r }; }
      }
      // v7: shells pass straight through hay/fences/trees without touching them (only tanks crush those)
      if (hit) {
        const hx = s.x + (x1 - s.x) * best, hy = s.y + (y1 - s.y) * best; s.dist += step * best; s.alive = false; s.x = hx; s.y = hy;
        this.onShellHit(s, hit, hx, hy);
      } else {
        s.x = x1; s.y = y1; s.dist += step;
        if (end || s.x < -5 || s.y < -5 || s.x > m.W + 5 || s.y > m.H + 5) { s.alive = false; this.events.push({ k: 'fizzle', x: s.x, y: s.y }); }
      }
    }
    this.shells = this.shells.filter(s => s.alive);
  }
  onShellHit(s, hit, hx, hy) {
    const o = s.owner;
    if (hit.k === 'solid') { this.events.push({ k: 'impact', x: hx, y: hy, owner: o }); return; }
    if (hit.k === 'wall') { this.events.push({ k: 'impact', x: hx, y: hy, owner: o }); return; }   // v7: indestructible
    if (hit.k === 'wreck') { this.events.push({ k: 'impact', x: hx, y: hy, owner: o, wreck: true }); return; }
    const t = hit.o, geo = this.hitGeometry(t, hx, hy, s.dx, s.dy, hit.r), pen = penAtDistance(s.g, s.dist);
    const plate = t.d.armor[geo.face];   // v20: one blended plate per face (75% hull / 25% turret)
    const res = resolveHit(s.g, pen, plate, geo.cosH, this.rng);
    o.stats.hits++; t.lastHit = { x: o.x, y: o.y, t: this.time, by: o };
    let dealt = 0;
    if (res.result === 'pen') { dealt = Math.min(res.dmg, t.hp); t.hp -= res.dmg; o.stats.dmg += dealt; o.stats.pens++; o.stats.pf[geo.face]++; t.stats.taken += dealt; }
    else { if (res.result === 'ricochet') o.stats.rics++; else o.stats.nopens++; t.stats.blocked += s.g.dmg; if (o.brain && o.brain.target === t) o.brain.fails++; }
    this.events.push({ k: 'hit', x: hx, y: hy, t: t, by: o, res: res, dealt: dealt, part: geo.part, face: geo.face, pen: pen, plate: plate, dist: s.dist, a: Math.atan2(s.dy, s.dx) });
    if (t.hp <= 0) this.kill(t, o);
  }
  hitGeometry(t, hx, hy, dx, dy, r) {
    return { part: 'hull', face: r.face, cosH: r.cosH };   // v20: no separate turret roll - the turret is folded into the face plate
  }
  // expected pen chance of a shot along (dx,dy) hitting t at (hx,hy) - used by the reticle colour
  penChanceAt(shooter, t, hx, hy, dx, dy, r, dist) {
    const g = shooter.d.gun, pen = penAtDistance(g, dist), d = t.d;
    return { p: penChance(pen, plateEval(g, d.armor[r.face], r.cosH)), face: r.face };
  }
  // what the gun is pointing at (for the reticle). Only tanks visible to viewTeam count.
  aimTrace(t, viewTeam) {
    const tp = this.turretPos(t), dx = Math.cos(t.tur), dy = Math.sin(t.tur), R = CFG.shellRange;
    const x1 = tp.x + dx * R, y1 = tp.y + dy * R; let best = 1, tank = null, rr = null;
    for (const b of this.map.solids) { const tt = segAabb(tp.x, tp.y, x1, y1, b); if (tt >= 0 && tt < best) { best = tt; tank = null; } }
    for (const w of this.map.walls) { if (!w.alive) continue; const tt = segAabb(tp.x, tp.y, x1, y1, w); if (tt >= 0 && tt < best) { best = tt; tank = null; } }
    for (const e of this.tanks) {
      if (e === t || (e.alive && e.team === t.team) || e.sunk) continue; if (e.alive && !this.visibleTo(viewTeam, e)) continue;
      const r = segObb(tp.x, tp.y, x1, y1, e.x, e.y, e.h, e.d.len / 2, e.d.wid / 2);
      if (r && r.t < best) { best = r.t; tank = e.alive ? e : null; rr = r; }
    }
    const out = { x0: tp.x, y0: tp.y, x: tp.x + dx * R * best, y: tp.y + dy * R * best, dist: R * best, tank: tank };
    if (tank) { const pc = this.penChanceAt(t, tank, out.x, out.y, dx, dy, rr, out.dist); out.p = pc.p; out.face = pc.face; }
    return out;
  }
  // auto-aim helper (v8): sample a 9x5 grid over the whole hull (edges + corners included); among points the shooter
  // can actually see, pick the best pen chance, preferring points whose neighbours are also exposed (so spread doesn't
  // clip the wall). Returns null if no part of the hull can be hit. fx/fy = hull-local fractions.
  softSpot(me, e) {
    const tp = this.turretPos(me), c = Math.cos(e.h), s = Math.sin(e.h), hl = e.d.len / 2, hw = e.d.wid / 2;
    const FX = [-0.97, -0.75, -0.5, -0.25, 0, 0.25, 0.5, 0.75, 0.97], FY = [-0.92, -0.46, 0, 0.46, 0.92], vis = [], P = [];
    // v20: wrecks stop shells too - a cell behind a wreck is not a shot (bots used to sit 'engaged' forever behind one)
    const anyWreck = !TKF_SIM.oldWreck && this.tanks.some(o => !o.alive), wb = (px, py) => anyWreck && this.wreckBlocks(tp.x, tp.y, px, py, me, e);
    for (let i = 0; i < FX.length; i++) { vis.push([]); P.push([]); for (let j = 0; j < FY.length; j++) { const px = e.x + c * hl * FX[i] - s * hw * FY[j], py = e.y + s * hl * FX[i] + c * hw * FY[j]; P[i].push([px, py]); vis[i].push(this.losClear(tp.x, tp.y, px, py) && !wb(px, py)); } }
    let best = null, bs = -1;
    for (let i = 0; i < FX.length; i++) for (let j = 0; j < FY.length; j++) {
      if (!vis[i][j]) continue; const px = P[i][j][0], py = P[i][j][1];
      const d = Math.hypot(px - tp.x, py - tp.y) || 1, dx = (px - tp.x) / d, dy = (py - tp.y) / d;
      const r = segObb(tp.x, tp.y, tp.x + dx * (d + 8), tp.y + dy * (d + 8), e.x, e.y, e.h, hl, hw); if (!r) continue;
      const hx = tp.x + dx * (d + 8) * r.t, hy = tp.y + dy * (d + 8) * r.t;
      let nb = 0; for (const [a, b2] of [[i - 1, j], [i + 1, j], [i, j - 1], [i, j + 1]]) if (vis[a] && vis[a][b2]) nb++;
      const pc = this.penChanceAt(me, e, hx, hy, dx, dy, r, d).p, sc = pc + 0.06 * nb - 0.02 * (Math.abs(FX[i]) + Math.abs(FY[j]));
      if (sc > bs) { bs = sc; best = { x: px, y: py, ox: px - e.x, oy: py - e.y, fx: FX[i], fy: FY[j], p: pc }; }
    }
    if (best) { let n = 0; for (const row of vis) for (const v of row) if (v) n++; best.nVis = n; }   // v16: how much of the hull is exposed (of 45)
    return best;
  }
  // v20: does a wreck (full hull outline) stand on the line from (x0,y0) to (x1,y1)?
  wreckBlocks(x0, y0, x1, y1, a, b) { for (const o of this.tanks) { if (o.alive || o === a || o === b || o.sunk) continue; if (segObb(x0, y0, x1, y1, o.x, o.y, o.h, o.d.len / 2, o.d.wid / 2)) return true; } return false; }
  kill(t, by) {
    // v46: a tank knocked out on a bridge slides off into the river - a wreck must never plug a crossing (that left river battles
    // with the two sides unable to reach each other)
    /* v67 (Logan): now that wrecks can be pushed, one knocked out on a bridge stays there to be pushed off (TK_FLAGS.oldSink = v46-v66: it slid into the river) */ if (TKF_SIM.oldSink && this.map.bridges.some(b => t.x > b.x0 && t.x < b.x1 && t.y > b.y0 && t.y < b.y1)) t.sunk = true;
    else if (!TKF_SIM.oldWreck) { const k = this.wreckBox(t, {}); t.navK = k; t.wvx = t.wvy = 0; (this.nav.wrecks = this.nav.wrecks || []).push(k); this.nav.rebuild(k); }   // v20 (v63: the box follows a pushed wreck)
    t.alive = false; t.hp = 0; t.v = 0; t.deathTime = this.time; t.killedBy = by; if (by) by.stats.kills++;
    if (t.brain && t.brain.claim != null) this.claims.delete(t.brain.claim);
    this.events.push({ k: 'kill', t: t, by: by, x: t.x, y: t.y });
  }
  destroyWall(w) { w.alive = false; this.nav.rebuild(w); this.events.push({ k: 'wallDown', w: w }); }
  crush(c, ang, t) {
    c.crushed = true; c.crushTime = this.time; c.fallA = ang; this.events.push({ k: 'crush', c: c, by: t });
    if (c.fol) { c.fol.x = c.x + Math.cos(ang) * 4.2; c.fol.y = c.y + Math.sin(ang) * 4.2; c.fol.r = 2.3; }   // v9: the fallen crown still hides tanks
  }
  crushCheck(t) {
    const cs = this.circles(t), list = this.crushB.at(t.x, t.y);
    for (const c of list) {
      if (c.crushed) continue;
      for (const q of cs) { const hitc = c.k === 'fence' ? boxDist(c, q.x, q.y) < q.r : Math.hypot(c.x - q.x, c.y - q.y) < c.r + q.r; if (hitc) { this.crush(c, t.h + (t.v < 0 ? Math.PI : 0), t); t.crushSlow = 0.35; break; } }
    }
  }
  // v9: 'in' foliage = hull touching a bush / tree crown (standing or fallen). Used for seeing out of your own bush.
  inBush(x, y) {
    for (const f of this.foliage) if (Math.abs(f.x - x) < f.r + 1.2 && Math.abs(f.y - y) < f.r + 1.2 && Math.hypot(f.x - x, f.y - y) < f.r + 1.2) return true;
    return false;
  }
  // hull sample points: centre, 4 corners, 2 side midpoints
  hullPts(e) {
    const c = Math.cos(e.h), s = Math.sin(e.h), hl = e.d.len * 0.47, hw = e.d.wid * 0.47, out = [];
    for (const q of [[0, 0], [1, 1], [1, -1], [-1, 1], [-1, -1], [0, 1], [0, -1]]) out.push({ x: e.x + c * hl * q[0] - s * hw * q[1], y: e.y + s * hl * q[0] + c * hw * q[1] });
    return out;
  }
  // every hull point sits inside some foliage outline (observer-independent 'fully hidden in the bush' check)
  hullInFoliage(e) {
    for (const p of this.hullPts(e)) { let ok = false; for (const f of this.foliage) { if (Math.hypot(f.x - p.x, f.y - p.y) < f.r) { ok = true; break; } } if (!ok) return false; }
    return true;
  }
  // foliage crossing the sight line from o's turret to point (px,py); foliage the observer touches doesn't count (see out of your own bush)
  folCross(list, ox, oy, px, py) { for (const f of list) if (pointSegDist(f.x, f.y, ox, oy, px, py) < f.r) return true; return false; }
  folNear(o, tp, e) {
    const out = []; for (const f of this.foliage) { if (Math.hypot(f.x - o.x, f.y - o.y) < f.r + 1.2) continue; if (pointSegDist(f.x, f.y, tp.x, tp.y, e.x, e.y) < f.r + 3.6) out.push(f); }
    return out;
  }
  camoOf(e, o) {
    const base = Math.hypot(e.vx, e.vy) > 0.6 ? e.d.camoMove : e.d.camoStill;
    const since = this.time - e.lastFire, fired = since < CFG.fireCamoTime;
    const bush = CFG.bushCamo * (fired ? CFG.fireBushKeep : 1) * (e.d.cls === 'heavy' && !TKF_SIM.oldHeavyBush ? CFG.heavyBush : 1);   // v22: bushes don't hide heavies
    const fireTerm = fired ? e.d.gun.firePen * (1 - since / CFG.fireCamoTime) : 0;
    return clamp(base + bush - fireTerm, 0, 0.92);
  }
  // v2 spotting: same screen-sized view box for every tank, shrunk by the target's camo
  inViewBox(o, e) { return Math.abs(e.x - o.x) <= CFG.viewHalfW && Math.abs(e.y - o.y) <= CFG.viewHalfH; }
  // v9: check 7 hull points. Any point with a clear sight line that crosses no foliage -> lit (tank is not fully covered).
  // If every visible point is behind/inside foliage, bush camo applies (view box shrinks). No visible point -> hidden.
  canSee(o, e) {
    const dx = Math.abs(e.x - o.x), dy = Math.abs(e.y - o.y), p = CFG.proxSpot;
    if (dx * dx + dy * dy <= p * p) return true;
    if (dx > CFG.viewHalfW || dy > CFG.viewHalfH) return false;
    const tp = this.turretPos(o), fol = this.folNear(o, tp, e); let veiled = false;
    if (globalThis.TK_FLAGS && globalThis.TK_FLAGS.oldCamo && e.inBush) { const k = 1 - this.camoOf(e, o); if (dx > p + (CFG.viewHalfW - p) * k || dy > p + (CFG.viewHalfH - p) * k) return false; }
    const He = this.hullPts(e);
    for (const q of He) {
      if (!this.losClear(tp.x, tp.y, q.x, q.y)) continue;
      if (!fol.length || !this.folCross(fol, tp.x, tp.y, q.x, q.y)) return true;
      veiled = true;
    }
    // v54 (Logan): sight works both ways. Seen only from the turret, a tank whose hull corner poked past a building was spotted and
    // shot by a tank its own turret could not see. Now any sight line between a point of o (turret or hull) and a point of e
    // (hull or turret) counts for both of them - the same set of points on each side, so if e can see o, o can see e (camo aside)
    if (!veiled && !TKF_SIM.oneWaySight) {
      const Ho = this.hullPts(o).concat([tp]), Te = He.concat([this.turretPos(e)]); let x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
      for (const p of Ho.concat(Te)) { x0 = Math.min(x0, p.x); y0 = Math.min(y0, p.y); x1 = Math.max(x1, p.x); y1 = Math.max(y1, p.y); }
      const L = this.losNear(x0, y0, x1, y1);
      for (const a of Ho) for (const q of Te) {
        if (a === tp && q !== Te[Te.length - 1]) continue;   // turret to hull is the check above
        if (!this.losClearL(L, a.x, a.y, q.x, q.y)) continue;
        if (!fol.length || !this.folCross(fol, a.x, a.y, q.x, q.y)) return true;
        veiled = true;
      }
    }
    if (!veiled) return false;
    const k = 1 - this.camoOf(e, o);
    return dx <= p + (CFG.viewHalfW - p) * k && dy <= p + (CFG.viewHalfH - p) * k;
  }
  // kept for callers that only need 'is e behind/in foliage as seen from o'
  bushCover(e, o) { const tp = this.turretPos(o), fol = this.folNear(o, tp, e); if (!fol.length) return 0; for (const q of this.hullPts(e)) if (this.losClear(tp.x, tp.y, q.x, q.y) && !this.folCross(fol, tp.x, tp.y, q.x, q.y)) return 0; return 1; }
  updateSpotting() {
    for (const e of this.tanks) {
      if (!e.alive) continue;
      const T = 1 - e.team; let seen = false, by = null;
      for (const o of this.tanks) { if (!o.alive || o.team !== T) continue; if (this.canSee(o, e)) { seen = true; by = o; break; } }
      if (seen) {
        if (this.time - e.spot[T] > CFG.spotLinger) { by.stats.spots++; this.events.push({ k: 'spotted', t: e, by: by }); }
        e.spot[T] = this.time; e.known[T] = { x: e.x, y: e.y, t: this.time };
        if (e.spottedSince == null) e.spottedSince = this.time;
      } else if (this.time - e.spot[T] > 0.5) e.spottedSince = null;
    }
  }
  checkEnd() {
    const a0 = this.alive(0), a1 = this.alive(1);
    if (a0 === 0 || a1 === 0 || this.time >= CFG.matchTime) {
      this.over = true; this.endTime = this.time;
      this.result = a1 === 0 && a0 > 0 ? 'win' : a0 === 0 && a1 > 0 ? 'loss' : 'draw';
      this.events.push({ k: 'over', result: this.result });
    }
  }
  // v63 (Logan): wrecks can be pushed, easier or harder by weight and speed. Pushing, a tank moves a wreck at mp / (mp + wreckDrag * mw)
  // of its own speed (the wreck's tracks are locked); a ram at speed shoves it on - it slides, slowing by wreckFric - and a push off the
  // middle turns it. Wrecks hit buildings, walls, rivers, the edge and each other. One pushed onto a bridge sinks (v46: a crossing is
  // never plugged). The bots' path grid follows a moved wreck. Weights: whole tank in tonnes (data mass)
  massOf(t) { return t.d.mass || ({ light: 24, medium: 34, heavy: 55 })[t.d.cls] || 34; }
  slideWrecks(dt) {
    for (const t of this.tanks) { if (t.alive || t.sunk) continue; t._x0 = t.x; t._y0 = t.y; t._pin = null;
      const sp = Math.hypot(t.wvx || 0, t.wvy || 0); if (sp < 1e-3) { t.wvx = t.wvy = 0; continue; }
      t.x += t.wvx * dt; t.y += t.wvy * dt; const k = Math.max(0, sp - CFG.wreckFric * dt) / sp; t.wvx *= k; t.wvy *= k; }
  }
  // a wreck pushed back out of a wall / the edge: remember which way the wall faces, and it stops sliding into it
  pinWreck(t, px, py) { const L = Math.hypot(px, py) || 1, nx = px / L, ny = py / L, d = (t.wvx || 0) * nx + (t.wvy || 0) * ny; t._pin = [nx, ny]; if (d < 0) { t.wvx -= d * nx; t.wvy -= d * ny; } }
  // the push lands on wreck w's circle c from direction (dx, dy), moving it amt: turn it by the lever arm, and hand it the pusher's
  // speed along the push shared by weight (never slows it)
  shove(w, c, dx, dy, amt, by) {
    const rx = c.x - dx * c.r - w.x, ry = c.y - dy * c.r - w.y, I = (w.d.len * w.d.len + w.d.wid * w.d.wid) / 12;
    w.h += clamp((rx * dy - ry * dx) * amt / I, -0.05, 0.05) * 0.8;
    const vb = by.alive ? (by.vx || 0) * dx + (by.vy || 0) * dy : (by.wvx || 0) * dx + (by.wvy || 0) * dy, vw = (w.wvx || 0) * dx + (w.wvy || 0) * dy;
    const mb = this.massOf(by) * (by.alive ? 1 : CFG.wreckDrag), mw = this.massOf(w) * CFG.wreckDrag, v = vb * mb / (mb + mw);
    if (v > vw) { w.wvx = (w.wvx || 0) + (v - vw) * dx; w.wvy = (w.wvy || 0) + (v - vw) * dy; }
  }
  settleWrecks() {
    for (const t of this.tanks) { if (t.alive || t.sunk) continue; if (t.x !== t._x0 || t.y !== t._y0) t.shoved = true; if (!t.shoved) continue;
      if (TKF_SIM.oldSink && this.map.bridges.some(b => t.x > b.x0 && t.x < b.x1 && t.y > b.y0 && t.y < b.y1)) { t.sunk = true; t.sinkTime = this.time;   /* v67: oldSink only */ t.wvx = t.wvy = 0;
        if (t.navK) { const L = this.nav.wrecks || [], i = L.indexOf(t.navK); if (i >= 0) L.splice(i, 1); this.nav.rebuild(t.navK); t.navK = null; } continue; }
      const K = t.navK; if (!K || this.time - (t.navT || 0) < 0.3 || (Math.hypot(t.x - t.navX, t.y - t.navY) < 0.8 && Math.abs(angNorm(t.h - t.navH)) < 0.15)) continue;
      const o = { x0: K.x0, y0: K.y0, x1: K.x1, y1: K.y1 }; this.wreckBox(t, K); this.nav.rebuild({ x0: Math.min(o.x0, K.x0), y0: Math.min(o.y0, K.y0), x1: Math.max(o.x1, K.x1), y1: Math.max(o.y1, K.y1) }); }
  }
  // the path grid's box for a wreck (90% of its outline's bounding box), and where / when it was last set
  wreckBox(t, k) { const c = Math.abs(Math.cos(t.h)), sn = Math.abs(Math.sin(t.h)), ex = (t.d.len * c + t.d.wid * sn) / 2 * 0.9, ey = (t.d.len * sn + t.d.wid * c) / 2 * 0.9;
    k.x0 = t.x - ex; k.y0 = t.y - ey; k.x1 = t.x + ex; k.y1 = t.y + ey; t.navX = t.x; t.navY = t.y; t.navH = t.h; t.navT = this.time; return k; }
  resolveCollisions() {
    const m = this.map, tanks = this.tanks;
    for (let pass = 0; pass < 2; pass++) {
      for (const t of tanks) {
        if (!t.alive && (t.sunk || TKF_SIM.fixedWrecks)) continue;   // v63: wrecks hit buildings, walls, rivers and the edge too
        for (let ci = 0; ci < 2; ci++) {
          const q = this.circles(t)[ci];
          const push = (b) => {
            if (q.x < b.x0 - q.r || q.x > b.x1 + q.r || q.y < b.y0 - q.r || q.y > b.y1 + q.r) return;
            const cx = clamp(q.x, b.x0, b.x1), cy = clamp(q.y, b.y0, b.y1); let dx = q.x - cx, dy = q.y - cy; const d2 = dx * dx + dy * dy;
            if (d2 >= q.r * q.r) return;
            let px, py;
            if (d2 < 1e-8) { const l = q.x - b.x0, r = b.x1 - q.x, bo = q.y - b.y0, tp = b.y1 - q.y, mn = Math.min(l, r, bo, tp); px = mn === l ? -(l + q.r) : mn === r ? r + q.r : 0; py = mn === bo ? -(bo + q.r) : mn === tp ? tp + q.r : 0; }
            else { const d = Math.sqrt(d2); px = dx / d * (q.r - d); py = dy / d * (q.r - d); }
            t.x += px; t.y += py; q.x += px; q.y += py; if (!t.alive) this.pinWreck(t, px, py);
          };
          for (const b of m.solids) push(b);
          for (const b of m.water) push(b);   // v46: rivers stop tanks (shells and sight pass over them)
          for (const w of m.walls) if (w.alive) push(w);
          const bx = clamp(q.x, q.r, m.W - q.r) - q.x, by = clamp(q.y, q.r, m.H - q.r) - q.y; t.x += bx; t.y += by; if (!t.alive && (bx || by)) this.pinWreck(t, bx, by);
        }
      }
      for (let i = 0; i < tanks.length; i++) for (let j = i + 1; j < tanks.length; j++) {
        const a = tanks[i], b = tanks[j]; if (a.sunk || b.sunk || (!a.alive && !b.alive && TKF_SIM.fixedWrecks)) continue;
        if (Math.abs(a.x - b.x) > 8 || Math.abs(a.y - b.y) > 8) continue;
        const ca = this.circles(a), cb = this.circles(b);
        for (const p of ca) for (const q of cb) {
          const dx = p.x - q.x, dy = p.y - q.y, d = Math.hypot(dx, dy), min = p.r + q.r; if (d >= min || d < 1e-6) continue;
          const o = (min - d), nx = dx / d, ny = dy / d;
          let wa = !a.alive ? 0 : !b.alive ? 1 : 0.5;
          if (!TKF_SIM.fixedWrecks && !(a.alive && b.alive)) {   // v63: a wreck gives way by weight (its locked tracks count as wreckDrag x its weight) - not into a wall it is jammed against
            const ra = this.massOf(a) * (a.alive ? 1 : CFG.wreckDrag), rb = this.massOf(b) * (b.alive ? 1 : CFG.wreckDrag); wa = rb / (ra + rb);
            if (!a.alive && a._pin && nx * a._pin[0] + ny * a._pin[1] < -0.3) wa = 0; if (!b.alive && b._pin && -nx * b._pin[0] - ny * b._pin[1] < -0.3) wa = 1; }
          const wb = 1 - wa;
          a.x += nx * o * wa; a.y += ny * o * wa; b.x -= nx * o * wb; b.y -= ny * o * wb;
          if (!TKF_SIM.fixedWrecks) { if (!a.alive && wa > 0) this.shove(a, p, nx, ny, o * wa, b); if (!b.alive && wb > 0) this.shove(b, q, -nx, -ny, o * wb, a); }
        }
      }
    }
  }
  findCover(x, y, r, t) {
    let best = null, bd = 1e9;
    for (let i = 0; i < this.map.bushes.length; i++) {
      const b = this.map.bushes[i], d = Math.hypot(b.x - x, b.y - y); if ((b.r < 3 && !(globalThis.TK_FLAGS && globalThis.TK_FLAGS.anyBush)) || d > r || d >= bd) continue;
      const cl = this.claims.get(i); if (cl != null && cl !== t.id) continue;
      if (!this.nav.free(b.x, b.y)) continue; best = i; bd = d;
    }
    if (best != null) return { x: this.map.bushes[best].x, y: this.map.bushes[best].y, claim: best };
    // v9: no bush nearby -> hold tucked behind hard cover (sight lines toward the enemy side blocked), not in the open
    if (globalThis.TK_FLAGS && globalThis.TK_FLAGS.noFallback) return { x: x, y: y, claim: null };
    const ey = t.team === 0 ? 1 : -1; let bs = -1e9, bp = null;
    for (let k = 0; k < 20; k++) {
      const a = k * 2.399, rr = k ? Math.min(r, 3 + (k % 5) * 2.2) : 0, px = x + Math.cos(a) * rr, py = y + Math.sin(a) * rr;
      if (px < 4 || py < 4 || px > this.map.W - 4 || py > this.map.H - 4 || !this.nav.free(px, py)) continue;
      let hid = 0; for (const lx of [-14, -5, 5, 14]) if (!this.losClear(px, py, px + lx, py + ey * 26)) hid++;
      const sc = hid * 3 - rr * 0.25; if (sc > bs) { bs = sc; bp = { x: px, y: py }; }
    }
    if (bp && bs > 4) return { x: bp.x, y: bp.y, claim: null };
    return { x: x, y: y, claim: null };
  }
}

// ==== 06_ai.js ====
// ===== bot AI v11 =====
// Every bot rolls its OWN start-of-match goal (no team quotas, so each match spreads differently):
//   scout = sneak into a forward bush and spot, fall back when lit;  overwatch = hard cover looking over open ground;
//   flank = go wide (town west lane / east field edge) into the enemy half;  aggressive = push a random route to the centre;
//   wait = sit near spawn, then commit toward wherever enemies have been seen.
// Then the fight takes over (engage / shoot-and-scoot / retreat / pursuit / gunfire assist / late hunt) and a new
// random goal is rolled when the current one is finished or nothing has happened for a while.
// Spacing: no two teammates pick goals within 12 m of each other or the same route; bots steer around teammates.
// Coordinates are for the south team (home y < 90); the north team uses the mirror image.
const GOALS = {
  scout: { spots: [[54.5, 70.5], [80, 69.5], [108, 70.8], [80.5, 84.5]], cover: 'bush', hold: [15, 40] },
  overwatch: { spots: [[19.5, 72.5], [47.5, 70.5], [24.5, 75.6], [44, 80.4], [66.5, 34], [66.5, 87], [54.5, 60.5], [79, 58.5], [92, 45], [115, 45], [97, 55.5], [120.5, 55.5], [108.5, 27.5], [91.5, 72.5], [97.5, 72.5]], cover: 'hard', hold: [15, 40] },
  flank: { routes: [[[6, 30], [6, 62], [6, 78], [14, 104]], [[126, 30], [127, 50], [128, 70], [126, 102]]], cover: 'any', hold: [4, 10] },
  aggressive: { routes: [[[28, 30], [28, 60], [28, 82]], [[66, 30], [66, 60], [66, 84]], [[100, 30], [102, 52], [104, 82]], [[120, 30], [124, 52], [118, 80]], [[40, 30], [44, 56], [40, 80]]], cover: 'any', hold: [5, 12] },
  wait: { spots: [[14.5, 19.5], [95, 15.5], [45, 22], [108, 19], [28.5, 21]], cover: 'any', hold: [10, 35] },
};
// tank character nudges the odds (any bot can still roll any goal)
// v20: by class and mobility - heavies push and hold, fast mediums scout and flank, slow/accurate mediums overwatch
const GOAL_W = {
  fastMed: { scout: 1.6, flank: 1.5, overwatch: 0.7, aggressive: 1.0, wait: 0.8 },
  med: { scout: 1.0, flank: 1.0, overwatch: 1.3, aggressive: 1.1, wait: 0.9 },
  heavy: { scout: 0, flank: 0.6, overwatch: 1.3, aggressive: 1.6, wait: 1.0 },   // v22: bushes don't hide heavies -> no bush scouting
};
function goalStyle(d) { return d.cls === 'heavy' ? 'heavy' : d.cls === 'light' || d.wot.speed >= 54 ? 'fastMed' : 'med'; }
// v9 skill tiers. react = seconds to acquire a newly lit tank; snap = veteran reaction when the gun is already on it
// (pre-aimed at where it was last seen); memory = seconds the gun stays on a target's last seen spot; scoot = chance to
// back into cover right after firing.
const TKF = (typeof globalThis !== 'undefined' && globalThis.TK_FLAGS) || {};   // test-only switches
const TIERS = [
  { name: 'Rookie', react: [1.8, 2.5], skill: [0.5, 0.6], memory: 0, scoot: 0.6, seek: 0, aimErr: 0.9 },
  { name: 'Regular', react: [0.8, 1.2], reacq: [0.35, 0.55], skill: [0.7, 0.82], memory: 4, scoot: 0.8, seek: 0.5, aimAllow: 0.6, aimErr: 0.6 },
  { name: 'Veteran', react: [0.5, 0.7], snap: [0.25, 0.4], reacq: [0.15, 0.3], skill: [0.9, 1.0], memory: 12, scoot: 0.95, seek: 0.85, aimAllow: 0.9, aimErr: 0.2, antic: 1.0 },
];
// v48 (Logan): no more 'regular' brain - the easier crews run the VETERAN brain (same tactics: memory, seeking shots, reload
// anticipation, soft-spot aim) with a handicap: worse gunnery, slower reactions, and now and then a hesitation before the first
// shot. Tuned so a handicapped crew is as strong as the old regular (test/hand.mjs). Requested tier 1 -> this; tier 4 = old regular (tests).
// test/hand.mjs, identical 6v6 line-ups, 600 battles each, handicapped vs old regular: aimErr 0.6 -> 61.5%, these -> 49.6%, aimErr 1.0 -> 32.8%
const HAND = Object.assign({ aimErr: 0.8, react: [0.9, 1.3], snap: [0.6, 0.8], reacq: [0.45, 0.65], hes: [0.5, 0.5, 1.1] }, (typeof globalThis !== 'undefined' && globalThis.TK_HAND) || {});
TIERS[3] = Object.assign({}, TIERS[2], { name: 'Regular', hand: true }, HAND);
// v16: seek = chance per reload that a bot parked with no shot goes looking for one; reacq = reaction when the target is
// one it already knows about (just lost sight of it, or peeking out at it on purpose); aimAllow = how wide (m) the aim
// circle may be at the target's distance before it fires, so close shots go out unaimed and far ones get ~1 s of aiming.
// v17: aimErr = gunner error (m, per axis) on top of the gun's own dispersion - was ~1.4-2.4 m for every tier, which
// swamped the aim circle; antic = seconds of reload left when a veteran already starts moving to its next shot.
class Brain {
  constructor(g, t, lane, tier) {
    this.g = g; this.t = t; this.obj = null; this.chasing = null; this.huntSide = g.rng() < 0.5 ? 1 : -1;
    this.stage = 2; this.mode = 'move'; this.path = null; this.pathI = 0; this.goal = null; this.holdUntil = 0; this.thinkT = g.rng() * 0.15;
    this.target = null; this.reactAt = 0; this.aimSince = 0; this.lastShot = -99; this.ex = 0; this.ey = 0; this.errT = -9;
    this.stuckT = 0; this.unstickUntil = 0; this.unstickAngle = 0; this.repathAt = 0; this.claim = null;
    const tq = tier == null ? 1 : tier, hcap = tq === 1 && !TKF.oldRegular;   // v48: regulars = handicapped veterans
    this.tier = TIERS[hcap ? 3 : tq === 4 ? 1 : tq]; this.tierI = hcap ? 2 : tq === 4 ? 1 : tq; t.tier = hcap || tq === 4 ? 1 : this.tierI; this.skill = this.tier.skill[0] + g.rng() * (this.tier.skill[1] - this.tier.skill[0]); this.lastSeen = null; this.pursue = null; this.assist = null; this.angleOff = (25 + g.rng() * 20) * DEG; this.threat = null;
    this.aggr = 0.2 + g.rng() * 0.7; this.fails = 0; this.until = 0; this.peek = null; this.searchI = 0; this.spotCache = new Map();
    t.ctrl.revIn = 115; t.ctrl.revOut = 70; t.ctrl.turnRate = null; t.ctrl.drive = null; this.watch = this.enemySide(); this.watchT = 0;   // bots happily reverse to keep their front armour forward
    const sp = g.map.pois.map(p => ({ x: p.x, y: p.y }));
    for (const b of g.map.bushes) if (g.rng() < 0.5) sp.push({ x: b.x, y: b.y });                       // foliage where tanks hide
    for (const c of g.map.crush) if (c.k === 'tree' && g.rng() < 0.25) sp.push({ x: c.x, y: c.y });
    this.search = shuffle(sp, g.rng);
    // v46: each map brings its own goal points (spots / routes); cover and hold times come from GOALS
    this.G = g.map.goals ? Object.fromEntries(Object.keys(GOALS).map(k => [k, Object.assign({}, GOALS[k], g.map.goals[k] || {})])) : GOALS;
  }
  pt(p) { return { x: p[0], y: this.t.team === 0 ? p[1] : this.g.map.H - p[1] }; }
  back() { return this.t.team === 0 ? -1 : 1; }  // y direction toward own spawn
  enemySide() { return this.t.team === 0 ? Math.PI / 2 : -Math.PI / 2; }
  update(dt) { this.thinkT -= dt; if (this.thinkT <= 0) { this.thinkT = 0.12; this.think(); } this.control(dt); }
  setGoal(x, y, force) {
    if (!force && this.goal && Math.hypot(this.goal.x - x, this.goal.y - y) < 4 && this.path) return;
    this.goal = { x: x, y: y }; this.path = this.g.nav.findPath(this.t.x, this.t.y, x, y); this.pathI = 0; this.repathAt = this.g.time + 5;
  }
  releaseClaim() { if (this.claim != null) { this.g.claims.delete(this.claim); this.claim = null; } }
  // 0 = very passive, ~1.3 = all-in
  mood() {
    const g = this.g, t = g.time, al = g.alive(this.t.team), en = g.alive(1 - this.t.team);
    const ph = t < 40 ? -0.1 : t < 120 ? 0.15 : t < 180 ? 0.35 : t < 210 ? 0.8 : 1.2;   // v6: seeks contact sooner
    if (t > 210) this.defensive = false;
    let a = this.aggr + ph + (al - en) * 0.08; if (this.t.hp / this.t.maxHp < 0.35 && t < 210) a -= 0.4;
    return clamp(a, 0, 1.3);
  }
  // v11: roll this bot's own goal. Weighted by tank type, personality, match time, HP and recent intel; never a goal
  // within 12 m of a teammate's goal or a route a teammate is already on.
  pickObjective(prev) {
    const g = this.g, t = this.t, now = g.time, r = g.rng, W = GOAL_W[goalStyle(t.d)], a = this.aggr, hpF = t.hp / t.maxHp;
    const mates = g.tanks.filter(o => o !== t && o.alive && o.team === t.team && o.brain && o.brain.obj);
    const taken = q => mates.some(o => Math.hypot(o.brain.obj.spot.x - q.x, o.brain.obj.spot.y - q.y) < 12);
    const routeTaken = (k, i) => mates.some(o => o.brain.obj.type === k && o.brain.obj.ri === i);
    let intel = null; for (const e of g.tanks) { if (!e.alive || e.team === t.team) continue; const kn = e.known[t.team]; if (kn && now - kn.t < 15 && (!intel || kn.t > intel.t)) intel = kn; }
    // v34 (Logan): nobody sits at the back. No 'wait' goal, no overwatch spots in our rear half, and never a goal behind where we already are.
    const NG = !TKF.oldGoals, fy = t.team === 0 ? t.y : g.map.H - t.y;
    const w = { scout: W.scout, overwatch: W.overwatch, flank: 0.8 * W.flank * (0.6 + a), aggressive: W.aggressive * (0.4 + a * 1.6), wait: !NG && now < 20 ? 0.7 * W.wait * (1.6 - a) : 0 };
    if (prev === 'scout') w.scout *= 0.3;
    if (now > 120) { w.aggressive *= 2; w.flank *= 1.5; w.scout *= 0.5; }
    if (hpF < 0.5) { w.aggressive *= 0.3; w.flank *= 0.5; w.overwatch *= 1.6; }
    const opts = [];
    for (const k in w) {
      const G = this.G[k]; if (!(w[k] > 0)) continue;
      if (G.spots) G.spots.forEach((q, i) => { if (NG && (q[1] < 55 || q[1] < fy - 10)) return; const P = this.pt(q); if (!taken(P)) opts.push({ k: k, i: i, p: P, w: w[k] / G.spots.length }); });
      else G.routes.forEach((R, i) => { if (NG && R[R.length - 1][1] < fy - 10) return; const P = this.pt(R[R.length - 1]); if (!routeTaken(k, i) && !taken(P)) opts.push({ k: k, i: i, p: P, w: w[k] / G.routes.length, route: R.filter(q => !NG || q[1] > fy - 4) }); });
    }
    if (intel && prev === 'wait') for (const o of opts) o.w *= 1 + 3 * Math.exp(-Math.abs(o.p.x - intel.x) / 20);   // wait-and-see: commit toward the action
    let o = null;
    // v48 (Logan: small battles start too slow): two or fewer tanks a side and nobody knows where the enemy is - go and look in their half
    const small = !TKF.oldSmall && g.alive(t.team) <= 2 && g.alive(1 - t.team) <= 2;
    if (small && !intel && now > 12) { o = { k: 'aggressive', i: -1, p: this.nextProbe(), route: null }; }
    else if (opts.length) { let tot = 0; for (const q of opts) tot += q.w; let x = r() * tot; for (const q of opts) { x -= q.w; if (x <= 0) { o = q; break; } } o = o || opts[opts.length - 1]; }
    else if (NG) { const q = this.nextProbe(); o = { k: 'aggressive', i: -1, p: q, route: null }; this.pushes = (this.pushes || 0) + 1; }   // everything left is behind us: push on into their half
    else { const R = this.G.aggressive.routes, i = (r() * R.length) | 0; o = { k: 'aggressive', i: i, p: this.pt(R[i][R[i].length - 1]), route: R[i] }; }
    const pts = [];
    if (o.route) for (const q of o.route.slice(0, -1)) { const P = this.pt([q[0] + (r() - 0.5) * 5, q[1] + (r() - 0.5) * 5]), F = this.freeNear(P.x, P.y); if (F) pts.push(F); }
    const H = this.G[o.k].hold, hk = small ? 0.4 : 1;   // v48: small battles hold spots for less time
    this.obj = { type: o.k, ri: o.i, pts: pts, i: 0, spot: o.p, cover: this.G[o.k].cover, hold: (H[0] + r() * (H[1] - H[0])) * hk, arrived: false, departAt: now < 5 ? now + r() * (NG ? 2 : 6) : now, expire: now + 75, g: null };
    t.goalType = o.k;   // for tests / debug
  }
  // v34: where to look when nobody knows where the enemy is - the enemy's own likely positions (their forward bushes and cover
  // first, then deeper, then their spawn line), nearest lane first, skipping spots a teammate is already heading for
  nextProbe() {
    const g = this.g, t = this.t, H = g.map.H;
    if (!this.probe) { const pts = [], add = q => pts.push({ x: q[0], y: t.team === 0 ? H - q[1] : q[1], d: q[1] });
      for (const k of ['scout', 'overwatch']) for (const q of this.G[k].spots) add(q); for (const R of this.G.aggressive.routes.concat(this.G.flank.routes)) for (const q of R) add(q); for (const x of [14, 40, 66, 96, 120]) add([x, 14]);
      this.probe = pts.map(q => ({ x: q.x, y: q.y, s: -q.d + Math.abs(q.x - t.x) * 0.5 + g.rng() * 25 })).sort((a, b) => a.s - b.s); this.probeI = 0; }
    const P = this.probe; let s = P[this.probeI % P.length];
    for (let k = 0; k < P.length && (Math.hypot(s.x - t.x, s.y - t.y) < 8 || this.crowd(s.x, s.y, 12) > 0); k++) { this.probeI++; s = P[this.probeI % P.length]; }
    return this.freeNear(s.x, s.y) || { x: s.x, y: s.y };
  }
  // hard cover near (x, y) that still lets us see part of the ground toward the enemy (half the sight lines blocked)
  hardSpot(x, y, R) {
    const g = this.g, ey = -this.back(); let best = null, bs = -1e9;
    for (let k = 0; k < 24; k++) {
      const a = k * 2.399, rr = k ? Math.min(R, 2 + (k % 6) * 1.6) : 0, q = this.freeNear(x + Math.cos(a) * rr, y + Math.sin(a) * rr); if (!q) continue;
      let hid = 0; for (const lx of [-20, -8, 0, 8, 20]) if (!g.losClear(q.x, q.y, q.x + lx, q.y + ey * 30)) hid++;
      let sc = (hid >= 2 && hid <= 4 ? 8 : hid * 2) - rr * 0.3 - this.crowd(q.x, q.y, 9) * 6;
      for (const so of g.map.solids) if (boxDist(so, q.x, q.y) < 4) { sc += 2; break; }
      if (sc > bs) { bs = sc; best = q; }
    }
    return best || { x: x, y: y };
  }
  // a reachable point 'rmin..rmax' away, biased toward our own side, hidden from every threat
  antic() { return TKF.noAntic ? 0.3 : (this.tier.antic || 0.3); }
  // v16: should this bot go and look for a shot right now? (rolled once per reload)
  canSeek(now) {
    const t = this.t, T = this.tier; if (TKF.noSeek || !T.seek || t.reload > this.antic() || now < (this.seekCool || 0)) return false;
    const parked = this.mode === 'hold' || (this.mode === 'move' && (!this.path || this.pathI >= this.path.length));
    if (!parked || (this.obj && now < (this.obj.departAt || 0))) return false;
    const per = t.d.gun.reload * CFG.reloadScale, key = this.lastShot + Math.floor((now - Math.max(0, this.lastShot)) / per) * 1e-3;   // re-rolled every reload period
    if (this.seekKey !== key) { this.seekKey = key; this.seekOk = this.g.rng() < T.seek; }
    return this.seekOk;
  }
  // known enemies: lit for our team (a teammate may be the spotter) or seen by this bot within its memory
  knownEnemies() {
    const g = this.g, t = this.t, now = g.time, out = [];
    for (const e of g.tanks) if (e.alive && e.team !== t.team && g.visibleTo(t.team, e)) out.push({ e: e, x: e.x, y: e.y, lit: true });
    const ls = this.lastSeen; if (ls && ls.e.alive && now - ls.t < this.tier.memory && !out.some(o => o.e === ls.e)) out.push({ e: ls.e, x: ls.x, y: ls.y, lit: false });
    return out.filter(o => Math.hypot(o.x - t.x, o.y - t.y) < CFG.shellRange);
  }
  // nearby spot (<=15 m) with a line to at least 2 hull points of a known enemy; short moves and little exposure to
  // other known enemies preferred
  findShot() {
    const g = this.g, t = this.t, K = this.knownEnemies(); if (!K.length) return null;
    let best = null, bs = -1e9;
    for (const r of [3, 5, 7.5, 10, 12.5, 15]) for (let k = 0; k < 16; k++) {
      const a = k / 16 * Math.PI * 2 + r * 0.37, x = t.x + Math.cos(a) * r, y = t.y + Math.sin(a) * r;
      if (x < 4 || y < 4 || x > g.map.W - 4 || y > g.map.H - 4 || !g.nav.free(x, y)) continue;
      for (const o of K) {
        if (Math.abs(o.x - x) > CFG.viewHalfW - 2 || Math.abs(o.y - y) > CFG.viewHalfH - 2) continue;
        let n = 0; const pts = o.lit ? g.hullPts(o.e) : [{ x: o.x, y: o.y }];
        for (const q of pts) if (g.losClear(x, y, q.x, q.y)) n++;
        if (n < (o.lit ? 2 : 1)) continue;
        let exp = 0; for (const z of K) if (z !== o && z.lit && g.losClear(z.x, z.y, x, y)) exp++;
        const sc = -r * 1.0 - exp * 6 + Math.min(n, 4) * 0.3 + (o.lit ? 2 : 0) + (1 - o.e.hp / o.e.maxHp) * 3 - this.crowd(x, y, 6) * 4;
        if (sc > bs) { bs = sc; best = { x: x, y: y, d: r, e: o.e, ex: o.x, ey: o.y }; }
      }
    }
    return best;
  }
  expo(e) { const sp = this.aimSpot(e); return sp && sp.n != null && !TKF.oldFire ? clamp(sp.n / 12, 0.6, 1) : 1; }
  // v16: veterans/regulars fire once the aim circle at the target's distance is small enough (aimAllow metres)
  fireDisp(e) {
    const t = this.t, T = this.tier; if (TKF.oldFire || !T.aimAllow) return 1.35;
    const tp = this.g.turretPos(t), d = Math.max(1, Math.hypot(e.x - tp.x, e.y - tp.y)), r1 = t.d.gun.disp / 100 * CFG.dispScale;
    const sp = this.aimSpot(e), expo = sp && sp.n != null ? clamp(sp.n / 12, 0.6, 1) : 1;   // only a corner showing -> aim a bit tighter
    return clamp(T.aimAllow * expo / (d * r1), this.tierI >= 2 ? 1.2 : 1.35, 6);
  }
  hiddenSpot(threats, rmin, rmax) {
    const g = this.g, t = this.t, back = this.back() < 0 ? -Math.PI / 2 : Math.PI / 2; let best = null, bs = -1e9;
    for (let k = 0; k < 16; k++) {
      const a = back + (k / 15 - 0.5) * Math.PI * 1.7, r = rmin + (rmax - rmin) * (((k * 7) % 16) / 15);
      const x = t.x + Math.cos(a) * r, y = t.y + Math.sin(a) * r;
      if (x < 3 || y < 3 || x > g.map.W - 3 || y > g.map.H - 3 || !g.nav.free(x, y)) continue;
      let hidden = true; for (const e of threats) if (g.losClear(e.x, e.y, x, y)) { hidden = false; break; }
      const s = (hidden ? 10 : 0) + (t.d.cls !== 'heavy' && g.inBush(x, y) ? 3 : 0) - Math.abs(angNorm(a - back)) * 1.5 - r * 0.08 - this.crowd(x, y, 9) * 6;
      if (s > bs) { bs = s; best = { x: x, y: y, hidden: hidden }; }
    }
    return best;
  }
  // v11 spacing: how crowded a spot is by teammates (their position and where they are heading)
  crowd(x, y, R) {
    let n = 0; for (const o of this.g.tanks) { if (o === this.t || !o.alive || o.team !== this.t.team) continue; if (Math.hypot(o.x - x, o.y - y) < R) n++; const gl = o.brain && o.brain.goal; if (gl && Math.hypot(gl.x - x, gl.y - y) < R) n++; }
    return n;
  }
  startMove(mode, x, y, dur) { this.mode = mode; this.until = this.g.time + dur; this.releaseClaim(); this.setGoal(x, y, true); }
  think() {
    const g = this.g, t = this.t, now = g.time, tp = g.turretPos(t), A = this.mood(), hpF = t.hp / t.maxHp;
    this.chasing = null; const O0 = this.obj;
    let best = null, bestS = 1e9, chase = null, chaseD = 1e9; const threats = [];
    for (const e of g.tanks) {
      if (!e.alive || e.team === t.team || !g.visibleTo(t.team, e)) continue;
      const d = Math.hypot(e.x - t.x, e.y - t.y); if (d < 70) threats.push(e);
      if (d < CFG.shellRange && g.inViewBox(t, e) && this.aimSpot(e)) { const sc = d * (0.5 + e.hp / e.maxHp) * (g.losClear(tp.x, tp.y, e.x, e.y) ? 1 : 1.6); if (sc < bestS) { bestS = sc; best = e; } }   // behind crates: still a target (shoot through)
      else if (d < chaseD) { chaseD = d; chase = e; }
    }
    if (best !== this.target && best) {
      const T = this.tier, R = g.rng(), bear = Math.atan2(best.y - tp.y, best.x - tp.x), onGun = Math.abs(angNorm(t.tur - bear)) < 10 * DEG;
      const known = !TKF.noSeek && T.reacq && ((this.mode === 'peekshot' && this.pk && this.pk.e === best) || (this.lastSeen && this.lastSeen.e === best && now - this.lastSeen.t < T.memory));
      let rr = T.snap && onGun ? T.snap : T.react; if (known && T.reacq[1] < rr[1]) rr = T.reacq;
      this.reactAt = now + rr[0] + R * (rr[1] - rr[0]); this.aimSince = now; this.fails = 0;
      if (T.hes && g.rng() < T.hes[0]) this.reactAt += T.hes[1] + g.rng() * (T.hes[2] - T.hes[1]);   // v48 handicap: a hesitation before the first shot
      if (T.snap && onGun) { this.snapUntil = this.reactAt + 1; this.ex = this.ey = 0; this.errT = now; }   // pre-aimed: take the shot straight away
    }
    // remember where enemies were last seen (veterans keep the gun on that spot = pre-aimed at the corner they ducked behind)
    for (const e of g.tanks) { if (!e.alive || e.team === t.team || !g.visibleTo(t.team, e) || !g.inViewBox(t, e)) continue; if (!this.lastSeen || e === best || this.lastSeen.e === e || now - this.lastSeen.t > 1) this.lastSeen = { e: e, x: e.x, y: e.y, t: now }; }
    if (this.lastSeen && !this.lastSeen.e.alive) this.lastSeen = null;
    this.target = best || (this.mode === 'flank' ? this.target : null);
    const hitNow = t.lastHit && now - t.lastHit.t < 0.25;
    if (hitNow) this.threat = { a: Math.atan2(t.lastHit.y - t.y, t.lastHit.x - t.x), t: now, x: t.lastHit.x, y: t.lastHit.y };
    if (t.d.cls === 'light' && !TKF.noLight) { this.lightThink(threats, hpF); return; }   // v28: lights run their own brain
    const busy = this.mode === 'retreat' || this.mode === 'scoot' || this.mode === 'flank';
    // --- retreat: badly hurt, or outnumbered nearby, after taking a hit ---
    if (!busy && hitNow) {
      let nearA = 0; for (const o of g.tanks) if (o !== t && o.alive && o.team === t.team && Math.hypot(o.x - t.x, o.y - t.y) < 25) nearA++;
      const outnumbered = threats.length >= nearA + 2;
      if ((hpF < 0.4 && A < 1.0) || (outnumbered && A < 0.85)) {
        const ts = threats.length ? threats : [{ x: t.lastHit.x, y: t.lastHit.y }];
        const s = this.hiddenSpot(ts, 10, 20);
        if (s) { if (hpF < 0.35) this.defensive = true; this.obj = null; this.startMove('retreat', s.x, s.y, 7); return; }
      }
    }
    if (this.mode === 'retreat') { if (now < this.until && this.path && this.pathI < this.path.length) return; this.mode = 'hold'; this.holdUntil = now + 3 + (1 - Math.min(1, A)) * 7; this.goal = { x: t.x, y: t.y }; return; }
    if (this.mode === 'scoot') { if (t.reload > Math.max(0.4, this.antic()) && now < this.until) return; this.mode = 'move'; if (this.peek) this.setGoal(this.peek.x, this.peek.y, true); return; }
    if (this.mode === 'flank') { if (now < this.until && this.path && this.pathI < this.path.length) return; this.mode = 'move'; this.goal = null; }
    if (now - this.lastShot > 0.5) this.scootRolled = false;
    // v11 scout: sitting in its bush and now lit (and under pressure) -> fall back behind cover, then pick a new goal
    if (O0 && O0.type === 'scout' && O0.arrived && g.visibleTo(1 - t.team, t) && (threats.length >= 2 || hpF < 0.6 || hitNow)) {
      const s = this.hiddenSpot(threats.length ? threats : [{ x: t.x, y: t.y - this.back() * 30 }], 10, 20);
      if (s) { this.obj = null; this.lastGoal = 'scout'; this.startMove('retreat', s.x, s.y, 6); return; }
    }
    if (best) {
      // shoot-and-scoot: cautious bots duck out of sight while reloading, then peek back
      if (this.mode === 'engage' && now - this.lastShot < 0.4 && t.reload > 1.2 && (TKF.oldScoot ? g.rng() < (1 - Math.min(1, A)) * 0.85 : !this.scootRolled && (this.scootRolled = true) && g.rng() < this.tier.scoot * clamp(1.5 - A, 0.3, 1))) {
        const s = this.hiddenSpot(threats.length ? threats : [best], 5, 12);
        if (s && s.hidden) { this.peek = { x: t.x, y: t.y }; this.startMove('scoot', s.x, s.y, t.reload + 1.5); return; }
      }
      // v20: an aggressive medium facing a heavy it can't reliably pen from here circles to the heavy's side (right after
      // firing, or straight away if the pen chance is hopeless), keeping the gun on it and snap-firing on the move
      if (!TKF.noSideHunt && t.d.cls === 'medium' && best.d.cls === 'heavy' && hpF > 0.4 && now > (this.sideCool || 0) && (A > 0.55 || (this.obj && (this.obj.type === 'aggressive' || this.obj.type === 'flank')))) {
        const sp = this.aimSpot(best);
        if (sp && sp.p != null && sp.p < 0.5 && (t.reload > 0.5 || sp.p < 0.25)) {
          this.sideCool = now + 10; const d = Math.hypot(t.x - best.x, t.y - best.y), r = clamp(d * 0.8, 14, 28); let pt = null, pd = 1e9;
          for (const sd of [1, -1]) { const ang = best.h + sd * (90 + (g.rng() - 0.5) * 40) * DEG, q = this.freeNear(best.x + Math.cos(ang) * r, best.y + Math.sin(ang) * r); if (q) { const qd = Math.hypot(q.x - t.x, q.y - t.y); if (qd < pd) { pd = qd; pt = q; } } }
          if (pt) { this.sideHunts = (this.sideHunts || 0) + 1; this.startMove('flank', pt.x, pt.y, 3 + pd / Math.max(2, t.d.speed * CFG.speedScale)); return; }
        }
      }
      if (this.mode === 'engage' && now - Math.max(this.aimSince, this.lastShot) > 6) this.fails = 2;
      const bd = Math.hypot(t.x - best.x, t.y - best.y);
      if (this.fails >= 2 && bd < 18 && !TKF.oldCircle) this.fails = 0;   // v20: point blank - circling just makes two slow turrets chase each other; stay and shoot
      if (this.fails >= 2 && A > 0.35) {   // bounce fest: go round for a side shot
        this.fails = 0; const d = Math.hypot(t.x - best.x, t.y - best.y), a = Math.atan2(t.y - best.y, t.x - best.x) + (g.rng() < 0.5 ? 1 : -1) * (55 + g.rng() * 30) * DEG, r = clamp(d * 0.7, 15, 40);
        this.startMove('flank', clamp(best.x + Math.cos(a) * r, 4, g.map.W - 4), clamp(best.y + Math.sin(a) * r, 4, g.map.H - 4), 6); return;
      }
      this.mode = 'engage'; return;
    }
    if (this.mode === 'engage') { this.mode = 'move'; this.goal = null; }
    if (this.threat && now - this.threat.t < 0.25 && this.mode === 'hold') { this.mode = 'move'; this.goal = null; this.releaseClaim(); if (this.obj && this.obj.arrived) { this.lastGoal = this.obj.type; this.obj = null; } }   // shot by something unseen: move on
    // v16 look for a shot: parked + reloaded + an enemy we know about but can't hit from here -> move to a nearby spot
    // that has a line to it (gun already turned that way), shoot, then the usual scoot back into cover
    if (this.mode === 'peekshot') {
      const P = this.pk, arrived = !this.path || this.pathI >= this.path.length || Math.hypot(this.goal.x - t.x, this.goal.y - t.y) < 1.5;
      if (g.visibleTo(t.team, P.e)) { P.x = P.e.x; P.y = P.e.y; }
      if (arrived && !P.arrT) P.arrT = now + Math.max(0, t.reload);   // v17: arrived early (anticipating reload) -> the 2.5 s wait starts when loaded
      if (!P.e.alive || now > this.until || (P.arrT && now - P.arrT > 2.5)) { this.seekCool = now + 8; this.pk = null; this.mode = 'move'; this.goal = null; this.path = null; }   // nothing there: back to normal decisions
      else return;
    }
    if (this.canSeek(now)) {
      const sp = this.findShot();
      if (sp) { this.pk = { e: sp.e, x: sp.ex, y: sp.ey, home: { x: t.x, y: t.y }, arrT: 0 }; this.startMove('peekshot', sp.x, sp.y, sp.d / 3 + 4); if (this.path) return; this.pk = null; this.mode = 'hold'; }
      this.seekCool = now + 2;
    }
    // v20 corner ambush: a known enemy within 18 m but no shot for 8 s usually means two tanks chasing each other round the
    // same building. Half the time this bot stops and waits with its gun on the enemy's bearing instead (6-12 s).
    if (!TKF.noAmbush) {
      if (this.mode === 'hold' && now < (this.ambushUntil || 0)) return;
      if (this.ambushUntil && now >= this.ambushUntil) { this.ambushUntil = 0; this.closeSince = now; this.ambushRolled = false; if (this.mode === 'hold') { this.mode = 'move'; this.goal = null; } }
      let ce = null, cd = 18; for (const e of g.tanks) { if (!e.alive || e.team === t.team) continue; const kn = e.known[t.team]; if (!kn || now - kn.t > 6) continue; const d = Math.hypot(kn.x - t.x, kn.y - t.y); if (d < cd) { cd = d; ce = kn; } }
      if (!ce) this.closeSince = null; else if (this.closeSince == null) { this.closeSince = now; this.ambushRolled = false; }
      else if (now - this.closeSince > 8 && !this.ambushRolled) {
        this.ambushRolled = true;
        if (g.rng() < 0.5) { this.mode = 'hold'; this.ambushUntil = this.holdUntil = now + 6 + g.rng() * 6; this.goal = { x: t.x, y: t.y }; this.path = null; this.releaseClaim(); this.ambushA = Math.atan2(ce.y - t.y, ce.x - t.x); this.ambushes = (this.ambushes || 0) + 1; return; }
        this.closeSince = now;   // didn't wait: re-roll in another 8 s
      }
    }
    // v34: if nobody on our team has seen an enemy for a while, stop waiting and go and find them (sooner with fewer tanks:
    // 20 s for two tanks, 40 s for seven). Small battles used to take ~40 s to the first hit; holds are cut short too.
    let intelT = 0; for (const e of g.tanks) { if (!e.alive || e.team === t.team) continue; const kn = e.known[t.team]; if (kn && kn.t > intelT) intelT = kn.t; }
    const quiet = !TKF.oldGoals && now - intelT > 8 + 4 * g.alive(t.team); t.quiet = quiet;
    // small teams (4 or fewer left on our side) have nobody to wait for: any enemy the team knows about is everyone's business
    const small = !TKF.oldGoals && g.alive(t.team) <= 4;
    const en = g.alive(1 - t.team), hunt = en <= 1 || now > 150 || (A > 0.85 && now > 90) || quiet || (small && intelT > 0 && now - intelT < 40 && (hpF > 0.35 || en <= g.alive(t.team)));
    // v9 pursuit: go after a badly damaged enemy when we clearly have more HP and aren't outnumbered there
    let pr = this.pursuitTarget(hpF);
    if (pr) this.pursueOk = now; else if (this.pursue && this.pursue.e.alive && now - (this.pursueOk || 0) < 2 && this.pursue.e.known[t.team]) pr = this.pursue.e;   // sticky through brief knowledge blips
    if (pr) {
      const kn = pr.known[t.team], d = Math.hypot(kn.x - t.x, kn.y - t.y);
      if (!this.pursue || this.pursue.e !== pr) this.pursue = { e: pr, side: g.rng() < 0.5 ? 1 : -1, wp: null };
      const P = this.pursue; this.assist = null; this.mode = 'move'; this.releaseClaim();
      if (d > 22 && !P.direct) {   // approach from an angle, not head-on down the same line
        if (!P.wp) { const a = Math.atan2(t.y - kn.y, t.x - kn.x) + P.side * 50 * DEG; P.wp = this.freeNear(kn.x + Math.cos(a) * 16, kn.y + Math.sin(a) * 16); }
        if (P.wp && Math.hypot(P.wp.x - t.x, P.wp.y - t.y) > 5) { this.setGoal(P.wp.x, P.wp.y); return; }
        P.direct = true;
      }
      if (d < 5) kn.t = -99;
      this.setGoal(kn.x, kn.y); return;
    }
    this.pursue = null;
    // v9 gunfire: shots heard nearby pull up to 2 idle bots per fight, each coming in from a different side
    if (this.assistThink(now, hpF, A, threats)) return;
    // a spotted enemy we can't shoot from here: only pushers go after it, and at most 2 per enemy
    if (chase && (small ? hpF > 0.35 || en <= g.alive(t.team) : chaseD < 55 && A > 0.45 && (A > 0.8 || (O0 && (O0.type === 'aggressive' || O0.type === 'flank'))))) {
      let n = 0; for (const o of g.tanks) if (o !== t && o.alive && o.team === t.team && o.brain && o.brain.chasing === chase) n++;
      if (n < 2 || small) { this.chasing = chase; this.mode = 'move'; this.releaseClaim(); this.setGoal(chase.x, chase.y); return; }
    }
    if (hunt) {
      let k = null, kd = 1e9;
      for (const e of g.tanks) { if (!e.alive || e.team === t.team) continue; const kn = e.known[t.team]; if (!kn || now - kn.t > 40) continue; const d = Math.hypot(kn.x - t.x, kn.y - t.y); if (d < kd) { kd = d; k = kn; } }
      if (this.mode === 'hold' && now < this.holdUntil && !k) { if (quiet && this.holdUntil - now > 5) this.holdUntil = now + 2 + g.rng() * 3; return; }
      this.mode = 'move'; this.releaseClaim();
      if (k) { if (kd < 6) k.t = -99; if (kd > 14) { const a = Math.atan2(t.y - k.y, t.x - k.x) + this.huntSide * 40 * DEG, q = this.freeNear(k.x + Math.cos(a) * 10, k.y + Math.sin(a) * 10) || k; this.setGoal(q.x, q.y); } else this.setGoal(k.x, k.y); }   // hunters come in from different sides
      else if (!TKF.oldGoals && (this.probeI || 0) < 40) { if (!this.goal || !this.probeGoal || this.goal !== this.probeGoal || Math.hypot(this.goal.x - t.x, this.goal.y - t.y) < 6 || !this.path) { const s = this.nextProbe(); this.setGoal(s.x, s.y, true); this.probeGoal = this.goal; } }
      else { let s = this.search[this.searchI % this.search.length]; if (Math.hypot(s.x - t.x, s.y - t.y) < 8) { this.searchI++; s = this.search[this.searchI % this.search.length]; } this.setGoal(s.x, s.y); }
      return;
    }
    // ---- v11 goal: travel its route, take the spot, hold, then roll a new goal ----
    if (this.mode === 'hold') { if (now < this.holdUntil) return; if (this.obj && this.obj.arrived) { this.lastGoal = this.obj.type; this.obj = null; } this.goal = null; this.releaseClaim(); this.mode = 'move'; }
    if (this.obj && now > this.obj.expire && !this.obj.arrived) { this.lastGoal = this.obj.type; this.obj = null; this.goal = null; this.releaseClaim(); }
    if (!this.obj) this.pickObjective(this.lastGoal);
    const O = this.obj;
    if (now < O.departAt) { this.mode = 'hold'; this.holdUntil = O.departAt; this.goal = { x: t.x, y: t.y }; return; }
    if (!this.goal || this.goal !== O.g) {
      if (O.i < O.pts.length) { const q = O.pts[O.i]; this.releaseClaim(); this.setGoal(q.x, q.y, true); O.leg = 'wp'; }
      else {
        const S = O.spot; let c;
        if (O.cover === 'hard') c = { x: 0, y: 0, claim: null }, Object.assign(c, this.hardSpot(S.x, S.y, 6));
        else c = g.findCover(S.x, S.y, O.cover === 'bush' ? 5 : 8, t);
        this.releaseClaim(); if (c.claim != null) { this.claim = c.claim; g.claims.set(c.claim, t.id); }
        this.setGoal(c.x, c.y, true); O.leg = 'final';
      }
      O.g = this.goal;
    }
    const gd = Math.hypot(this.goal.x - t.x, this.goal.y - t.y), pathDone = !this.path || this.pathI >= this.path.length;
    if (O.leg === 'wp') { if (gd < 4 || (pathDone && gd < 8)) { O.i++; this.goal = null; } return; }
    if (this.claim != null ? gd < 0.8 || (pathDone && gd < 3.2) : gd < 3.2) {
      this.mode = 'hold'; O.arrived = true;
      this.holdUntil = now + O.hold * (1.4 - Math.min(1, A) * 0.6);
    }
  }
  // ===== v28 light tanks (Logan): never park. Opening = a wide edge route on the side fewer teammates are heading.
  // Then hunt: pick a known enemy (heavies, damaged and isolated ones first), get round to its rear arc and weave there at
  // ~19 m, snap-firing on the move. After each shot, or when its gun swings onto us, swing wide and come back in.
  // Hurt and hit, or 3+ enemies close: run (still moving) and pick again. No enemy known: patrol likely spots (spotting).
  lightThink(threats, hpF) {
    const g = this.g, t = this.t, now = g.time; let L = this.L;
    if (!L) {
      L = this.L = { phase: 'route', ri: 0, tgt: null, att: false, feintUntil: 0, stalkSince: null, outUntil: 0, evadeUntil: 0, pickAt: 0, seenH: {}, goal: null, direct: false, pathAt: 0, noDirect: 0, pp: null };
      let w = 0, east = 0;
      for (const o of g.tanks) { if (o === t || o.team !== t.team || !o.brain || !o.brain.obj) continue; const O = o.brain.obj, p = O.pts && O.pts.length ? O.pts[O.pts.length - 1] : O.spot; if (p) { if (p.x < g.map.W / 2) w++; else east++; } }
      const side = w === east ? (g.rng() < 0.5 ? 0 : 1) : w > east ? 1 : 0;
      L.route = this.G.flank.routes[side].filter(p => p[1] < 85).map(p => this.pt(p));   // our half of the edge route only - don't dive in alone
      t.ctrl.revIn = 999; t.ctrl.revOut = 999;   // never back up (only to get unstuck) - turn round at speed
    }
    this.mode = 'light'; this.releaseClaim(); this.obj = null;
    for (const e of g.tanks) if (e.alive && e.team !== t.team && g.visibleTo(t.team, e)) { L.seenH[e.id] = e.h; (L.seenTur || (L.seenTur = {}))[e.id] = e.tur; }
    const hitNow = t.lastHit && now - t.lastHit.t < 0.25;
    let close = 0, cx = 0, cy = 0; for (const e of threats) if (Math.hypot(e.x - t.x, e.y - t.y) < 30) { close++; cx += e.x; cy += e.y; }
    if (now > L.evadeUntil && ((hitNow && hpF < 0.4) || close >= 3)) {
      const fx = close ? cx / close : t.lastHit.x, fy = close ? cy / close : t.lastHit.y, a0 = Math.atan2(t.y - fy, t.x - fx);
      let q = null; const hs = this.hiddenSpot(close ? threats : [{ x: t.lastHit.x, y: t.lastHit.y }], 12, 28); if (hs && hs.hidden) q = { x: hs.x, y: hs.y };
      if (!q) for (const da of [0, 0.5, -0.5, 1, -1, 1.6, -1.6]) { q = this.freeNear(t.x + Math.cos(a0 + da) * 28, t.y + Math.sin(a0 + da) * 28); if (q && Math.hypot(q.x - t.x, q.y - t.y) > 12) break; q = null; }
      if (q) { L.circle = null; L.evadeUntil = now + 4 + g.rng() * 2; L.tgt = null; L.pickAt = L.evadeUntil; L.phase = 'hunt'; this.lightEvades = (this.lightEvades || 0) + 1; this.lightGo(q, true); return; }
    }
    if (now < L.evadeUntil) { L.circle = null; if (L.goal && Math.hypot(L.goal.x - t.x, L.goal.y - t.y) > 5) { this.lightGo(L.goal); return; } L.evadeUntil = 0; }
    const kn0 = L.tgt && L.tgt.known[t.team];
    if (now > L.pickAt || !L.tgt || !L.tgt.alive || !kn0 || now - kn0.t > 8) { const n = this.lightPick(hpF); if (n !== L.tgt) L.dirSet = false; L.tgt = n; L.pickAt = now + 1; }
    // opening: run our half of the edge route, then patrol that flank (moving, spotting) until the fight has started
    // (2+ shots by other tanks, or 35 s) - then go hunting. A close, isolated enemy on the way can still be jumped.
    if (L.phase === 'route' || L.phase === 'scout') {
      let shots = 0; for (const n of g.noise) if (Math.hypot(n.x - t.x, n.y - t.y) > 3) shots++;
      const kn = L.tgt && L.tgt.known[t.team], jump = kn && Math.hypot(kn.x - t.x, kn.y - t.y) < 30;
      // v43 experiment (Logan: lights shouldn't yolo), OFF by default - TK_FLAGS.patientLight turns it on: with a lot of tanks on the field,
      // stay out on the flank spotting until the fight thins out. Identical 6v6, light vs medium in the same slot (test/lightduel.mjs class,
      // 2,400 battles each): original 39.9%, all three rules 36.1%, shoot-and-scoot only 38.9%, lone-target only 39.8% - none helped
      const eA = g.alive(1 - t.team), big = TKF.patientLight && !TKF.noBigOpen && eA >= 5, lone = jump && this.lightLone(L.tgt) && (!big || L.tgt.hp / L.tgt.maxHp < 0.7 || L.tgt.d.cls === 'heavy');
      if (big ? (now > 55 || eA <= 3 || eA < g.alive(t.team) || lone) : (shots >= 2 || now > 35 || jump || (!TKF.oldGoals && g.alive(t.team) <= 4 && (now > 10 || kn)))) L.phase = 'hunt';   // v34: in a small battle the light goes looking straight away
      else if (L.phase === 'route') { while (L.ri < L.route.length && Math.hypot(L.route[L.ri].x - t.x, L.route[L.ri].y - t.y) < 7) L.ri++; if (L.ri < L.route.length) { this.lightGo(L.route[L.ri]); return; } L.phase = 'scout'; L.si = 0; }
      if (L.phase === 'scout') { const n = L.route.length, P = [L.route[n - 1], L.route[Math.max(0, n - 2)]], q = P[L.si % 2]; if (Math.hypot(q.x - t.x, q.y - t.y) < 7) L.si++; this.lightGo(P[L.si % 2]); return; }
    }
    const e = L.tgt;
    if (!e && hpF < 0.5) {   // hurt and nothing to finish off: fall back behind our own tanks and keep spotting from there
      let mx = 0, my = 0, n = 0; for (const o of g.tanks) if (o !== t && o.alive && o.team === t.team) { mx += o.x; my += o.y; n++; }
      const hx = n ? mx / n : t.x, hy = n ? my / n + this.back() * 15 : t.y + this.back() * 30;
      if (!L.pp || L.ppHurt !== true || Math.hypot(L.pp.x - t.x, L.pp.y - t.y) < 7) { const a2 = g.rng() * Math.PI * 2; L.pp = this.freeNear(hx + Math.cos(a2) * 12, hy + Math.sin(a2) * 12); L.ppHurt = true; }
      if (L.pp) this.lightGo(L.pp); return;
    }
    if (!e) { L.ppHurt = false;   // patrol: keep moving through likely spots so the team gets spotting
      if (!TKF.oldGoals && (this.probeI || 0) < 40) { if (!L.pp || L.ppHurt || Math.hypot(L.pp.x - t.x, L.pp.y - t.y) < 9) L.pp = this.nextProbe(); }   // v34: patrol where the enemy is likely to be, not our own half
      else if (!L.pp || Math.hypot(L.pp.x - t.x, L.pp.y - t.y) < 7) for (let k = 0; k < this.search.length; k++) { const s = this.search[(this.searchI++) % this.search.length]; if (Math.hypot(s.x - t.x, s.y - t.y) > 20) { L.pp = s; break; } }
      if (L.pp) this.lightGo(L.pp); return;
    }
    const vis = g.visibleTo(t.team, e), kn = e.known[t.team], ex = vis ? e.x : kn.x, ey = vis ? e.y : kn.y;
    const eh = vis ? e.h : L.seenH[e.id] != null ? L.seenH[e.id] : Math.atan2(t.y - ey, t.x - ex) + Math.PI;
    const d = Math.hypot(t.x - ex, t.y - ey), rel = angNorm(Math.atan2(t.y - ey, t.x - ex) - eh - Math.PI);   // rel 0 = right behind it
    if (!vis && d < 9) { kn.t = -99; L.tgt = null; L.pickAt = 0; return; }   // it's not where we last saw it
    // timing (as a WoT light player would): go in while the target is reloading (or its gun points well away) and no other
    // loaded enemy has a line on us; otherwise stalk just out of its sight, still moving. Waited 5 s -> feint in to bait a shot.
    const eLeft = e.d.gun.reload * CFG.reloadScale - (now - e.lastFire), eTur = vis ? e.tur : L.seenTur && L.seenTur[e.id] != null ? L.seenTur[e.id] : Math.atan2(t.y - ey, t.x - ex), gunOff = Math.abs(angNorm(eTur - Math.atan2(t.y - ey, t.x - ex)));   // out of sight: assume its gun is still where we last saw it
    let danger = 0;
    for (const o of g.tanks) { if (o === e || !o.alive || o.team === t.team) continue; const k = o.known[t.team]; if (!k || now - k.t > 6) continue; const vo = g.visibleTo(t.team, o), ox = vo ? o.x : k.x, oy = vo ? o.y : k.y;
      if (Math.hypot(ox - t.x, oy - t.y) > 50 || !g.losClear(ox, oy, t.x, t.y)) continue; if (o.d.gun.reload * CFG.reloadScale - (now - o.lastFire) < 0.8) danger++; }
    // v43: shoot and scoot - while our own gun reloads, pull back out of sight (unless we're circling a heavy that can't track us)
    const scoot = TKF.patientLight && !TKF.noScoot && t.reload > 0.6 && g.alive(1 - t.team) >= 3 && !(L.circle && L.circle.e === e && !danger);
    const safe = (eLeft > 1.2 || gunOff > 50 * DEG) && !danger && !scoot;
    // v67 (Logan: it kept changing direction): hold attack / stalk at least 1.5 s before switching (it flipped every ~4 s); a new
    // loaded threat still sends an attacking light back to stalking at once. TK_FLAGS.oldLightAim = v28-v66
    let want = safe || (now < L.feintUntil && !scoot);
    if (!TKF.oldLightAim && L.att != null && !!L.att !== want && (now - (L.attT || -9) < 1.5 || L.steadyTo) && !(L.att && danger)) want = !!L.att;
    if (want) { L.stalkSince = null; if (!L.att) { L.att = true; L.spotAt = 0; L.attT = now; } }
    else { if (L.att) { L.att = false; L.spotAt = 0; L.circle = null; L.attT = now; } if (L.stalkSince == null) L.stalkSince = now; if (now - L.stalkSince > 5 && !danger) { L.feintUntil = now + 2.5; L.stalkSince = null; this.lightFeints = (this.lightFeints || 0) + 1; } }
    if (TKF.forceCircle && vis && d < 40) L.att = true;   // test only (test/circle.mjs): a light that circles relentlessly, like a human player
    const att = L.att;
    // attacking, close, with a clear line: CIRCLE it (tight on heavies - their turret + hull can't keep up), shooting whenever loaded
    if (att && vis && d < 32 && e.d.cls === 'heavy' && g.losClear(t.x, t.y, e.x, e.y)) {
      if (!L.circle || L.circle.e !== e) { L.circle = { e: e, dir: rel > 0 ? -1 : 1, flipAt: 0 }; this.lightCircles = (this.lightCircles || 0) + 1; }
      L.circle.r = e.d.cls === 'heavy' ? 13 : 17; L.goal = null; return;
    }
    L.circle = null;
    // otherwise drive to a point around it: with a line to it when attacking, out of its (and others') sight when stalking
    if (!L.spot || (now > L.spotAt && !(L.steadyTo && !TKF.oldLightAim)) || Math.hypot(L.spot.x - t.x, L.spot.y - t.y) < 5) { L.spot = this.lightSpot(e, ex, ey, eh, d, hpF, !att); L.spotAt = now + (TKF.oldLightAim ? 0.4 : 1.2); }   /* v67: a new spot every 1.2 s, not 0.4 */
    if (L.spot) this.lightGo(L.spot); else { L.tgt = null; L.pickAt = now + 0.5; }
  }
  // candidate points around the target: line of fire to it (or the opposite while breaking off), few other known enemies
  // looking at the point, its rear arc, not too far to drive, and not where we already are (keep moving)
  lightSpot(e, ex, ey, eh, d, hpF, out) {
    const g = this.g, t = this.t, now = g.time, K = [];
    for (const o of g.tanks) { if (!o.alive || o.team === t.team || o === e) continue; const k = o.known[t.team]; if (k && now - k.t < 10) K.push(g.visibleTo(t.team, o) ? { x: o.x, y: o.y } : k); }
    const radii = d > 42 ? [30, 38] : out ? [26, 33, 40] : hpF < 0.4 ? [20, 26] : [14, 19, 25], tw = TKF.oldLightAim ? 0.1 : 0.25;
    let best = null, bs = 1e9;
    for (let i = -5; i <= 5; i++) {
      const rel = i * 22 * DEG, ang = eh + Math.PI + rel;
      for (const R of radii) {
        const p = this.freeNear(ex + Math.cos(ang) * R, ey + Math.sin(ang) * R); if (!p) continue;
        const mv = Math.hypot(p.x - t.x, p.y - t.y); if (mv < 6) continue;
        const los = g.losClear(p.x, p.y, ex, ey); let exp = 0; for (const k of K) if (Math.hypot(k.x - p.x, k.y - p.y) < 55 && g.losClear(k.x, k.y, p.x, p.y)) exp++;
        const turn = Math.abs(angNorm(Math.atan2(p.y - t.y, p.x - t.x) - t.h)) / DEG;   // keep rolling: prefer points ahead of the hull
        const s = (out ? (los ? 20 : 0) : (los ? 0 : 22)) + exp * (out || hpF < 0.4 ? 30 : 18) + Math.abs(rel) / DEG * 0.12 + mv * 0.25 + turn * tw;
        if (s < bs) { bs = s; best = p; }
      }
    }
    // v67: keep the spot it is already driving to unless a new one is clearly better (8 points), so it stops zig-zagging as the
    // target's hull swings; and v67 leans harder on points ahead of the hull (tw 0.25 a degree, v28-v66 0.1)
    const P0 = !TKF.oldLightAim && this.L && this.L.spot;
    if (P0 && best !== P0) { const mv = Math.hypot(P0.x - t.x, P0.y - t.y), rd = Math.hypot(P0.x - ex, P0.y - ey);
      if (mv >= 6 && rd > radii[0] - 5 && rd < radii[radii.length - 1] + 6) { const rel = angNorm(Math.atan2(P0.y - ey, P0.x - ex) - eh - Math.PI), los = g.losClear(P0.x, P0.y, ex, ey); let exp = 0; for (const k of K) if (Math.hypot(k.x - P0.x, k.y - P0.y) < 55 && g.losClear(k.x, k.y, P0.x, P0.y)) exp++;
        const turn = Math.abs(angNorm(Math.atan2(P0.y - t.y, P0.x - t.x) - t.h)) / DEG, s0 = (out ? (los ? 20 : 0) : (los ? 0 : 22)) + exp * (out || hpF < 0.4 ? 30 : 18) + Math.abs(rel) / DEG * 0.12 + mv * 0.25 + turn * tw;
        if (s0 - 8 < bs) best = P0; } }
    return best;
  }
  lightPick(hpF) {
    const g = this.g, t = this.t, now = g.time; let best = null, bs = 1e9;
    for (const e of g.tanks) {
      if (!e.alive || e.team === t.team) continue; const kn = e.known[t.team]; if (!kn || now - kn.t > 8) continue;
      if (hpF < 0.5 && e.hp / e.maxHp > 0.35) continue;   // hurt: only finish off badly damaged enemies
      if (TKF.patientLight && !TKF.noLone && g.alive(e.team) >= 4 && e.hp / e.maxHp > 0.3 && !this.lightLone(e, 1)) continue;   // v43: a crowded field - only go for enemies with at most one friend nearby
      const vis = g.visibleTo(t.team, e), x = vis ? e.x : kn.x, y = vis ? e.y : kn.y, d = Math.hypot(x - t.x, y - t.y);
      let near = 0; for (const o of g.tanks) if (o !== e && o.alive && o.team === e.team) { const k2 = o.known[t.team]; if (k2 && now - k2.t < 10 && Math.hypot(k2.x - x, k2.y - y) < 30) near++; }
      const onUs = vis && Math.abs(angNorm(e.tur - Math.atan2(t.y - e.y, t.x - e.x))) < 20 * DEG, busy = now - e.lastFire < 4 && !onUs;
      let mates = 0; for (const o of g.tanks) if (o !== t && o.alive && o.team === t.team && Math.hypot(o.x - x, o.y - y) < 45) mates++;   // already fighting our team?
      let s = d + Math.max(0, d - 50) * 1.5 + near * (hpF < 0.4 ? 34 : 16) - (e.d.cls === 'heavy' ? 12 : 0) - (1 - e.hp / e.maxHp) * 20 + (vis ? 0 : 8) - (e === this.L.tgt ? 10 : 0) + (e.d.cls === 'light' ? 40 : 0) + (onUs ? 15 : 0) - (busy ? 15 : 0) + (mates ? 0 : 12);
      if (s < bs) { bs = s; best = e; }
    }
    return best;
  }
  // v43: no more than 'allow' other known enemies within 30 m of e
  lightLone(e, allow) { const g = this.g, t = this.t, now = g.time, k = e && e.known[t.team]; if (!k) return false; let n = 0;
    for (const o of g.tanks) if (o !== e && o.alive && o.team === e.team) { const k2 = o.known[t.team]; if (k2 && now - k2.t < 10 && Math.hypot(k2.x - k.x, k2.y - k.y) < 30) n++; } return n <= (allow || 0); }
  lightGo(q, force) {
    const g = this.g, t = this.t, L = this.L, now = g.time; L.goal = q;
    L.direct = now > L.noDirect && g.nav.lineFree(t.x, t.y, q.x, q.y);
    if (!L.direct && (force || now > L.pathAt || !this.path || this.pathI >= this.path.length)) { this.setGoal(q.x, q.y, true); L.pathAt = now + 0.7; }
  }
  steerTo(c, x, y) {
    const t = this.t, dd = Math.hypot(x - t.x, y - t.y) || 1; let mx = (x - t.x) / dd, my = (y - t.y) / dd;
    for (const o of this.g.tanks) { if (o === t || !o.alive) continue; const dx = t.x - o.x, dy = t.y - o.y, d = Math.hypot(dx, dy); if (d > 8 || d < 0.01) continue; if (-(dx * mx + dy * my) / d < -0.3) continue; const k = (8 - d) / 8 * 1.5; mx += dx / d * k; my += dy / d * k; }
    c.moveAngle = Math.atan2(my, mx); c.throttle = 1;
  }
  lightFireDisp(e) { const t = this.t, tp = this.g.turretPos(t), d = Math.max(1, Math.hypot(e.x - tp.x, e.y - tp.y)), r1 = t.d.gun.disp / 100 * CFG.dispScale; return clamp(1.2 * this.expo(e) / (d * r1), 1.3, 9); }
  lightControl(dt, c) {
    const g = this.g, t = this.t, now = g.time, L = this.L; let moving = true;
    if (L.revBack && now > L.revBack) { L.revBack = 0; t.ctrl.revIn = 999; t.ctrl.revOut = 999; }   // unstuck: back to never reversing
    const C = L.circle;
    if (C && C.e.alive) {   // tangent steering round the target + pull toward radius r; blocked ahead -> reverse the circle
      const e = C.e, dx = t.x - e.x, dy = t.y - e.y, d = Math.hypot(dx, dy) || 1, ux = dx / d, uy = dy / d, k = clamp((d - C.r) / 6, -1, 1);
      let mx = -uy * C.dir - k * ux, my = ux * C.dir - k * uy; const ml = Math.hypot(mx, my) || 1; mx /= ml; my /= ml;
      const px = t.x + mx * 6, py = t.y + my * 6;
      if ((!g.nav.free(px, py) || !g.nav.lineFree(t.x, t.y, px, py)) && now > C.flipAt) { C.dir = -C.dir; C.flipAt = now + 1.2; this.lightFlips = (this.lightFlips || 0) + 1; }
      this.steerTo(c, t.x + mx * 8, t.y + my * 8);
    } else if (L.goal && L.direct) this.steerTo(c, L.goal.x, L.goal.y);
    else if (this.followPath(c)) c.throttle = Math.max(c.throttle, 0.8);
    else if (L.goal) this.steerTo(c, L.goal.x, L.goal.y);
    else moving = false;
    // fire on the move: loaded, gun on it, and the aim circle at that range is tight enough (ease off the throttle to steady it)
    const T = C && C.e.alive ? C.e : L.tgt; let e = null;
    if (T && T.alive && g.visibleTo(t.team, T) && g.inViewBox(t, T) && this.aimSpot(T)) e = T;
    else if (this.target && this.target.alive && g.visibleTo(t.team, this.target) && g.inViewBox(t, this.target)) e = this.target;
    if (e) {
      const aim = this.leadAim(e), off = Math.abs(angNorm(t.tur - aim)), thr = this.lightFireDisp(e); c.aimAngle = aim;
      if (t.reload < 0.4 && off < 15 * DEG && t.dispF > thr) c.throttle = Math.min(c.throttle, 0.55);
      // v67 (Logan: it kept turning, its aim never settled and it never fired): nearly loaded, target in sight with a clear line, gun
      // near it -> hold the hull straight and slow right down until the shot goes (from 1.5 s before it is loaded - at top speed it needs ~1.5 s to
      // brake - to 2 s after; then 1 s before the next try; no new spot or attack / stalk switch meanwhile). Not while
      // circling a heavy (that is meant to outturn it) or when the way ahead is blocked. TK_FLAGS.oldLightAim = v28-v66
      if (!TKF.oldLightAim && !(C && C.e.alive)) {
        if (!L.steadyTo && t.reload < 1.5 && off < 35 * DEG && now > (L.steadyNext || 0) && this.clearShot(e)) { L.steadyTo = now + Math.max(0, t.reload) + 2; L.steadyAt = now; L.steadyH = t.h; this.lightSteadies = (this.lightSteadies || 0) + 1; }
        if (L.steadyTo) { const ax = t.x + Math.cos(L.steadyH) * 5, ay = t.y + Math.sin(L.steadyH) * 5;
          if (now > L.steadyTo || this.lastShot >= L.steadyAt || !g.nav.free(ax, ay) || !this.clearShot(e)) { L.steadyTo = 0; L.steadyNext = now + 1; } else { c.moveAngle = L.steadyH; c.throttle = Math.min(c.throttle, 0.15); } }
      }
      const dd = Math.max(4, Math.hypot(e.x - t.x, e.y - t.y));
      // v67: loaded with it in sight for 1.5 s -> take a looser shot (aim circle up to 1.5x the usual limit) rather than wait on
      if (t.reload <= 0) { if (L.loadedAt == null) L.loadedAt = now; } else L.loadedAt = null;
      const thrF = !TKF.oldLightAim && L.loadedAt != null && now - L.loadedAt > 1.5 ? thr * 1.5 : thr;
      if (now >= this.reactAt && t.reload <= 0 && off < Math.asin(Math.min(1, 0.9 / dd)) && t.dispF < thrF && this.clearShot(e)) { c.fire = true; this.lastShot = now; this.aimSince = now; }   // gun within ~0.9 m of the aim point
    } else { const k = T && T.alive && T.known[t.team]; c.aimAngle = k ? Math.atan2(k.y - t.y, k.x - t.x) : this.idleAim(); if (L.steadyTo) { L.steadyTo = 0; L.steadyNext = now + 0.3; } L.loadedAt = null; }   /* v67: lost it - drop the steady run and the wait */
    if (moving) {
      const real = this.lastPos ? Math.hypot(t.x - this.lastPos.x, t.y - this.lastPos.y) / Math.max(dt, 1e-3) : 9; this.lastPos = { x: t.x, y: t.y };
      if (real < 0.6) this.stuckT += dt; else this.stuckT = Math.max(0, this.stuckT - dt);
      if (this.stuckT > 1.2) { this.stuckT = 0; this.unstickUntil = now + 0.7 + g.rng() * 0.5; this.unstickAngle = t.h + Math.PI + (g.rng() - 0.5) * 1.4; L.pathAt = 0; L.noDirect = now + 3; L.spotAt = 0; t.ctrl.revIn = 115; t.ctrl.revOut = 70; L.revBack = this.unstickUntil; this.lightStuck = (this.lightStuck || 0) + 1; }
    } else { this.lastPos = null; c.moveAngle = t.h; c.throttle = 0.5; }
  }
  pursuitTarget(hpF) {
    const g = this.g, t = this.t, now = g.time; if (hpF < 0.35 || TKF.noPursue) return null;
    let best = null, bd = 1e9;
    for (const e of g.tanks) {
      if (!e.alive || e.team === t.team) continue; const kn = e.known[t.team]; if (!kn || now - kn.t > 12) continue;
      if (e.hp / e.maxHp > 0.5 || t.hp < e.hp * 1.25 + 20) continue;
      const d = Math.hypot(kn.x - t.x, kn.y - t.y); if (d > 85 || d >= bd) continue;
      let others = 0, mates = 0;
      for (const o of g.tanks) { if (!o.alive || o === e || o === t) continue; if (o.team !== t.team) { const k2 = o.known[t.team]; if (k2 && now - k2.t < 10 && Math.hypot(k2.x - kn.x, k2.y - kn.y) < 25) others++; } else if (Math.hypot(o.x - t.x, o.y - t.y) < 30) mates++; }
      if (others > mates) continue;
      best = e; bd = d;
    }
    return best;
  }
  freeNear(x, y) {
    const g = this.g; x = clamp(x, 4, g.map.W - 4); y = clamp(y, 4, g.map.H - 4); if (g.nav.free(x, y)) return { x: x, y: y };
    for (let r = 2; r <= 10; r += 2) for (let k = 0; k < 8; k++) { const a = k * Math.PI / 4, px = x + Math.cos(a) * r, py = y + Math.sin(a) * r; if (px > 3 && py > 3 && px < g.map.W - 3 && py < g.map.H - 3 && g.nav.free(px, py)) return { x: px, y: py }; }
    return null;
  }
  // near the approach point, prefer a spot in a bush or tucked against hard cover, hidden from the fight
  coverNear(x, y, F) {
    const g = this.g; let best = null, bs = -1e9;
    for (let k = 0; k < 13; k++) {
      const a = k * 2.4, r = k ? 2 + (k % 3) * 2.5 : 0, q = this.freeNear(x + Math.cos(a) * r, y + Math.sin(a) * r); if (!q) continue;
      let sc = -r * 0.3 + (this.t.d.cls !== 'heavy' && g.inBush(q.x, q.y) ? 3 : 0) + (g.losClear(F.x, F.y, q.x, q.y) ? 0 : 2) - this.crowd(q.x, q.y, 9) * 4;
      for (const s of g.map.solids) if (boxDist(s, q.x, q.y) < 4.5) { sc += 1.5; break; }
      if (sc > bs) { bs = sc; best = q; }
    }
    return best;
  }
  assistThink(now, hpF, A, threats) {
    const g = this.g, t = this.t;
    if (this.assist && (now > this.assist.until || hpF < 0.3)) this.assist = null;
    if (!this.assist) {
      if (TKF.noAssist) return false;
      if (hpF < 0.4 || A < 0.1 || threats.length || this.mode === 'retreat') return false;
      let n = null; for (const q of g.noise) { if (now - q.t > 3) continue; const d = Math.hypot(q.x - t.x, q.y - t.y); if (d < 15 || d > 60) continue; if (!n || q.t > n.t) n = q; }
      if (!n) return false;
      const F = { x: n.x + (g.rng() - 0.5) * 8, y: n.y + (g.rng() - 0.5) * 8 };
      let cnt = 0, takenSide = 0;
      for (const o of g.tanks) { if (o === t || !o.alive || o.team !== t.team || !o.brain || !o.brain.assist) continue; const as = o.brain.assist; if (now < as.until && Math.hypot(as.fx - F.x, as.fy - F.y) < 25) { cnt++; takenSide = as.side; } }
      if (cnt >= 2) return false;
      const side = takenSide ? -takenSide : (g.rng() < 0.5 ? 1 : -1), a = Math.atan2(t.y - F.y, t.x - F.x) + side * (25 + g.rng() * 20) * DEG, r = 22 + g.rng() * 6;
      const P = this.coverNear(F.x + Math.cos(a) * r, F.y + Math.sin(a) * r, F); if (!P) return false;
      this.assist = { fx: F.x, fy: F.y, side: side, p: P, stage: 0, until: now + 16 };
      this.mode = 'move'; this.releaseClaim(); this.setGoal(P.x, P.y, true); return true;
    }
    const as = this.assist;
    if (this.mode === 'hold' && now < this.holdUntil) return true;
    if (as.stage === 0) {
      if (Math.hypot(as.p.x - t.x, as.p.y - t.y) < 3.5 || (!this.path || this.pathI >= this.path.length)) { as.stage = 1; this.mode = 'hold'; this.holdUntil = now + 1.5 + g.rng() * 2; this.goal = { x: t.x, y: t.y }; return true; }
      this.mode = 'move'; this.setGoal(as.p.x, as.p.y); return true;
    }
    if (as.stage === 1) {   // peeked from cover: creep in closer on the same side
      const a = Math.atan2(as.p.y - as.fy, as.p.x - as.fx), q = this.coverNear(as.fx + Math.cos(a) * 12, as.fy + Math.sin(a) * 12, { x: as.fx, y: as.fy });
      if (!q) { this.assist = null; return false; }
      as.stage = 2; as.p = q; this.mode = 'move'; this.setGoal(q.x, q.y, true); return true;
    }
    if (Math.hypot(as.p.x - t.x, as.p.y - t.y) < 3.5 || (!this.path || this.pathI >= this.path.length)) { this.assist = null; this.mode = 'hold'; this.holdUntil = now + 2 + g.rng() * 3; this.goal = { x: t.x, y: t.y }; return true; }
    this.mode = 'move'; this.setGoal(as.p.x, as.p.y); return true;
  }
  // v4: no pre-aiming at unseen tanks. Moving: gun along the direction of travel. Holding: watch a sector toward
  // the enemy side (re-picked every few seconds). Just shot at: look toward where it came from.
  idleAim() {
    const g = this.g, t = this.t, now = g.time;
    if (this.threat && now - this.threat.t < 4) return this.threat.a;
    if (this.mode === 'hold' && now < (this.ambushUntil || 0)) return this.ambushA;   // v20: gun on the corner the enemy will come round
    if (this.mode === 'peekshot' && this.pk) { const tp = g.turretPos(t), gx = this.goal ? this.goal.x : tp.x, gy = this.goal ? this.goal.y : tp.y; return Math.atan2(this.pk.y - gy, this.pk.x - gx); }   // v16: gun already on where the target will appear
    const ls = this.lastSeen; if (ls && this.tier.memory && !TKF.noMemory && now - ls.t < this.tier.memory) { const tp = g.turretPos(t); return Math.atan2(ls.y - tp.y, ls.x - tp.x); }   // v9: gun stays on where it was last seen
    if (Math.abs(t.v) > 1) return t.h + (t.v < 0 ? Math.PI : 0);
    if (now > this.watchT) { this.watchT = now + 3 + g.rng() * 4; this.watch = this.enemySide() + (g.rng() - 0.5) * 100 * DEG; }
    return this.watch;
  }
  // v13 aim point by skill tier: regulars and veterans always pick the softest exposed spot on the hull (same search as
  // the player's auto-aim); rookies aim centre mass and so need the centre of the hull in view. Spot is kept in hull-local fractions so it follows the target; re-picked every 0.3 s.
  usesSoft(e) {
    if (TKF.centreAim) return false; return this.tierI >= 1;   // v13: regulars + veterans always, rookies never
  }
  aimSpot(e) {
    const g = this.g, now = g.time, c = this.spotCache.get(e.id); if (c && now - c.t < 0.3) return c.s;
    const tp = g.turretPos(this.t); let sp = null;
    if (this.usesSoft(e)) { const q = g.softSpot(this.t, e); if (q) sp = { fx: q.fx, fy: q.fy, n: q.nVis, p: q.p }; }
    else if (g.losSolid(tp.x, tp.y, e.x, e.y)) { sp = { fx: 0, fy: 0 }; if (!this.clearShot0(e)) sp = null; }   // v20: not through a wreck either
    this.spotCache.set(e.id, { t: now, s: sp }); return sp;
  }
  clearShot0(e) { const g = this.g, tp = g.turretPos(this.t); return !g.wreckBlocks(tp.x, tp.y, e.x, e.y, this.t, e); }
  spotXY(e, sp) { const c = Math.cos(e.h), sn = Math.sin(e.h), hl = e.d.len / 2, hw = e.d.wid / 2; return { x: e.x + c * hl * sp.fx - sn * hw * sp.fy, y: e.y + sn * hl * sp.fx + c * hw * sp.fy }; }
  clearShot(e) {
    const g = this.g, t = this.t, tp = g.turretPos(t), sp = this.aimSpot(e); if (!sp) return false;
    const P = this.spotXY(e, sp); if (!g.losSolid(tp.x, tp.y, P.x, P.y)) return false;
    const d = Math.hypot(P.x - tp.x, P.y - tp.y);
    if (g.wreckBlocks(tp.x, tp.y, P.x, P.y, t, e)) return false;   // v20: full wreck outline
    return true;
  }
  leadAim(e) {
    const g = this.g, t = this.t, tp = g.turretPos(t), now = g.time, P = this.spotXY(e, this.aimSpot(e) || { fx: 0, fy: 0 }), d = Math.hypot(P.x - tp.x, P.y - tp.y);
    if (now - this.errT > 1.2) { this.errT = now; const s = TKF.oldAimErr || this.tier.aimErr == null ? (1.6 - this.skill) * 2.2 : this.tier.aimErr * (1.6 - this.skill) / (1.6 - (this.tier.skill[0] + this.tier.skill[1]) / 2); this.ex = randn(g.rng) * s; this.ey = randn(g.rng) * s; }
    const tt = d / (t.d.gun.shellV * CFG.shellSpeedScale);
    return Math.atan2(P.y + e.vy * tt * this.skill + this.ey - tp.y, P.x + e.vx * tt * this.skill + this.ex - tp.x);
  }
  followPath(c) {
    const t = this.t;
    if (!this.path || this.pathI >= this.path.length) return false;
    let p = this.path[this.pathI];
    while (this.pathI < this.path.length - 1 && Math.hypot(p.x - t.x, p.y - t.y) < 3) { this.pathI++; p = this.path[this.pathI]; }
    const last = this.pathI === this.path.length - 1, dd = Math.hypot(p.x - t.x, p.y - t.y);
    const fin = this.claim != null && this.mode === 'move' ? 0.5 : 2;   // v9: park right in the middle of a bush clump
    if (last && dd < fin) { this.pathI++; return false; }
    let mx = (p.x - t.x) / (dd || 1), my = (p.y - t.y) / (dd || 1), slow = 1;
    for (const o of this.g.tanks) {   // v11: steer around teammates in the way instead of shoving through them
      if (o === t || !o.alive || o.team !== t.team) continue; const dx = t.x - o.x, dy = t.y - o.y, d = Math.hypot(dx, dy);
      if (d > 10 || d < 0.01) continue; const ahead = -(dx * mx + dy * my) / d; if (ahead < -0.3) continue; const k = (10 - d) / 10 * 2; mx += dx / d * k; my += dy / d * k; if (ahead > 0.6 && d < 10 && o.id < t.id) slow = Math.min(slow, 0.4);
    }
    c.moveAngle = Math.atan2(my, mx); c.throttle = (last && dd < 8 ? (fin < 1 && dd < 3 ? 0.3 : 0.55) : 1) * slow; return true;
  }
  // v11: parked right next to a teammate -> ease a few metres apart (sideways from the enemy if possible)
  makeRoom(c) {
    const t = this.t; let o = null, od = 6.5;
    for (const q of this.g.tanks) { if (q === t || !q.alive || q.team !== t.team) continue; const d = Math.hypot(q.x - t.x, q.y - t.y); if (d < od) { od = d; o = q; } }
    if (!o || (o.id > t.id && o.brain && o.brain.mode !== 'hold' && o.brain.mode !== 'engage')) return;   // let the moving one do it
    const a = Math.atan2(t.y - o.y, t.x - o.x), q = this.freeNear(t.x + Math.cos(a) * 4, t.y + Math.sin(a) * 4); if (!q) return;
    c.moveAngle = Math.atan2(q.y - t.y, q.x - t.x); c.throttle = 0.45;
  }
  // v44 (Logan: a light could circle the last heavy forever). A heavy with a light within 25 m stops, swings its hull with the turret
  // (turret speed + hull speed) and snap-fires the moment the gun line crosses the light with a decent pen chance - like the
  // player's auto-aim - instead of waiting for a settled aim it never gets. Only heavies, only against lights. TK_FLAGS.noHeavyCounter = off
  heavyVsLight(e, aim, c) {
    const g = this.g, t = this.t; if (TKF.noHeavyCounter || t.d.cls !== 'heavy' || e.d.cls !== 'light' || !g.visibleTo(t.team, e) || Math.hypot(e.x - t.x, e.y - t.y) > 25) return false;
    c.throttle = 0; c.aimAngle = aim; c.holdHeading = aim;
    if (t.reload <= 0 && g.time >= this.reactAt) { const tr = g.aimTrace(t, t.team); if (tr.tank === e && tr.p > 0.3) { c.fire = true; this.lastShot = g.time; this.aimSince = g.time; } }
    return true;
  }
  control(dt) {
    const g = this.g, t = this.t, c = t.ctrl, now = g.time;
    c.fire = false; c.holdHeading = null; c.aimRate = 1; c.throttle = 0;
    // v48 (Logan: bots reversing around near spawn doing nothing): only back up to a destination when an enemy is known nearby,
    // the destination is a few metres away, or on purpose (retreat, scoot, unstick). Otherwise turn round and drive forward -
    // before, 'move' drove long distances in reverse whenever the goal was > 115 deg off the nose (43% of 1v1 search time)
    if (!this.L && !TKF.oldReverse) { let near = this.mode === 'retreat' || this.mode === 'scoot' || now < this.unstickUntil;
      if (!near && this.goal && Math.hypot(this.goal.x - t.x, this.goal.y - t.y) < 14) near = true;
      if (!near) for (const e of g.tanks) { if (!e.alive || e.team === t.team) continue; const k = e.known[t.team]; if (k && now - k.t < 12 && Math.hypot(k.x - t.x, k.y - t.y) < 70) { near = true; break; } }
      if (near) { c.revIn = 115; c.revOut = 70; } else { c.revIn = 999; c.revOut = 999; } }   // 999/999: stop reversing at once and turn round
    if (now < this.unstickUntil) { c.moveAngle = this.unstickAngle; c.throttle = 1; c.aimAngle = this.idleAim(); return; }
    if (this.L && this.mode === 'light') { this.lightControl(dt, c); return; }
    if (this.mode === 'engage' && this.target && this.target.alive) {
      const e = this.target, b = Math.atan2(e.y - t.y, e.x - t.x), a1 = b + this.angleOff, a2 = b - this.angleOff;
      // v16: regulars/veterans with a loaded gun take the shot first and angle the hull while reloading (swinging the
      // hull blooms the aim and drags the turret off target)
      if (!(this.tierI >= 1 && t.reload <= this.antic() && !TKF.noSeek)) c.holdHeading = Math.abs(angNorm(a1 - t.h)) < Math.abs(angNorm(a2 - t.h)) ? a1 : a2;
      const aim = this.leadAim(e); c.aimAngle = aim;
      if (!TKF.oldCircle && Math.abs(angNorm(t.tur - aim)) > 12 * DEG) c.holdHeading = aim;   // v20: turret lagging (slow heavy turrets, close targets) -> swing the hull to help it
      if (this.heavyVsLight(e, aim, c)) { this.makeRoom(c); return; }
      if (now >= this.reactAt && t.reload <= 0 && Math.abs(angNorm(t.tur - aim)) < 1.5 * DEG && (t.dispF < Math.max(now < (this.snapUntil || 0) ? 1.9 * this.expo(e) : 0, this.fireDisp(e)) || now - this.aimSince > 2.6) && this.clearShot(e)) { c.fire = true; this.aimSince = now; this.lastShot = now; }
      this.makeRoom(c);
      return;
    }
    const moving = this.mode !== 'hold' && this.followPath(c); if (!moving) this.lastPos = null;
    // while moving (flank / scoot / retreat / travel) keep the gun on a target if there is one and take snap shots
    const e = this.target && this.target.alive && g.visibleTo(t.team, this.target) ? this.target : null;
    if (e && this.heavyVsLight(e, this.leadAim(e), c)) return;
    if (e) { c.aimAngle = this.leadAim(e); if (t.reload <= 0 && g.inViewBox(t, e) && Math.abs(angNorm(t.tur - c.aimAngle)) < 1.5 * DEG && t.dispF < 2.5 && this.clearShot(e)) { c.fire = true; this.lastShot = now; } }
    else c.aimAngle = this.idleAim();
    if (!moving) { c.throttle = 0; c.holdHeading = this.threat && now - this.threat.t < 8 ? this.threat.a : this.enemySide(); this.makeRoom(c); }
    if (moving) {
      // v16: judge 'stuck' by how far the tank actually moved - pressed against an obstacle its speed still reads high
      const real = this.lastPos ? Math.hypot(t.x - this.lastPos.x, t.y - this.lastPos.y) / Math.max(dt, 1e-3) : 9; this.lastPos = { x: t.x, y: t.y };
      if ((TKF.oldStuck ? Math.abs(t.v) : real) < 0.6) this.stuckT += dt; else this.stuckT = Math.max(0, this.stuckT - dt);
      if (this.stuckT > 1.4) { this.stuckT = 0; this.unstickUntil = now + 0.8 + g.rng() * 0.6; this.unstickAngle = t.h + Math.PI + (g.rng() - 0.5) * 1.4; this.repathAt = this.unstickUntil + 0.05; if (this.mode !== 'move') this.until = 0; }
      if (now > this.repathAt && this.goal) this.setGoal(this.goal.x, this.goal.y, true);
    } else if (this.mode === 'move' && this.goal && Math.hypot(this.goal.x - t.x, this.goal.y - t.y) > 3.2 && now > this.repathAt) this.setGoal(this.goal.x, this.goal.y, true);
  }
}

// ==== 07_render.js ====
// ===== Three.js renderer: tilted toy-box camera, low-poly tanks =====
const PAL = { ally: [0x3f74b0, 0x3d8aa8, 0x5468b0], enemy: [0xc0503a, 0xb0643c, 0xb84a5a], player: 0x2bb3e8 };
class Renderer {
  constructor(canvas) {
    this.canvas = canvas;
    const gl = this.gl = new THREE.WebGLRenderer({ canvas: canvas, antialias: true, powerPreference: 'high-performance' });
    gl.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    gl.shadowMap.enabled = true; gl.shadowMap.type = THREE.PCFShadowMap;
    this.camera = new THREE.PerspectiveCamera(30, 1, 20, 900);
    this.look = { x: 120, y: 30 }; this.mats = new Map(); this.v3 = new THREE.Vector3();
    this.resize();
  }
  setSaver(on) { this.saver = on; this.gl.setPixelRatio(Math.min(window.devicePixelRatio || 1, on ? 1.5 : 2)); this.lowered = false; this.resize(); }
  resize() { this.shFit = null; const w = window.innerWidth, h = window.innerHeight; this.gl.setSize(w, h); this.camera.aspect = w / h; this.camera.updateProjectionMatrix(); this.w = w; this.h = h; }
  mat(col, opts) { const k = col + (opts ? JSON.stringify(opts) : ''); let m = this.mats.get(k); if (!m) { m = new THREE.MeshLambertMaterial(Object.assign({ color: col }, opts || {})); this.mats.set(k, m); } return m; }
  dispose() {
    if (!this.scene) return; const cached = new Set(this.mats.values());
    this.scene.traverse(o => { if (o.geometry) o.geometry.dispose(); if (o.material) { const ms = Array.isArray(o.material) ? o.material : [o.material]; for (const m of ms) if (!cached.has(m)) { if (m.map) m.map.dispose(); m.dispose(); } } });
    this.scene = null;
  }
  setGame(game) {
    this.dispose(); this.game = game; const s = this.scene = new THREE.Scene();
    s.background = new THREE.Color(0x4f6a3c);
    s.add(new THREE.HemisphereLight(0xfffbe8, 0x56684a, 1.9));
    const sun = this.sun = new THREE.DirectionalLight(0xfff2d8, 2.3); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048);
    const sc = sun.shadow.camera; sc.left = -85; sc.right = 85; sc.top = 85; sc.bottom = -85; sc.near = 1; sc.far = 400; sun.shadow.bias = -0.0006; sun.shadow.normalBias = 0.04; sc.up.set(0, 0, -1);   // v19: north-up so the box can be fitted to the screen
    s.add(sun); s.add(sun.target);
    this.buildGround(); this.buildStatic(); if (!(globalThis.TK_FLAGS && TK_FLAGS.noMerge)) this.mergeStatic();
    s.traverse(o => { if (o === sun || o === sun.target) return; o.updateMatrix(); o.matrixAutoUpdate = false; });   // v19: static world - skip per-frame matrix rebuilds
    this.buildTanks(); this.buildFx(); this.shFit = null;
    const p = game.player; this.look = { x: p.x, y: p.y + 10 }; this.zoom = 1;
  }
  buildGround() {
    const m = this.game.map, P = 4, MX = 45, MY = 75, GW = m.W + 2 * MX, GH = m.H + 2 * MY, cv = document.createElement('canvas'); cv.width = GW * P; cv.height = GH * P; const c = cv.getContext('2d'); const rng = mulberry32(99);
    this.margin = { MX: MX, MY: MY };
    c.fillStyle = '#86a85e'; c.fillRect(0, 0, cv.width, cv.height);
    for (let i = 0; i < 7000; i++) { c.fillStyle = rng() < 0.5 ? 'rgba(70,100,45,0.22)' : 'rgba(185,210,125,0.18)'; const s = 3 + rng() * 10; c.fillRect(rng() * cv.width, rng() * cv.height, s, s); }
    const X = x => (x + MX) * P, Y = y => (m.H + MY - y) * P;
    // scenery beyond the boundary (ground): town continues west, fields east, road runs on north/south
    const zr = (x0, y0, x1, y1, col) => { c.fillStyle = col; c.fillRect(X(x0), Y(y1), (x1 - x0) * P, (y1 - y0) * P); };
    const kind = m.kind || 'farm';
    if (kind === 'farm') {
      zr(-MX, 0, 2, m.H, '#a7a294'); zr(-30, -MY, -22, m.H + MY, '#c4bda9');
      for (let y = -MY; y < m.H + MY; y += 26) { zr(m.W + 4, y, m.W + MX, y + 20, ['#d9c066', '#8f6d48', '#77a24b'][((y + MY) / 26 | 0) % 3]); c.fillStyle = 'rgba(0,0,0,0.12)'; for (let yy = y + 1; yy < y + 20; yy += 2) c.fillRect(X(m.W + 4), Y(yy), (MX - 4) * P, 3); }
      zr(60, -MY, 72, 0, '#c2a372'); zr(60, m.H, 72, m.H + MY, '#c2a372');
    } else if (kind === 'castle') { zr(92, -MY, 102, 0, '#c2a372'); zr(92, m.H, 102, m.H + MY, '#c2a372'); }
    const FILL = { city: '#a7a294', street: '#c4bda9', road: '#c2a372', wheat: '#d9c066', plowed: '#8f6d48', crops: '#77a24b', yard: '#ad9670', court: '#b3a78c', meadow: '#9cbf68' };
    for (const z of m.zones) {
      const x = X(z.x0), y = Y(z.y1), w = (z.x1 - z.x0) * P, h = (z.y1 - z.y0) * P;
      c.fillStyle = FILL[z.k] || '#888'; c.fillRect(x, y, w, h);
      if (z.k === 'court') { c.fillStyle = 'rgba(60,50,35,0.10)'; for (let gy = y; gy < y + h; gy += 6) for (let gx = x + ((gy / 6) % 2) * 6; gx < x + w; gx += 12) c.fillRect(gx, gy, 10, 1.5); }
      if (z.k === 'meadow') { c.fillStyle = 'rgba(255,240,140,0.35)'; for (let i = 0; i < w * h / 260; i++) c.fillRect(x + rng() * w, y + rng() * h, 2, 2); }
      if (z.k === 'city') { c.fillStyle = 'rgba(0,0,0,0.05)'; for (let gx = x; gx < x + w; gx += 8) c.fillRect(gx, y, 1, h); for (let gy = y; gy < y + h; gy += 8) c.fillRect(x, gy, w, 1); }
      if (z.k === 'wheat' || z.k === 'plowed' || z.k === 'crops') { c.fillStyle = z.k === 'wheat' ? 'rgba(150,120,40,0.28)' : z.k === 'plowed' ? 'rgba(60,40,20,0.32)' : 'rgba(40,80,30,0.32)'; for (let gy = y + 2; gy < y + h; gy += 8) c.fillRect(x, gy, w, 3); }
      if (z.k === 'road') { c.fillStyle = 'rgba(120,90,50,0.35)'; c.fillRect(x + w * 0.22, y, 7, h); c.fillRect(x + w * 0.72, y, 7, h); }
      const n = (w * h) / 500; c.fillStyle = 'rgba(0,0,0,0.07)'; for (let i = 0; i < n; i++) c.fillRect(x + rng() * w, y + rng() * h, 2 + rng() * 3, 2 + rng() * 3);
    }
    // v46 rivers: muddy banks, then the water with a few ripple lines
    for (const w of m.water) zr(w.x0 - 1.4, w.y0 - (w.y0 < 0.5 ? 0 : 1.4), w.x1 + 1.4, w.y1 + (w.y1 > m.H - 0.5 ? 0 : 1.4), '#9c8c6a');
    for (const w of m.water) { zr(w.x0, w.y0, w.x1, w.y1, '#3f7fae'); c.fillStyle = 'rgba(255,255,255,0.10)'; for (let i = 0; i < (w.y1 - w.y0) / 3; i++) c.fillRect(X(w.x0 + 1 + rng() * (w.x1 - w.x0 - 3)), Y(w.y0 + rng() * (w.y1 - w.y0)), 2 * P, 0.25 * P); }
    // red painted boundary line
    c.strokeStyle = '#d0342c'; c.lineWidth = 1.1 * P; c.strokeRect(X(0) - 0.55 * P, Y(m.H) - 0.55 * P, m.W * P + 1.1 * P, m.H * P + 1.1 * P);
    c.strokeStyle = 'rgba(255,255,255,0.5)'; c.lineWidth = 0.25 * P; c.strokeRect(X(0) - 1.35 * P, Y(m.H) - 1.35 * P, m.W * P + 2.7 * P, m.H * P + 2.7 * P);
    const tex = new THREE.CanvasTexture(cv); tex.colorSpace = THREE.SRGBColorSpace; tex.anisotropy = Math.min(8, this.gl.capabilities.getMaxAnisotropy());
    const ground = new THREE.Mesh(new THREE.PlaneGeometry(GW, GH), new THREE.MeshLambertMaterial({ map: tex }));
    ground.rotation.x = -Math.PI / 2; ground.position.set(m.W / 2, 0, -m.H / 2); ground.receiveShadow = true; this.scene.add(ground);
    const outer = new THREE.Mesh(new THREE.PlaneGeometry(1600, 1600), new THREE.MeshLambertMaterial({ color: 0x55703f }));
    outer.rotation.x = -Math.PI / 2; outer.position.set(m.W / 2, -0.05, -m.H / 2); this.scene.add(outer);
    this.buildOutside(MX, MY);
  }
  // decorative scenery outside the red line (not part of the game world)
  buildOutside(MX, MY) {
    const m = this.game.map, s = this.scene, rng = mulberry32(4242), inside = (x, y, pad) => x > -pad && x < m.W + pad && y > -pad && y < m.H + pad;
    const trees = [], kind = m.kind || 'farm', gaps = kind === 'farm' ? [[58, 74], [-32, -20]] : kind === 'castle' ? [[90, 104]] : [];
    for (let i = 0; i < 900 && trees.length < 170; i++) { const x = -MX + rng() * (m.W + 2 * MX), y = -MY + rng() * (m.H + 2 * MY); if (inside(x, y, 4)) continue; if (gaps.some(([a, b]) => x > a && x < b)) continue; if (kind === 'farm' && x < 2 && y > 0 && y < m.H && rng() < 0.6) continue; trees.push([x, y, 0.8 + rng() * 0.5]); }
    const trunkG = new THREE.CylinderGeometry(0.22, 0.3, 3, 6), crownG = new THREE.IcosahedronGeometry(2.1, 0), dmy = new THREE.Object3D();
    const ti = new THREE.InstancedMesh(trunkG, this.mat(0x6b4a2f), trees.length), ci = new THREE.InstancedMesh(crownG, this.mat(0x3f7a35, { flatShading: true }), trees.length);
    trees.forEach((t, i) => { dmy.position.set(t[0], 1.5 * t[2], -t[1]); dmy.scale.setScalar(t[2]); dmy.rotation.set(0, t[0] * 3, 0); dmy.updateMatrix(); ti.setMatrixAt(i, dmy.matrix); dmy.position.y = 4.3 * t[2]; dmy.scale.set(t[2], t[2] * 1.2, t[2]); dmy.updateMatrix(); ci.setMatrixAt(i, dmy.matrix); });
    ti.castShadow = ci.castShadow = true; s.add(ti, ci);
    const box = new THREE.BoxGeometry(1, 1, 1), roofG = new THREE.ConeGeometry(1, 1, 4); roofG.rotateY(Math.PI / 4);
    const BC = ['#d9c3a0', '#c98f6b', '#b9b2a6', '#e0d6c0'], RC = ['#8b3a2e', '#6d4c41', '#5d5d6a'];
    if (kind !== 'farm') return;   // the town and the hay fields outside the line belong to the farm map
    for (let y = -MY + 6; y < m.H + MY - 10; y += 16 + rng() * 6) for (const x0 of [-44, -17]) {
      const w = 9 + rng() * 4, h = 9 + rng() * 5, ht = 5 + rng() * 5, cx = x0 + w / 2 + rng() * 2, cy = y + h / 2;
      if (x0 === -17 && cy > -2 && cy < m.H + 2) continue;
      const b = new THREE.Mesh(box, this.mat(BC[(rng() * 4) | 0])); b.scale.set(w, ht, h); b.position.set(cx, ht / 2, -cy); b.castShadow = b.receiveShadow = true; s.add(b);
      const r = new THREE.Mesh(roofG, this.mat(RC[(rng() * 3) | 0], { flatShading: true })); const rh = Math.min(w, h) * 0.38; r.scale.set(w / 1.414 * 1.05, rh, h / 1.414 * 1.05); r.position.set(cx, ht + rh / 2, -cy); r.castShadow = true; s.add(r);
    }
    const hayG = new THREE.CylinderGeometry(1.1, 1.1, 1.6, 10); hayG.rotateZ(Math.PI / 2);
    for (let i = 0; i < 24; i++) { const h = new THREE.Mesh(hayG, this.mat(0xd9b65a)); h.position.set(m.W + 8 + rng() * (MX - 12), 1.1, -(-MY + rng() * (m.H + 2 * MY))); h.rotation.y = rng() * 6; h.castShadow = true; s.add(h); }
  }
  treeUpd(c) {
    const T = this.treeI, o = c.mesh; o.updateMatrix(); T.tr.setMatrixAt(c.ti, T.m.multiplyMatrices(o.matrix, T.trL)); T.cr.setMatrixAt(c.ti, T.m.multiplyMatrices(o.matrix, T.crL));
    T.tr.instanceMatrix.needsUpdate = T.cr.instanceMatrix.needsUpdate = true; T.tr.computeBoundingSphere(); T.cr.computeBoundingSphere();
  }
  buildStatic() {
    this.fadeB = []; this.treeList = [];
    const m = this.game.map, s = this.scene, box = new THREE.BoxGeometry(1, 1, 1), roofG = new THREE.ConeGeometry(1, 1, 4); roofG.rotateY(Math.PI / 4);
    const sh = o => { o.castShadow = true; o.receiveShadow = true; return o; };
    for (const b of m.solids) {
      const w = b.x1 - b.x0, h = b.y1 - b.y0, cx = (b.x0 + b.x1) / 2, cy = (b.y0 + b.y1) / 2;
      if (b.k === 'building') {
        // v7: walls stay solid; only the roof (and the box's top face) goes see-through when it hides a tank behind it
        const bm = this.mat(b.col), top = this.mat(b.col).clone(), rm = this.mat(b.rcol, b.roof === 'pyr' ? { flatShading: true } : null).clone(); top.transparent = rm.transparent = true;
        // v19: walls (box minus its top face) share one material so they merge; the top is its own plane for the fade
        const mesh = sh(new THREE.Mesh(this.boxNoTop(), bm)); mesh.scale.set(w, b.ht, h); mesh.position.set(cx, b.ht / 2, -cy); s.add(mesh);
        const tp = sh(new THREE.Mesh(this.topG || (this.topG = new THREE.PlaneGeometry(1, 1).rotateX(-Math.PI / 2)), top)); tp.scale.set(w, 1, h); tp.position.set(cx, b.ht, -cy); s.add(tp);
        if (b.roof === 'pyr') { const rh = Math.min(w, h) * 0.38; const r = sh(new THREE.Mesh(roofG, rm)); r.scale.set(w / 1.414 * 1.05, rh, h / 1.414 * 1.05); r.position.set(cx, b.ht + rh / 2, -cy); s.add(r); }
        else { const r = sh(new THREE.Mesh(box, rm)); r.scale.set(Math.max(0.5, w - 1.0), 0.45, Math.max(0.5, h - 1.0)); r.position.set(cx, b.ht + 0.22, -cy); s.add(r); }
        this.fadeB.push({ b: b, top: top, roof: rm, op: 1 });
      } else if (b.k === 'stone') {
        const mesh = sh(new THREE.Mesh(box, this.mat(0x8f8a80))); mesh.scale.set(w, b.ht, h); mesh.position.set(cx, b.ht / 2, -cy); s.add(mesh);
        const cap = sh(new THREE.Mesh(box, this.mat(0x75706a))); cap.scale.set(w + 0.25, 0.25, h + 0.25); cap.position.set(cx, b.ht, -cy); s.add(cap);
      } else if (b.k === 'rock') {
        const mesh = sh(new THREE.Mesh(new THREE.DodecahedronGeometry(1, 0), this.mat(0x8c8a84, { flatShading: true }))); mesh.scale.set(w / 1.6, b.ht / 1.5, h / 1.6); mesh.position.set(cx, b.ht * 0.38, -cy); mesh.rotation.y = cx; s.add(mesh);
      } else if (b.k === 'logs') {
        // stacked log pile: 3 logs below, 2 on top, lying along the long axis
        const along = w >= h, L = along ? w : h, D = along ? h : w, rr = D / 6, g = new THREE.Group(); g.position.set(cx, 0, -cy); if (!along) g.rotation.y = Math.PI / 2;
        const lg = new THREE.CylinderGeometry(rr * 1.45, rr * 1.45, L, 9); lg.rotateZ(Math.PI / 2); const lm = this.mat(0x8a5a32), em = this.mat(0xd2a878);
        const pos = [[-2, 1], [0, 1], [2, 1], [-1, 2.7], [1, 2.7]];
        for (const [px, py] of pos) { const lo = sh(new THREE.Mesh(lg, lm)); lo.position.set(0, py * rr * 1.4, px * rr * 1.45); g.add(lo); for (const sd of [-1, 1]) { const cap = new THREE.Mesh(new THREE.CircleGeometry(rr * 1.2, 9), em); cap.position.set(sd * (L / 2 + 0.01), py * rr * 1.4, px * rr * 1.45); cap.rotation.y = sd * Math.PI / 2; g.add(cap); } }
        s.add(g);
      } else if (b.k === 'wreck') {
        // burned-out tank hulk: charred hull, track blocks, knocked-askew turret, drooping barrel
        const along = w >= h, L = along ? w : h, D = along ? h : w, g = new THREE.Group(); g.position.set(cx, 0, -cy); g.rotation.y = (along ? 0 : Math.PI / 2) + (b.rot || 0) * 0.15;
        const hull = sh(new THREE.Mesh(box, this.mat(0x3a3530, { flatShading: true }))); hull.scale.set(L * 0.92, 1.25, D * 0.72); hull.position.y = 0.95; hull.rotation.z = 0.06; g.add(hull);
        for (const sd of [-1, 1]) { const tr = sh(new THREE.Mesh(box, this.mat(0x1f1d1b))); tr.scale.set(L * 0.98, 0.9, D * 0.16); tr.position.set(0, 0.45, sd * D * 0.42); g.add(tr); }
        const tur = sh(new THREE.Mesh(box, this.mat(0x2e2a27, { flatShading: true }))); tur.scale.set(L * 0.38, 0.8, D * 0.55); tur.position.set(-L * 0.05, 1.95, 0.1); tur.rotation.set(0.12, 0.7 + (b.rot || 0), 0.08); g.add(tur);
        const bar = sh(new THREE.Mesh(new THREE.CylinderGeometry(0.11, 0.13, L * 0.5, 6), this.mat(0x24211f))); bar.rotation.z = Math.PI / 2 - 0.25; bar.position.set(L * 0.28, 1.7, 0.5); g.add(bar);
        const rust = new THREE.Mesh(box, this.mat(0x6b3b22)); rust.scale.set(L * 0.3, 0.05, D * 0.3); rust.position.set(L * 0.22, 1.6, -0.2); g.add(rust);
        s.add(g);
      } else if (b.k === 'sandbags' || b.k === 'truck' || b.k === 'tractor' || b.k === 'cart' || b.k === 'well') {
        s.add(this.propMesh(b, w, h, cx, cy, box, sh));
      } else if (b.k === 'castlewall' || b.k === 'tower') {
        // v46 castle: stone wall / tower with a darker plinth and crenellations along the top
        const tower = b.k === 'tower', mesh = sh(new THREE.Mesh(box, this.mat(tower ? 0x8e887e : 0x9d978b))); mesh.scale.set(w, b.ht, h); mesh.position.set(cx, b.ht / 2, -cy); s.add(mesh);
        const base = sh(new THREE.Mesh(box, this.mat(0x7a756c))); base.scale.set(w + 0.4, 0.8, h + 0.4); base.position.set(cx, 0.4, -cy); s.add(base);
        const mm = this.mat(tower ? 0x7f796f : 0x8a8478), edges = tower ? [[w, 0, h / 2 - 0.35], [w, 0, -(h / 2 - 0.35)], [h, 1, w / 2 - 0.35], [h, 1, -(w / 2 - 0.35)]] : w >= h ? [[w, 0, h / 2 - 0.3], [w, 0, -(h / 2 - 0.3)]] : [[h, 1, w / 2 - 0.3], [h, 1, -(w / 2 - 0.3)]];
        for (const [L, ax, off] of edges) { const n = Math.max(2, Math.round(L / 1.6)); for (let i = 0; i < n; i++) { const t = -L / 2 + (i + 0.5) * L / n, q = sh(new THREE.Mesh(box, mm)); q.scale.set(ax ? 0.6 : L / n * 0.55, 0.85, ax ? L / n * 0.55 : 0.6); q.position.set(cx + (ax ? off : t), b.ht + 0.42, -(cy + (ax ? t : off))); s.add(q); } }
        if (tower) { const pole = sh(new THREE.Mesh(new THREE.CylinderGeometry(0.08, 0.08, 3, 5), this.mat(0x3a3530))); pole.position.set(cx, b.ht + 1.5, -cy); s.add(pole); const fl = new THREE.Mesh(box, this.mat(0xc23b30)); fl.scale.set(1.3, 0.8, 0.05); fl.position.set(cx + 0.65, b.ht + 2.5, -cy); s.add(fl); }
      } else if (b.k === 'fountain') {
        const mesh = sh(new THREE.Mesh(box, this.mat(0xb7b2a6))); mesh.scale.set(w, 1.0, h); mesh.position.set(cx, 0.5, -cy); s.add(mesh);
        const wat = new THREE.Mesh(box, this.mat(0x5fa3c9)); wat.scale.set(w - 0.6, 0.1, h - 0.3); wat.position.set(cx, 1.02, -cy); s.add(wat);
        // v9: statue on a plinth at the centre of the (mirrored) fountain - only drawn once, by the north half
        if (Math.abs(b.y0 - m.H / 2) < 0.01) { const pl = sh(new THREE.Mesh(box, this.mat(0x9d978a))); pl.scale.set(1.8, 2.4, 1.8); pl.position.set(cx, 1.2, -m.H / 2); s.add(pl); const fig = sh(new THREE.Mesh(new THREE.CylinderGeometry(0.35, 0.55, 2.2, 7), this.mat(0x6f7f73, { flatShading: true }))); fig.position.set(cx, 3.5, -m.H / 2); s.add(fig); const hd = sh(new THREE.Mesh(new THREE.IcosahedronGeometry(0.42, 0), this.mat(0x6f7f73, { flatShading: true }))); hd.position.set(cx, 4.85, -m.H / 2); s.add(hd); }
      }
    }
    // v46: the water surface over the rivers, and wooden bridges (deck, planks, rails) - bridges are only scenery; the gap in the water is the crossing
    if (m.water.length) { const wm = new THREE.MeshPhongMaterial({ color: 0x3f86b8, specular: 0x557799, shininess: 70, transparent: true, opacity: 0.82 }); for (const w of m.water) { const q = new THREE.Mesh(this.topG || (this.topG = new THREE.PlaneGeometry(1, 1).rotateX(-Math.PI / 2)), wm); q.scale.set(w.x1 - w.x0, 1, w.y1 - w.y0); q.position.set((w.x0 + w.x1) / 2, 0.06, -(w.y0 + w.y1) / 2); q.receiveShadow = true; s.add(q); } }
    for (const br of m.bridges) {
      const w = br.x1 - br.x0, h = br.y1 - br.y0, cx = (br.x0 + br.x1) / 2, cy = (br.y0 + br.y1) / 2, deck = sh(new THREE.Mesh(box, this.mat(0x8a6a44))); deck.scale.set(w, 0.4, h - 0.6); deck.position.set(cx, 0.2, -cy); s.add(deck);
      for (let x = br.x0 + 0.9; x < br.x1 - 0.5; x += 1.4) { const pl = new THREE.Mesh(box, this.mat(0x6e5234)); pl.scale.set(0.12, 0.42, h - 0.7); pl.position.set(x, 0.21, -cy); s.add(pl); }
      for (const yy of [br.y0 + 0.35, br.y1 - 0.35]) { const rl = sh(new THREE.Mesh(box, this.mat(0x6b5034))); rl.scale.set(w, 0.22, 0.25); rl.position.set(cx, 1.05, -yy); s.add(rl); for (let x = br.x0 + 0.3; x <= br.x1 - 0.2; x += 2.4) { const po = sh(new THREE.Mesh(box, this.mat(0x5a4229))); po.scale.set(0.3, 1.1, 0.3); po.position.set(x, 0.55, -yy); s.add(po); } }
    }
    // wooden sheds - hard cover, can't be shot through or destroyed (v8: crate stacks removed)
    for (const w of m.walls) {
      const ww = w.x1 - w.x0, hh = w.y1 - w.y0, cx = (w.x0 + w.x1) / 2, cy = (w.y0 + w.y1) / 2;
      const g = new THREE.Group(); g.position.set(cx, 0, -cy);
      const mat = new THREE.MeshLambertMaterial({ color: w.k === 'shed' ? 0xa8743e : 0x5e6b3a });
      if (w.k === 'shed') {
        const body = sh(new THREE.Mesh(box, mat)); body.scale.set(ww, w.ht, hh); body.position.y = w.ht / 2; g.add(body);
        for (let i = 1; i < 5; i++) { const pl = new THREE.Mesh(box, this.mat(0x7a5530)); pl.scale.set(ww + 0.04, 0.08, hh + 0.04); pl.position.y = w.ht * i / 5; g.add(pl); }
        const r = sh(new THREE.Mesh(roofG, this.mat(0x5a3a2a, { flatShading: true }))); r.scale.set(ww / 1.414 * 1.1, 1.3, hh / 1.414 * 1.1); r.position.y = w.ht + 0.65; g.add(r);
      } else {
        const along = ww >= hh, len = along ? ww : hh, th = along ? hh : ww, n = Math.max(1, Math.round(len / 1.4)), cs = len / n, strapM = this.mat(0x2f3520);
        for (let i = 0; i < n; i++) {
          const off = -len / 2 + cs * (i + 0.5), cr = sh(new THREE.Mesh(box, mat));
          if (along) { cr.scale.set(cs - 0.12, w.ht, th); cr.position.set(off, w.ht / 2, 0); } else { cr.scale.set(th, w.ht, cs - 0.12); cr.position.set(0, w.ht / 2, -off); }
          g.add(cr);
          const st = new THREE.Mesh(box, strapM); st.scale.copy(cr.scale); st.scale.y = 0.14; st.scale.x += along ? 0.02 : 0.04; st.scale.z += along ? 0.04 : 0.02; st.position.copy(cr.position); st.position.y = w.ht * 0.55; g.add(st);
        }
      }
      w.mesh = g; w.mat = mat; s.add(g);
    }
    // round hay bales lying on their side (crushable; shells pass through)
    const trunkG = new THREE.CylinderGeometry(0.22, 0.3, 3, 6), crownG = new THREE.IcosahedronGeometry(2.1, 0), hayG = new THREE.CylinderGeometry(1.1, 1.1, 1.6, 12); hayG.rotateZ(Math.PI / 2);
    for (const c of m.crush) {
      let o;
      if (c.k === 'tree') { o = new THREE.Group(); o.position.set(c.x, 0, -c.y); c.ti = this.treeList.length; this.treeList.push(c); }   // v19: proxy only - drawn by the instanced trunk/crown meshes below
      else if (c.k === 'hay') { o = sh(new THREE.Mesh(hayG, this.mat(0xd9b65a))); o.position.set(c.x, 1.1, -c.y); }
      else { o = sh(new THREE.Mesh(box, this.mat(0x9a7448))); const w = Math.max(0.25, c.x1 - c.x0), h = Math.max(0.25, c.y1 - c.y0); o.scale.set(w, 1.1, h); o.position.set(c.x, 0.55, -c.y); }
      o.rotation.y = c.k === 'fence' ? 0 : (c.x * 7.1 + c.y) % 6.28; c.mesh = o; c.spin = o.rotation.y; if (c.k !== 'tree') s.add(o);
    }
    if (this.treeList.length) {
      const n = this.treeList.length; this.treeI = { tr: new THREE.InstancedMesh(trunkG, this.mat(0x6b4a2f), n), cr: new THREE.InstancedMesh(crownG, this.mat(0x3f7a35, { flatShading: true }), n),
        trL: new THREE.Matrix4().makeTranslation(0, 1.5, 0), crL: new THREE.Matrix4().compose(new THREE.Vector3(0, 4.3, 0), new THREE.Quaternion(), new THREE.Vector3(1, 1.2, 1)), m: new THREE.Matrix4() };
      for (const k of ['tr', 'cr']) { const im = this.treeI[k]; im.castShadow = im.receiveShadow = true; s.add(im); }
      for (const c of this.treeList) this.treeUpd(c);
    }
    const bushG = new THREE.IcosahedronGeometry(1, 0), nb = b => b.r >= 3 ? 7 : 3, n = m.bushes.reduce((s, b) => s + nb(b), 0);
    const im = new THREE.InstancedMesh(bushG, new THREE.MeshLambertMaterial({ color: 0xffffff, flatShading: true }), n);
    const dmy = new THREE.Object3D(), col = new THREE.Color(), rng = mulberry32(5); let i = 0;
    // v9: big clumps are 7 blobs (one centre + a ring) whose outer edge matches the bush's real radius
    for (const b of m.bushes) for (let k = 0, K = nb(b); k < K; k++) {
      let a, rr, sz;
      if (K === 3) { a = rng() * 6.28; rr = b.r * 0.35 * rng(); sz = b.r * (0.6 + rng() * 0.05) * (rr + b.r * 0.65 > b.r ? (b.r - rr) / (b.r * 0.65) : 1); }
      else if (k === 0) { a = 0; rr = 0; sz = b.r * 0.55; rng(); rng(); }
      else { a = k / (K - 1) * 6.283 + rng() * 0.4; rr = b.r * (0.5 + rng() * 0.06); sz = b.r - rr; rng(); }
      dmy.position.set(b.x + Math.cos(a) * rr, sz * 0.7, -(b.y + Math.sin(a) * rr)); dmy.scale.set(sz, sz * 0.85, sz); dmy.rotation.set(rng(), rng() * 6, rng()); dmy.updateMatrix();
      im.setMatrixAt(i, dmy.matrix); col.setHSL(0.25 + rng() * 0.07, 0.5, 0.26 + rng() * 0.08); im.setColorAt(i, col); i++;
    }
    im.castShadow = true; im.receiveShadow = true; s.add(im);
  }
  boxNoTop() {
    if (this._bnt) return this._bnt; const g = new THREE.BoxGeometry(1, 1, 1), idx = g.index.array, keep = [];
    for (const gr of g.groups) if (gr.materialIndex !== 2) for (let i = gr.start; i < gr.start + gr.count; i++) keep.push(idx[i]);
    g.setIndex(keep); g.clearGroups(); return (this._bnt = g);
  }
  // v19 battery: everything static (buildings' walls, stone, rocks, props, logs, scenery outside the red line) is baked
  // into one mesh per material per 80 m cell - ~same pixels, far fewer draw calls in both the colour and shadow passes.
  // Left alone: things that move or change (tanks, fx, crushables, sheds, fading roofs/tops, instanced trees/bushes, ground).
  mergeStatic() {
    const m = this.game.map, keep = new Set(), fade = new Set();
    for (const w of m.walls) if (w.mesh) w.mesh.traverse(o => keep.add(o));
    for (const c of m.crush) if (c.mesh) c.mesh.traverse(o => keep.add(o));
    for (const f of this.fadeB) { fade.add(f.top); fade.add(f.roof); }
    this.scene.updateMatrixWorld(true);
    const groups = new Map(), wp = new THREE.Vector3();
    this.scene.traverse(o => {
      if (!o.isMesh || o.isInstancedMesh || keep.has(o) || Array.isArray(o.material) || fade.has(o.material) || o.material.transparent || o.material.map || o.geometry.type === 'PlaneGeometry') return;
      wp.setFromMatrixPosition(o.matrixWorld); const key = o.material.uuid + '|' + o.castShadow + '|' + o.receiveShadow + '|' + Math.floor(wp.x / 80) + ',' + Math.floor(wp.z / 80);
      let a = groups.get(key); if (!a) groups.set(key, a = []); a.push(o);
    });
    let merged = 0;
    for (const list of groups.values()) {
      if (list.length < 2) continue;
      const parts = list.map(o => { const g = o.geometry.index ? o.geometry.toNonIndexed() : o.geometry.clone(); g.applyMatrix4(o.matrixWorld); return g; });
      let n = 0; for (const g of parts) n += g.attributes.position.count;
      const pos = new Float32Array(n * 3), nor = new Float32Array(n * 3); let k = 0;
      for (const g of parts) { pos.set(g.attributes.position.array, k * 3); nor.set(g.attributes.normal.array, k * 3); k += g.attributes.position.count; g.dispose(); }
      const geo = new THREE.BufferGeometry(); geo.setAttribute('position', new THREE.BufferAttribute(pos, 3)); geo.setAttribute('normal', new THREE.BufferAttribute(nor, 3)); geo.computeBoundingSphere();
      const mesh = new THREE.Mesh(geo, list[0].material); mesh.castShadow = list[0].castShadow; mesh.receiveShadow = list[0].receiveShadow; this.scene.add(mesh);
      for (const o of list) o.parent.remove(o); merged += list.length;
    }
    const empty = []; this.scene.traverse(o => { if (o.isGroup && !o.children.length && !keep.has(o)) empty.push(o); }); for (const o of empty) o.parent && o.parent.remove(o);
    this.mergedCount = merged;
  }
  // v10 props. Each is built along its long axis (local x) then rotated to fit the box.
  propMesh(b, w, h, cx, cy, box, sh) {
    const along = w >= h, L = along ? w : h, D = along ? h : w, g = new THREE.Group(); g.position.set(cx, 0, -cy); if (!along) g.rotation.y = Math.PI / 2;
    const part = (col, sx, sy, sz, x, y, z, geo) => { const o = sh(new THREE.Mesh(geo || box, this.mat(col))); o.scale.set(sx, sy, sz); o.position.set(x, y, z); g.add(o); return o; };
    const wheel = (r, wd, x, z, col) => { const o = sh(new THREE.Mesh(new THREE.CylinderGeometry(r, r, wd, 12), this.mat(col || 0x222222))); o.rotation.x = Math.PI / 2; o.position.set(x, r, z); g.add(o); return o; };
    if (b.k === 'sandbags') {
      // two staggered courses of bags
      const n = Math.max(2, Math.round(L / 1.1)), bl = L / n;
      for (let row = 0; row < 2; row++) for (let i = 0; i < n - row; i++) { const o = part(row ? 0xbfae86 : 0xb3a27a, bl * 0.95, 0.6, D * 0.9, -L / 2 + bl * (i + 0.5 + row * 0.5), 0.3 + row * 0.58, 0, new THREE.BoxGeometry(1, 1, 1, 1, 1, 1)); o.rotation.y = (i % 2 ? 0.04 : -0.04); }
    } else if (b.k === 'truck') {
      part(0x56603a, L * 0.3, 1.7, D * 0.92, L * 0.32, 1.35, 0);                    // cab
      part(0x3b4228, L * 0.06, 0.6, D * 0.8, L * 0.49, 0.95, 0);                    // grille/bumper
      part(0x4a5232, L * 0.66, 0.35, D, -L * 0.15, 0.95, 0);                          // bed
      const tarp = sh(new THREE.Mesh(new THREE.CylinderGeometry(D * 0.5, D * 0.5, L * 0.62, 10, 1, false, 0, Math.PI), this.mat(0x6f7550, { flatShading: true }))); tarp.rotation.z = Math.PI / 2; tarp.rotation.y = 0; tarp.position.set(-L * 0.15, 1.15, 0); tarp.rotation.x = -Math.PI / 2; g.add(tarp);
      for (const x of [L * 0.32, -L * 0.05, -L * 0.33]) for (const z of [-D * 0.45, D * 0.45]) wheel(0.48, 0.35, x, z);
    } else if (b.k === 'tractor') {
      part(0xb5382c, L * 0.5, 0.9, D * 0.42, L * 0.12, 1.15, 0);                    // engine hood
      part(0x8f2a20, L * 0.22, 0.5, D * 0.6, -L * 0.22, 1.0, 0);                    // seat housing
      part(0x2b2b2b, 0.12, 0.9, 0.12, L * 0.28, 1.95, D * 0.08, new THREE.CylinderGeometry(0.5, 0.5, 1, 6));   // exhaust
      part(0x333333, 0.5, 0.12, 0.5, -L * 0.25, 1.35, 0);                            // seat
      for (const z of [-D * 0.4, D * 0.4]) { wheel(0.95, 0.55, -L * 0.25, z, 0x1c1c1c); wheel(0.5, 0.35, L * 0.32, z, 0x1c1c1c); }
      for (const z of [-D * 0.4, D * 0.4]) { const hub = wheel(0.4, 0.58, -L * 0.25, z, 0xc8a12a); hub.position.y = 0.95; }
    } else if (b.k === 'cart') {
      part(0x7a5532, L * 0.78, 0.25, D * 0.95, -L * 0.06, 0.95, 0);                  // bed
      for (const z of [-D * 0.45, D * 0.45]) part(0x6a4628, L * 0.78, 0.45, 0.12, -L * 0.06, 1.25, z);   // side boards
      part(0xd9b65a, L * 0.74, 1.2, D * 0.9, -L * 0.06, 1.75, 0);                    // hay load
      part(0xe3c46c, L * 0.6, 0.35, D * 0.7, -L * 0.06, 2.45, 0);                    // heaped top
      for (const z of [-0.35, 0.35]) part(0x6a4628, L * 0.3, 0.1, 0.1, L * 0.45, 0.8, z);   // shafts
      for (const z of [-D * 0.5, D * 0.5]) wheel(0.75, 0.15, -L * 0.1, z, 0x5a3c22);
    } else if (b.k === 'well') {
      const ring = sh(new THREE.Mesh(new THREE.CylinderGeometry(D * 0.46, D * 0.5, 1.1, 14), this.mat(0x9a948a, { flatShading: true }))); ring.position.y = 0.55; g.add(ring);
      const water = new THREE.Mesh(new THREE.CircleGeometry(D * 0.36, 14), this.mat(0x2f4f63)); water.rotation.x = -Math.PI / 2; water.position.y = 1.0; g.add(water);
      for (const z of [-D * 0.42, D * 0.42]) part(0x6a4628, 0.18, 1.9, 0.18, 0, 1.6, z);
      part(0x6a4628, 0.12, 0.12, D * 0.9, 0, 2.4, 0);                                // windlass beam
      const roof = sh(new THREE.Mesh(new THREE.ConeGeometry(D * 0.62, 0.9, 4), this.mat(0x5a3a2a, { flatShading: true }))); roof.rotation.y = Math.PI / 4; roof.position.y = 2.95; g.add(roof);
    }
    return g;
  }
  buildTanks() {
    this.tankObjs = []; const ai = [0, 0];
    for (const t of this.game.tanks) { const idx = (ai[t.team]++) % 3; const col = this.tankCol(t, idx); const o = this.buildTankMesh(t, col); this.scene.add(o.g); this.tankObjs[t.id] = o; }
  }
  // v32: the player can move to another tank before the start - repaint instead of rebuilding
  recolorTanks() { const ai = [0, 0]; for (const t of this.game.tanks) { const idx = (ai[t.team]++) % 3, o = this.tankObjs[t.id]; if (t.alive) o.body.color.set(this.tankCol(t, idx)); } }
  // v38: tanks wear their team's color (picked in play now / the campaign teams): three shades per team, your own tank a lighter one
  pal() {
    const g = this.game; if (this._palG === g) return this._pal; const C = g.colors, sh = (hex, k) => { const c = new THREE.Color(hex); if (k > 0) c.lerp(new THREE.Color(0xffffff), k); else c.multiplyScalar(1 + k); return c.getHex(); };
    this._pal = !C ? PAL : { ally: [sh(C.a, 0), sh(C.a, -0.2), sh(C.a, 0.12)], enemy: [sh(C.b, 0), sh(C.b, -0.2), sh(C.b, 0.12)], player: sh(C.a, 0.34) }; this._palG = g; return this._pal;
  }
  tankCol(t, idx) { const P = this.pal(); return t.isPlayer ? P.player : (t.team === this.game.playerTeam ? P.ally[idx] : P.enemy[idx]); }
  buildTankMesh(t, col) {
    const d = t.d, body = new THREE.MeshLambertMaterial({ color: col, flatShading: true }), dark = this.mat(0x2f2e2a), metal = this.mat(0x3d3d38);
    const g = new THREE.Group(), L = d.len, Wd = d.wid, hl = L / 2;
    for (const sd of [-1, 1]) { const tr = new THREE.Mesh(new THREE.BoxGeometry(L * 0.98, 0.85, 0.62), dark); tr.position.set(0, 0.45, sd * (Wd / 2 - 0.31)); g.add(tr); }
    // v20: hull side profile + turret style come from d.model (12 tanks share a handful of shapes)
    const H = d.hullH, M = d.model || {}, prof = {
      t34: [[-hl, 0.55], [-hl, 0.95], [-hl + 0.45, H], [hl - 1.4, H], [hl, 0.75], [hl, 0.55]],
      sherman: [[-hl, 0.5], [-hl + 0.05, H], [hl - 1.9, H], [hl - 0.25, 1.0], [hl, 0.6], [hl, 0.5]],
      pz4: [[-hl, 0.5], [-hl, H], [hl - 0.7, H], [hl - 0.35, H - 0.15], [hl - 0.35, 1.05], [hl, 0.75], [hl, 0.5]],
      panther: [[-hl, 0.55], [-hl + 0.35, H], [hl - 1.9, H], [hl, 0.7], [hl, 0.55]],
      heavy: [[-hl, 0.5], [-hl, H], [hl - 1.6, H], [hl - 0.15, 0.95], [hl, 0.6], [hl, 0.5]],
      kv: [[-hl, 0.5], [-hl + 0.3, H], [hl - 0.9, H], [hl - 0.1, H - 0.65], [hl, 0.6], [hl, 0.5]],
      tiger: [[-hl, 0.5], [-hl, H], [hl - 0.45, H], [hl - 0.35, H - 0.2], [hl - 0.35, 1.1], [hl, 0.75], [hl, 0.5]],
      is: [[-hl, 0.55], [-hl + 0.4, H], [hl - 1.7, H], [hl - 0.55, 1.15], [hl, 0.85], [hl, 0.55]],
      // v59 tier 3
      pershing: [[-hl, 0.5], [-hl + 0.1, H], [hl - 1.75, H], [hl - 0.05, 0.85], [hl, 0.6], [hl, 0.5]],
      t32: [[-hl, 0.5], [-hl, H], [hl - 2.0, H], [hl - 0.1, 0.85], [hl, 0.6], [hl, 0.5]],
      t44: [[-hl, 0.5], [-hl + 0.25, H], [hl - 1.45, H], [hl, 0.62], [hl, 0.5]],
      is3: [[-hl, 0.55], [-hl + 0.55, H], [hl - 1.7, H], [hl - 1.7, 0.55]],   // + the pike nose below
      kingtiger: [[-hl, 0.5], [-hl + 0.3, H], [hl - 1.85, H], [hl - 0.05, 0.8], [hl, 0.55], [hl, 0.5]],
    }[M.hull || 'sherman'];
    const shape = new THREE.Shape(); prof.forEach((p, i) => i ? shape.lineTo(p[0], p[1]) : shape.moveTo(p[0], p[1])); shape.closePath();
    const depth = Wd * 0.92, hg = new THREE.ExtrudeGeometry(shape, { depth: depth, bevelEnabled: false }); hg.translate(0, 0, -depth / 2);
    g.add(new THREE.Mesh(hg, body));
    // v59 IS-3 pike nose: two sloped cheeks meeting at a point, in front of a hull that stops 1.7 short
    if (M.pike) { const xb = hl - 1.7, d2 = depth / 2, y0 = 0.55, yt = 0.9, A = [xb, H, -d2], B = [xb, H, d2], C = [xb, y0, -d2], D = [xb, y0, d2], T = [hl, yt, 0], U = [hl, y0, 0];
      const pg = new THREE.BufferGeometry(); pg.setAttribute('position', new THREE.Float32BufferAttribute([A, B, T, A, T, C, C, T, U, B, D, T, D, U, T, C, U, D].flat(), 3)); pg.computeVertexNormals(); g.add(new THREE.Mesh(pg, body)); }
    if (M.skirts) for (const sd of [-1, 1]) { const sk = new THREE.Mesh(new THREE.BoxGeometry(L * 0.62, 0.75, 0.06), body); sk.position.set(-0.2, 1.05, sd * (Wd / 2 + 0.06)); g.add(sk); }
    const tg = new THREE.Group(); tg.position.set(d.turret.off, H, 0); g.add(tg);
    const TL = d.turret.len, TW = d.turret.wid, th = d.cls === 'heavy' ? 1.0 : 0.85; let tur;
    if (M.tur === 'round') { tur = new THREE.Mesh(new THREE.CylinderGeometry(TW * 0.42, TW * 0.5, th, 12), body); tur.scale.set(TL / TW, 1, 1); }
    else if (M.tur === 'dome') { tur = new THREE.Mesh(new THREE.SphereGeometry(1, 16, 7, 0, Math.PI * 2, 0, Math.PI / 2), body); tur.scale.set(TL / 2, th * 1.15, TW / 2); }   // v59 IS-3
    else if (M.tur === 'kt') { const s = new THREE.Shape(); s.moveTo(-TL / 2, -TW / 2); s.lineTo(TL / 2, -TW * 0.36); s.lineTo(TL / 2, TW * 0.36); s.lineTo(-TL / 2, TW / 2); s.closePath();   // v59 Tiger II / Panther II: narrow-fronted turret
      const kg = new THREE.ExtrudeGeometry(s, { depth: th, bevelEnabled: false }); kg.rotateX(-Math.PI / 2); tur = new THREE.Mesh(kg, body); }
    else { tur = new THREE.Mesh(new THREE.BoxGeometry(TL, th, TW), body); }
    tur.position.y = M.tur === 'dome' || M.tur === 'kt' ? 0 : th / 2; tg.add(tur);
    const front = TL / 2;
    if (M.mant) { const man = new THREE.Mesh(new THREE.BoxGeometry(0.45, th * 0.7, TW * 0.45), body); man.position.set(front + 0.1, th * 0.5, 0); tg.add(man); }
    const cup = new THREE.Mesh(new THREE.CylinderGeometry(0.3, 0.34, 0.3, 10), body); cup.position.set(-TL * 0.2, th + 0.12, TW * 0.18); tg.add(cup);
    const bl = d.gun.barrel, br = 0.07 + d.gun.cal / 1600, bgeo = new THREE.CylinderGeometry(br, br * 1.3, bl, 8); bgeo.rotateZ(-Math.PI / 2); bgeo.translate(bl / 2, 0, 0);
    const barrel = new THREE.Mesh(bgeo, metal); barrel.position.set(front - 0.2, th * 0.5, 0); tg.add(barrel);
    if (M.brake) { const mb = new THREE.Mesh(new THREE.BoxGeometry(0.3, br * 2.4, br * 2.8), metal); mb.position.set(bl, 0, 0); barrel.add(mb); }
    g.traverse(o => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
    return { g: g, tg: tg, barrel: barrel, bx0: barrel.position.x, body: body, recoil: 0, dist: 0, lx: t.x, ly: t.y, smokeT: 0, smoke: false };
  }
  buildFx() {
    this.shellMeshes = []; const sg = new THREE.BoxGeometry(1.8, 0.22, 0.22), sm = new THREE.MeshBasicMaterial({ color: 0xfff1a8 });
    for (let i = 0; i < 40; i++) { const mm = new THREE.Mesh(sg, sm); mm.visible = false; this.scene.add(mm); this.shellMeshes.push(mm); }
    this.puffs = []; const pg = new THREE.IcosahedronGeometry(1, 1);
    for (let i = 0; i < 180; i++) { const mm = new THREE.Mesh(pg, new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 1, depthWrite: false })); mm.visible = false; this.scene.add(mm); this.puffs.push({ m: mm, life: 0, max: 1, vx: 0, vy: 0, vz: 0, s0: 1, s1: 2, o0: 1 }); }
    this.puffI = 0;
    const tmg = new THREE.PlaneGeometry(0.8, 0.5); tmg.rotateX(-Math.PI / 2);
    this.marks = new THREE.InstancedMesh(tmg, new THREE.MeshBasicMaterial({ color: 0x3b2f22, transparent: true, opacity: 0.22, depthWrite: false }), 1600);
    const z = new THREE.Matrix4().makeScale(0, 0, 0); for (let i = 0; i < 1600; i++) this.marks.setMatrixAt(i, z);
    this.marks.frustumCulled = false; this.scene.add(this.marks); this.markI = 0; this.dmy = new THREE.Object3D(); this.anims = [];
  }
  puff(x, y, z, o) {
    const p = this.puffs[this.puffI++ % this.puffs.length]; p.m.visible = true; p.life = 0; p.max = o.life || 1;
    p.vx = o.vx || 0; p.vy = o.vy || 0; p.vz = o.vz || 0; p.s0 = o.s0 || 0.5; p.s1 = o.s1 || 2; p.o0 = o.op == null ? 0.9 : o.op;
    p.m.material.color.setHex(o.col || 0xffffff); p.m.position.set(x, z, -y); p.m.scale.setScalar(p.s0); p.m.material.opacity = p.o0;
  }
  onEvents(evs, viewTeam) {
    const g = this.game, R = () => (Math.random() - 0.5);
    for (const e of evs) {
      if (e.k === 'fire') {
        if (!g.visibleTo(viewTeam, e.t)) continue; const o = this.tankObjs[e.t.id]; o.recoil = 0.5;
        this.puff(e.x, e.y, 2.1, { col: 0xffe27a, life: 0.12, s0: 0.7, s1: 1.6, op: 1 });
        for (let i = 0; i < 3; i++) this.puff(e.x + R(), e.y + R(), 2.0, { col: 0xd8d4cc, life: 1.0 + Math.random() * 0.6, s0: 0.5, s1: 2.0, op: 0.5, vx: Math.cos(e.a) * 1.5 + R(), vy: Math.sin(e.a) * 1.5 + R(), vz: 0.8 });
      } else if (e.k === 'hit') {
        const r = e.res.result;
        if (r === 'pen') { this.puff(e.x, e.y, 1.6, { col: 0xffa040, life: 0.25, s0: 0.7, s1: 2.2, op: 1 }); for (let i = 0; i < 3; i++) this.puff(e.x, e.y, 1.8, { col: 0x3a3632, life: 1.2, s0: 0.6, s1: 2.2, op: 0.6, vz: 1.5, vx: R() * 2, vy: R() * 2 }); }
        else if (r === 'ricochet') { this.puff(e.x, e.y, 1.7, { col: 0xffffff, life: 0.15, s0: 0.4, s1: 1.1, op: 1 }); for (let i = 0; i < 4; i++) this.puff(e.x, e.y, 1.7, { col: 0xfff0b0, life: 0.3, s0: 0.15, s1: 0.1, op: 1, vx: R() * 16, vy: R() * 16, vz: 3 }); }
        else { this.puff(e.x, e.y, 1.7, { col: 0xbfb8a8, life: 0.5, s0: 0.5, s1: 1.4, op: 0.8 }); for (let i = 0; i < 3; i++) this.puff(e.x, e.y, 1.7, { col: 0xffe0a0, life: 0.25, s0: 0.12, s1: 0.08, op: 1, vx: R() * 10, vy: R() * 10, vz: 2 }); }
      } else if (e.k === 'impact') {
        for (let i = 0; i < 3; i++) this.puff(e.x + R(), e.y + R(), 1.5, { col: 0xc9b48e, life: 0.9, s0: 0.5, s1: 2.0, op: 0.7, vz: 1.2 });
      } else if (e.k === 'fizzle') this.puff(e.x, e.y, 0.3, { col: 0xb9a57e, life: 0.8, s0: 0.4, s1: 1.6, op: 0.6, vz: 0.8 });
      else if (e.k === 'kill') {
        const o = this.tankObjs[e.t.id]; o.body.color.setHex(0x3c3833); o.tg.rotation.z = 0.1; o.smoke = true;
        this.puff(e.x, e.y, 2, { col: 0xffb040, life: 0.4, s0: 1.5, s1: 5, op: 1 });
        for (let i = 0; i < 6; i++) this.puff(e.x + R() * 2, e.y + R() * 2, 2, { col: 0x2a2725, life: 2, s0: 1, s1: 4, op: 0.7, vz: 2.5, vx: R() * 3, vy: R() * 3 });
      } else if (e.k === 'wallDown') {
        const w = e.w; w.mesh.visible = false;   // v2: no debris - destroyed objects vanish
        const cx = (w.x0 + w.x1) / 2, cy = (w.y0 + w.y1) / 2; for (let i = 0; i < 6; i++) this.puff(cx + R() * 4, cy + R() * 4, 1, { col: 0xb8ab94, life: 1.2, s0: 1, s1: 3.5, op: 0.8, vz: 1.5 });
        for (let i = 0; i < 6; i++) this.puff(cx + R() * 2, cy + R() * 2, 1.2, { col: 0xa8743e, life: 0.6, s0: 0.25, s1: 0.2, op: 1, vx: R() * 14, vy: R() * 14, vz: 4 });
      } else if (e.k === 'crush') this.anims.push({ c: e.c, t: 0 });
    }
  }
  addMarks(t) {
    const c = Math.cos(t.h), s = Math.sin(t.h), off = t.d.wid / 2 - 0.31, d = this.dmy;
    for (const sd of [-1, 1]) { d.position.set(t.x - s * off * sd, 0.04, -(t.y + c * off * sd)); d.rotation.set(0, t.h, 0); d.scale.set(1, 1, 1); d.updateMatrix(); this.marks.setMatrixAt(this.markI++ % 1600, d.matrix); }
    this.marks.instanceMatrix.needsUpdate = true;
  }
  // drop render resolution if the phone can't hold ~45 fps
  perf(dt) {
    if (!(dt > 0)) return; this.ft = (this.ft || 0) + dt; this.fn = (this.fn || 0) + 1;
    if (this.ft > 3) { const avg = this.ft / this.fn; this.ft = 0; this.fn = 0; const pr = this.gl.getPixelRatio();
      if (avg > (this.saver ? 0.04 : 0.022) && pr > 1) { this.gl.setPixelRatio(Math.max(1, pr - 0.5)); this.resize(); this.lowered = true; } }
  }
  frame(dt, evs, viewTeam, focus, aimA) {
    const g = this.game; if (!this.scene) return; this.perf(dt); this.onEvents(evs, viewTeam);
    for (const t of g.tanks) {
      const o = this.tankObjs[t.id], vis = g.visibleTo(viewTeam, t);
      o.g.visible = vis; o.g.position.set(t.x, 0, -t.y); o.g.rotation.y = t.h; o.tg.rotation.y = t.tur - t.h;
      // v46: a wreck on a bridge tips off the side and sinks into the river (it stops blocking the bridge straight away)
      if (t.sunk) { const k = Math.min(1, (g.time - (t.sinkTime || t.deathTime)) / 2.5), side = Math.sign(t.y - (Math.round(t.y / 90) * 90 || 90)) || 1; o.g.position.y = -3.2 * k * k; o.g.rotation.z = 0.6 * k * side; if (k >= 1) o.g.visible = false; }
      if (o.recoil > 0) o.recoil = Math.max(0, o.recoil - dt * 1.6); o.barrel.position.x = o.bx0 - o.recoil * 0.7;
      if ((t.alive || t.shoved) && !t.sunk && vis) { o.dist += Math.hypot(t.x - o.lx, t.y - o.ly);   /* v63: a pushed wreck leaves drag marks */ if (o.dist > 1.1) { o.dist = 0; this.addMarks(t); } }
      o.lx = t.x; o.ly = t.y;
      if (!t.alive && o.smoke) { o.smokeT -= dt; if (o.smokeT <= 0 && g.time - t.deathTime < 30) { o.smokeT = 0.4; this.puff(t.x, t.y, 2.5, { col: 0x2e2b28, life: 2.5, s0: 0.8, s1: 3.2, op: 0.4, vz: 2.2, vx: 0.6, vy: 0.3 }); } }
    }
    let i = 0;
    for (const s of g.shells) { if (i >= this.shellMeshes.length) break; const mm = this.shellMeshes[i++]; mm.visible = s.dist > 1.5; mm.position.set(s.x, 2.0, -s.y); mm.rotation.y = Math.atan2(s.dy, s.dx); }
    for (; i < this.shellMeshes.length; i++) this.shellMeshes[i].visible = false;
    for (const p of this.puffs) {
      if (!p.m.visible) continue; p.life += dt; const k = p.life / p.max; if (k >= 1) { p.m.visible = false; continue; }
      p.m.position.x += p.vx * dt; p.m.position.z -= p.vy * dt; p.m.position.y += p.vz * dt; p.m.scale.setScalar(lerp(p.s0, p.s1, Math.sqrt(k))); p.m.material.opacity = p.o0 * (1 - k);
    }
    for (const a of this.anims) {
      a.t = Math.min(1, a.t + dt / 0.5); const c = a.c, o = c.mesh, k = 1 - (1 - a.t) * (1 - a.t); o.matrixAutoUpdate = true;
      if (c.k === 'tree') { const dx = Math.cos(c.fallA), dz = -Math.sin(c.fallA); const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(dz, 0, -dx).normalize(), k * 1.45); const q2 = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), c.spin); o.quaternion.copy(q).multiply(q2); this.treeUpd(c); }
      else if (c.k === 'hay') { o.scale.set(1, 1 - 0.6 * k, 1 + 0.3 * k); o.position.y = 1.1 - 0.65 * k; }
      else { o.scale.y = 1.1 * (1 - 0.85 * k); o.position.y = 0.55 * (1 - 0.85 * k); o.rotation.z = 0.25 * k; }
    }
    this.anims = this.anims.filter(a => a.t < 1);
    // fade buildings that stand between the camera (south, tilted) and a visible tank
    for (const f of this.fadeB) {
      const b = f.b, reach = b.ht * 0.75 + 2.5; let hide = false;
      for (const t of g.tanks) { if (!t.alive || !g.visibleTo(viewTeam, t)) continue; if (t.x > b.x0 - 1.5 && t.x < b.x1 + 1.5 && t.y > (b.y0 + b.y1) / 2 && t.y < b.y1 + reach) { hide = true; break; } }
      // roof goes ~45% see-through; the box top under it disappears so there's only one translucent layer
      const target = hide ? 0 : 1; f.op += (target - f.op) * Math.min(1, (dt || 0.016) * 8);
      f.roof.opacity = 0.45 + 0.55 * f.op; f.top.opacity = f.op; f.top.visible = f.op > 0.02; f.roof.depthWrite = f.top.depthWrite = f.op > 0.98;
    }
    this.updateCamera(dt, focus, aimA);
    this.gl.render(this.scene, this.camera);
  }
  updateCamera(dt, focus, aimA) {
    // v2: camera centred on the tank (no look-ahead) and sized so the whole view box is on screen
    const k = dt > 0 ? Math.min(1, dt * 6) : 0; this.look.x += (focus.x - this.look.x) * k; this.look.y += (focus.y - this.look.y) * k;
    const cam = this.camera, vf = cam.fov * DEG / 2, pitch = 54 * DEG, tanH = Math.tan(vf), tanW = tanH * cam.aspect;
    const dist = Math.max((CFG.viewHalfW + 2) / tanW, (CFG.viewHalfH + 4) * Math.sin(pitch) * 1.1 / tanH) * (this.zoom || 1); cam.position.set(this.look.x, dist * Math.sin(pitch), -this.look.y + dist * Math.cos(pitch)); cam.lookAt(this.look.x, 0, -this.look.y);
    cam.near = dist * 0.4; cam.far = dist * 2.5; cam.updateProjectionMatrix();
    this.sun.position.set(this.look.x + 35, 100, -this.look.y + 25); this.sun.target.position.set(this.look.x, 0, -this.look.y);
    if (!this.shFit && !(globalThis.TK_FLAGS && TK_FLAGS.oldShadow)) this.fitShadow();
  }
  // v19 battery: the shadow map only needs to cover what is on screen (plus a margin for things casting into view), not a
  // 170 x 170 m square. Same texel size as before (~8 cm), fewer texels and fewer shadow casters drawn.
  fitShadow() {
    const cam = this.camera, sun = this.sun, sc = sun.shadow.camera; cam.updateMatrixWorld(); sun.updateMatrixWorld(); sun.target.updateMatrixWorld();
    sc.position.setFromMatrixPosition(sun.matrixWorld); sc.lookAt(sun.target.position); sc.updateMatrixWorld();
    let x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9; const v = new THREE.Vector3();
    for (const [sx, sy] of [[0, 0], [this.w, 0], [0, this.h], [this.w, this.h], [this.w / 2, 0], [this.w / 2, this.h]]) { const q = this.screenToGround(sx, sy); if (!q) return; for (const z of [0, 12]) { v.set(q.x, z, -q.y).applyMatrix4(sc.matrixWorldInverse); x0 = Math.min(x0, v.x); x1 = Math.max(x1, v.x); y0 = Math.min(y0, v.y); y1 = Math.max(y1, v.y); } }
    const M = 8; sc.left = x0 - M; sc.right = x1 + M; sc.bottom = y0 - M; sc.top = y1 + M; sc.updateProjectionMatrix();
    const tx = Math.min(2048, Math.ceil((sc.right - sc.left) / 0.083 / 64) * 64), ty = Math.min(2048, Math.ceil((sc.top - sc.bottom) / 0.083 / 64) * 64);
    if (sun.shadow.mapSize.x !== tx || sun.shadow.mapSize.y !== ty) { sun.shadow.mapSize.set(tx, ty); if (sun.shadow.map) { sun.shadow.map.dispose(); sun.shadow.map = null; } }
    this.shFit = { w: sc.right - sc.left, h: sc.top - sc.bottom, tx: tx, ty: ty };
  }
  screenToGround(sx, sy) {
    const v = new THREE.Vector3((sx / this.w) * 2 - 1, -(sy / this.h) * 2 + 1, 0.5).unproject(this.camera), o = this.camera.position, d = v.sub(o).normalize();
    if (d.y >= -1e-4) return null; const t = -o.y / d.y; return { x: o.x + d.x * t, y: -(o.z + d.z * t) };
  }
  project(x, y, z) { const v = this.v3.set(x, z, -y).project(this.camera); return { x: (v.x + 1) / 2 * this.w, y: (1 - v.y) / 2 * this.h, ok: v.z < 1 }; }
}

// ==== 08_hud.js ====
// ===== HUD overlay (2D canvas) =====
class Hud {
  constructor(canvas) { this.cv = canvas; this.ctx = canvas.getContext('2d'); this.safeTop = 0; this.safeBot = 0; this.resize(); this.setGame(null); }
  resize() { const dpr = Math.min(window.devicePixelRatio || 1, 2); this.dpr = dpr; this.w = window.innerWidth; this.h = window.innerHeight; this.cv.width = Math.round(this.w * dpr); this.cv.height = Math.round(this.h * dpr); this.cv.style.width = this.w + 'px'; this.cv.style.height = this.h + 'px'; this.mini = null; }
  wipe() { const c = this.ctx; c.setTransform(1, 0, 0, 1, 0, 0); c.clearRect(0, 0, this.cv.width, this.cv.height); }   // v34: the campaign board shows through this canvas
  setGame(g) { this.game = g; this.floats = []; this.feed = []; this.hitDirs = []; this.debugLines = []; this.mini = null; this.lock = null; this.warn = 0; this.time = 0; }
  onEvents(evs, me, debug) {
    const g = this.game;
    for (const e of evs) {
      if (e.k === 'hit') {
        const mine = e.by === me, onMe = e.t === me;
        if (mine || onMe) {
          let txt, col; const r = e.res.result;
          if (r === 'pen') { txt = '-' + e.dealt; col = onMe ? '#ff5a4a' : '#ffe066'; }
          else if (r === 'ricochet') { txt = 'RICOCHET'; col = onMe ? '#9fe0ff' : '#d6dde3'; }
          else { txt = onMe ? 'BLOCKED' : 'NO PEN'; col = onMe ? '#9fe0ff' : '#d6dde3'; }
          this.floats.push({ x: e.x, y: e.y, z: 3, txt: txt, col: col, t: 0, max: 1.5, big: r === 'pen' });
        }
        if (onMe) this.hitDirs.push({ a: Math.atan2(e.by.y - me.y, e.by.x - me.x), t: 0 });
        if (debug && (mine || onMe)) {
          const ev = e.res.ev;
          this.debugLines.unshift((mine ? 'YOU' : e.by.name) + ' > ' + (onMe ? 'YOU' : e.t.name) + ': ' + e.part + ' ' + e.face + ' ' + e.plate.t + 'mm/' + e.plate.s + '\u00b0  imp ' + Math.round(ev.imp / DEG) + '\u00b0  eff ' + (ev.ric ? 'RIC' : Math.round(ev.eff)) + '  pen ' + Math.round(e.pen) + (e.res.roll ? ' (roll ' + Math.round(e.res.roll) + ')' : '') + ' = ' + e.res.result.toUpperCase() + (e.dealt ? ' ' + e.dealt : ''));
          this.debugLines.length = Math.min(this.debugLines.length, 6);
        }
      } else if (e.k === 'kill') {
        this.feed.unshift({ txt: (e.by ? e.by.name + (e.by === me ? ' (you)' : '') : '?') + '  \u2716  ' + e.t.name + (e.t === me ? ' (you)' : ''), col: e.t.team === g.playerTeam ? '#ff9c8c' : '#a6f0a8', t: 0 });
        this.feed.length = Math.min(this.feed.length, 4);
        if (e.by === me) this.floats.push({ x: e.x, y: e.y, z: 4.5, txt: 'DESTROYED', col: '#ffffff', t: 0, max: 2, big: true });
      } else if (e.k === 'spotted' && e.t.team !== g.playerTeam) this.floats.push({ x: e.t.x, y: e.t.y, z: 5, txt: '!', col: '#ff6a5a', t: 0, max: 1.2, big: true, follow: e.t });
    }
  }
  text(c, s, x, y, col, font, align) { c.font = font; c.textAlign = align || 'center'; c.lineWidth = 3; c.strokeStyle = 'rgba(0,0,0,0.65)'; c.strokeText(s, x, y); c.fillStyle = col; c.fillText(s, x, y); }
  rr(c, x, y, w, h, r) { c.beginPath(); c.moveTo(x + r, y); c.arcTo(x + w, y, x + w, y + h, r); c.arcTo(x + w, y + h, x, y + h, r); c.arcTo(x, y + h, x, y, r); c.arcTo(x, y, x + w, y, r); c.closePath(); }
  draw(dt, R, me, focus, inp, opt) {
    const c = this.ctx, g = this.game, W = this.w, H = this.h, st = this.safeTop; this.time += dt;
    c.setTransform(this.dpr, 0, 0, this.dpr, 0, 0); c.clearRect(0, 0, W, H);
    if (!g) return;
    // tank labels
    for (const t of g.tanks) {
      if (!t.alive || t === me || !g.visibleTo(g.playerTeam, t)) continue;
      const p = R.project(t.x, t.y, 3.6); if (!p.ok || p.x < -40 || p.x > W + 40 || p.y < -20 || p.y > H + 20) continue;
      const ally = t.team === g.playerTeam, bw = 40, f = clamp(t.hp / t.maxHp, 0, 1);
      c.fillStyle = 'rgba(0,0,0,0.55)'; c.fillRect(p.x - bw / 2 - 1, p.y - 1, bw + 2, 6);
      c.fillStyle = ally ? '#5fd36a' : '#ff5a4a'; c.fillRect(p.x - bw / 2, p.y, bw * f, 4);
      this.text(c, t.name + (opt.showTier && t.tier != null ? ' \u00b7 ' + ['Rookie', 'Regular', 'Veteran'][t.tier] : ''), p.x, p.y - 4, ally ? '#e2ffe6' : '#ffe0da', '600 10px system-ui,sans-serif');
      // v7: other targetable enemies get faint white brackets - tap one to switch to it
      if (this.lock && this.lock !== t && this.targets && this.targets.includes(t)) { c.strokeStyle = 'rgba(255,255,255,0.55)'; c.lineWidth = 1.5; const q = R.project(t.x, t.y, 1.2), s = 18; c.beginPath(); for (const [sx, sy] of [[-1, -1], [1, -1], [1, 1], [-1, 1]]) { c.moveTo(q.x + sx * s, q.y + sy * s * 0.8 - sy * 6); c.lineTo(q.x + sx * s, q.y + sy * s * 0.8); c.lineTo(q.x + sx * s - sx * 6, q.y + sy * s * 0.8); } c.stroke(); }
      // v48 (Logan): no 'NO SHOT' label over the target
      if (this.lock === t) { c.strokeStyle = this.lockShot ? '#ffd23f' : 'rgba(200,200,200,0.85)'; c.lineWidth = 2; const q = R.project(t.x, t.y, 1.2), s = 20; c.beginPath(); for (const [sx, sy] of [[-1, -1], [1, -1], [1, 1], [-1, 1]]) { c.moveTo(q.x + sx * s, q.y + sy * s * 0.8 - sy * 7); c.lineTo(q.x + sx * s, q.y + sy * s * 0.8); c.lineTo(q.x + sx * s - sx * 7, q.y + sy * s * 0.8); } c.stroke(); }
    }
    // v54 (Logan): your own tank is named for the first 10 seconds of the battle, then the label fades out
    if (me.alive && g.time < 10) { const p = R.project(me.x, me.y, 0); if (p.ok) { c.globalAlpha = clamp((10 - g.time) / 2, 0, 1); const s = 'YOU \u00b7 ' + me.name; c.font = '800 12px system-ui,sans-serif'; const w = c.measureText(s).width + 16, y = p.y + 72;   // below the tank and its health bar, clear of the aim line
      c.fillStyle = 'rgba(20,18,6,0.8)'; this.rr(c, p.x - w / 2, y - 14, w, 20, 10); c.fill(); c.strokeStyle = '#ffd23f'; c.lineWidth = 1.5; c.stroke(); c.fillStyle = '#ffd23f'; c.textAlign = 'center'; c.fillText(s, p.x, y); c.globalAlpha = 1; } }
    if (me.alive && opt.goal) { // destination + route
      const pts = [R.project(me.x, me.y, 0.1)]; if (opt.path) for (let i = opt.pathI || 0; i < opt.path.length; i++) pts.push(R.project(opt.path[i].x, opt.path[i].y, 0.1));
      c.setLineDash([4, 6]); c.strokeStyle = 'rgba(140,230,255,0.75)'; c.lineWidth = 2; c.beginPath(); pts.forEach((p, i) => i ? c.lineTo(p.x, p.y) : c.moveTo(p.x, p.y)); c.stroke(); c.setLineDash([]);
      const q = R.project(opt.goal.x, opt.goal.y, 0.1); c.strokeStyle = 'rgba(140,230,255,0.95)'; c.lineWidth = 2.5; c.beginPath(); c.ellipse(q.x, q.y, 12, 8, 0, 0, 7); c.stroke();
    }
    if (me.alive) { this.drawHalo(c, R, me); this.drawAim(c, R, me, inp, opt); }
    // floating text
    for (const f of this.floats) { f.t += dt; const k = f.t / f.max; const fx = f.follow ? f.follow.x : f.x, fy = f.follow ? f.follow.y : f.y; const p = R.project(fx, fy, f.z); c.globalAlpha = clamp(1.6 - k * 1.6, 0, 1); this.text(c, f.txt, p.x, p.y - k * 26, f.col, (f.big ? '800 17px' : '700 13px') + ' system-ui,sans-serif'); c.globalAlpha = 1; }
    this.floats = this.floats.filter(f => f.t < f.max);
    // hit direction
    if (me.alive) { const p = R.project(me.x, me.y, 1); for (const hd of this.hitDirs) { hd.t += dt; const a = -hd.a; c.strokeStyle = 'rgba(255,60,40,' + clamp(1 - hd.t / 1.6, 0, 1) + ')'; c.lineWidth = 7; c.beginPath(); c.arc(p.x, p.y, 62, a - 0.32, a + 0.32); c.stroke(); } }
    this.hitDirs = this.hitDirs.filter(h => h.t < 1.6);
    this.drawTop(c, me, st); this.drawMinimap(c, me, st);
    // kill feed
    let fy = st + 76; for (const f of this.feed) { f.t += dt; if (f.t > 7) continue; c.globalAlpha = clamp(7 - f.t, 0, 1); this.text(c, f.txt, 10, fy, f.col, '600 11px system-ui,sans-serif', 'left'); fy += 15; c.globalAlpha = 1; }
    this.feed = this.feed.filter(f => f.t < 7);
    // sixth sense
    // sixth sense: lamp stays up the whole time enemies can see you; big alert when it first lights
    const lit = me.alive && !g.over && g.litBy(1 - me.team, me);
    if (lit && !this.wasLit) this.alertT = 0; this.wasLit = lit;
    if (lit) {
      this.alertT = (this.alertT || 0) + dt; const a = this.alertT, x = W / 2, y = st + 84;
      if (a < 0.9) { // screen-edge flash + expanding ring + banner
        const k = 1 - a / 0.9, gr = c.createRadialGradient(W / 2, H / 2, Math.min(W, H) * 0.35, W / 2, H / 2, Math.max(W, H) * 0.75); gr.addColorStop(0, 'rgba(255,140,0,0)'); gr.addColorStop(1, 'rgba(255,140,0,' + (0.55 * k) + ')'); c.fillStyle = gr; c.fillRect(0, 0, W, H);
        c.strokeStyle = 'rgba(255,170,30,' + k + ')'; c.lineWidth = 4; c.beginPath(); c.arc(x, y, 18 + a * 90, 0, 7); c.stroke();
        this.text(c, 'SPOTTED!', W / 2, H * 0.32, 'rgba(255,200,80,' + Math.min(1, k * 1.5) + ')', '900 ' + Math.round(30 + 10 * k) + 'px system-ui,sans-serif');
      }
      const s = a < 0.5 ? 2.0 - 2.0 * a : 1 + 0.08 * Math.sin(a * 6), R0 = 27 * Math.max(1, s);   // v7: bigger steady lamp
      c.fillStyle = 'rgba(255,170,30,0.97)'; c.beginPath(); c.arc(x, y, R0, 0, 7); c.fill(); c.strokeStyle = '#3a2400'; c.lineWidth = 2.5; c.stroke();
      this.text(c, '!', x, y + R0 * 0.42, '#3a2400', '900 ' + Math.round(R0 * 1.25) + 'px system-ui,sans-serif');
      this.text(c, 'SPOTTED', x, y + R0 + 17, '#ffbf40', '900 14px system-ui,sans-serif');
    }
    this.drawSticks(c, inp);
    if (opt.debug && this.debugLines.length) { let y = H - this.safeBot - 96; for (const l of this.debugLines) { this.text(c, l, 8, y, '#f0f0f0', '500 9.5px ui-monospace,Menlo,monospace', 'left'); y -= 12; } }
    if (inp.ffBtn) { const b = inp.ffBtn, on = inp.ff.active; c.fillStyle = on ? 'rgba(255,210,63,0.85)' : 'rgba(20,20,20,0.55)'; c.strokeStyle = '#ffd23f'; c.lineWidth = 3; c.beginPath(); c.arc(b.x, b.y, b.r, 0, 7); c.fill(); c.stroke();   // v18 fast-forward
      const col = on ? '#1a1a1a' : '#ffd23f'; c.fillStyle = col; for (const dx of [-15, 3]) { c.beginPath(); c.moveTo(b.x + dx, b.y - 15); c.lineTo(b.x + dx + 16, b.y - 3); c.lineTo(b.x + dx, b.y + 9); c.closePath(); c.fill(); }
      this.text(c, on ? '10\u00d7 SPEED' : 'HOLD 10\u00d7', b.x, b.y + 28, col, '800 12px system-ui,sans-serif'); }
    if (!me.alive) this.text(c, focus === me ? 'Destroyed' + (opt.specIn > 0 ? ' \u00b7 watching an ally in ' + Math.ceil(opt.specIn) : '') : 'Watching ' + focus.name + (focus.alive ? '  ' + focus.hp + ' / ' + focus.maxHp : '  (destroyed)'), W / 2, st + 100, '#ffffff', '700 14px system-ui,sans-serif');
    if (inp.specBtn) { const b = inp.specBtn; c.fillStyle = 'rgba(20,20,20,0.55)'; c.strokeStyle = '#cfe8ff'; c.lineWidth = 3; c.beginPath(); c.arc(b.x, b.y, b.r, 0, 7); c.fill(); c.stroke();   // v32 next ally
      c.fillStyle = '#cfe8ff'; c.beginPath(); c.moveTo(b.x - 10, b.y - 16); c.lineTo(b.x + 8, b.y - 4); c.lineTo(b.x - 10, b.y + 8); c.closePath(); c.fill(); c.fillRect(b.x + 9, b.y - 16, 4, 24); this.text(c, 'NEXT TANK', b.x, b.y + 26, '#cfe8ff', '800 10px system-ui,sans-serif'); }
    // v32 start: 3-2-1 then GO
    if (opt.pre && opt.pre.phase === 'count') { const tt = Math.max(0, opt.pre.t), n = Math.max(1, Math.ceil(tt)), fr = tt - Math.floor(tt) || (tt > 0 ? 1 : 0), k = fr * fr;
      c.fillStyle = 'rgba(10,12,8,' + (0.25 * clamp(tt / opt.pre.total, 0, 1)) + ')'; c.fillRect(0, 0, W, H);
      this.text(c, 'GET READY', W / 2, H * 0.27, '#ffd23f', '900 20px system-ui,sans-serif'); this.text(c, (MAP_NAMES[g.map.kind] || '').toUpperCase(), W / 2, H * 0.27 + 24, '#ffffff', '800 13px system-ui,sans-serif'); c.globalAlpha = clamp(0.35 + fr * 1.4, 0, 1); this.text(c, String(n), W / 2, H * 0.27 + 110 + 20 * k, '#ffffff', '900 ' + Math.round(120 + 70 * k) + 'px system-ui,sans-serif'); c.globalAlpha = 1; }
    if (opt.go > 0) { const k = clamp(opt.go, 0, 1), a = 1 - k; c.strokeStyle = 'rgba(255,210,63,' + k + ')'; c.lineWidth = 6; c.beginPath(); c.arc(W / 2, H * 0.36, 60 + a * 220, 0, 7); c.stroke(); c.globalAlpha = Math.min(1, k * 2); this.text(c, 'GO!', W / 2, H * 0.36 + 34, '#ffd23f', '900 ' + Math.round(96 + 40 * a) + 'px system-ui,sans-serif'); c.globalAlpha = 1; }
    if (!inp.touched && g.time < 14 && me.alive && !(opt.pre && opt.pre.phase === 'pick')) {
      const y = H - this.safeBot - 150, f = '700 12px system-ui,sans-serif', f2 = '600 12px system-ui,sans-serif';
      if (inp.mode === 'tap') { this.text(c, 'TAP or HOLD on the map: your tank drives there', W / 2, y, '#ffffff', f); this.text(c, 'FIRE circle: tap = fire.  Tap a tank to switch target', W / 2, y + 18, '#ffffff', f2); }
      else if (inp.mode === 'one') { this.text(c, 'ONE THUMB anywhere: push the way you want to drive', W / 2, y, '#ffffff', f); this.text(c, 'The gun fires itself on a green or yellow aim.  Tap a tank to switch target', W / 2, y + 18, '#ffffff', f2); }
      else if (inp.mode === 'one2') { this.text(c, 'ONE THUMB anywhere: push to drive, hold still near the start to stop', W / 2, y, '#ffffff', f); this.text(c, 'Let go to fire.  Tap a tank to switch target', W / 2, y + 18, '#ffffff', f2); }
      else { this.text(c, (inp.aimRight ? 'RIGHT' : 'LEFT') + ' thumb: TAP to fire.  Tap a tank to switch target', W / 2, y, '#ffffff', f); this.text(c, (inp.aimRight ? 'LEFT' : 'RIGHT') + ' thumb: ' + (inp.mode === 'tank' ? 'stick = tank (up fwd, down back, sideways = pivot)' : 'push the way you want to drive'), W / 2, y + 18, '#ffffff', f2); }
    }
    if (inp.mode === 'tap' && me.alive) { const z = inp.fireZone(); c.fillStyle = 'rgba(255,190,60,0.13)'; c.strokeStyle = 'rgba(255,190,60,0.55)'; c.lineWidth = 2; c.beginPath(); c.arc(z.x, z.y, z.r, 0, 7); c.fill(); c.stroke(); this.text(c, 'FIRE', z.x, z.y + 5, 'rgba(255,214,130,0.9)', '800 15px system-ui,sans-serif'); if (this.nTargets > 1) this.text(c, '\u25C0 swipe \u25B6', z.x, z.y + 22, 'rgba(255,214,130,0.8)', '700 10px system-ui,sans-serif'); }
    if (inp.showSwitch) { // v8: SWITCH TARGET button above the usual aim-thumb spot
      const b = inp.switchBtn(), fl = inp.switchFlash && performance.now() - inp.switchFlash < 200;
      c.fillStyle = fl ? 'rgba(255,210,63,0.55)' : 'rgba(20,20,20,0.45)'; c.strokeStyle = '#ffd23f'; c.lineWidth = 2; c.beginPath(); c.arc(b.x, b.y, b.r, 0, 7); c.fill(); c.stroke();
      this.text(c, '\u21C4', b.x, b.y + 3, '#ffd23f', '900 20px system-ui,sans-serif'); this.text(c, 'TARGET', b.x, b.y + 15, '#ffd23f', '800 8px system-ui,sans-serif');
    }
    this.text(c, VERSION, W - 6, H - this.safeBot - 4, 'rgba(255,255,255,0.6)', '500 9px system-ui,sans-serif', 'right');
  }
  drawAim(c, R, me, inp, opt) {
    const g = this.game, tr = g.aimTrace(me, g.playerTeam), L = tr.dist, r = g.dispRad(me), bl = me.d.gun.barrel + 1;
    const p0 = R.project(tr.x0 + Math.cos(me.tur) * bl, tr.y0 + Math.sin(me.tur) * bl, 2.0), p1 = R.project(tr.x, tr.y, 1.6);
    let col = 'rgba(255,255,255,0.9)';
    if (tr.tank) col = tr.p > 0.7 ? '#4cff6a' : tr.p > 0.3 ? '#ffd23f' : '#ff4a3a';
    c.lineWidth = 1; c.strokeStyle = 'rgba(255,255,255,0.28)'; const ends = [];
    for (const sd of [-1, 1]) { const a = me.tur + sd * r; const q = R.project(tr.x0 + Math.cos(a) * L, tr.y0 + Math.sin(a) * L, 1.6); ends.push(q); c.beginPath(); c.moveTo(p0.x, p0.y); c.lineTo(q.x, q.y); c.stroke(); }
    c.setLineDash([6, 5]); c.strokeStyle = col; c.globalAlpha = 0.75; c.lineWidth = 1.5; c.beginPath(); c.moveTo(p0.x, p0.y); c.lineTo(p1.x, p1.y); c.stroke(); c.setLineDash([]); c.globalAlpha = 1;
    const rad = Math.max(5, Math.hypot(ends[0].x - ends[1].x, ends[0].y - ends[1].y) / 2);
    c.strokeStyle = col; c.lineWidth = 2; c.beginPath(); c.arc(p1.x, p1.y, rad, 0, 7); c.stroke();
    if (tr.tank && opt.debug) this.text(c, Math.round(tr.p * 100) + '% ' + tr.face, p1.x, p1.y - rad - 10, col, '700 11px system-ui,sans-serif');
    if (this.warn > 0) { this.warn -= 1 / 60; this.text(c, 'RELOADING', p1.x, p1.y + rad + 18, '#ffffff', '800 12px system-ui,sans-serif'); }
  }
  drawTop(c, me, st) {
    const g = this.game, W = this.w, tl = Math.max(0, CFG.matchTime - g.time), mm = Math.floor(tl / 60), ss = Math.floor(tl % 60);
    const a0 = g.alive(g.playerTeam), a1 = g.alive(1 - g.playerTeam), bw = 132, x = W / 2 - bw / 2 - 30, y = st + 8;
    c.fillStyle = 'rgba(20,24,18,0.62)'; this.rr(c, x, y, bw, 34, 9); c.fill();
    this.text(c, mm + ':' + (ss < 10 ? '0' : '') + ss, x + bw / 2, y + 23, '#ffffff', '800 17px system-ui,sans-serif');
    this.text(c, String(a0), x + 18, y + 24, '#7dff8a', '900 18px system-ui,sans-serif'); this.text(c, String(a1), x + bw - 18, y + 24, '#ff7a6a', '900 18px system-ui,sans-serif');
    // pause button
    c.fillStyle = 'rgba(20,24,18,0.62)'; this.rr(c, 8, st + 8, 36, 34, 9); c.fill(); c.fillStyle = '#fff'; c.fillRect(19, st + 17, 4, 16); c.fillRect(29, st + 17, 4, 16);
    this.text(c, 'DMG ' + me.stats.dmg, 10, st + 58, '#ffe066', '800 12px system-ui,sans-serif', 'left');
  }
  drawMinimap(c, me, st) {
    const g = this.game, m = g.map, mw = Math.round(Math.min(74, this.w * 0.19)), mh = Math.round(mw * m.H / m.W), x0 = this.w - mw, y0 = st, sx = mw / m.W;
    if (!this.mini || this.mini.w !== mw) {
      const cv = document.createElement('canvas'), k = 2; cv.width = mw * k; cv.height = mh * k; const q = cv.getContext('2d'); q.scale(k * sx, k * sx);
      q.fillStyle = '#7d9a5a'; q.fillRect(0, 0, m.W, m.H);
      const F = { city: '#9d988a', street: '#b6af9c', road: '#b39468', wheat: '#c9b25e', plowed: '#86684a', crops: '#6f9548', yard: '#a08b68', court: '#a89c82', meadow: '#8fb562' };
      for (const z of m.zones) { q.fillStyle = F[z.k] || '#888'; q.fillRect(z.x0, m.H - z.y1, z.x1 - z.x0, z.y1 - z.y0); }
      q.fillStyle = '#3f7fae'; for (const w of m.water) q.fillRect(w.x0, m.H - w.y1, w.x1 - w.x0, w.y1 - w.y0);   // v46 rivers + bridges
      q.fillStyle = '#8a6a44'; for (const b of m.bridges) q.fillRect(b.x0, m.H - b.y1, b.x1 - b.x0, b.y1 - b.y0);
      q.fillStyle = '#3f5a32'; for (const b of m.bushes) { q.beginPath(); q.arc(b.x, m.H - b.y, b.r, 0, 7); q.fill(); }
      q.fillStyle = '#4a4640'; for (const b of m.solids) q.fillRect(b.x0, m.H - b.y1, b.x1 - b.x0, b.y1 - b.y0);
      this.mini = { w: mw, cv: cv };
    }
    c.fillStyle = 'rgba(0,0,0,0.5)'; c.fillRect(x0 - 2, y0 - 2, mw + 4, mh + 4); c.drawImage(this.mini.cv, x0, y0, mw, mh);
    const P = (x, y) => [x0 + x * sx, y0 + (m.H - y) * sx];
    c.fillStyle = '#777065'; for (const w of m.walls) if (w.alive) { const p = P(w.x0, w.y1); c.fillRect(p[0], p[1], Math.max(1, (w.x1 - w.x0) * sx), Math.max(1, (w.y1 - w.y0) * sx)); }
    c.font = '700 7px system-ui,sans-serif'; c.textAlign = 'center';
    if (me.alive) { const p = P(me.x, me.y); c.strokeStyle = 'rgba(255,255,255,0.55)'; c.lineWidth = 1; c.setLineDash([3, 3]); c.strokeRect(p[0] - CFG.viewHalfW * sx, p[1] - CFG.viewHalfH * sx, CFG.viewHalfW * 2 * sx, CFG.viewHalfH * 2 * sx); c.setLineDash([]); }
    const tri = (x, y, a, s, fill, hollow) => { c.save(); c.translate(x, y); c.rotate(-a); c.beginPath(); c.moveTo(s, 0); c.lineTo(-s * 0.7, s * 0.65); c.lineTo(-s * 0.7, -s * 0.65); c.closePath(); if (hollow) { c.strokeStyle = fill; c.lineWidth = 1.2; c.stroke(); } else { c.fillStyle = fill; c.fill(); c.strokeStyle = 'rgba(0,0,0,0.6)'; c.lineWidth = 0.8; c.stroke(); } c.restore(); };
    for (const t of g.tanks) {
      const p = P(t.x, t.y), ally = t.team === g.playerTeam;
      if (!t.alive) { if (ally || g.visibleTo(g.playerTeam, t)) { c.strokeStyle = 'rgba(30,30,30,0.8)'; c.lineWidth = 1.5; c.beginPath(); c.moveTo(p[0] - 3, p[1] - 3); c.lineTo(p[0] + 3, p[1] + 3); c.moveTo(p[0] + 3, p[1] - 3); c.lineTo(p[0] - 3, p[1] + 3); c.stroke(); } continue; }
      if (t === me) continue;
      if (ally) tri(p[0], p[1], t.h, 4.5, '#6dff7c');
      else if (g.visibleTo(g.playerTeam, t)) tri(p[0], p[1], t.h, 4.5, '#ff4a3a');
      else { const kn = t.known[g.playerTeam]; if (kn && g.time - kn.t < CFG.mapMemory) { const q = P(kn.x, kn.y); c.globalAlpha = 1 - (g.time - kn.t) / CFG.mapMemory; c.strokeStyle = '#ff7a6a'; c.lineWidth = 1.2; c.beginPath(); c.arc(q[0], q[1], 3.5, 0, 7); c.stroke(); c.globalAlpha = 1; } }
    }
    if (me.alive) { const p = P(me.x, me.y); tri(p[0], p[1], me.h, 6, '#ffffff'); c.strokeStyle = 'rgba(255,255,160,0.9)'; c.lineWidth = 1; c.beginPath(); c.moveTo(p[0], p[1]); c.lineTo(p[0] + Math.cos(me.tur) * 12, p[1] - Math.sin(me.tur) * 12); c.stroke(); }
  }
  // v2: reload halo around the player's tank + small HP bar under it
  drawHalo(c, R, me) {
    const N = 48, rad = 4.4, pts = [];
    for (let i = 0; i <= N; i++) { const a = Math.PI / 2 - i / N * Math.PI * 2; pts.push(R.project(me.x + Math.cos(a) * rad, me.y + Math.sin(a) * rad, 0.15)); }
    const rmax = me.d.gun.reload * CFG.reloadScale, p = 1 - clamp(me.reload / rmax, 0, 1), ready = me.reload <= 0;
    const path = n => { c.beginPath(); c.moveTo(pts[0].x, pts[0].y); for (let i = 1; i <= n; i++) c.lineTo(pts[i].x, pts[i].y); };
    c.lineCap = 'round'; c.lineJoin = 'round';
    path(N); c.strokeStyle = me.fullBush && me.d.cls !== 'heavy' ? 'rgba(30,110,30,0.8)' : me.inBush ? 'rgba(150,120,30,0.7)' : 'rgba(0,0,0,0.4)'; c.lineWidth = 7; c.stroke();
    if (ready) { path(N); c.strokeStyle = 'rgba(110,255,130,0.95)'; c.lineWidth = 3.5; c.stroke(); }
    else if (p > 0.01) { path(Math.max(1, Math.round(p * N))); c.strokeStyle = 'rgba(255,214,90,0.95)'; c.lineWidth = 3.5; c.stroke(); }
    c.lineCap = 'butt';
    // hull-front chevron on the ring
    const tip = R.project(me.x + Math.cos(me.h) * (rad + 1.5), me.y + Math.sin(me.h) * (rad + 1.5), 0.15), l1 = R.project(me.x + Math.cos(me.h + 0.22) * rad, me.y + Math.sin(me.h + 0.22) * rad, 0.15), l2 = R.project(me.x + Math.cos(me.h - 0.22) * rad, me.y + Math.sin(me.h - 0.22) * rad, 0.15);
    c.fillStyle = 'rgba(255,255,255,0.95)'; c.strokeStyle = 'rgba(0,0,0,0.6)'; c.lineWidth = 1.2; c.beginPath(); c.moveTo(tip.x, tip.y); c.lineTo(l1.x, l1.y); c.lineTo(l2.x, l2.y); c.closePath(); c.fill(); c.stroke();
    const b = R.project(me.x, me.y - 5.8, 0), bw = 46, f = clamp(me.hp / me.maxHp, 0, 1);
    c.fillStyle = 'rgba(0,0,0,0.6)'; c.fillRect(b.x - bw / 2 - 1, b.y - 1, bw + 2, 7);
    c.fillStyle = f > 0.5 ? '#5fd36a' : f > 0.25 ? '#ffd23f' : '#ff5a4a'; c.fillRect(b.x - bw / 2, b.y, bw * f, 5);
  }
  drawBottom(c, me, opt) {
    if (!me.alive) return;
    const W = this.w, H = this.h - this.safeBot, bw = Math.min(220, W * 0.56), x = W / 2 - bw / 2, y = H - 52;
    c.fillStyle = 'rgba(20,24,18,0.62)'; this.rr(c, x - 8, y - 18, bw + 16, 58, 10); c.fill();
    this.text(c, me.name, x, y - 4, '#ffffff', '700 12px system-ui,sans-serif', 'left');
    this.text(c, me.hp + ' / ' + me.maxHp, x + bw, y - 4, '#ffffff', '700 12px system-ui,sans-serif', 'right');
    const f = me.hp / me.maxHp; c.fillStyle = 'rgba(0,0,0,0.5)'; c.fillRect(x, y, bw, 9); c.fillStyle = f > 0.5 ? '#5fd36a' : f > 0.25 ? '#ffd23f' : '#ff5a4a'; c.fillRect(x, y, bw * f, 9);
    const rmax = me.d.gun.reload * CFG.reloadScale, rl = me.reload; c.fillStyle = 'rgba(0,0,0,0.5)'; c.fillRect(x, y + 15, bw, 6); c.fillStyle = rl > 0 ? '#e8e8e8' : '#7dff8a'; c.fillRect(x, y + 15, bw * (1 - rl / rmax), 6);
    this.text(c, rl > 0 ? 'Reload ' + rl.toFixed(1) + 's' : 'READY', x, y + 34, rl > 0 ? '#dddddd' : '#7dff8a', '700 11px system-ui,sans-serif', 'left');
    this.text(c, (me.inBush && me.d.cls === 'heavy' ? 'Heavy: bushes don\'t hide you  ' : me.fullBush ? 'Hidden in bush  ' : me.inBush ? 'Sticking out of bush  ' : '') + 'Aim ' + Math.max(0, Math.round(100 / me.dispF)) + '%', x + bw, y + 34, '#cfe8ff', '600 11px system-ui,sans-serif', 'right');
  }
  drawSticks(c, inp) {
    const a = inp.aim;
    if (a.active && !inp.autoAim) { // v8: turret joystick with dead zone (no targets)
      const dx = a.x - a.ox, dy = a.y - a.oy, d = Math.hypot(dx, dy), R = 56, k = d > R ? R / d : 1;
      c.fillStyle = 'rgba(255,190,60,0.10)'; c.strokeStyle = 'rgba(255,190,60,0.5)'; c.lineWidth = 2; c.beginPath(); c.arc(a.ox, a.oy, R, 0, 7); c.fill(); c.stroke();
      c.fillStyle = 'rgba(255,255,255,0.16)'; c.beginPath(); c.arc(a.ox, a.oy, 14, 0, 7); c.fill();
      c.fillStyle = 'rgba(255,190,60,0.85)'; c.beginPath(); c.arc(a.ox + dx * k, a.oy + dy * k, 17, 0, 7); c.fill();
      this.text(c, 'aim turret \u00B7 tap = FIRE', a.ox, a.oy + R + 18, '#ffd27a', '700 11px system-ui,sans-serif');
    }
    for (const [st, isAim] of [[inp.drive, false]]) {
      if (!st.active) continue; const dx = st.x - st.ox, dy = st.y - st.oy, d = Math.hypot(dx, dy), R = 56, k = d > R ? R / d : 1;
      c.fillStyle = isAim ? 'rgba(255,190,60,0.14)' : 'rgba(255,255,255,0.12)'; c.strokeStyle = isAim ? 'rgba(255,190,60,0.6)' : 'rgba(255,255,255,0.45)'; c.lineWidth = 2;
      c.beginPath(); c.arc(st.ox, st.oy, R, 0, 7); c.fill(); c.stroke();
      c.fillStyle = isAim ? 'rgba(255,190,60,0.7)' : 'rgba(255,255,255,0.6)'; c.beginPath(); c.arc(st.ox + dx * k, st.oy + dy * k, 22, 0, 7); c.fill();
      if (isAim) this.text(c, 'release = FIRE', st.ox, st.oy + R + 16, '#ffd27a', '700 11px system-ui,sans-serif');
    }
  }
}

// ==== 09_input.js ====
// ===== touch input: two relative (floating) joysticks =====
class Input {
  constructor(el) {
    this.el = el; this.aim = { active: false }; this.drive = { active: false }; this.aimRight = localStorage.getItem('tk_aimside') !== 'left';   // v2 default: drive left, aim right
    this.fireQueued = false; this.keys = {}; this.swipes = []; this.autoAim = false;
    this.mode = localStorage.getItem('tk_drive') || 'point';   // 'point' | 'tank' | 'tap' | 'one' (one thumb, auto-fire) | 'one2' (one thumb, fire on release)
    try { this.thumb = JSON.parse(localStorage.getItem('tk_thumb') || 'null'); } catch (er) { this.thumb = null; }   // where the aim thumb usually lands
    this.showSwitch = false;
    this.dest = { active: false, fresh: false }; this.onPause = null; this.pauseRect = { x: 4, y: 4, w: 46, h: 44 }; this.touched = false;
    this.ffBtn = null; this.specBtn = null; this.onSpec = null; this.ff = { active: false, id: null };   // v18: hold-to-fast-forward after the player dies
    el.addEventListener('pointerdown', e => this.down(e), { passive: false });
    el.addEventListener('pointermove', e => this.move(e), { passive: false });
    el.addEventListener('pointerup', e => this.up(e, false));
    el.addEventListener('pointercancel', e => this.up(e, true));
    window.addEventListener('keydown', e => { if (!this.keys[e.code]) { if (e.code === 'Space') this.fireQueued = true; if (e.code === 'KeyQ') this.swipes.push(-1); if (e.code === 'KeyE') this.swipes.push(1); } this.keys[e.code] = true; });
    window.addEventListener('keyup', e => { this.keys[e.code] = false; });
  }
  down(e) {
    e.preventDefault(); const x = e.clientX, y = e.clientY, pr = this.pauseRect;
    if (x >= pr.x && x <= pr.x + pr.w && y >= pr.y && y <= pr.y + pr.h) { if (this.onPause) this.onPause(); return; }
    const fb = this.ffBtn; if (fb && !this.ff.active && Math.hypot(x - fb.x, y - fb.y) < fb.r + 14) { this.ff.active = true; this.ff.id = e.pointerId; try { this.el.setPointerCapture(e.pointerId); } catch (er) { } return; }
    const sb = this.specBtn; if (sb && Math.hypot(x - sb.x, y - sb.y) < sb.r + 12) { if (this.onSpec) this.onSpec(); return; }   // v32: watch the next ally
    this.touched = true;
    // v7: touching another visible enemy tank selects it as the target (no drive / fire from that touch)
    if (this.showSwitch) { const b = this.switchBtn(); if (Math.hypot(x - b.x, y - b.y) < b.r + 10) { this.swipes.push(1); this.switchFlash = performance.now(); return; } }
    if (this.pickTank) { const t = this.pickTank(x, y); if (t) { this.picked = t; return; } }
    if (this.oneThumb()) {   // v40 (Logan): one thumb anywhere, left or right, is the drive stick (point & go)
      if (this.drive.active) return; Object.assign(this.drive, { active: true, id: e.pointerId, ox: x, oy: y, x: x, y: y, moved: false, t0: performance.now() }); try { this.el.setPointerCapture(e.pointerId); } catch (er) { } return;
    }
    if (this.mode === 'tap') {
      // tap-to-move: bottom-right FIRE zone = aim thumb (tap = fire); anywhere else = drive destination
      if (this.inFireZone(x, y)) { if (!this.aim.active) { Object.assign(this.aim, { active: true, id: e.pointerId, ox: x, oy: y, x: x, y: y, moved: false, t0: performance.now() }); try { this.el.setPointerCapture(e.pointerId); } catch (er) { } } }
      else if (!this.dest.active) { Object.assign(this.dest, { active: true, fresh: true, id: e.pointerId, x: x, y: y }); try { this.el.setPointerCapture(e.pointerId); } catch (er) { } }
      return;
    }
    const left = x < window.innerWidth / 2, isAim = this.aimRight ? !left : left, st = isAim ? this.aim : this.drive;
    if (st.active) return;
    Object.assign(st, { active: true, id: e.pointerId, ox: x, oy: y, x: x, y: y, moved: false, t0: performance.now() });
    if (isAim) { const t = this.thumb || { x: x, y: y }; this.thumb = { x: t.x * 0.8 + x * 0.2, y: t.y * 0.8 + y * 0.2 }; try { localStorage.setItem('tk_thumb', JSON.stringify(this.thumb)); } catch (er) { } }
    try { this.el.setPointerCapture(e.pointerId); } catch (er) { }
  }
  // SWITCH TARGET button: just above where the aim thumb usually lands (above the FIRE circle in tap mode)
  switchBtn() {
    const W = window.innerWidth, H = window.innerHeight, r = 25;
    if (this.mode === 'tap') { const z = this.fireZone(); return { x: z.x, y: z.y - z.r * 1.25 - r - 8, r: r }; }
    const t = this.thumb || { x: this.aimRight ? W * 0.76 : W * 0.24, y: H * 0.8 };
    return { x: clamp(t.x, r + 8, W - r - 8), y: clamp(t.y - 100, H * 0.45, H - 120), r: r };
  }
  // no targets: v2-style turret joystick - direction = where the gun points, distance past the dead zone = traverse speed
  aimCmd() {
    if (!this.aim.active) return null; const dx = this.aim.x - this.aim.ox, dy = this.aim.y - this.aim.oy, d = Math.hypot(dx, dy); if (d < 14) return null;
    const u = clamp((d - 14) / 52, 0, 1); return { a: Math.atan2(-dy, dx), rate: 0.15 + 0.85 * Math.pow(u, 1.4) };
  }
  fireZone() { const W = window.innerWidth, H = window.innerHeight; return { x: W * 0.78, y: H * 0.8, r: Math.min(W, H) * 0.2 }; }
  inFireZone(x, y) { const z = this.fireZone(); return Math.hypot(x - z.x, y - z.y) < z.r * 1.25; }
  move(e) {
    if (this.dest.active && this.dest.id === e.pointerId) { e.preventDefault(); this.dest.x = e.clientX; this.dest.y = e.clientY; this.dest.fresh = true; return; }
    for (const st of [this.aim, this.drive]) if (st.active && st.id === e.pointerId) {
      e.preventDefault(); st.x = e.clientX; st.y = e.clientY;
      const dx = st.x - st.ox, dy = st.y - st.oy, d = Math.hypot(dx, dy); if (d > 12) st.moved = true;
      // v43 (Logan): the stick base stays exactly where the thumb first landed - it no longer follows a thumb that goes past the ring
    }
  }
  up(e, cancel) {
    // v3: fire = quick TAP with the aim (right) thumb; dragging never fires
    if (this.aim.active && this.aim.id === e.pointerId) { this.aim.active = false; if (!cancel && !this.aim.moved && performance.now() - this.aim.t0 < 350) this.fireQueued = true; }
    if (this.drive.active && this.drive.id === e.pointerId) { this.drive.active = false; if (this.mode === 'one2' && !cancel && !this.noReleaseFire) this.fireQueued = true; }   // v40: one thumb, fire on release
    if (this.dest.active && this.dest.id === e.pointerId) this.dest.active = false;
    if (this.ff.active && this.ff.id === e.pointerId) this.ff.active = false;
  }
  // v5: back to v1 driving - push the way you want to go (screen direction); the tank turns and drives there,
  // reversing if you pull more than ~115 deg away from where it faces
  driveCmd() {
    // v40: 'one2' has a wider dead zone, so you can rest the thumb near where it landed and the tank neither moves nor turns
    if (this.drive.active) { const DZ = this.mode === 'one2' ? 26 : 8, dx = this.drive.x - this.drive.ox, dy = this.drive.y - this.drive.oy, d = Math.hypot(dx, dy); if (d < DZ) return null; return { angle: Math.atan2(-dy, dx), throttle: clamp((d - DZ) / 45, 0, 1) }; }
    const k = this.keys, x = (k.KeyD || k.ArrowRight ? 1 : 0) - (k.KeyA || k.ArrowLeft ? 1 : 0), y = (k.KeyW || k.ArrowUp ? 1 : 0) - (k.KeyS || k.ArrowDown ? 1 : 0);
    if (!x && !y) return null; return { angle: Math.atan2(y, x), throttle: 1 };
  }
  // 'tank' mode: the stick is the tank (up fwd, down reverse, sideways pivot)
  driveTank() {
    if (this.drive.active) {
      const dx = this.drive.x - this.drive.ox, dy = this.drive.y - this.drive.oy, d = Math.hypot(dx, dy); if (d < 8) return { fwd: 0, turn: 0 };
      const m = clamp((d - 8) / 45, 0, 1), ux = dx / d, uy = -dy / d; let fwd = uy * m, turn = ux * m;
      if (Math.abs(uy) < 0.34) fwd = 0; if (Math.abs(ux) < 0.26) turn = 0; return { fwd: fwd, turn: clamp(turn * 1.3, -1, 1) };
    }
    const k = this.keys; return { fwd: (k.KeyW || k.ArrowUp ? 1 : 0) - (k.KeyS || k.ArrowDown ? 1 : 0), turn: (k.KeyD || k.ArrowRight ? 1 : 0) - (k.KeyA || k.ArrowLeft ? 1 : 0) };
  }
  consumeSwipe() { const s = this.swipes.length ? this.swipes.reduce((a, b) => a + b, 0) : 0; this.swipes = []; return s; }
  // v3: slide left/right turns the turret that way; further = faster; dead zone in the middle. Returns -1..1 (+ = counter-clockwise)
  aimTurn() {
    const k = this.keys; if (!this.aim.active) return (k.KeyJ ? 1 : 0) - (k.KeyL ? 1 : 0);
    const dx = this.aim.x - this.aim.ox, DZ = 12; if (Math.abs(dx) < DZ) return 0;
    const u = clamp((Math.abs(dx) - DZ) / 58, 0, 1); return -Math.sign(dx) * (0.06 + 0.94 * Math.pow(u, 1.6));
  }
  consumeFire() { const f = this.fireQueued; this.fireQueued = false; return f; }
  oneThumb() { return this.mode === 'one' || this.mode === 'one2'; }
  reset() { this.aim.active = false; this.drive.active = false; this.fireQueued = false; this.touched = false; this.swipes = []; this.picked = null; this.dest.active = false; this.dest.fresh = false; }
}

// ==== 09a_campaign.js ====
// ===== campaign (v37): dice for the draft and the turn order, a fixed rotation, supplies at the start of your own turn, attack as
// often as you can pay for (each extra attack in a turn costs more). One treasury, forces bought per battle.
// Pure logic (no DOM): also runs headless in test/campsim.mjs =====
const CAMP = {
  // v54: supplies a factory takes off one tank in each battle. test/rules.mjs (Total War, 1,000 campaigns): the old 'most expensive
  // tank free' saved its owner 4.2-5.2 supplies per factory per turn (4-5 depots); this saves 1.0-1.5 (about one depot)
  factoryOff: 1,
  // v55 (Logan: 'why surrender at 40%?'): how rivals decide to defend (botDefence). test/rules.mjs, War chest, every seat the rival AI
  // (1,000-1,500 campaigns per cell, Blitz / Offensive / Total War):
  //   old     gives up 68/63/59% of the attacks it could fight at 40%+ with all it holds; hopeless defenses 5/6/5%; 13/14/15 days
  //   all     fights any fair fight with everything: gives up none, but attackers then bring overwhelming forces - hopeless
  //           18-25%, and 18-27% for the auto-player standing in for you. Beats the old rule head to head (62-71% of wins on 50% of seats)
  //   allx    defends like 'all' while attackers still size their forces for the old defense: gives up none of them (3-4% of all
  //           attacks), hopeless 10/11/11%, 10/12/12 days (auto-player 8/8/7 vs 12/12/11), 2x the battles; wins 61-70% head to head
  //   fair / fair50 (spend what it can spare beyond the capital reserve when 40%+ is in reach): still gives up 27-38%, 16-18 days
  // Under Attack fee / Survivors (no fee to the defender) allx costs the defender more: with the auto-player for you on the old rule,
  // hopeless defenses for it rose 19/15/11 -> 25/22/17% (fee) and 25/23/19 -> 36/29/28% (survivors) while give-ups fell from 67-81%
  // to 28-55% of attacks. War chest: 8-10% either way. est (v55) = battles to win with every attack now fought
  defMode: 'allx',
  // v59 tier 3 (WoT 8, Offensive + Total War campaigns started from v59): worth 2.6 tier 1 tanks (model.w8, test/t3fit.mjs: 3,120 bot
  // battles, 95% 2.57-2.66). Price 5 picked with test/rules.mjs (Attack fee, 600 campaigns a cell; off / 5 / 6): Total War all-AI seats
  // 27/21/19/18/16 -> 25/20/18/20/18 / 26/23/18/17/16, hopeless defenses 29 -> 27 / 26%, days p90 (auto-player) 10 -> 15 / 17,
  // tier 3 in 8% of attacks and 20 / 24% of defenses (a defender can now spend more than 4 tier 2 = 12)
  cost: { 6: 2, 7: 3, 8: 6 },   /* v60 Logan: tier 3 6 (was 5) so it is used less */      // supplies per tank. Fitted: a tier 7 is worth 1.44 tier 6 tanks in battle (test/teamsim, 1,960 bot battles)
  fortCost: 4, maxFort: 3, maxTanks: 6, defTanks: 4, startCash: 3, cap: Infinity, capDays: 0, seaHop: 4, W: 100, H: 170,   // attackers bring up to 6 tanks, defenders can rush 4 to the front (+ fort tanks); cap = most supplies a country can store
  // v37 (test/turnexp.mjs, 300 campaigns a mode): brake = extra supplies per tank for each attack already made this turn (without it one
  // team swept up to 12 territories in a turn); seatBonus = starting supplies per place in the turn order (moving first was worth 58%
  // vs 27-29% in Blitz; with +2 a place: 34/35/27). look = the draft look-ahead (candidates, play-outs each, weight on exposed borders)
  // v51 (Logan): a border at least minBorder long makes neighbours (was 7: a third of all visible contacts did not count). Shorter
  // contacts get a V notch of water cut into both sides (notchD deep) so tiles that are not neighbours never look as if they touch
  minBorder: 2.5, notchD: 2.2,
  // v57 (Logan: 'pointless to own land' - with +20 a turn and a 30 cap he could not keep a reserve AND attack a rival sitting on
  // 20) - no cap (was 30 since v33, never tested). test/rules.mjs, Attack fee, 400 campaigns a cell, Total / Offensive / Blitz:
  //   keeping 15 in reserve and attacking with the rest won 1 / 2 / 4% with the cap (it could never afford a full attack) and
  //   28 / 29 / 30% without; attacking with everything 22 / 27 / 31% -> 20 / 24 / 28%; keeping 40 back 18 / 18 / 19% (0% capped)
  //   the first team to hold half the map won 77 -> 81% (all-AI Total War); half the map -> the end 4/15 -> 3/9 days (median/p90,
  //   reserve player); rivals in all-AI Total War sat at the cap on 31% of their turns, losing 35% of their income to it
  //   biggest nights for the rivals unchanged (territories you lose in one night p99 12 / 8 / 5); cap 45 or 60 measured the same as
  //   none. capDays (cap = 2-3 days of income, at least 30) did not help: the reserve player still won 4-9% (early income is too small)
  brake: 1, seatBonus: 0, look: { K: 6, reps: 3, wB: 0.25 },
  // v52 (Logan): tanks that survive a battle come home - each side gets back this share of what it paid for its bought tanks
  // still alive at the end (atk = attacking, def = defending; the free light, wall tanks and factory tanks pay nothing back).
  // A battle that is not played out (auto-resolve, rival against rival) draws the winner's survivors from surv: a bought tank
  // survives with chance 1 / (1 + e^-(c0 + c1 x)), x = ln(winner strength / loser strength), fitted on real bot battles
  // (test/survfit.mjs: 1,440 battles, 6,837 bought tanks on the winning side; 65% survive overall, 46% when the winner was the
  // underdog, 76% at 1.4 : 1. Tier 2 tanks outlive tier 1: c0 0.31 vs -0.04)
  // v52 economy (test/econ.mjs, 800-1,500 campaigns per cell): with no refund the auto-player held only 10-15% of the attacks on
  // it and median campaigns had 2-5 real battles; a full refund -> held 23-26%, 5-8 battles, and attacking at fair odds pays as
  // well as hoarding for the rivals. It mostly rewards winning: an even player 35/27/24% -> 42/30/26%, a 15% better one
  // 48/39/30% -> 69/66/50% (Blitz / Offensive / Total War). Hoarding (never spending below 15) wins 3-20% under every rule tried
  // v53: plus one shared roll per battle (how it went: luck x N(0,1) on every tank's odds) - real battles are 14% more spread out than
  // independent tank-by-tank rolls (1,421 battles); luck 0.4 matches that, with c0 +0.02 to keep the average
  surv: { 6: { c0: -0.02, c1: 2.58 }, 7: { c0: 0.33, c1: 2.87 }, 8: { c0: 0.49, c1: 3.03 } }, luck: 0.4,   // v59 tier 3: survfit T3=1, 1,200 battles (79% of winners' tier 3s survive) salvage: 0,   // salvage (test switch): share of a beaten attacker's tank price the defender gets
  // v53 (Logan): the economy rules are a campaign setting (S.rules; a campaign saved before v53 plays 'survivors'). refund = share of
  // the price of bought tanks alive at the end that comes home (atk / def); brake = extra supplies per tank for each attack already
  // made this turn; fee = [first, step]: flat supplies an attack costs on top of its tanks, +step for each attack already made this
  // turn; feeTo = the fee goes to the defender; guard = free tier 1 tanks defending every owned territory, on top of walls.
  // A defender that gives up returns nothing to the attacker (v53, Logan)
  // Picked with test/rules.mjs (600 campaigns per cell to choose, 2,500 to confirm; the auto-player at an even skill; hopeless =
  // attacks on it where the best defense it could afford with everything it held won < 20%; Blitz / Offensive / Total War):
  //   survivors (v52, per-tank brake)          hopeless 24/22/19%  its battles 2/4/4  days 6/5/5
  //   fee [2,2], survivors both sides            19/15/15%                    3/4/4        9/8/6
  //   fee [1,2] to the defender, survivors       4/5/5%                       5/6/6       12/12/8   <- default
  // est = battles to win, 10th-90th percentile, for an auto-player 15% better in battle (1,500 campaigns a cell)
  // Fees to the defender of [2,1] / [2,2] cut hopeless to 1-4% but Blitz ran 19-21 days (p90 48-58) with 2% stalling at day 90.
  // Refunding defenders only was worse every time (r0-1: hopeless 20/19/17% with fee [2,2], longer campaigns): every team is an
  // attacker on its own turn, and without attack refunds it is broke when the counterattack comes. A free guard tank on every
  // territory stalled 14-23% of Total War campaigns. Hoarding (never spending below 15) wins 0-9% under all of them.
  // v56 (Logan): Attack fee is the default (first card on the wizard). v69 (Logan): it is the only rule set - War chest and Survivors
  // are gone from the game (test/rules.mjs still takes their tokens: r0-1_f1-2_t, r0-1_b1); a campaign saved under them plays Attack fee
  rulesets: {
    fee: { name: 'Attack fee', tag: 'Default', refund: { atk: 0, def: 1 }, brake: 0, fee: [0, 3], guard: 0,   /* v69 (Logan): +3 per extra attack (0, 3, 6, 9...). v68 (Logan): the first attack of a turn has no fee (was [2, 2]); +4 per extra attack, not +2: with +2 hopeless defenses rose 33/30/26 -> 43/41/36%, with +4 34/33/29% and campaigns still shorter (p90 days 17/19/22 -> 13/13/14) - test/rules.mjs 'me', 400 a cell */
      lines: ['Your first attack each turn has no fee. Each extra attack that turn costs \u25c63 more than the one before.', 'Defenders that survive a battle pay back what they cost. Attacking tanks are spent, win or lose.'] },
  },
  // v67: est = battles you fight in the campaigns you win, 10th-90th percentile (test/rules.mjs 'me', 400 campaigns a cell)
  // v67 (Logan: 'the meta is to buy the most OP lineup, win, then get them all back'): no rule set pays attackers back any more -
  // every tank you attack with is spent. Defenders' survivors still come home. Saved campaigns play the new rule too
  ruleOld: 'fee', ruleDefault: 'fee',
  // v67 (Logan): warn before an attack that would leave your capital exposed - a rival could then beat the best defense you could
  // buy there at least p of the time, and the attack raised that by rise or more (or made it cross p)
  expose: { p: 0.5, rise: 0.1 },
  // v70 (Logan, Blitz on Hard: once ahead he passed turn after turn up to 80+ supplies and the rivals could do nothing): on Hard and
  // Brutal (diff >= gang.diff) the rivals gang up on a runaway leader - a team whose power (income + stores / bank) is at least lead x
  // the next team's. Against it they plan for the best defense it can really buy (wc: it fights with everything) and strike at odds
  // down to nerve, its land is worth boost x as a target, they keep nothing back for their capitals against it, and they leave each
  // other alone (other < 0: no other rival's land but its capital) - so they save up for a strike instead of bleeding each other.
  // test/rules.mjs, 400 campaigns a cell, 'turtle' = the auto-player passes once its income tops every rival's until its stores stop
  // growing; win once ahead ('me' / 'turtle'), Blitz / Offensive / Total War, at even skill: 60/60 62/62, 60/69 55/57, 53/63 49/52
  // (old / gang); 20% better in battle: 86/94 87/90, 82/93 78/86, 88/94 83/83. Rival-on-rival attacks while you sit: 0.17 -> 0.06 a
  // night (Blitz). Also tried (no help at 20% better): stores decaying, plunder, spoils per capture, cheaper attacks on the leader
  gang: { lead: 1.2, bank: 8, boost: 2, nerve: 0.5, other: -1, wc: true, diff: 2 },
  // v38 (Logan): moving later is made up by a richer capital - a permanent bonus to its supplies a turn (3 -> 4 or 5), by place in
  // the turn order. v40: a captured capital is razed to plain land (worth 1), so the bonus never passes to the captor. hall = 1 + bonus. Fitted with test/campsim.mjs (HALL=...), 2,000
  // campaigns a mode, even auto-player's wins by place: Blitz 38/31/39 (no bonus 45/32/38), Offensive 28/31/31/31 (37/30/23/25),
  // Total War 24/28/20/25/21 (33/26/21/16/18). Keyed by the number of teams.
  // v40 values (2,000-3,000 campaigns a mode, even auto-player's wins by place): Blitz regions [1,0,0] -> 32/33/36 (none: 26/45/39 -
  // moving first AND picking last hurts); Offensive regions need none -> 34/27/31/30; Total War draft [0,1,1,2,2] -> 23/30/20/22/20
  // v44 re-fit after every force came from the slider ladder: Blitz [2,0,0] -> 35/33/31 (2,000; [1,0,0] dropped to 24/40/35);
  // Offensive none -> 27/32/28/26 (1,500); Total War [0,1,1,2,2] -> 24/26/18/19/20 (800)
  // v48: with Blitz sea routes (38% of Blitz maps get one) the first place needs less: +2 -> 38/24/28, +1 -> 37/33/36, none -> 31/37/39
  // v51 refit for the new borders (6000 Total War campaigns: seats 34/32/35/36/31; old [0,1,1,2,2] gave 34/41/33/37/30)
  // v52 refit with survivors coming home (test/hallfit.mjs): moving first got stronger. Blitz [1,0,0] 92/63/58 -> [0,1,1] 72/83/77
  // (6,000; none 86/72/66, [0,0,1] 77/67/82); Offensive none 69/67/61/58 -> [0,0,1,1] 64/61/70/68 (4,000); Total War keeps
  // [0,0,1,2,2]: 55/50/49/56/50 (2,000)
  // v53 (Logan): no more make-up for the turn order - every capital is worth the same (3 a turn); the dice are the luck of the draw.
  // Who wins by place with every seat played by the rival AI (test/rules.mjs bots, 2,500 campaigns, War chest): Blitz 31/36/34,
  // Offensive 23/25/25/27, Total War 27/22/20/17/12
  hall: {},
  hallDays: {},     // v45 experiments: capital bonus only through this day (mode -> day); none = for good
  startBonus: {},   // v45 experiments: one-time starting supplies by place (mode -> list)
  // auto-resolve and the odds shown: your side's strength multiplier per difficulty. Measured in 960 mirrored bot battles (test/diffbattle.mjs):
  // your side won 72 / 53 / 33 / 27% -> 1.11 / 1.02 / 0.93 / 0.90 (+-0.012); Normal is taken as 1
  diffMul: [1.11, 1, 0.92, 0.875],   // v48 re-measured with handicapped-veteran crews: 72.9 / 55.8 / 31.3 / 22.5%
  ab: {},   // test switches (test/campsim.mjs AB=...): oldGoal, oldWant = v36 tank sizing
  // battle model from the same sims: strength = 1.45 (the free light + being there) + n6 + 1.44 n7; P(A wins) = logistic(9.25 ln(Sa / Sb))
  model: { base: 1.45, w6: 1, w7: 1.44, w8: 2.6, k: 9.25 },
  // v36: the map starts empty and is drafted. Depots / fortresses / factories are on it before the draft, fewer than there are teams.
  // est (v69, Logan: minutes in battle, not battles) = minutes of battle in the campaigns you win, 10th-90th percentile. test/rules.mjs
  // LOGB=1 ('me', Attack fee [0,3], 800 campaigns a mode; 242/214/180 won) logged every battle you fight; test/durfit.mjs replayed
  // all 2,201/2,221/2,283 of them in the battle engine (bots, same map and lineups) and added up the clock. Battles to win 4-8-15 /
  // 5-9-17 / 6-11-23 (10th-50th-90th); minutes 6-11-24 / 7-14-27 / 9-17-39; a battle 58-83-120 / 62-89-134 / 65-95-137 s, 0.4-0.5%
  // reach the 5 minute cap
  modes: {
    blitz: { name: 'Blitz', terr: 12, lakes: 1, coast: 2, bots: 2, depots: 0, forts: 0, factories: 0, fortify: false, regions: true, sea: true, seaN: 1, seaHop: 3, est: '6-24 min',
      blurb: 'Small map, 2 rivals. Draft your land, keep it connected, take their capitals. A sea route links far coasts.' },
    offensive: { name: 'Offensive', terr: 20, lakes: 2, coast: 2, bots: 3, depots: 3, forts: 3, factories: 0, fortify: false, regions: true, sea: true, seaN: 2, t3: true, est: '7-27 min',
      blurb: 'Medium map, 3 rivals. Three supply depots and three fortresses to draft and fight over. Sea routes link far coasts. Tier 3 tanks.' },
    total: { name: 'Total War', terr: 30, lakes: 2, coast: 3, bots: 4, depots: 4, forts: 4, factories: 3, fortify: true, sea: true, seaN: 2, t3: true, est: '9-39 min',
      blurb: 'Large map, 4 rivals. Depots, fortresses, tank factories, sea routes, tier 3 tanks, and you can fortify your own land.' },
  },
  // rival characters: how they spend, when they strike and what they go for (cut = how much they value starving a rival). v37: hidden from the player
  types: {
    raider: { name: 'Raider', aggr: 0.5, act: 1, res: 0.05, caution: 0.8, cut: 0.5, text: 'Attacks almost every day and keeps little in reserve. Hit it back when it has just spent.' },
    warden: { name: 'Warden', aggr: 0.68, act: 0.7, res: 0.3, caution: 1, cut: 0.4, text: 'Hoards supplies and defends hard. Slow to attack, expensive to break.' },
    schemer: { name: 'Schemer', aggr: 0.6, act: 0.9, res: 0.15, caution: 0.9, cut: 1.3, text: 'Goes for supply lines, and for whoever has just emptied their stores.' },
  },
  // v34: teams are colours (Logan); each colour is dealt a nation's tanks for that campaign, you pick your own colour and nation
  colors: [{ key: 'red', name: 'Red', col: '#d9483e' }, { key: 'orange', name: 'Orange', col: '#ec8a2c' }, { key: 'green', name: 'Green', col: '#5fae49' }, { key: 'blue', name: 'Blue', col: '#3f8fe0' }, { key: 'purple', name: 'Purple', col: '#9c6ade' }],
  adj: { USA: 'American', USSR: 'Soviet', Germany: 'German' },
  neutralCol: '#a9a391',
  names: ['Ardennes', 'Kursk', 'Normandy', 'Tobruk', 'Kharkov', 'Caen', 'Bastogne', 'Smolensk', 'Minsk', 'Lorraine', 'Alsace', 'Saar', 'Ruhr', 'Danzig', 'Silesia', 'Odessa', 'Narvik', 'Anzio', 'Cassino', 'Arnhem', 'Falaise',
    'Vyazma', 'Rzhev', 'Kasserine', 'Alamein', 'Brest', 'Lvov', 'Kiev', 'Rostov', 'Metz', 'Aachen', 'Remagen', 'Orel', 'Tula', 'Vitebsk', 'Crete', 'Sicily', 'Tunis'],
};
function campClip(poly, ax, ay, bx, by) {   // keep the part of poly closer to a than to b
  const mx = (ax + bx) / 2, my = (ay + by) / 2, nx = bx - ax, ny = by - ay, out = [];
  for (let i = 0; i < poly.length; i++) {
    const p = poly[i], q = poly[(i + 1) % poly.length], dp = (p[0] - mx) * nx + (p[1] - my) * ny, dq = (q[0] - mx) * nx + (q[1] - my) * ny;
    if (dp <= 0) out.push(p);
    if ((dp < 0 && dq > 0) || (dp > 0 && dq < 0)) { const t = dp / (dp - dq); out.push([p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t]); }
  }
  return out;
}
const Campaign = {
  rnd(S) { let t = (S.rs = (S.rs + 0x6D2B79F5) | 0); t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; },
  // ---------- map ----------
  // v51: cut a V of water into edges es of polygon P: a point notchD in from each edge's middle, towards the centre (cx, cy). The corners
  // stay where they are, so the borders with the other neighbours (and the roads across them) do not change
  notch(P, es, cx, cy, d) { const out = []; for (let e = 0; e < P.length; e++) { const p = P[e], q = P[(e + 1) % P.length]; out.push(p); if (!es.includes(e)) continue;
      const mx = (p[0] + q[0]) / 2, my = (p[1] + q[1]) / 2, L = Math.hypot(cx - mx, cy - my) || 1, k = Math.min(d, 0.45 * L); out.push([mx + (cx - mx) / L * k, my + (cy - my) / L * k]); } return out; },
  genMap(seed, M) {
    for (let a = 0; a < 3000; a++) { const m = this.tryMap(mulberry32((seed + a * 7919) >>> 0), M); if (m) { m.attempt = a; return m; } }
    throw new Error('campaign map generation failed');
  },
  hops(T) { return T.map(s => { const d = T.map(() => 99), q = [s.id]; d[s.id] = 0; for (let h = 0; h < q.length; h++) for (const j of T[q[h]].adj) if (d[j] > d[q[h]] + 1) { d[j] = d[q[h]] + 1; q.push(j); } return d; }); },
  tryMap(r, M) {
    const W = CAMP.W, H = CAMP.H, n = M.terr + M.lakes + M.coast, pts = [], EPS = 1e-6;
    for (let i = 0; i < n; i++) { let best = null, bd = -1; for (let c = 0; c < 16; c++) { const x = 6 + r() * (W - 12), y = 6 + r() * (H - 12); let d = 1e9; for (const p of pts) d = Math.min(d, Math.hypot(p[0] - x, p[1] - y)); if (d > bd) { bd = d; best = [x, y]; } } pts.push(best); }
    const cells = pts.map((s, i) => { let poly = [[0, 0], [W, 0], [W, H], [0, H]]; for (let j = 0; j < n && poly.length; j++) if (j !== i) poly = campClip(poly, s[0], s[1], pts[j][0], pts[j][1]); return poly; });
    if (cells.some(c => c.length < 3)) return null;
    const adj = pts.map(() => []), edge = pts.map(() => false), short = pts.map(() => []);
    for (let i = 0; i < n; i++) { const P = cells[i];
      for (let e = 0; e < P.length; e++) { const p = P[e], q = P[(e + 1) % P.length], len = Math.hypot(p[0] - q[0], p[1] - q[1]), mx = (p[0] + q[0]) / 2, my = (p[1] + q[1]) / 2;
        if (mx < EPS || my < EPS || mx > W - EPS || my > H - EPS) { edge[i] = true; continue; }
        const di = Math.hypot(mx - pts[i][0], my - pts[i][1]);
        for (let j = 0; j < n; j++) if (j !== i && Math.abs(Math.hypot(mx - pts[j][0], my - pts[j][1]) - di) < 1e-4) { if (len < CAMP.minBorder) short[i].push({ e: e, j: j }); else if (!adj[i].includes(j)) adj[i].push(j); } } }
    // water: lakes (interior) and bays (edge) - only where the land stays in one piece and nobody is left with a single neighbour
    const land = pts.map(() => true);
    const okLand = () => { const L = []; for (let i = 0; i < n; i++) if (land[i]) L.push(i); if (!L.length) return false; const seen = new Set([L[0]]), q = [L[0]];
      for (let h = 0; h < q.length; h++) for (const j of adj[q[h]]) if (land[j] && !seen.has(j)) { seen.add(j); q.push(j); }
      if (seen.size !== L.length) return false; for (const i of L) { const d = adj[i].filter(j => land[j]).length; if (d < 2 || d > 7) return false; } return true; };
    const sink = (want, onEdge) => { const c = shuffle(pts.map((_, i) => i).filter(i => land[i] && edge[i] === onEdge), r); let k = 0; for (const i of c) { if (k >= want) break; land[i] = false; if (okLand()) k++; else land[i] = true; } return k === want; };
    if (!sink(M.lakes, false) || !sink(M.coast, true) || !okLand()) return null;
    const id = pts.map(() => -1); let k = 0; for (let i = 0; i < n; i++) if (land[i]) id[i] = k++;
    const T = []; for (let i = 0; i < n; i++) if (land[i]) { let P = cells[i], cx = 0, cy = 0, A = 0; for (let e = 0; e < P.length; e++) { const p = P[e], q = P[(e + 1) % P.length], w = p[0] * q[1] - q[0] * p[1]; A += w; cx += (p[0] + q[0]) * w; cy += (p[1] + q[1]) * w; }
      const nE = short[i].filter(s => land[s.j]).map(s => s.e); if (nE.length) P = this.notch(P, nE, cx / (3 * A), cy / (3 * A), CAMP.notchD);
      T.push({ id: id[i], x: +(cx / (3 * A)).toFixed(2), y: +(cy / (3 * A)).toFixed(2), poly: P.map(p => [+p[0].toFixed(2), +p[1].toFixed(2)]), adj: adj[i].filter(j => land[j]).map(j => id[j]), owner: -1, cap: -1, special: null, fort: 0, gar: null, name: '', lake: adj[i].some(j => !land[j] && !edge[j]) }); }   // lake: borders an inland lake (v46: river battles)
    const water = []; for (let i = 0; i < n; i++) if (!land[i]) water.push(cells[i].map(p => [+p[0].toFixed(2), +p[1].toFixed(2)]));
    const hop = this.hops(T), N = T.length;
    // features go on the empty map: fortresses on the choke points (the territories most routes pass through), depots spread far
    // apart, factories near the middle. Nobody owns anything yet - that is what the draft is for.
    const rk = T.map(() => r());
    const btw = T.map(t => { let c = 0; for (let a = 0; a < N; a++) for (let b = a + 1; b < N; b++) if (a !== t.id && b !== t.id && hop[a][t.id] + hop[t.id][b] === hop[a][b]) c++; return c; });
    const put = (kind, want, order) => { let k = 0; for (const t of order) { if (k >= want) break; if (t.special || t.adj.some(j => T[j].special === kind)) continue; t.special = kind; if (kind === 'fort') t.fort = 2; k++; } return k === want; };
    if (!put('fort', M.forts, T.slice().sort((a, b) => btw[b.id] - btw[a.id] || a.adj.length - b.adj.length || rk[a.id] - rk[b.id]))) return null;
    for (let k = 0; k < M.depots; k++) { const have = T.filter(t => t.special === 'depot'), opts = T.filter(t => !t.special); if (!opts.length) return null;
      opts.sort((a, b) => (have.length ? Math.min(...have.map(h => hop[b.id][h.id])) - Math.min(...have.map(h => hop[a.id][h.id])) : 0) || rk[a.id] - rk[b.id]); opts[0].special = 'depot'; }
    if (!put('factory', M.factories, T.filter(t => !t.special).sort((a, b) => Math.hypot(a.x - W / 2, a.y - H / 2) - Math.hypot(b.x - W / 2, b.y - H / 2)))) return null;
    if (T.filter(t => !t.special).length < 2 * (M.bots + 1)) return null;   // room for every capital on plain land
    const nm = shuffle(CAMP.names.slice(), r); T.forEach((t, i) => { t.name = nm[i % nm.length]; });
    return { terr: T, water: water };
  },
  // ---------- new campaign ----------
  create(opt) {
    const M = CAMP.modes[opt.mode] || CAMP.modes.blitz, seed = (opt.seed || ((Math.random() * 2 ** 31) | 0)) >>> 0, r = mulberry32(seed ^ 0x9e3779b9);
    const mine = CAMP.colors.find(c => c.key === opt.color) || CAMP.colors[4], rivals = shuffle(CAMP.colors.filter(c => c !== mine), r).slice(0, M.bots), nat = Object.keys(NATIONS);
    const map = this.genMap(seed, M), kinds = shuffle(Object.keys(CAMP.types), r);
    const S = { v: 5, seed: seed, rs: seed | 0, mode: opt.mode, t3: !!M.t3 && !opt.noT3, rules: CAMP.rulesets[opt.rules] ? opt.rules : CAMP.ruleDefault, diff: opt.diff == null ? 1 : opt.diff, nation: opt.nation, day: 0, phase: 'draft', order: null, turn: 0, atkN: 0, ex: [], tst: 0, fortified: false, pending: null, over: null, ev: [], rolls: {}, seen: {},
      log: [], stats: { battles: 0, wins: 0, losses: 0, attacks: 0, defences: 0, auto: 0 }, terr: map.terr, water: map.water,
      factions: [{ id: 0, key: mine.key, name: mine.name, nation: opt.nation, col: mine.col, cash: CAMP.startCash, alive: true, player: true, type: null, aggr: 0.6, act: 1, res: 0.15, caution: 1, cut: 0.7 }] };
    // every rival gets a character; with more than three rivals the kinds repeat
    rivals.forEach((c, i) => { const k = kinds[i % kinds.length], K = CAMP.types[k]; S.factions.push({ id: i + 1, key: c.key, name: c.name, nation: nat[(r() * nat.length) | 0], col: c.col, cash: CAMP.startCash, alive: true, player: false, type: k, aggr: K.aggr, act: K.act, res: K.res, caution: K.caution, cut: K.cut }); });
    const n = S.factions.length, per = Math.floor(S.terr.length / n), ro = this.rollOrder(S, S.factions.map(f => f.id)), order = ro.order, seq = []; S.rolls.draft = ro;
    // v40 (Logan): Blitz and Offensive - one roll sets the turn order, then teams pick a predetermined region in REVERSE order (the
    // lowest roll picks first). Total War keeps the territory-by-territory snake draft.
    if (M.regions) {   // a map that cannot be split into fair regions (rare: ~1 in 300) is swapped for the next one
      for (let k = 0; k < 40 && !S.regions; k++) { try { S.regions = this.makeRegions(S, n, mulberry32((S.seed ^ 0x5bd1e995) >>> 0)); } catch (e) { S.seed = (seed + 7919 * (k + 1)) >>> 0; const m2 = this.genMap(S.seed, M); S.terr = m2.terr; S.water = m2.water; } }
      if (!S.regions) throw new Error('campaign: no region split');
      S.sea = M.sea && !CAMP.ab.noSea ? this.addSeaLanes(S) : [];
      S.draft = { kind: 'region', seq: CAMP.ab.regFwd ? order.slice() : order.slice().reverse(), i: 0, per: 1 }; return S; }
    S.sea = M.sea && !CAMP.ab.noSea ? this.addSeaLanes(S) : [];   // v58: Offensive / Total War have sea routes too
    // snake draft in dice order, reversed every round; the first round is the capitals
    for (let k = 0; k < per; k++) seq.push(...(k % 2 ? order.slice().reverse() : order));
    S.draft = { seq: seq, i: 0, per: per }; return S;
  },
  // v40: split the land into n regions of equal size, each in one piece with a capital spot on plain land well inside it. Many tries
  // from far-apart seeds grown a territory at a time; keep the split whose regions are worth the most alike.
  makeRegions(S, n, r) {
    const T = S.terr, N = T.length, hop = this.hops(T), size = Math.floor(N / n), extra = N - size * n; let best = null;
    for (let tries = 0; tries < 400; tries++) {
      const seeds = [(r() * N) | 0]; while (seeds.length < n) { let bi = -1, bd = -1; for (let i = 0; i < N; i++) { if (seeds.includes(i)) continue; const d = Math.min(...seeds.map(s => hop[s][i])) + r() * 1.5; if (d > bd) { bd = d; bi = i; } } seeds.push(bi); }
      const own = T.map(() => -1), sz = seeds.map((s, k) => { own[s] = k; return 1; }), cap = k => size + (k < extra ? 1 : 0); let ok = true;
      for (let left = N - n; left > 0 && ok; left--) {
        const ks = seeds.map((s, k) => k).filter(k => sz[k] < cap(k)).sort((x, y) => sz[x] - sz[y] || r() - 0.5); let done = false;
        for (const k of ks) { let bi = -1, bd = 1e9; for (let i = 0; i < N; i++) if (own[i] < 0 && T[i].adj.some(j => own[j] === k)) { const d = hop[seeds[k]][i] + r() * 0.6; if (d < bd) { bd = d; bi = i; } } if (bi >= 0) { own[bi] = k; sz[k]++; done = true; break; } }
        if (!done) ok = false; }
      if (!ok) continue;
      const regs = seeds.map((s, k) => ({ id: k, terr: T.filter(t => own[t.id] === k).map(t => t.id) }));
      for (const g of regs) { let bc = -1, bs = -1e9; for (const id of g.terr) { const t = T[id]; if (t.special) continue; const s = t.adj.filter(j => own[j] === g.id).length * 1.2 - t.adj.filter(j => own[j] !== g.id).length * 1.5 - 0.3 * Math.max(...g.terr.map(q => hop[id][q])); if (s > bs) { bs = s; bc = id; } } g.cap = bc; }
      if (regs.some(g => g.cap < 0) || regs.some(g => regs.some(h => h !== g && T[g.cap].adj.includes(h.cap)))) continue;
      const v = regs.map(g => this.regionValue(S, g, own)), score = Math.max(...v) - Math.min(...v) + 0.02 * tries * 0;
      if (!best || score < best.score) best = { score: score, regs: regs, own: own.slice() };
      if (best.score < 0.4) break; }
    if (!best) throw new Error('no region split');
    T.forEach(t => { t.reg = best.own[t.id]; }); return best.regs;
  },
  // what a region is worth to whoever picks it: supplies a turn (its capital counted at 3), fortresses, a factory, and how
  // many borders it shares with the other regions (fewer = easier to hold)
  regionValue(S, g, own) {
    const T = S.terr, o = own || T.map(t => t.reg); let v = 0, b = 0;
    for (const id of g.terr) { const t = T[id]; v += 1 + (t.special === 'depot' ? 1 : 0) + (id === g.cap ? 2 : 0) + (t.special === 'fort' ? 0.8 : 0) + (t.special === 'factory' ? 1.5 : 0); b += t.adj.filter(j => o[j] !== g.id).length; }
    return v - 0.25 * b;
  },
  // v58 (Logan: the route looked like a short loop round a choke point - 'stretch to the other side', more ports, more attack angles):
  // M.seaN routes along the OUTSIDE of the board, each between two coastal territories on the same side of it (a stretch of rim coast
  // at least 4 long), picked to join places far apart by land (most hops, recounted after each route), regions that don't touch
  // first, longer voyages preferred a little (none under 35, shore to shore). No capitals, one port per territory, ports 24+ apart. A sea route is a normal
  // border: attacks and supply go across it. ab.seaN = test override; ab.oldSea = the v48 rule below
  // v63 (Logan: routes overlapped and it was confusing; too many ports; routes on inland water are fine when they serve a purpose):
  // up to M.seaN routes, each either round the OUTSIDE of the board (two coastal territories on one side, voyage 35+, as v58) or
  // straight across one lake or bay (two territories on its shore). Every route needs a purpose - its ends at least seaHop land hops
  // apart, recounted after each route - and the most hops saved wins (regions that don't touch first). No overlaps: routes on one
  // side keep their stretches of coast 8+ apart (a route across a bay claims the bay's mouth too), one route per lake or bay, ports
  // 24+ apart, one port per territory, no capitals. S.seaW[i] = the water cell route i crosses, -1 round the outside.
  // ab.seaV58 = the v58 rule, ab.seaHop / ab.noLakeSea = test overrides
  addSeaLanes(S) {
    if (CAMP.ab.oldSea) return this.addSeaLanesV48(S);
    if (CAMP.ab.seaV58) return this.addSeaLanesV58(S);
    const T = S.terr, M = CAMP.modes[S.mode] || {}, R = S.regions, want = CAMP.ab.seaN || M.seaN || 1, minHop = CAMP.ab.seaHop || M.seaHop || CAMP.seaHop, gap = CAMP.ab.seaGap || M.seaGap || 24;
    const W = CAMP.W, H = CAMP.H, E = 0.01, WS = S.water || [], out = [], used = [], spans = [], lakes = [], r = mulberry32((S.seed ^ 0x51ab3c) >>> 0); S.seaW = [];
    const on = (p, s) => s === 0 ? p[1] < E : s === 1 ? p[0] > W - E : s === 2 ? p[1] > H - E : p[0] < E, uOf = (p, s) => s === 0 || s === 2 ? p[0] : p[1];
    const sides = T.map(t => { const s = []; for (let i = 0; i < t.poly.length; i++) { const p = t.poly[i], q = t.poly[(i + 1) % t.poly.length]; for (let k = 0; k < 4; k++) if (on(p, k) && on(q, k) && Math.hypot(p[0] - q[0], p[1] - q[1]) >= 4 && !s.includes(k)) s.push(k); } return s; });
    const rim = T.map(t => [0, 1, 2, 3].map(s => { const o = []; for (let i = 0; i < t.poly.length; i++) { const p = t.poly[i], q = t.poly[(i + 1) % t.poly.length]; if (!on(p, s) || !on(q, s)) continue; const n = Math.max(1, Math.ceil(Math.hypot(p[0] - q[0], p[1] - q[1]) / 2)); for (let k = 0; k <= n; k++) o.push([p[0] + (q[0] - p[0]) * k / n, p[1] + (q[1] - p[1]) * k / n]); } return o; }));
    const isCap = id => !!(R && R.some(g => g.cap === id)), apart = (a, b) => !!(R && !R[a.reg].terr.some(x => T[x].adj.some(j => T[j].reg === b.reg)));
    // round the outside: the shortest stretch of a side both share - its length and where along the side it runs
    const voyage = (a, b) => { let o = null; for (const s of sides[a.id]) if (sides[b.id].includes(s)) for (const p of rim[a.id][s]) for (const q of rim[b.id][s]) { const d = Math.hypot(p[0] - q[0], p[1] - q[1]); if (!o || d < o.d) o = { d: d, s: s, u0: Math.min(uOf(p, s), uOf(q, s)), u1: Math.max(uOf(p, s), uOf(q, s)) }; } return o; };
    // shore each territory has on each water cell (edges whose both ends are corners of the cell), and the rim mouth of each bay
    const near = (p, q) => Math.abs(p[0] - q[0]) < 0.06 && Math.abs(p[1] - q[1]) < 0.06;
    const shore = T.map(t => WS.map(P => { let L = 0; for (let i = 0; i < t.poly.length; i++) { const p = t.poly[i], q = t.poly[(i + 1) % t.poly.length]; if (P.some(v => near(v, p)) && P.some(v => near(v, q))) L += Math.hypot(p[0] - q[0], p[1] - q[1]); } return L; }));
    const mouth = WS.map(P => { for (let s = 0; s < 4; s++) { const q = P.filter(p => on(p, s)); if (q.length >= 2) { const u = q.map(p => uOf(p, s)); return { s: s, u0: Math.min(...u), u1: Math.max(...u) }; } } return null; });
    const clash = sp => spans.some(o => o.s === sp.s && sp.u0 < o.u1 + 8 && o.u0 < sp.u1 + 8);
    for (let k = 0; k < want; k++) {
      const hop = this.hops(T); let best = null, bs = -1e9;
      for (const a of T) for (const b of T) {
        if (b.id <= a.id || isCap(a.id) || isCap(b.id) || a.adj.includes(b.id) || (R && a.reg === b.reg) || hop[a.id][b.id] < minHop) continue;
        if ([a, b].some(t => used.some(u => u === t.id || Math.hypot(T[u].x - t.x, T[u].y - t.y) < gap))) continue;
        const base = hop[a.id][b.id] + (apart(a, b) ? 4 : 0) + 0.4 * r(), v = voyage(a, b);
        if (v && v.d >= (CAMP.ab.seaMin || 35) && !clash(v) && base + v.d / 80 > bs) { bs = base + v.d / 80; best = { a: a.id, b: b.id, w: -1, sp: v }; }
        if (!CAMP.ab.noLakeSea) for (let w = 0; w < WS.length; w++) { if (lakes.includes(w) || shore[a.id][w] < 4 || shore[b.id][w] < 4 || (mouth[w] && clash(mouth[w]))) continue; if (base > bs) { bs = base; best = { a: a.id, b: b.id, w: w, sp: mouth[w] }; } } }
      if (!best) break; T[best.a].adj.push(best.b); T[best.b].adj.push(best.a); out.push([best.a, best.b]); S.seaW.push(best.w); used.push(best.a, best.b); if (best.sp) spans.push(best.sp); if (best.w >= 0) lakes.push(best.w); }
    return out;
  },
  addSeaLanesV58(S) {
    const T = S.terr, M = CAMP.modes[S.mode] || {}, R = S.regions, want = CAMP.ab.seaN || M.seaN || 1, W = CAMP.W, H = CAMP.H, E = 0.01, out = [], used = [], r = mulberry32((S.seed ^ 0x51ab3c) >>> 0);
    const on = (p, s) => s === 0 ? p[1] < E : s === 1 ? p[0] > W - E : s === 2 ? p[1] > H - E : p[0] < E;
    const sides = T.map(t => { const s = []; for (let i = 0; i < t.poly.length; i++) { const p = t.poly[i], q = t.poly[(i + 1) % t.poly.length]; for (let k = 0; k < 4; k++) if (on(p, k) && on(q, k) && Math.hypot(p[0] - q[0], p[1] - q[1]) >= 4 && !s.includes(k)) s.push(k); } return s; });
    const isCap = id => !!(R && R.some(g => g.cap === id)), apart = (a, b) => !!(R && !R[a.reg].terr.some(x => T[x].adj.some(j => T[j].reg === b.reg)));
    // rim points of t on side s (its rim edges sampled every ~2), for the length of the voyage between two territories
    const rim = T.map(t => [0, 1, 2, 3].map(s => { const o = []; for (let i = 0; i < t.poly.length; i++) { const p = t.poly[i], q = t.poly[(i + 1) % t.poly.length]; if (!on(p, s) || !on(q, s)) continue; const n = Math.max(1, Math.ceil(Math.hypot(p[0] - q[0], p[1] - q[1]) / 2)); for (let k = 0; k <= n; k++) o.push([p[0] + (q[0] - p[0]) * k / n, p[1] + (q[1] - p[1]) * k / n]); } return o; }));
    const voyage = (a, b) => { let d = 1e9; for (const s of sides[a.id]) if (sides[b.id].includes(s)) for (const p of rim[a.id][s]) for (const q of rim[b.id][s]) d = Math.min(d, Math.hypot(p[0] - q[0], p[1] - q[1])); return d; };
    for (let k = 0; k < want; k++) {
      const hop = this.hops(T); let best = null, bs = -1e9;
      for (const a of T) for (const b of T) {
        if (b.id <= a.id || isCap(a.id) || isCap(b.id) || a.adj.includes(b.id) || (R && a.reg === b.reg) || !sides[a.id].some(s => sides[b.id].includes(s))) continue;
        if ([a, b].some(t => used.some(u => u === t.id || Math.hypot(T[u].x - t.x, T[u].y - t.y) < (CAMP.ab.seaGap || M.seaGap || 24)))) continue;
        const L = voyage(a, b); if (L < (CAMP.ab.seaMin || 35)) continue;   // shore to shore along the rim: no short hops across a bay
        const sc = hop[a.id][b.id] + (apart(a, b) ? 4 : 0) + L / 80 + 0.4 * r(); if (sc > bs) { bs = sc; best = [a.id, b.id]; } }
      if (!best) break; T[best[0]].adj.push(best[1]); T[best[1]].adj.push(best[0]); out.push(best); used.push(best[0], best[1]); }
    return out;
  },
  // v48 (Logan, like Risk): regions that don't touch get a sea route - the closest pair of their territories (not capitals) whose
  // straight line crosses the least land of other regions. A sea route is a normal border: attacks and supply go across it.
  addSeaLanesV48(S) {
    const T = S.terr, R = S.regions, out = [], inPoly = (x, y, P) => { let c = false; for (let i = 0, j = P.length - 1; i < P.length; j = i++) if ((P[i][1] > y) !== (P[j][1] > y) && x < (P[j][0] - P[i][0]) * (y - P[i][1]) / (P[j][1] - P[i][1]) + P[i][0]) c = !c; return c; };
    for (let i = 0; i < R.length; i++) for (let j = i + 1; j < R.length; j++) {
      const A = R[i], B = R[j]; if (A.terr.some(a => T[a].adj.some(k => T[k].reg === B.id))) continue; let best = null, bs = 1e9;
      for (const a of A.terr) for (const b of B.terr) { if (a === A.cap || b === B.cap) continue; const ta = T[a], tb = T[b]; let land = 0;
        for (let s = 1; s < 20; s++) { const x = ta.x + (tb.x - ta.x) * s / 20, y = ta.y + (tb.y - ta.y) * s / 20; if (T.some(q => q.reg !== A.id && q.reg !== B.id && inPoly(x, y, q.poly))) land++; }
        const sc = land * 3 + Math.hypot(tb.x - ta.x, tb.y - ta.y) / 20; if (sc < bs) { bs = sc; best = [a, b]; } }
      if (best) { T[best[0]].adj.push(best[1]); T[best[1]].adj.push(best[0]); out.push(best); } }
    return out;
  },
  // v65 (Logan: a rival won a territory straight back from him while he had to wait a round): a territory that changes hands is safe
  // from everyone for one full round - until the taker's next turn - so whoever lost it misses exactly one of its own turns, wherever
  // it sits in the order. Before, it was safe only until the day rolled over: a team seated before the taker could strike back on its
  // very next turn, while one seated after it had to sit a turn out. Saves from before v65 (no shieldTo) keep the old rule for those
  // territories. ab.oldShield = the old rule everywhere (sims)
  shielded(S, t) { return CAMP.ab.oldShield || t.shieldTo == null ? t.shield === S.day : (S.tn | 0) < t.shieldTo; },
  isSea(S, a, b) { return !!(S.sea && S.sea.some(p => (p[0] === a && p[1] === b) || (p[0] === b && p[1] === a))); },
  regionOf(S, t) { return S.regions && t.reg != null ? S.regions[t.reg] : null; },
  // everyone rolls a die, highest first; teams that tie roll again among themselves until every place is settled.
  // Returns { order, rolls: { id: [first roll, tie-break rolls...] } } so the screen can replay the dice.
  rollOrder(S, ids) {
    const rolls = {}; for (const id of ids) rolls[id] = [];
    const settle = g => { if (g.length < 2) return g; const by = {}; for (const id of g) { const v = 1 + ((this.rnd(S) * 6) | 0); rolls[id].push(v); (by[v] = by[v] || []).push(id); }
      return Object.keys(by).map(Number).sort((a, b) => b - a).flatMap(v => settle(by[v])); };
    return { order: settle(ids.slice()), rolls: rolls };
  },
  mode(S) { return CAMP.modes[S.mode]; },
  owned(S, f) { return S.terr.filter(t => t.owner === f); },
  hop(S) { if (!this._hop || this._hop.seed !== S.seed || this._hop.n !== S.terr.length) this._hop = { seed: S.seed, n: S.terr.length, h: this.hops(S.terr) }; return this._hop.h; },
  // ---------- the draft ----------
  draftTurn(S) { return S.draft && S.draft.i < S.draft.seq.length ? S.draft.seq[S.draft.i] : -1; },
  capPick(S, f) { return !S.terr.some(t => t.cap === f); },
  // a capital goes on plain land and not next to another capital (unless no such spot is left); after that anything unowned
  draftOk(S, f, t) {
    if (S.draft && S.draft.kind === 'region') { const g = this.regionOf(S, t); return !!g && g.terr.every(id => S.terr[id].owner < 0); }
    if (t.owner >= 0) return false; if (!this.capPick(S, f)) return true; if (t.special) return false;
    const clear = q => !q.adj.some(j => S.terr[j].cap >= 0); return clear(t) || !S.terr.some(q => q.owner < 0 && !q.special && clear(q));
  },
  // how much team f wants t. Capital: far from the other capitals, few borders, room and prizes next door. Later picks: land that
  // connects to the capital (unconnected land pays nothing), depots / factories / fortresses, a buffer round the capital.
  draftScore(S, f, t, noise) {
    const F = S.factions[f], hop = this.hop(S), rn = noise ? noise * this.rnd(S) : 0;
    if (this.capPick(S, f)) {   // far from the other capitals, with unclaimed land around it to grow into (so nobody is boxed in), prizes next door
      let d = 4, room = 0; for (const q of S.terr) { if (q.cap >= 0) d = Math.min(d, hop[t.id][q.id]); else if (q.owner < 0 && q.id !== t.id && hop[t.id][q.id] <= 2 && !S.terr.some(c => c.cap >= 0 && hop[c.id][q.id] < hop[t.id][q.id])) room++; }
      return 2.4 * d + 0.6 * Math.min(room, 7) + 0.7 * t.adj.filter(j => S.terr[j].special && S.terr[j].owner < 0).length - 0.3 * t.adj.length + (F.type === 'warden' ? -0.3 * t.adj.length : 0) + rn; }
    const sup = this.supplied(S, f), conn = t.adj.some(j => sup.has(j)), cap = S.terr.find(q => q.cap === f), foe = t.adj.some(j => S.terr[j].owner >= 0 && S.terr[j].owner !== f);
    let s = (conn ? 4 : 0) + ({ depot: 3, factory: 3, fort: 2.2 }[t.special] || 0) * (conn ? 1 : 0.5) + 0.5 * t.adj.filter(j => S.terr[j].owner === f).length + (t.adj.includes(cap.id) ? 1.2 : 0) + (conn && foe && t.adj.length <= 4 ? 0.8 : 0) - 0.4 * hop[cap.id][t.id];
    if (F.type === 'raider' && foe) s += 0.8; if (F.type === 'warden') s += (t.special === 'fort' ? 1 : 0) + (t.adj.includes(cap.id) ? 0.6 : 0);
    if (F.type === 'schemer') s += (t.special === 'depot' || t.special === 'factory' ? 1 : 0) + (t.adj.some(j => S.terr[j].cap >= 0 && S.terr[j].cap !== f) ? 0.8 : 0);   // takes the land next to a rival's capital
    return s + rn;
  },
  // region draft: the free region worth the most (its capital tile stands for it)
  regionBest(S) { let best = null, bv = -1e9; for (const g of S.regions) { if (!g.terr.every(id => S.terr[id].owner < 0)) continue; const v = this.regionValue(S, g); if (v > bv) { bv = v; best = S.terr[g.cap]; } } return best; },
  draftBest(S, f, noise) { if (S.draft && S.draft.kind === 'region') return this.regionBest(S); let best = null, bs = -1e9; for (const t of S.terr) { if (!this.draftOk(S, f, t)) continue; const s = this.draftScore(S, f, t, noise); if (s > bs) { bs = s; best = t; } } return best; },
  // v37: look ahead. For the few best-looking picks, play the rest of the draft out (everyone else greedy, with noise) and keep the
  // pick that ends with the most supplies and the fewest exposed borders. Tested on 200 drafts a mode (test/draftq2.mjs): income
  // +5/+9/+11%, land cut off after the draft 0.3-0.6 -> ~0.1, about 30% fewer exposed borders. Used by the rivals and the green ring.
  draftLook(S, f) {
    if (S.draft && S.draft.kind === 'region') return this.regionBest(S);
    const L = CAMP.look, c = S.terr.filter(t => this.draftOk(S, f, t)).map(t => ({ t: t, s: this.draftScore(S, f, t, 0) })).sort((a, b) => b.s - a.s).slice(0, L.K);
    if (c.length < 2) return c.length ? c[0].t : null; let best = null, bv = -1e9;
    for (const o of c) { let v = 0;
      for (let k = 0; k < L.reps; k++) { const T = { seed: S.seed, rs: (S.rs ^ Math.imul(o.t.id + 1, 0x9e3779b1) ^ Math.imul(k + 1, 0x85ebca6b)) | 0, factions: S.factions, terr: S.terr.map(q => Object.assign({}, q)), draft: { seq: S.draft.seq, i: S.draft.i, per: S.draft.per } };
        this.draftApply(T, f, T.terr[o.t.id]); while (T.draft.i < T.draft.seq.length) { const g = T.draft.seq[T.draft.i], q = this.draftBest(T, g, 1.2); if (!q) break; this.draftApply(T, g, q); }
        let b = 0; for (const t of T.terr) if (t.owner === f) for (const j of t.adj) if (T.terr[j].owner !== f) b++; v += this.income(T, f) - L.wB * b; }
      if (v > bv) { bv = v; best = o.t; } }
    return best;
  },
  draftApply(S, f, t) { if (this.capPick(S, f)) { t.cap = f; t.fort = CAMP.maxFort; t.name = S.factions[f].name + ' HQ'; } t.owner = f; S.draft.i++; },
  draftPick(S, f, tid) {
    const t = S.terr[tid]; if (this.draftTurn(S) !== f || !this.draftOk(S, f, t)) return false;
    if (S.draft.kind === 'region') { const g = this.regionOf(S, t); for (const id of g.terr) S.terr[id].owner = f; const c = S.terr[g.cap]; c.cap = f; c.fort = CAMP.maxFort; c.name = S.factions[f].name + ' HQ'; S.draft.i++; }
    else this.draftApply(S, f, t);
    if (S.draft.i >= S.draft.seq.length) { for (const q of S.terr) if (q.owner < 0) q.owner = this.draftLeft(S, q); S.draft = null; this.startPlay(S); }   // leftovers (uneven maps) join a neighbour
    return true;
  },
  draftLeft(S, t) { const c = {}; for (const j of t.adj) { const o = S.terr[j].owner; if (o >= 0) c[o] = (c[o] || 0) + 1; } const k = Object.keys(c).sort((a, b) => c[b] - c[a]); return k.length ? +k[0] : 0; },
  // ---------- supply lines ----------
  // the territories of team f that connect to its capital through its own land. Only these pay supplies (and only their
  // factories count). alt = { territoryId: owner } tries out a change of ownership without making it.
  supplied(S, f, alt) {
    const own = t => (alt && alt[t.id] !== undefined ? alt[t.id] : t.owner) === f, cap = S.terr.find(t => t.cap === f), seen = new Set(); if (!cap || !own(cap)) return seen;
    const q = [cap.id]; seen.add(cap.id); for (let h = 0; h < q.length; h++) for (const j of S.terr[q[h]].adj) if (!seen.has(j) && own(S.terr[j])) { seen.add(j); q.push(j); }
    return seen;
  },
  income(S, f, alt) { let n = 0; for (const id of this.supplied(S, f, alt)) n += this.terrIncome(S.terr[id]); return n; },
  terrIncome(t) { return 1 + (t.special === 'depot' ? 1 : 0) + (t.cap >= 0 ? 2 + (t.hallInc | 0) : 0); },
  factories(S, f) { let n = 0; for (const id of this.supplied(S, f)) if (S.terr[id].special === 'factory') n++; return n; },
  // ---------- forces ----------
  strength(F, fort) { const m = CAMP.model; return m.base + m.w6 * (F.n6 + (fort || 0)) + m.w7 * F.n7 + m.w8 * (F.n8 | 0); },
  // v59: tanks bought in a force (any tier), a copy with all three counts, and whether this campaign has tier 3 (set when it was created)
  nT(F) { return (F.n6 | 0) + (F.n7 | 0) + (F.n8 | 0); },
  fz(F) { return { n6: F.n6 | 0, n7: F.n7 | 0, n8: F.n8 | 0 }; },
  t3(S) { return !!(S && S.t3) && !CAMP.ab.noT3; },
  win(sa, sb) { return 1 / (1 + Math.exp(-CAMP.model.k * Math.log(sa / sb))); },
  // v54 (Logan): each factory you hold takes 1 supply off one of your tanks in every battle (was: your most expensive tank free -
  // with two factories a capital's full defense of 4 tier 2 tanks cost 6 instead of 12). ab.oldFactory = the old rule, for tests
  cost(S, f, F) { let c = CAMP.cost[6] * F.n6 + CAMP.cost[7] * F.n7 + CAMP.cost[8] * (F.n8 | 0), free = this.factories(S, f); if (!free) return c;
    if (CAMP.ab.oldFactory) { let n8 = F.n8 | 0, n7 = F.n7, n6 = F.n6; while (free-- > 0) { if (n8 > 0) { n8--; c -= CAMP.cost[8]; } else if (n7 > 0) { n7--; c -= CAMP.cost[7]; } else if (n6 > 0) { n6--; c -= CAMP.cost[6]; } } return c; }
    return c - Math.min(free, this.nT(F)) * CAMP.factoryOff; },
  // v37: every attack after the first in a turn stretches the supply lines: +brake per tank for each attack already made this turn
  rule(S) { return CAMP.rulesets[S && S.rules] || CAMP.rulesets[CAMP.ruleOld]; },
  surcharge(S) { return (S.atkN | 0) * (this.rule(S).brake || 0); },
  // v53: a flat price for the attack itself, rising with each attack already made this turn (rules with a fee)
  fee(S) { const R = this.rule(S); return R.fee ? R.fee[0] + R.fee[1] * (S.atkN | 0) : 0; },
  atkCost(S, f, F) { return this.cost(S, f, F) + this.surcharge(S) * this.nT(F) + this.fee(S); },
  // free tanks defending t: walls (1 tier 1 per level) + the guard some rules give every territory
  guard(S, t) { return t.owner >= 0 ? this.rule(S).guard | 0 : 0; },
  dw(S, t) { return t.fort + this.guard(S, t); },
  give(S, f, n) { if (!f || !n) return 0; const c0 = f.cash; f.cash = this.capped(S, f, f.cash + n); return f.cash - c0; },
  // v57: the most supplies a country can store - cap, or capDays days of its income if that is more (Infinity = no limit). capped never
  // takes away what it already holds (an income-based cap can drop below the stores when land is lost)
  capOf(S, f) { const d = CAMP.capDays; return d ? Math.max(CAMP.cap, d * this.income(S, f.id)) : CAMP.cap; },
  capped(S, f, v) { return Math.max(Math.min(f.cash, v), Math.min(this.capOf(S, f), v)); },
  // ---------- v52: survivors come home ----------
  survP(x, tier, z) { const m = CAMP.surv[tier]; return 1 / (1 + Math.exp(-(m.c0 + m.c1 * x + (z || 0)))); },
  gauss(S) { const u = Math.max(1e-9, this.rnd(S)), v = this.rnd(S); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); },
  // the winner's bought tanks still alive after a battle nobody played: one roll for how the battle went, then each tank survives with survP
  survDraw(S, F, sw, sl) { const z = CAMP.luck * this.gauss(S), x = Math.log(sw / sl), p7 = this.survP(x, 7, z), p6 = this.survP(x, 6, z); let s7 = 0, s6 = 0, s8 = 0; for (let i = 0; i < F.n7; i++) if (this.rnd(S) < p7) s7++; for (let i = 0; i < F.n6; i++) if (this.rnd(S) < p6) s6++;
    if (F.n8) { const p8 = this.survP(x, 8, z); for (let i = 0; i < F.n8; i++) if (this.rnd(S) < p8) s8++; } return { s7: s7, s6: s6, s8: s8 }; },   // v59: tier 3 rolled last (old saves draw the same numbers)
  // supplies back for survivors sv of force F that cost paid (tanks only, no surcharge); never more than was paid
  refundOf(S, F, paid, sv, side) { const r = this.rule(S).refund[side] || 0; if (!r || !sv || !paid) return 0; return Math.round(r * Math.min(paid, CAMP.cost[8] * Math.min(sv.s8 | 0, F.n8 | 0) + CAMP.cost[7] * Math.min(sv.s7, F.n7) + CAMP.cost[6] * Math.min(sv.s6, F.n6))); },
  payBack(S, f, n) { if (!f || !n) return 0; const c0 = f.cash; f.cash = this.capped(S, f, f.cash + n); f.back = (f.back || 0) + f.cash - c0; return f.cash - c0; },
  all(F) { return { s7: F.n7, s6: F.n6, s8: F.n8 | 0 }; },
  // what a force is expected to cost once the survivors are home: price - P(win) x refund x expected survivors
  netCost(S, F, cost, paid, p, sMine, sTheirs, side) { const r = this.rule(S).refund[side] || 0; if (!r) return cost; const x = Math.log(sMine / sTheirs); return cost - r * p * Math.min(paid, (F.n8 ? CAMP.cost[8] * F.n8 * this.survP(x, 8) : 0) + CAMP.cost[7] * F.n7 * this.survP(x, 7) + CAMP.cost[6] * F.n6 * this.survP(x, 6)); },
  // v44 (Logan): every force - yours and the rivals' - comes from the same ladder as the slider: tier 1 tanks until all slots are full,
  // then upgrades to tier 2 one at a time. So nobody ever fields e.g. 1 tier 1 + 1 tier 2.
  // v59: with tier 3 (Offensive / Total War) the ladder goes on: once every slot is tier 2, upgrades to tier 3 one at a time
  steps(slots, t3) { const st = [{ n6: 0, n7: 0, n8: 0 }]; for (let n = 1; n <= slots; n++) st.push({ n6: n, n7: 0, n8: 0 }); for (let u = 1; u <= slots; u++) st.push({ n6: slots - u, n7: u, n8: 0 });
    if (t3) for (let u = 1; u <= slots; u++) st.push({ n6: 0, n7: slots - u, n8: u }); return st; },
  // v54 (Logan): the ladder with prices; a step that costs no less than the next, stronger step is dropped (same money, weaker force)
  ladder(S, f, slots, atk) { const st = this.steps(slots, this.t3(S)).map(F => ({ n6: F.n6, n7: F.n7, n8: F.n8, cost: atk ? this.atkCost(S, f, F) : this.cost(S, f, F) })); return st.filter((F, i) => i === st.length - 1 || st[i + 1].cost > F.cost); },
  options(S, f, slots, budget, atk) { return this.ladder(S, f, slots, atk).filter(F => F.cost <= budget).sort((a, b) => a.cost - b.cost); },
  // tanks for a force: heavies = ceil(n / 2) per tier (odd numbers give the extra heavy), plus the free light; a fort adds a tier 6 heavy per level on top of the 6
  keys(nation, F, fort) { const N = NATIONS[nation], out = []; for (let i = 0; i < (F.n8 | 0); i++) out.push(i < Math.ceil(F.n8 / 2) ? N.h8 : N.m8); for (let i = 0; i < F.n7; i++) out.push(i < Math.ceil(F.n7 / 2) ? N.h7 : N.m7); for (let i = 0; i < F.n6; i++) out.push(i < Math.ceil(F.n6 / 2) ? N.h6 : N.m6); for (let i = 0; i < (fort || 0); i++) out.push(N.h6); out.push(N.l); return out; },
  // crew skill by difficulty: share of veterans on your side / against you (the rest are regulars); veterans crew the best tanks
  lineup(S, nation, F, fort, ally) { const ks = this.keys(nation, F, fort), share = ally ? [0.8, 0.4, 0.2, 0][S.diff] : [0, 0.34, 0.67, 1][S.diff], v = Math.round(share * ks.length); return ks.map((k, i) => ({ key: k, tier: i < v ? 2 : 1 })); },
  nationOf(S, t) { return t.owner >= 0 ? S.factions[t.owner].nation : t.gar.nation; },
  // ---------- bot decisions ----------
  // what a faction buys to defend t against force A (it sees the attacker's lineup). exact = the planner's noise-free estimate
  // v55 (Logan: 'why surrender at 40%?'): the share of its stores it will spend on a non-capital and the supplies it keeps back for
  // its capital now limit what a defense is EXPECTED to cost once its survivors come home (netCost), not its price. With the old
  // price limits, rivals gave up 59-68% of the attacks they could have fought at 40%+ with what they held (test/rules.mjs, War
  // chest): 76-87% of those because of the share, 51-71% because of the capital reserve. ab.oldDef / f.oldDef = the old rule
  botDefence(S, d, t, A, exact) {
    const cap = t.cap === d.id, slots = CAMP.defTanks, lose = this.income(S, d.id) - this.income(S, d.id, { [t.id]: -9 }), mode0 = CAMP.ab.oldDef || d.oldDef ? 'old' : d.defMode || CAMP.ab.defMode || CAMP.defMode, mode = mode0 === 'allx' ? (exact ? 'old' : 'all') : mode0;   // allx: defends like 'all', attackers still plan for the old defense   // supplies a day gone if it falls, cut-off land included
    const share = clamp(0.45 + 0.1 * lose + (t.special === 'fort' || t.special === 'factory' ? 0.15 : 0), 0.5, 0.9), resv = exact ? 0 : this.capNeed(S, d, A.by, mode === 'fair50' ? 0.5 : 0.75);
    let budget = cap ? d.cash : mode === 'net' ? d.cash : Math.max(0, Math.min(Math.floor(d.cash * share), d.cash - resv));
    // v55 variants under test: 'fair' / 'fair50' = if 40%+ odds are affordable with what it can spare beyond its capital reserve, it
    // spends up to that; 'all' = it fights any fair fight with everything it holds
    if (!cap && (mode === 'fair' || mode === 'fair50' || mode === 'all')) { const lim = mode === 'all' ? d.cash : Math.max(0, d.cash - resv), sx = this.strength(A, 0); let pt = 0;
      for (const o of this.options(S, d.id, slots, lim)) pt = Math.max(pt, this.win(this.strength(o, this.dw(S, t)), sx)); if (pt >= 0.4) budget = Math.max(budget, lim); }
    // a capital is defended in earnest; elsewhere the defender misjudges the attacker a little. v37: the odds it aims for rise with
    // what it stands to lose (cut-off land, a fortress or factory): about 55-75% for a dead end, up to 90% for a corridor
    const stake = lose + (t.special === 'fort' || t.special === 'factory' ? 1.5 : 0), sa = this.strength(A, 0) * (exact || cap ? 1 : 0.88 + 0.24 * this.rnd(S));
    const goal = cap ? 0.9 : CAMP.ab.oldGoal ? (exact ? 0.7 : 0.6 + 0.25 * this.rnd(S)) : clamp((exact ? 0.6 : 0.5 + 0.2 * this.rnd(S)) + 0.06 * stake, 0.5, 0.9); let best = null, top = null;
    for (const o of this.options(S, d.id, slots, budget)) { o.s = this.strength(o, this.dw(S, t));
      if (mode === 'net' && !cap && o.cost > 0) { const net = this.netCost(S, o, o.cost, o.cost, this.win(o.s, sa), o.s, sa, 'def'); if (net > d.cash * share || d.cash - net < resv) continue; }
      if (!best && this.win(o.s, sa) >= goal) best = o; if (!top || o.s > top.s) top = o; }
    const pick = best || top;
    if (!best && !cap && t.fort === 0 && this.win(top.s, sa) < 0.2) return { n6: 0, n7: 0, n8: 0, cost: 0, concede: true };
    return { n6: pick.n6, n7: pick.n7, n8: pick.n8 | 0, cost: pick.cost };
  },
  // supplies a faction should hold back so its capital survives the strongest attack a bordering rival can afford with what it holds now
  // (skip = the attacker it is answering). v37 tried counting the income rivals get before f moves again: everyone hoarded, campaigns
  // took twice as many days and the auto-player won 55% of Blitz instead of ~35% - so it stays 'what they hold now'
  capNeed(S, f, skip, hold) {
    const cap = S.terr.find(t => t.cap === f.id && t.owner === f.id); if (!cap) return 0; let need = 0;
    // a rival counts if it borders the capital, or borders one of our territories next to the capital (one capture away)
    const near = e => cap.adj.some(j => { const q = S.terr[j]; return q.owner === e.id || (q.owner === f.id && q.adj.some(k => S.terr[k].owner === e.id)); });
    for (const e of S.factions) { if (!e.alive || e.id === f.id || e.id === skip || !near(e)) continue;
      let top = 0; for (const o of this.options(S, e.id, CAMP.maxTanks, e.cash)) top = Math.max(top, this.strength(o, 0));
      const all = this.options(S, f.id, CAMP.defTanks, 1e9); let c = all[all.length - 1].cost; for (const o of all) if (this.win(this.strength(o, this.dw(S, cap)), top) >= (hold || 0.75)) { c = o.cost; break; }
      need = Math.max(need, c); }
    return need;
  },
  gang(S, f) { const A = CAMP.ab.gang || (S.diff >= CAMP.gang.diff ? CAMP.gang : null); if (!A || f.player) return null; const alive = S.factions.filter(q => q.alive); if (alive.length < 3) return null;   // 1 on 1: it is already the only enemy
    const pw = q => this.income(S, q.id) + q.cash / A.bank; let L = null, top = -1, sec = -1; for (const q of alive) { const p = pw(q); if (p > top) { sec = top; top = p; L = q; } else if (p > sec) sec = p; }
    return L && L.id !== f.id && top >= A.lead * Math.max(1, sec) ? { id: L.id, boost: A.boost, nerve: A.nerve, other: A.other, wc: !!A.wc } : null; },
  leader(S) { let b = -1, n = -1; for (const f of S.factions) if (f.alive) { const c = this.owned(S, f.id).length; if (c > n) { n = c; b = f.id; } } return b; },
  // best attack for faction f: the cheapest force that should win against the expected defence, on the most valuable target
  bestAttack(S, f, o) {
    o = o || {}; const G = this.gang(S, f), inc0 = this.income(S, f.id), lead = this.leader(S), pT = f.aggr - 0.12 * clamp((f.cash - 20) / 10, 0, 1), hold = Math.round(this.capNeed(S, f, G ? G.id : undefined) * (f.caution == null ? 1 : f.caution)); let best = null;   // v70: no reserve against a runaway leader
    for (const t of S.terr) {
      if (t.owner === f.id || this.shielded(S, t) || !t.adj.some(j => S.terr[j].owner === f.id)) continue; if (o.noPlayer && t.owner === 0) continue;
      if ((S.ex || []).includes(t.id)) continue;   // beaten back there earlier this turn
      if (!f.player && f.failT === t.id && f.failDay === S.day - 1) continue;   // beaten back there yesterday: regroup first
      const D = t.owner >= 0 ? S.factions[t.owner] : null, isCap = D && t.cap === D.id, budget = isCap ? f.cash - hold : Math.min(f.cash - Math.floor(f.cash * f.res), f.cash - hold);
      // siege: with at least twice the income, a capital is worth attacking at poor odds - every assault drains its defender
      let pN = isCap && this.income(S, f.id) >= 2 * this.income(S, D.id) ? Math.min(pT, 0.3) : pT; let pick = null; if (G && D && D.id === G.id) pN = Math.min(pN, G.nerve); if (G && G.other < 0 && D && D.id !== G.id && !isCap) continue;   /* v70 gang: strike the leader, truce with the rest */
      // worth = supplies a day I gain (0 if it would not connect to my capital, more if it reconnects land of mine) + what the owner
      // loses, counting everything it cuts off behind it; a capital is worth the whole country
      const alt = { [t.id]: f.id }, gain = this.income(S, f.id, alt) - inc0, loss = D ? this.income(S, D.id) - this.income(S, D.id, alt) : 0;
      let val = 0.3 + gain + (f.cut == null ? 0.6 : f.cut) * loss + (t.special === 'factory' ? 1.5 : 0) + (t.special === 'fort' ? 0.8 : 0) + (isCap ? 2 + this.owned(S, D.id).length : 0);
      if (G && D) val *= D.id === G.id ? G.boost : isCap ? 1 : G.other < 0 ? 1 : G.other;
      // v37: the more a target is worth, the surer the force it brings (a capital: 90%); it settles for its nerve threshold if it cannot afford more
      const want = isCap ? 0.9 : CAMP.ab.oldWant ? pN : Math.min(0.9, pN + 0.05 * Math.max(0, val - 2));
      const dc = D ? D.cash : 0; if (D && this.rule(S).feeTo) D.cash = this.capped(S, D, dc + this.fee(S));   // v53: the defender will have the fee too
      for (const F of this.options(S, f.id, CAMP.maxTanks, budget, true)) { if (this.nT(F) === 0) continue; let sd;
        if (D && G && G.wc && D.id === G.id) sd = this.worstCase(S, t).s;   /* v70 gang: the leader will defend with everything it holds */
        else if (D) { const R = this.botDefence(S, D, t, F, true); sd = R.concede ? CAMP.model.base : this.strength(R, this.dw(S, t)); } else sd = this.strength(t.gar, t.fort);
        const p = this.win(this.strength(F, 0), sd); if (p >= pN) { if (!pick || p > pick.p + 1e-9) pick = { F: F, p: p, sd: sd }; if (p >= want) break; } }
      if (D) D.cash = dc;
      if (!pick) continue;
      if (f.type === 'schemer' && D && D.cash * 2 < f.cash) val *= 1.35;   // strikes whoever has emptied their stores (was 'spent today', which always meant you: you move first)
      if (D && D.id === lead) val *= 1 + 0.15 * (S.factions.filter(q => q.alive).length - 1);   // everyone leans on the leader, more so in a crowded war
      const score = pick.p * val - 0.12 * this.netCost(S, pick.F, pick.F.cost, this.cost(S, f.id, pick.F), pick.p, this.strength(pick.F, 0), pick.sd, 'atk') + 0.3 * this.rnd(S);   // v52: net of the survivors coming home
      if (!best || score > best.score) best = { tid: t.id, force: this.fz(pick.F), cost: pick.F.cost, p: pick.p, score: score };
    }
    return best;
  },
  // ---------- turn flow ----------
  note(S, txt, kind) { S.logN = (S.logN || 0) + 1; S.log.push({ n: S.logN, day: S.day, txt: txt, kind: kind || 'info' }); if (S.log.length > 60) S.log.splice(0, S.log.length - 60); },
  // ---------- turns (v37) ----------
  // after the draft the dice decide a turn order that never changes. Teams later in the order start with more supplies (moving
  // first is worth about two supplies a place - test/turnexp.mjs). Everyone gets day 1's supplies now; from day 2 supplies arrive at
  // the start of your own turn, so every team waits one full round between spending and being paid. (Paying everyone at dawn made a
  // fixed order brutal: in Blitz the first team won 5% and the last 59%.) A day is one pass through the order.
  startPlay(S) {
    const ro = S.regions ? S.rolls.draft : this.rollOrder(S, S.factions.map(f => f.id)); S.order = ro.order; S.rolls.play = ro; if (S.regions) S.seen.play = true;   // v40: one roll in region modes
    const HL = CAMP.hall[S.mode] || CAMP.hall[S.order.length] || []; S.order.forEach((id, k) => { const cap = S.terr.find(t => t.cap === id); if (cap) { cap.hallInc = HL[k] | 0; cap.hall = 1 + cap.hallInc; } });
    const SB = CAMP.startBonus[S.mode] || []; S.order.forEach((id, k) => { const f = S.factions[id], c0 = f.cash; f.bonus = k * CAMP.seatBonus + (SB[k] | 0); f.cash = this.capped(S, f, f.cash + f.bonus + this.income(S, id)); f.day1 = Math.max(0, f.cash - c0 - f.bonus); });   // day1: shown as day 1's collection
    S.day = 1; S.turn = 0; S.ev = []; this.beginTurn(S);
  },
  mover(S) { return S.order ? S.order[S.turn] : -1; },
  nextAfter(S, id) { if (!S.order) return -1; const n = S.order.length, i = S.order.indexOf(id); for (let k = 1; k < n; k++) { const j = S.order[(i + k) % n]; if (S.factions[j].alive) return j; } return -1; },
  beginTurn(S) {
    for (let g = 0; g < 12 && !S.factions[S.order[S.turn]].alive; g++) this.nextSeat(S);
    const f = S.factions[S.order[S.turn]]; S.atkN = 0; S.ex = []; S.fortified = false; S.tst = 0; f.paid = 0;
    const hd = CAMP.hallDays[S.mode]; if (hd && S.day > hd) for (const t of S.terr) if (t.hallInc) { t.hallInc = 0; t.hall = 1; }
    if (S.day > 1) { const inc = this.income(S, f.id), c0 = f.cash; f.cash = this.capped(S, f, f.cash + inc); f.paid = f.cash - c0; } else if (f.day1) { f.paid = f.day1; f.day1 = 0; }
    S.phase = f.player ? 'player' : 'enemy';
  },
  nextSeat(S) { S.tn = (S.tn | 0) + 1; S.turn++; if (S.turn >= S.order.length) { S.turn = 0; S.day++; } },   // v65: tn counts seats played (dead seats too)
  endTurn(S) { this.nextSeat(S); this.beginTurn(S); },
  // v46 (Logan): where a battle is fought - walled territories and capitals on the castle map, territories by an inland lake on the
  // river map, everything else on the farmland
  battleMap(S, t) { return t.fort > 0 || this.liveCap(S, t) ? 'castle' : t.lake ? 'river' : 'farm'; },
  liveCap(S, t) { return t.cap >= 0 && t.owner === t.cap && S.factions[t.cap].alive; },
  // v38 (Logan): territories have no names on screen - say what a place is instead
  kind(S, t) { if (this.liveCap(S, t)) return t.cap === 0 ? 'your capital' : 'the ' + S.factions[t.cap].name + ' capital'; return t.cap >= 0 ? 'a captured capital' : { depot: 'a supply depot', fort: 'a fortress', factory: 'a tank factory' }[t.special] || 'a territory'; },
  yours(S, t) { return this.kind(S, t).replace(/^an? /, 'your '); },
  title(S, t) { const k = this.kind(S, t).replace(/^(an?|the) /, ''); return k[0].toUpperCase() + k.slice(1); },
  truced() { return false; },   // v37: capitals can be attacked from day 1 (the brake keeps that from deciding campaigns early)
  // you can attack any rival territory on your border that did not change hands today, if you can pay for at least one tank
  canAttack(S, t) { return !S.over && S.phase === 'player' && t.owner !== 0 && !this.shielded(S, t) && t.adj.some(j => S.terr[j].owner === 0) && this.canAfford(S); },
  canAfford(S) { return this.options(S, 0, 1, S.factions[0].cash, true).some(o => this.nT(o) > 0); },
  canFortify(S, t) { return !S.over && S.phase === 'player' && this.mode(S).fortify && !S.fortified && t.owner === 0 && t.fort < CAMP.maxFort && S.factions[0].cash >= CAMP.fortCost; },
  fortify(S, t) { if (!this.canFortify(S, t)) return false; S.factions[0].cash -= CAMP.fortCost; t.fort++; S.fortified = true; this.note(S, 'You fortified ' + this.yours(S, t) + '.', 'you'); return true; },
  who(S, id) { return id < 0 ? 'the garrison' : id === 0 ? 'you' : S.factions[id].name; },
  capture(S, t, by) {
    const prev = t.owner, was = prev >= 0 ? S.factions[prev] : null; t.owner = by; t.gar = null; t.shield = S.day; t.shieldTo = (S.tn | 0) + (S.order ? S.order.length : 1);   // just taken: safe for one full round (v65: shielded)
    if (was && was.alive && t.cap === prev) {   // capital taken: that country is out
      was.alive = false; was.cash = 0; let n = 0;
      for (const q of S.terr) if (q.owner === prev) { n++; q.owner = by; }   // it hands over everything, whoever beat it (v35: no unclaimed land)
      this.note(S, by === 0 ? was.name + ' surrendered to you' + (n ? ': ' + (n + 1) + ' territories are yours.' : '.') : prev === 0 ? 'Your capital fell to ' + S.factions[by].name + '.' : was.name + ' surrendered to ' + S.factions[by].name + (n ? ', which takes all ' + (n + 1) + ' of its territories.' : '.'), by === 0 ? 'good' : prev === 0 ? 'bad' : 'info');
      if (prev === 0) S.over = 'loss';
      t.cap = -1; t.hall = 0; t.hallInc = 0; t.razed = true;   // v40 (Logan): a captured capital is razed - plain land worth 1, no bonus for the captor
    }
    if (!S.over && !S.factions.some(f => f.alive && !f.player)) { S.over = 'win'; for (const q of S.terr) { q.owner = 0; q.gar = null; } }
  },
  // you attack t with force F (already checked affordable). Returns the battle to play, or { walkover: true } if nobody defends
  playerAttack(S, t, F) {
    const me = S.factions[0], fee = this.fee(S), cost = this.atkCost(S, 0, F); me.cash -= cost; if (cost) me.spent = S.day; S.atkN = (S.atkN | 0) + 1; S.stats.attacks++;
    const D = t.owner >= 0 ? S.factions[t.owner] : null; let R; const had = D ? D.cash : 0;   // v56: the defender's supplies before this battle (the side panel shows them until it is decided)
    if (D && this.rule(S).feeTo) this.give(S, D, fee);
    if (D) { R = this.botDefence(S, D, t, Object.assign(this.fz(F), { by: 0 }), false); D.cash -= R.cost; if (R.cost) D.spent = S.day; } else R = { n6: t.gar.n6, n7: t.gar.n7 };
    const B = { kind: 'attack', tid: t.id, foe: t.owner, mine: this.fz(F), theirs: this.fz(R), fort: this.dw(S, t), guard: this.guard(S, t), cost: cost, fee: fee, paidMine: this.cost(S, 0, F), paidTheirs: D ? R.cost | 0 : 0, had: D ? had : null };
    // v53 (Logan): nothing comes back from a walkover - the tanks stay to hold the ground
    if (R.concede) { B.backMine = 0; this.capture(S, t, 0); this.note(S, 'You took ' + this.kind(S, t) + ' without a fight: ' + D.name + ' pulled out.', 'good'); B.walkover = true; return B; }
    B.a = this.lineup(S, me.nation, F, 0, true); B.b = this.lineup(S, this.nationOf(S, t), R, B.fort, false); S.pending = B; return B;
  },
  // report the result of the battle in S.pending (won = the player's side won; a draw on the clock keeps the territory with its defender)
  // v52: sv = { mine, theirs } = bought tanks alive at the end of a played battle ({ s7, s6 }); without it (auto-resolve) the
  // winner's survivors are drawn from the model. Survivors come home and pay back what they cost (CAMP.refund)
  finishBattle(S, won, auto, sv) {
    const B = S.pending, t = S.terr[B.tid]; S.pending = null; S.stats.battles++; if (won) S.stats.wins++; else S.stats.losses++; if (auto) S.stats.auto = (S.stats.auto | 0) + 1;
    const me = S.factions[0], foe = B.foe >= 0 ? S.factions[B.foe] : null, atk = B.kind === 'attack';
    if (!sv) { const sm = this.strength(B.mine, atk ? 0 : B.fort), st = this.strength(B.theirs, atk ? B.fort : 0); sv = won ? { mine: this.survDraw(S, B.mine, sm, st), theirs: null } : { mine: null, theirs: this.survDraw(S, B.theirs, st, sm) }; }
    B.sv = sv; B.backMine = this.payBack(S, me, this.refundOf(S, B.mine, B.paidMine, sv.mine, atk ? 'atk' : 'def')); B.backTheirs = foe ? this.payBack(S, foe, this.refundOf(S, B.theirs, B.paidTheirs, sv.theirs, atk ? 'def' : 'atk')) : 0;
    if (CAMP.salvage) { if (!atk && won) B.backMine += this.payBack(S, me, Math.round(CAMP.salvage * (B.paidTheirs | 0))); if (atk && !won && foe) B.backTheirs += this.payBack(S, foe, Math.round(CAMP.salvage * (B.paidMine | 0))); }
    const home = B.backMine ? ' ' + this.homeText(sv.mine, B.backMine) : '';
    if (atk) { if (won) { const from = this.who(S, B.foe); this.capture(S, t, 0); if (!S.over) this.note(S, 'You captured ' + this.kind(S, t) + ' from ' + from + '.' + home, 'good'); } else this.note(S, 'Your attack on ' + this.kind(S, t) + ' failed.' + home, 'bad'); }
    else { if (won) { const e = S.factions[B.foe]; e.failT = t.id; e.failDay = S.day; S.ex = (S.ex || []).concat(t.id); this.note(S, 'You held ' + this.yours(S, t) + ' against ' + e.name + '.' + home, 'good'); } else { this.note(S, S.factions[B.foe].name + ' took ' + this.yours(S, t) + '.', 'bad'); this.capture(S, t, B.foe); } }
    return B;
  },
  homeText(s, n) { const k = s ? s.s7 + s.s6 + (s.s8 | 0) : 0; return (k === 1 ? '1 tank' : k + ' tanks') + ' came home: +' + n + ' supplies.'; },
  endPlayerPhase(S) { S.ev = []; this.endTurn(S); },
  // run the rivals' turns in order until one of them attacks you (returns { type: 'defend', ... }) or it is your turn again
  // ({ type: 'done' }). A rival attacks as long as it finds a target worth its supplies; S.tst: 0 = turn not started, 1 = attacking,
  // 2 = sitting this turn out. S.ev collects what happened, in order, for the replay: { k: 'atk' | 'hit' | 'fort', by, tid, src, from, won, out }
  enemyStep(S) {
    S.ev = S.ev || [];
    for (let g = 0; g < 400 && !S.over && S.phase === 'enemy'; g++) {
      const f = S.factions[this.mover(S)];
      if (!S.tst) { S.tst = 1;
        // a Warden with full stores digs in: +1 fort level on the border territory it can least afford to lose
        if (this.mode(S).fortify && f.type === 'warden' && f.cash >= 16) { const inc = this.income(S, f.id), c = this.owned(S, f.id).filter(t => t.fort < CAMP.maxFort && t.adj.some(j => S.terr[j].owner !== f.id)).sort((x, y) => this.income(S, f.id, { [x.id]: -9 }) - this.income(S, f.id, { [y.id]: -9 }))[0];
          if (c && inc > 0) { f.cash -= CAMP.fortCost; c.fort++; S.ev.push({ k: 'fort', by: f.id, tid: c.id }); this.note(S, f.name + ' fortified ' + c.name + '.', 'info'); } }
        if (this.rnd(S) > f.act) S.tst = 2; }
      const plan = S.tst === 1 ? this.bestAttack(S, f) : null;
      if (!plan) { this.endTurn(S); continue; }
      const t = S.terr[plan.tid], sup = this.supplied(S, f.id), near = t.adj.filter(j => S.terr[j].owner === f.id), src = near.find(j => sup.has(j)), fee = this.fee(S); f.cash -= plan.cost; f.spent = S.day; S.atkN++;
      if (t.owner >= 0 && this.rule(S).feeTo) this.give(S, S.factions[t.owner], fee);
      const ev = { k: 'atk', by: f.id, tid: t.id, src: src === undefined ? near[0] : src, from: t.owner };
      // an attack on you waits for your answer; had = the attacker's supplies before it bought this force
      const paidA = this.cost(S, f.id, plan.force);
      if (t.owner === 0) { S.stats.defences++; ev.k = 'hit'; S.ev.push(ev); S.pending = { kind: 'defend', tid: t.id, foe: f.id, theirs: plan.force, fort: this.dw(S, t), guard: this.guard(S, t), fee: fee, open: true, had: f.cash + plan.cost, src: ev.src, paidTheirs: paidA }; return { type: 'defend', pend: S.pending }; }
      const D = S.factions[t.owner], R = this.botDefence(S, D, t, Object.assign(this.fz(plan.force), { by: f.id }), false); D.cash -= R.cost; if (R.cost) D.spent = S.day;
      const sd = R.concede ? 0.01 : this.strength(R, this.dw(S, t)), from = this.who(S, t.owner), sa = this.strength(plan.force, 0);
      ev.won = this.rnd(S) < this.win(sa, sd); S.ev.push(ev);
      // v52: the winner's survivors come home (v53: none if the defender pulled out - they stay to hold it)
      if (ev.won) this.payBack(S, f, R.concede ? 0 : this.refundOf(S, plan.force, paidA, this.survDraw(S, plan.force, sa, sd), 'atk'));
      else { this.payBack(S, D, this.refundOf(S, R, R.cost, this.survDraw(S, R, sd, sa), 'def')); if (CAMP.salvage) this.payBack(S, D, Math.round(CAMP.salvage * paidA)); }
      if (ev.won) { this.capture(S, t, f.id); if (!D.alive) ev.out = D.id; else this.note(S, f.name + ' took ' + this.kind(S, t) + ' from ' + from + '.', 'info'); }
      else { f.failT = t.id; f.failDay = S.day; S.ex.push(t.id); this.note(S, f.name + ' attacked ' + this.kind(S, t) + ' and was beaten back.', 'info'); }
    }
    return { type: 'done' };
  },
  // v37 auto-resolve: the battle in S.pending decided by the strength model, with your crews' difficulty factored in
  // (CAMP.diffMul, measured in real bot battles - test/diffbattle.mjs). Returns the odds used and the result.
  autoOdds(S, B) { const m = CAMP.diffMul[S.diff], mine = B.kind === 'attack' ? this.strength(B.mine, 0) : this.strength(B.mine, B.fort), theirs = B.kind === 'attack' ? this.strength(B.theirs, B.fort) : this.strength(B.theirs, 0); return this.win(mine * m, theirs); },
  autoResolve(S) { const B = S.pending, p = this.autoOdds(S, B), won = this.rnd(S) < p; this.finishBattle(S, won, true); return { p: p, won: won, B: B }; },
  // answer the attack in S.pending: F = your force, or null to give the territory up without a fight
  playerDefend(S, F) {
    const B = S.pending, t = S.terr[B.tid], foe = S.factions[B.foe]; B.open = false;
    if (!F) { S.pending = null; this.note(S, 'You gave up ' + this.yours(S, t) + ' to ' + foe.name + '.', 'bad'); this.capture(S, t, foe.id); return { walkover: true }; }
    const me = S.factions[0], cost = this.cost(S, 0, F); me.cash -= cost; if (cost) me.spent = S.day; B.mine = this.fz(F); B.cost = cost; B.paidMine = cost;
    B.a = this.lineup(S, me.nation, F, B.fort, true); B.b = this.lineup(S, foe.nation, B.theirs, 0, false); return B;
  },
  // ---------- helpers for the screen ----------
  objective(S) {
    const mine = this.owned(S, 0), hop = this.hops(S.terr); let best = null;
    for (const t of S.terr) if (t.cap >= 0 && t.cap !== 0 && t.owner === t.cap && S.factions[t.cap].alive) { const d = Math.min(...mine.map(m => hop[m.id][t.id])); if (!best || d < best.d) best = { t: t, d: d }; }
    return best ? 'Take the ' + S.factions[best.t.cap].name + ' capital and ' + S.factions[best.t.cap].name + ' surrenders' + (best.d <= 1 ? ' - it is on your border' : ' (' + (best.d - 1) + ' territor' + (best.d === 2 ? 'y' : 'ies') + ' in the way)') : '';
  },
  // strongest force a faction could put up in defence of t with everything it has (what an attacker has to plan for)
  worstCase(S, t) { if (t.owner < 0) return { n6: t.gar.n6, n7: t.gar.n7, s: this.strength(t.gar, t.fort), exact: true }; let top = null; for (const o of this.options(S, t.owner, CAMP.defTanks, this.capped(S, S.factions[t.owner], S.factions[t.owner].cash + (this.rule(S).feeTo ? this.fee(S) : 0)))) { o.s = this.strength(o, this.dw(S, t)); if (!top || o.s > top.s) top = o; } return top; },
  // v67 (Logan): would spending 'spend' now leave your capital open? Every rival moves once before you do again and collects its
  // supplies first, so it can spend what it holds + its income. It reaches your capital straight away if it borders it, or through
  // one of your territories next to it (it takes that one first with the cheapest force that beats the walls there - you would
  // give it up to keep your supplies for the capital), paying the attack fee for each attack. p = its best odds against the best
  // defense you could buy at the capital with what you would have left; p0 = the same if you kept everything; keep = the least
  // you could keep to bring every rival under CAMP.expose.p (null if nothing you hold is enough)
  capRisk(S, spend) {
    const me = S.factions[0], cap = S.terr.find(t => t.cap === 0 && t.owner === 0); if (!cap || S.over || !S.order) return null;
    const R = this.rule(S), fk = k => R.fee ? R.fee[0] + R.fee[1] * k : 0, br = k => k * (R.brake || 0), dm = CAMP.diffMul[S.diff] || 1, th = [];
    const mine = b => { let top = 0; for (const o of this.options(S, 0, CAMP.defTanks, b)) top = Math.max(top, this.strength(o, this.dw(S, cap))); return top * dm; };
    const price = (o, k) => o.cost + br(k) * this.nT(o) + fk(k);
    for (const e of S.factions) { if (!e.alive || e.player) continue;
      const funds = this.capped(S, e, e.cash + this.income(S, e.id)), L = this.ladder(S, e.id, CAMP.maxTanks, false).filter(o => this.nT(o) > 0); let k = -1, left = 0, via = -1;
      if (cap.adj.some(j => S.terr[j].owner === e.id)) { k = 0; left = funds; }
      else for (const j of cap.adj) { const q = S.terr[j]; if (q.owner !== 0 || this.shielded(S, q) || !q.adj.some(i => S.terr[i].owner === e.id)) continue;
        const sq = this.strength({ n6: 0, n7: 0, n8: 0 }, this.dw(S, q)); let c = null; for (const o of L) { const ac = price(o, 0); if (ac <= funds && this.win(this.strength(o, 0), sq) >= 0.5 && (c === null || ac < c)) c = ac; }
        if (c !== null && (k < 0 || funds - c > left)) { k = 1; left = funds - c; via = q.id; } }
      if (k < 0) continue; let top = 0; for (const o of L) if (price(o, k) <= left) top = Math.max(top, this.strength(o, 0));
      if (top) th.push({ by: e.id, top: top, gets: R.feeTo ? fk(k) : 0, funds: funds, via: via }); }
    if (!th.length) return null;
    const at = b => { let w = null; for (const x of th) { const p = this.win(x.top, mine(b + x.gets)); if (!w || p > w.p) w = { p: p, by: x.by, funds: x.funds, via: x.via }; } return w; };
    const bank = Math.max(0, me.cash - (spend | 0)), a = at(bank), z = at(me.cash); let keep = null; for (let b = 0; b <= me.cash; b++) if (at(b).p < CAMP.expose.p) { keep = b; break; }
    return { p: a.p, by: a.by, funds: a.funds, via: a.via, p0: z.p, keep: keep, bank: bank };
  },
  // the warning is due: exposed after the attack, and the attack is what did it (or made it clearly worse)
  exposed(r) { return !!r && r.p >= CAMP.expose.p && (r.p0 < CAMP.expose.p || r.p - r.p0 >= CAMP.expose.rise); },
  oddsWord(p) { return p < 0.2 ? 'Long shot' : p < 0.42 ? 'Underdog' : p < 0.58 ? 'Even fight' : p < 0.8 ? 'Favored' : 'Strong favorite'; },
  // v39 (Logan): forces as counts by tier (tier 1 = WoT tier 6, tier 2 = tier 7, v59 tier 3 = tier 8); the free light tank is never mentioned
  countText(F, fort) { const c = F.n8 | 0, a = F.n7 | 0, b = (F.n6 | 0) + (fort || 0), p = []; if (c) p.push(c + ' tier 3'); if (a) p.push(a + ' tier 2'); if (b) p.push(b + ' tier 1'); return p.length ? p.join(' + ') + ' tank' + (a + b + c > 1 ? 's' : '') : 'no tanks'; },
  forceText(nation, F, fort) { const ks = this.keys(nation, F, fort), c = new Map(); for (const k of ks) c.set(k, (c.get(k) || 0) + 1); return [...c].map(([k, n]) => (n > 1 ? n + '× ' : '') + TANKS[k].name).join(', '); },
  summary(S) { return S.factions[0].name + ' team \u00b7 ' + this.mode(S).name + (S.draft ? ' \u00b7 drafting' : ' \u00b7 day ' + S.day + ' \u00b7 ' + this.owned(S, 0).length + ' of ' + S.terr.length + ' territories'); },
  save(S) { try { if (S.over) localStorage.removeItem('tk_camp'); else localStorage.setItem('tk_camp', JSON.stringify(S)); } catch (e) { } },
  load() { try { const S = JSON.parse(localStorage.getItem('tk_camp') || 'null'); return S && S.v === 5 && !S.over ? S : null; } catch (e) { return null; } },
  clear() { try { localStorage.removeItem('tk_camp'); } catch (e) { } },
};

// ==== 09b_campui.js ====
// ===== campaign screens (v37): tilted board map, dice for the order, turn-order panel, day and night, pinch zoom and pan, force
// sliders, auto-resolve. Rules live in 09a_campaign.js =====
const CampUI = {
  S: null, sel: -1, pick: { nation: 'USA', color: 'blue', mode: 'blitz', rules: CAMP.ruleDefault, diff: 1 }, sky: 1, skyTo: 1, skyCb: null, sugC: null,
  $(id) { return document.getElementById(id); },
  // v44: supplies are gold coins (src/index.html .sup)
  sup(n) { return '<i class="sup"></i>' + n; },
  init() {
    const $ = this.$, pk = this.pick; try { Object.assign(pk, JSON.parse(localStorage.getItem('tk_campnew') || '{}')); } catch (e) { }
    if (!NATIONS[pk.nation]) pk.nation = 'USA'; if (!CAMP.modes[pk.mode]) pk.mode = 'blitz'; if (!CAMP.colors.some(c => c.key === pk.color)) pk.color = 'blue'; if (!(CAMP.rulesets[pk.rules] || {}).name || pk.rv !== 2) { pk.rules = CAMP.ruleDefault; pk.rv = 2; } pk.diff = clamp(pk.diff | 0, 0, 3);   // v56: Attack fee became the default - reset the remembered choice once
    this.diffS = mkSlider($('cn-diff'), { min: 0, max: 3, value: pk.diff, labels: DIFFS.map(d => d.name), onChange: v => { pk.diff = v; this.paintNew(); } });
    $('cn-start').onclick = () => { if (this.page < 3) {   /* v69 (Logan): no Rules page - Attack fee is the only rule set */
  this.page++; this.paintNew(); } else this.startNew(); };
    $('cn-back').onclick = () => { if (this.page > 1) { this.page--; this.paintNew(); } else App.show('menu'); };
    $('c-menu').onclick = () => { if (this.S) Campaign.save(this.S); App.show('menu'); };
    $('ce-menu').onclick = () => App.show('menu');
    $('c-help').onclick = () => this.sheetHelp(); $('help-camp').innerHTML = this.rules().map(r => '\u2022 ' + r).join('<br>');
    this.gestures($('c-map')); $('c-reset').onclick = () => { CampScene.resetView(); this.viewChanged(); };
  },
  // v37: one finger drags the board, two fingers pinch-zoom it (and drag), a tap without movement selects. Mouse wheel zooms on desktop.
  gestures(cv) {
    const P = new Map(); let g = null;
    cv.addEventListener('pointerdown', e => { try { cv.setPointerCapture(e.pointerId); } catch (err) { } P.set(e.pointerId, { x: e.clientX, y: e.clientY });
      if (P.size === 1) g = { x: e.clientX, y: e.clientY, sx: e.clientX, sy: e.clientY, moved: false, multi: false };
      else if (g && P.size === 2) { const [a, b] = [...P.values()]; g.multi = true; g.d0 = Math.max(20, Math.hypot(a.x - b.x, a.y - b.y)); g.z0 = CampScene.view.z; g.mx = (a.x + b.x) / 2; g.my = (a.y + b.y) / 2; } });
    cv.addEventListener('pointermove', e => { if (!g || !P.has(e.pointerId)) return; P.set(e.pointerId, { x: e.clientX, y: e.clientY });
      if (P.size === 1) { if (!g.moved && Math.hypot(e.clientX - g.sx, e.clientY - g.sy) > 9) g.moved = true; if (g.moved || g.multi) { CampScene.panBy(e.clientX - g.x, e.clientY - g.y); this.viewChanged(); } g.x = e.clientX; g.y = e.clientY; }
      else if (P.size === 2) { const [a, b] = [...P.values()], d = Math.hypot(a.x - b.x, a.y - b.y), mx = (a.x + b.x) / 2, my = (a.y + b.y) / 2; CampScene.zoomTo(g.z0 * d / g.d0); CampScene.panBy(mx - g.mx, my - g.my); g.mx = mx; g.my = my; this.viewChanged(); } });
    const up = e => { if (!P.has(e.pointerId)) return; P.delete(e.pointerId);
      if (!P.size) { if (g && !g.moved && !g.multi) this.tap(e.clientX, e.clientY); g = null; } else if (g) { const [a] = [...P.values()]; g.x = a.x; g.y = a.y; } };
    cv.addEventListener('pointerup', up); cv.addEventListener('pointercancel', e => { P.delete(e.pointerId); if (!P.size) g = null; });
    cv.addEventListener('wheel', e => { e.preventDefault(); CampScene.zoomTo(CampScene.view.z * Math.exp(-e.deltaY * 0.0015)); this.viewChanged(); }, { passive: false });
  },
  viewChanged() { const v = CampScene.view; this.$('c-reset').classList.toggle('hidden', v.z < 1.04 && Math.abs(v.x) < 3 && Math.abs(v.y) < 3); this.draw(); },
  // ---------- new campaign ----------
  // v38 (Logan): one question per page - 1 color + nation (the nation's tanks in 3D, in your color), 2 campaign, 3 rules (v53), 4 difficulty
  openNew() { this.page = 1; App.show('campnew'); this.paintNew(); },
  paintNew() {
    const $ = this.$, pk = this.pick, pg = this.page || 1; localStorage.setItem('tk_campnew', JSON.stringify(pk));
    ['cn-p1', 'cn-p2', 'cn-p3'].forEach((id, i) => $(id).classList.toggle('hidden', i + 1 !== pg));
    $('cn-h').textContent = ['Your team', 'Campaign', 'Difficulty'][pg - 1]; $('cn-stepn').textContent = pg + ' / 3'; $('cn-start').textContent = pg < 3 ? 'NEXT' : 'START CAMPAIGN';
    const col = (CAMP.colors.find(c => c.key === pk.color) || CAMP.colors[4]);
    try { $('cn-lineup').src = Preview.lineupImg(pk.nation, col.col, 360, 220); } catch (e) { console.warn('preview', e); }
    $('cn-team').innerHTML = '<small>' + CAMP.adj[pk.nation] + ' tanks</small>' + col.name + ' team';
    const seg = $('cn-nations'); seg.innerHTML = '';
    for (const n of Object.keys(NATIONS)) { const b = document.createElement('button'); b.textContent = n.toUpperCase(); b.id = 'cn-' + n; if (n === pk.nation) b.className = 'on'; b.onclick = () => { pk.nation = n; this.paintNew(); }; seg.appendChild(b); }
    const cs = $('cn-colors'); cs.innerHTML = '';
    for (const c of CAMP.colors) { const b = document.createElement('button'); b.id = 'cc-' + c.key; b.className = 'sw' + (c.key === pk.color ? ' on' : ''); b.style.background = c.col; b.title = c.name; b.onclick = () => { pk.color = c.key; this.paintNew(); }; cs.appendChild(b); }
    const el = $('cn-modes'); el.innerHTML = '';
    for (const k of Object.keys(CAMP.modes)) { const M = CAMP.modes[k], c = document.createElement('button'); c.className = 'card' + (k === pk.mode ? ' on' : ''); c.id = 'cm-' + k;
      c.innerHTML = '<div class="tn">' + M.name + '<span class="cls">' + M.est + '</span></div><div class="row">' + M.terr + ' territories \u00b7 ' + M.bots + ' rival teams</div><div class="note">' + M.blurb + '</div>'; c.onclick = () => { pk.mode = k; this.paintNew(); }; el.appendChild(c); }
    $('cn-diffnote').textContent = ['Your crews are mostly veterans; theirs are not.', 'Crews are evenly matched.', 'Their crews are mostly veterans.', 'Every enemy crew is a veteran; none of yours are.'][pk.diff];
    $('cn-warn').classList.toggle('hidden', !Campaign.load());
  },
  startNew() { const pk = this.pick; this.S = Campaign.create({ nation: pk.nation, color: pk.color, mode: pk.mode, rules: pk.rules, diff: pk.diff, seed: App.params.get('cseed') ? +App.params.get('cseed') : undefined }); this.S.seenN = 0; Campaign.save(this.S); this.open(); },
  resume() {
    const S = this.S = Campaign.load(); if (!S) return; this.open(); if (S.draft || !S.seen.play) return;
    if (S.pending && S.pending.done) this.settle(S.pending.done.r, S.pending.done.sv); else if (S.pending && S.pending.a) this.sheetBattle(S.pending); else if (S.pending && S.pending.open) this.sheetDefend(); else if (S.phase === 'enemy') this.continueEnemy();
  },
  open() {
    const S = this.S; this.sel = -1; this.busy = false; this.anim = null; this.closeSheet(); App.show('camp'); App.hud.wipe(); if (CampScene.S !== S) CampScene.build(S);
    this.sky = this.skyTo = S.phase === 'enemy' ? 0 : 1; this.skyCb = null; CampScene.setSky(this.sky); this.paint(); this.viewChanged();
    if (S.draft) { if (!S.seen.draft) this.sheetDice('draft', () => this.draftRivals()); else if (Campaign.draftTurn(S) !== 0) this.draftRivals(); }
    else if (!S.seen.play) this.sheetDice('play', () => this.startTurns());
  },
  // ---------- dice: who drafts first, and the turn order (rolled in the rules, replayed here so nobody feels cheated) ----------
  die(v, cls) { const on = { 1: [4], 2: [0, 8], 3: [0, 4, 8], 4: [0, 2, 6, 8], 5: [0, 2, 4, 6, 8], 6: [0, 2, 3, 5, 6, 8] }[v] || []; let h = '<span class="die' + (cls ? ' ' + cls : '') + '">'; for (let i = 0; i < 9; i++) h += '<i' + (on.includes(i) ? ' class="on"' : '') + '></i>'; return h + '</span>'; },
  place(k) { return ['1st', '2nd', '3rd', '4th', '5th', '6th'][k]; },
  // v38 (Logan): you throw the dice yourself - tap ROLL and every team's die is thrown into the tray, bouncing off the walls and each
  // other until it settles. Ties throw again (you tap again if you are in the tie). The results were already drawn by the rules
  // (Campaign.rollOrder); the throw only reveals them.
  sheetDice(kind, done) {
    const S = this.S, ro = S.rolls[kind], el = this.$('c-sheet'), ids = S.factions.map(f => f.id), fast = App.params.has('fast'), rounds = [];
    for (let r = 0; ; r++) { const g = ids.filter(id => ro.rolls[id].length > r); if (!g.length) break; rounds.push(g); }
    const st = { r: 0, phase: 'wait', dice: [], raf: 0, t0: 0 }, hallTxt = k => { const v = (CAMP.hall[S.mode] || CAMP.hall[ids.length] || [])[k]; return v ? 'capital worth ' + (3 + v) : ''; }, reg = kind === 'draft' && S.draft && S.draft.kind === 'region';
    el.innerHTML = '<div class="sh"><div class="sh-t">' + (kind === 'draft' && !reg ? 'Roll for the draft' : 'Roll for the turn order') + '</div><div class="sh-i">' + (reg ? 'Highest roll moves first all campaign. Regions are picked the other way round: the lowest roll picks first.' + (CAMP.hall[S.mode] && CAMP.hall[S.mode].some(x => x) ? ' One place also gets a richer capital to even things out.' : '') : kind === 'draft' ? 'Highest roll picks first; the order snakes back every round.' : 'Highest roll moves first, and the order stays the same all campaign. Later places get a richer capital (worth 4 or 5 a turn instead of 3) to even things out.') +
      '</div><div id="dice-tray"></div><div id="dice-rows"></div><div class="rowb"><button class="big go" id="sh-ok">ROLL</button></div></div>';
    el.classList.remove('hidden');
    const tray = this.$('dice-tray'), TW = () => tray.clientWidth, TH = () => tray.clientHeight, D = 40;
    const rows = () => { const R = this.$('dice-rows'); if (!R) return; const fin = st.phase === 'done';
      R.innerHTML = (fin ? ro.order : ids).map(id => { const f = S.factions[id], r = ro.rolls[id], k = ro.order.indexOf(id), shown = r.slice(0, fin ? r.length : st.r + (st.phase === 'settled' && rounds[st.r].includes(id) ? 1 : 0));
        return '<div class="dice-row"><span class="pl">' + (fin ? this.place(k) : '') + '</span><span class="nm"><i style="background:' + f.col + '"></i>' + (f.player ? 'You' : f.name) + '</span><span class="dd">' + shown.map((v, j) => this.die(v, j < shown.length - 1 ? 'old sm' : 'sm')).join('') + '</span><span class="bn">' + (!fin ? '' : reg ? 'picks ' + this.place(ids.length - 1 - k) + (hallTxt(k) ? ', ' + hallTxt(k) : '') : kind === 'play' ? (hallTxt(k) || (k ? '' : 'moves first')) : k === 0 ? 'picks first' : '') + '</span></div>'; }).join('');
      const ok = this.$('sh-ok'); if (ok) ok.textContent = st.phase === 'done' ? 'CONTINUE' : st.phase !== 'wait' || !(st.r === 0 || rounds[st.r].includes(0)) ? 'ROLLING...' : st.r === 0 ? 'ROLL' : 'ROLL AGAIN'; };
    // throw: the player's die comes from the bottom, the rivals' from the other walls; velocities aimed across the tray
    const throwRound = () => {
      const g = rounds[st.r]; tray.innerHTML = ''; st.dice = g.map((id, n) => { const f = S.factions[id], w = TW(), h = TH(), side = f.player ? 0 : 1 + (n % 3);
        const x = side === 0 ? w / 2 : side === 1 ? 8 : side === 2 ? w - D - 8 : w / 2 + (n % 2 ? -60 : 60), y = side === 0 ? h - D - 4 : side === 3 ? 4 : 20 + Math.random() * (h - 80);
        const tx = w * (0.3 + 0.4 * Math.random()), ty = h * (0.3 + 0.4 * Math.random()), a = Math.atan2(ty - y, tx - x), sp = 520 + Math.random() * 260;
        const e = document.createElement('div'); e.className = 'dthrow'; e.style.setProperty('--c', f.col); e.innerHTML = this.die(1 + ((Math.random() * 6) | 0)); tray.appendChild(e);
        return { id: id, e: e, x: x, y: y, vx: Math.cos(a) * sp, vy: Math.sin(a) * sp, ang: Math.random() * 360, va: (Math.random() < 0.5 ? -1 : 1) * (500 + Math.random() * 500), face: 0, ft: 0, done: false, v: ro.rolls[id][st.r] }; });
      st.phase = 'rolling'; st.t0 = performance.now(); let last = st.t0; rows();
      const step = now => {
        if (!this.$('dice-tray') || App.screen !== 'camp') return; let dt = Math.min(0.04, (now - last) / 1000) * (fast ? 6 : 1); last = now; const w = TW(), h = TH(), el2 = (now - st.t0) / 1000 * (fast ? 6 : 1);
        for (const d of st.dice) { if (d.done) continue; const f = Math.exp(-2.1 * dt); d.vx *= f; d.vy *= f; d.va *= Math.exp(-2.6 * dt); d.x += d.vx * dt; d.y += d.vy * dt; d.ang += d.va * dt;
          if (d.x < 0) { d.x = 0; d.vx = Math.abs(d.vx) * 0.72; d.va *= -0.8; } if (d.x > w - D) { d.x = w - D; d.vx = -Math.abs(d.vx) * 0.72; d.va *= -0.8; }
          if (d.y < 0) { d.y = 0; d.vy = Math.abs(d.vy) * 0.72; d.va *= -0.8; } if (d.y > h - D) { d.y = h - D; d.vy = -Math.abs(d.vy) * 0.72; d.va *= -0.8; } }
        for (let i = 0; i < st.dice.length; i++) for (let j = i + 1; j < st.dice.length; j++) { const p = st.dice[i], q = st.dice[j], dx = q.x - p.x, dy = q.y - p.y, d2 = Math.hypot(dx, dy);   // dice knock each other
          if (d2 > 0 && d2 < D) { const nx = dx / d2, ny = dy / d2, push = (D - d2) / 2; p.x -= nx * push; p.y -= ny * push; q.x += nx * push; q.y += ny * push; const rv = (q.vx - p.vx) * nx + (q.vy - p.vy) * ny; if (rv < 0) { p.vx += rv * nx * 0.9; p.vy += rv * ny * 0.9; q.vx -= rv * nx * 0.9; q.vy -= rv * ny * 0.9; p.done = q.done = false; } } }
        let all = true;
        for (const d of st.dice) { const sp = Math.hypot(d.vx, d.vy);
          if (!d.done && (sp < 45 && el2 > 0.9 || el2 > 2.6)) { d.done = true; d.vx = d.vy = 0; d.va = 0; d.ang = Math.round(d.ang / 90) * 90 + (Math.random() - 0.5) * 16; d.e.innerHTML = this.die(d.v); d.e.classList.add('landed'); }
          if (!d.done) { all = false; d.ft -= dt; if (d.ft <= 0) { d.ft = 0.07 + 0.25 * (1 - Math.min(1, sp / 600)); d.e.innerHTML = this.die(1 + ((Math.random() * 6) | 0)); } }
          d.e.style.transform = 'translate(' + d.x.toFixed(1) + 'px,' + d.y.toFixed(1) + 'px) rotate(' + d.ang.toFixed(1) + 'deg)'; }
        if (!all) { st.raf = requestAnimationFrame(step); return; }
        st.phase = 'settled'; rows();
        setTimeout(() => { if (!this.$('dice-tray')) return; st.r++; if (st.r >= rounds.length) { st.phase = 'done'; rows(); return; }
          st.phase = 'wait'; rows(); const tie = rounds[st.r]; this.$('dice-tray').insertAdjacentHTML('beforeend', '<div class="dtie">Tie: ' + tie.map(id => S.factions[id].player ? 'you' : S.factions[id].name).join(' and ') + ' roll again</div>');
          if (!tie.includes(0)) setTimeout(() => { if (st.phase === 'wait' && this.$('dice-tray')) throwRound(); }, fast ? 60 : 900); }, fast ? 80 : 650);
      };
      st.raf = requestAnimationFrame(step);
    };
    tray.onclick = () => { if (st.phase === 'wait' && rounds[st.r].includes(0)) throwRound(); };
    this.$('sh-ok').onclick = () => {
      if (st.phase === 'wait') { if (rounds[st.r].includes(0) || st.r === 0) throwRound(); return; }
      if (st.phase === 'rolling') { st.t0 -= 5000; return; }   // tap again: the dice settle at once
      if (st.phase === 'done') { cancelAnimationFrame(st.raf); S.seen[kind] = true; Campaign.save(S); this.closeSheet(); done(); }
    };
    // the dice wait in the tray before your throw
    tray.innerHTML = ''; ids.forEach((id, n) => { const f = S.factions[id], e = document.createElement('div'); e.className = 'dthrow idle'; e.style.setProperty('--c', f.col); e.innerHTML = this.die(1 + n % 6);
      const x = f.player ? 0.5 : (n + 0.5) / ids.length; e.style.transform = 'translate(' + Math.round(x * (TW() || 320) - D / 2) + 'px,' + (f.player ? (TH() || 150) - D - 6 : 8) + 'px)'; tray.appendChild(e); });
    rows();
  },
  // ---------- the draft: teams take turns claiming the map; the first pick is the capital ----------
  draftPick(tid) {
    const S = this.S; if (this.busy || !S.draft || Campaign.draftTurn(S) !== 0 || !Campaign.draftPick(S, 0, tid)) return;
    CampScene.pop(tid); this.sel = -1; Campaign.save(S); this.draftRivals();
  },
  draftRivals() {
    const S = this.S; if (!S.draft) { this.busy = false; this.sel = -1; this.paint(); if (!S.seen.play) this.sheetDice('play', () => this.startTurns()); else this.startTurns(); return; }
    const f = Campaign.draftTurn(S); if (f === 0) { this.busy = false; this.paint(); return; }
    this.busy = true; this.paint();
    setTimeout(() => { if (this.S !== S || !S.draft || App.screen !== 'camp') { this.busy = false; return; } const t = Campaign.draftLook(S, f), cap = Campaign.capPick(S, f); Campaign.draftPick(S, f, t.id); CampScene.pop(t.id); Campaign.save(S);
      this.toast(S.factions[f].name + (S.regions ? ' claims a region' : cap ? ' places its capital' : ' takes ' + Campaign.kind(S, t))); this.draftRivals(); }, App.params.has('fast') ? 20 : 520);
  },
  // ---------- day and night: your turn is the day; End day brings the night, when everyone else moves ----------
  startTurns() { const S = this.S, me = S.factions[0]; this.busy = false; this.sel = -1; this.paint();
    if (S.phase === 'enemy') { this.busy = true; const go = () => { this.banner('NIGHT', true); this.setSky(0, () => this.continueEnemy()); };
      // v50 (Logan): every team is paid day 1's supplies up front (Campaign.startPlay). When rivals move before you, show yours arriving
      // now - before any attack can make you spend them - instead of replaying them on your first turn, when they were already in your store
      if (me.day1 > 0) { this.coinsDone(); this.coinHold = me.day1; me.day1 = 0; Campaign.save(S); this.paint(); this.flyCoins(); this.toast('Day 1: +' + this.coinHold + ' supplies now. From day 2 you collect at the start of your turn.'); setTimeout(go, App.params.has('fast') ? 250 : 2000); }
      else go(); }
    else this.dawn(); },
  dawn() { const S = this.S, me = S.factions[0]; for (const el of this.coinEls || []) el.remove(); this.coinEls = []; this.coinHold = me.paid | 0;   /* v70: no coinsDone() here - it showed the new total for a moment */ this.banner('DAY ' + S.day); this.paint(); this.setSky(1, () => { this.paint(); this.flyCoins(); }); this.toast('Day ' + S.day + '. ' + (me.paid ? '+' + me.paid + ' supplies. ' : '') + 'Your move.'); },
  // v44 (Logan): your supplies fly as coins from each territory that pays to your row in the turn-order panel; the total counts up
  // as they land. The held-back amount (coinHold) is subtracted from what the panels show until then.
  // v56 (Logan): a rival's bank on the side panel stays at what it had before the battle in S.pending until that battle is decided
  shownCash(f) { const B = this.S && this.S.pending; if (B && !f.player && B.foe === f.id && B.had != null) return B.had; return f.cash - (f.player ? this.coinHold | 0 : 0); },
  flyCoins(from) {   // from = a territory: every coin flies from there (v52: survivors coming home from a battle)
    const S = this.S, n = this.coinHold | 0; if (!n || !CampScene.scene) { this.coinsDone(); return; }
    const fast = App.params.has('fast'), tgtEl = () => document.querySelector('#c-side .sd[data-f="0"] b') || this.$('c-cash'), src = [];
    const sup = Campaign.supplied(S, 0); if (from) src.push(from); else for (const t of S.terr) if (t.owner === 0 && sup.has(t.id)) for (let k = 0; k < Campaign.terrIncome(t); k++) src.push(t);
    src.sort((a, b) => a.y - b.y || a.x - b.x); const W = window.innerWidth, H = window.innerHeight; this.coinEls = [];
    for (let i = 0; i < n; i++) {
      const t = src.length ? src[Math.floor(i * src.length / n)] : null, T = t && CampScene.tiles[t.id], p0 = T ? CampScene.px(t.x, t.y, T.h + 0.8) : [W / 2, H / 2];
      const tr = tgtEl().getBoundingClientRect(), x1 = tr.left + tr.width / 2, y1 = tr.top + tr.height / 2, x0 = clamp(p0[0], 8, W - 8) + (Math.random() - 0.5) * 10, y0 = clamp(p0[1], 8, H - 8);
      const mx = (x0 + x1) / 2 + (Math.random() - 0.5) * 40, my = Math.min(y0, y1) - 40 - Math.random() * 40, el = document.createElement('i'); el.className = 'coinfly'; document.body.appendChild(el); this.coinEls.push(el);
      const an = el.animate([{ transform: 'translate(' + x0 + 'px,' + y0 + 'px) scale(.4)', opacity: 0 }, { transform: 'translate(' + x0 + 'px,' + (y0 - 16) + 'px) scale(1.05)', opacity: 1, offset: 0.18 },
        { transform: 'translate(' + mx + 'px,' + my + 'px) scale(.95)', opacity: 1, offset: 0.6 }, { transform: 'translate(' + x1 + 'px,' + y1 + 'px) scale(.6)', opacity: 1 }],
        { duration: fast ? 60 : 720, delay: (fast ? 3 : Math.min(45, 1100 / n)) * i, easing: 'cubic-bezier(.45,.05,.6,1)', fill: 'both' });
      an.onfinish = () => { el.remove(); if (this.coinHold > 0) { this.coinHold--; this.coinTick(); } };
    }
  },
  coinTick() {   // a coin landed: one more supply in the panels, with a little bump
    const S = this.S, me = S.factions[0], b = document.querySelector('#c-side .sd[data-f="0"] b'), c = this.$('c-cash');
    if (b) { b.innerHTML = this.sup(this.shownCash(me)); b.classList.remove('bump'); void b.offsetWidth; b.classList.add('bump'); }
    if (c && !S.draft) c.innerHTML = this.sup(this.shownCash(me)) + '<small>' + this.capTxt(S, me) + ' +' + Campaign.income(S, 0) + ' a turn</small>';
    if (!this.coinHold) this.paint();
  },
  coinsDone() { for (const el of this.coinEls || []) el.remove(); this.coinEls = []; if (this.coinHold) { this.coinHold = 0; if (this.S) this.paint(); } },
  setSky(to, cb) { if (Math.abs(this.sky - to) < 0.001) { this.sky = this.skyTo = to; CampScene.setSky(to); this.draw(); if (cb) cb(); return; } this.skyFrom = this.sky; this.skyTo = to; this.skyT = 0; this.skyCb = cb || null; },
  banner(txt, night) { const el = this.$('c-banner'); el.textContent = txt; el.className = night ? 'night' : ''; el.style.animation = 'none'; void el.offsetWidth; el.style.animation = ''; clearTimeout(this.banT); this.banT = setTimeout(() => el.classList.add('hidden'), 1950); },
  // ---------- map screen ----------
  paint() {
    const S = this.S, $ = this.$, me = S.factions[0];
    if (S.draft && S.draft.kind === 'region') { const mine = Campaign.draftTurn(S) === 0, k = S.draft.seq.indexOf(0) + 1;
      $('c-day').textContent = 'Regions'; $('c-cash').innerHTML = '<small>you pick </small>' + this.place(k - 1) + '<small> of ' + S.draft.seq.length + '</small>';
      $('c-obj').innerHTML = mine ? 'Pick your region: tap one to see it, then claim it. The castle is its capital.' : 'The rivals are picking regions...'; }
    else if (S.draft) { const mine = Campaign.draftTurn(S) === 0, cap = Campaign.capPick(S, 0), n = Math.min(S.draft.per, Campaign.owned(S, 0).length + 1);
      $('c-day').textContent = 'Draft'; $('c-cash').innerHTML = '<small>your pick </small>' + n + '<small> of ' + S.draft.per + '</small>';
      $('c-obj').innerHTML = !mine ? 'The rivals are picking...' : cap ? 'Place your capital: plain land, not next to another capital. Lose it and the campaign is over.' : 'Claim a territory. Only land that connects to your capital through your own territory pays supplies.'; }
    else { const need = Campaign.capNeed(S, me), cut = Campaign.owned(S, 0).length - Campaign.supplied(S, 0).size;
      $('c-day').textContent = 'Day ' + S.day; $('c-cash').innerHTML = this.sup(this.shownCash(me)) + '<small>' + this.capTxt(S, me) + ' +' + Campaign.income(S, 0) + ' a turn</small>';
      $('c-obj').innerHTML = (S.phase === 'enemy' ? '<div>Night: the other teams are moving.</div>' : '') + (me.cash < need ? '<div class="warn">\u26A0 Your capital is exposed: keep ' + this.sup(need) + ' in reserve to hold it.</div>' : '') + (cut ? '<div class="warn">\u26A0 ' + cut + ' of your territories ' + (cut > 1 ? 'are' : 'is') + ' cut off from your capital and pay' + (cut > 1 ? '' : 's') + ' nothing.</div>' : '') + '<div>' + Campaign.objective(S) + '</div>'; }
    this.paintSide(); this.paintPanel(); this.draw();
  },
  // v37: every team in the order it moves - supplies, income, land; who is moving now and who moves after you
  paintSide() {
    const S = this.S, el = this.$('c-side'), A = this.anim; if (!el) return;
    const ids = S.draft ? (S.draft.kind === 'region' ? S.draft.seq : S.rolls.draft.order) : S.order, now = S.draft ? Campaign.draftTurn(S) : A && A.evs[A.i] ? A.evs[A.i].by : Campaign.mover(S), nx = S.draft ? -1 : Campaign.nextAfter(S, 0);
    const mini = localStorage.getItem('tk_sidemini') === '1'; el.classList.toggle('mini', mini);   // tap the header to fold the panel to a strip (and back)
    el.innerHTML = '<div class="sd-h" id="sd-tog">' + (mini ? '\u25B8' : (S.draft ? (S.draft.kind === 'region' ? 'Pick order' : 'Draft order') : 'Turn order') + ' \u25C2') + '</div>' + ids.map((id, k) => { const f = S.factions[id], n = Campaign.owned(S, id).length;
      return '<div class="sd' + (f.alive ? '' : ' out') + (id === now && f.alive ? ' now' : '') + '" data-f="' + id + '" style="--c:' + f.col + '"><div class="nm"><i>' + (k + 1) + '</i><span class="nmt">' + (f.player ? 'You' : f.name) + '</span>' + (S.draft || !f.alive ? '' : '<b>' + this.sup(this.shownCash(f)) + '</b>') + '</div>' +
        '<div class="dt">' + (!f.alive ? 'out of the war' : S.draft ? n + ' picked' : '+' + Campaign.income(S, id) + ' a turn \u00b7 ' + n + ' land') + '</div>' +
        (id === now && f.alive ? '<span class="tag">' + (f.player ? (S.draft ? 'YOUR PICK' : 'YOUR TURN') : S.draft ? 'PICKING' : 'MOVING') + '</span>' : id === nx ? '<span class="tag nx">AFTER YOU</span>' : '') + '</div>'; }).join('');
    el.querySelectorAll('.sd').forEach(d => { d.onclick = () => this.sheetTeam(+d.dataset.f); });
    this.$('sd-tog').onclick = () => { localStorage.setItem('tk_sidemini', mini ? '0' : '1'); this.paintSide(); };
  },
  sheetTeam(fid) {
    const S = this.S, f = S.factions[fid]; if (this.busy || this.anim) return; const el = this.$('c-sheet'), n = Campaign.owned(S, fid).length, cut = n - Campaign.supplied(S, fid).size, k = S.order ? S.order.indexOf(fid) : -1, nx = k >= 0 ? Campaign.nextAfter(S, fid) : -1;
    el.innerHTML = '<div class="sh"><div class="sh-t" style="color:' + f.col + '">' + (f.player ? 'You: ' + f.name + ' team' : f.name + ' team') + '</div><div class="rp">Fields ' + CAMP.adj[f.nation] + ' tanks.</div>' +
      (f.alive ? '<div class="rp">' + n + ' territories' + (cut ? ', ' + cut + ' cut off' : '') + (S.draft ? '' : ' \u00b7 ' + this.sup(this.shownCash(f)) + ' in store, +' + Campaign.income(S, fid) + ' at the start of each turn') + '.</div>' +
        (k >= 0 ? '<div class="rp">Moves ' + this.place(k) + ' each day' + (nx >= 0 && nx !== fid ? ', then ' + (S.factions[nx].player ? 'you' : S.factions[nx].name) : '') + '.</div>' : '') : '<div class="rp">Out of the war.</div>') + '<div class="rowb"><button class="big" id="sh-ok">OK</button></div></div>';
    el.classList.remove('hidden'); this.$('sh-ok').onclick = () => this.closeSheet();
  },
  specialText(S, t) {
    if (t.cap >= 0 && S.factions[t.cap].alive && t.owner === t.cap) return t.cap === 0 ? 'Your capital. Lose it and the campaign is over.' : 'Take it and ' + S.factions[t.cap].name + ' surrenders everything to you. The capital is razed to plain land.';
    if (t.razed) return 'The ruins of a capital: plain land now.';
    return { depot: 'Supply depot: worth double supplies.', fort: 'Fortress.', factory: 'Tank factory: takes ' + CAMP.factoryOff + ' supply off one of its owner\'s tanks in every battle.' }[t.special] || (t.cap >= 0 ? 'A captured capital: a rich city.' : '');
  },
  draftSug(S) { if (!S.draft || Campaign.draftTurn(S) !== 0) return -1; if (!this.sugC || this.sugC.S !== S || this.sugC.i !== S.draft.i) { const t = Campaign.draftLook(S, 0); this.sugC = { S: S, i: S.draft.i, id: t ? t.id : -1 }; } return this.sugC.id; },
  paintPanel() {
    const S = this.S, el = this.$('c-panel'), t = this.sel >= 0 ? S.terr[this.sel] : null; let h = '<div class="p-info">', act = '';
    const F = t && t.owner >= 0 ? S.factions[t.owner] : null, own = t && t.owner === 0;
    const head = () => '<div class="p-name">' + Campaign.title(S, t) + '<span style="color:' + (F ? F.col : CAMP.neutralCol) + '">' + (own ? 'Yours' : F ? F.name + ' team \u00b7 ' + CAMP.adj[F.nation] + ' tanks' : 'Unclaimed') + '</span></div>' +
      '<div class="p-row">+' + Campaign.terrIncome(t) + ' supplies a turn' + this.freeText(S, t) + '</div>';
    if (S.draft && S.draft.kind === 'region') {
      const mine = Campaign.draftTurn(S) === 0 && !this.busy, g = t ? Campaign.regionOf(S, t) : null; this.sug = mine ? this.draftSug(S) : -1;
      if (g) { const free = g.terr.every(id => S.terr[id].owner < 0), T2 = g.terr.map(id => S.terr[id]), seat = S.rolls.draft.order.indexOf(0), bonus = (CAMP.hall[S.mode] || [])[seat] | 0;
        const pays = T2.reduce((a, q) => a + (q.id === g.cap ? 3 + bonus : 1 + (q.special === 'depot' ? 1 : 0)), 0), cnt = k => T2.filter(q => q.special === k).length;
        const sp = [[cnt('depot'), 'depot', 'depots'], [cnt('fort'), 'fortress', 'fortresses'], [cnt('factory'), 'factory', 'factories']].filter(x => x[0]).map(x => x[0] + ' ' + (x[0] > 1 ? x[2] : x[1])).join(', ');
        h += '<div class="p-name">Region<span style="color:#cfe1ec">' + g.terr.length + ' territories</span></div><div class="p-row">Pays ' + this.sup(pays) + ' a turn' + (sp ? ' \u00b7 ' + sp : '') + '.</div>' + (free ? '' : '<div class="p-row dim">Already taken.</div>');
        if (free && mine) act = '<button class="big go" id="p-pick">CLAIM REGION</button>'; }
      else h += '<div class="p-row">' + (mine ? 'Tap a region to see it. The green ring marks a sound choice.' : 'The rivals are picking regions...') + '</div>';
      el.innerHTML = h + '</div><div class="p-act">' + act + (mine ? '<button class="big quiet" id="p-auto">AUTO PICK</button>' : '') + '</div>';
      const p = this.$('p-pick'); if (p) p.onclick = () => this.draftPick(g.cap); const a = this.$('p-auto'); if (a) a.onclick = () => { if (this.sug >= 0) this.draftPick(this.sug); }; return;
    }
    if (S.draft) {
      const mine = Campaign.draftTurn(S) === 0 && !this.busy; this.sug = mine ? this.draftSug(S) : -1;
      if (t) { const sp = this.specialText(S, t), ok = mine && Campaign.draftOk(S, 0, t), cap = Campaign.capPick(S, 0), conn = !cap && t.owner < 0 && t.adj.some(j => Campaign.supplied(S, 0).has(j));
        h += head() + (sp ? '<div class="p-row">' + sp + '</div>' : '') + (t.owner < 0 && mine ? '<div class="p-row' + (ok && (cap || conn) ? '' : ' dim') + '">' + (!ok ? 'A capital goes on plain land, not next to another capital.' : cap ? 'Your capital would stand here, with 3 fort levels.' : conn ? 'Connects to your capital.' : 'Does not touch your land: it pays nothing until you connect it.') + '</div>' : '');
        if (ok) act = '<button class="big go" id="p-pick">' + (cap ? 'CAPITAL HERE' : 'CLAIM') + '</button>'; }
      else h += '<div class="p-row">' + (mine ? 'Tap a territory to claim it. The green ring is a sound choice.' : 'The rivals are picking...') + '</div>';
      el.innerHTML = h + '</div><div class="p-act">' + act + (mine ? '<button class="big quiet" id="p-auto">AUTO PICK</button>' : '') + '</div>';
      const p = this.$('p-pick'); if (p) p.onclick = () => this.draftPick(t.id); const a = this.$('p-auto'); if (a) a.onclick = () => { if (this.sug >= 0) this.draftPick(this.sug); }; return;
    }
    const mineTurn = S.phase === 'player' && !S.over, afford = Campaign.canAfford(S), any = S.terr.some(q => Campaign.canAttack(S, q)), nx = Campaign.nextAfter(S, 0);
    if (t) {
      const sp = this.specialText(S, t), cutT = F && !Campaign.supplied(S, F.id).has(t.id);
      const more = (cutT ? '<div class="p-row warn">Cut off from ' + (own ? 'your' : 'its') + ' capital: it pays ' + (own ? 'you' : 'them') + ' nothing.</div>' : sp ? '<div class="p-row">' + sp + '</div>' : '') +
        ((S.sea || []).some(p => p[0] === t.id || p[1] === t.id) ? '<div class="p-row">Sea route: the boat links it to the territory across the water. Attacks and supply roads cross it like a border.</div>' : '');
      // v67: on a rival's territory its defense (and why you can't attack) come first, the description after - the box is short
      h += head(); if (own) h += more;
      if (!own) {
        // what taking it would do to the supply lines
        const lost = Campaign.supplied(S, F.id).size - Campaign.supplied(S, F.id, { [t.id]: 0 }).size - (cutT ? 0 : 1), pays = Campaign.income(S, 0, { [t.id]: 0 }) > Campaign.income(S, 0);
        h += '<div class="p-row">' + F.name + ' has ' + this.sup(F.cash) + ' to defend it with' + (Campaign.rule(S).feeTo && mineTurn ? ', +' + this.sup(Campaign.fee(S)) + ' from your attack fee' : '') + ': at best <b class="p-best">' + this.bestLine(S, t) + '</b>.' + (lost > 0 && !Campaign.liveCap(S, t) ? ' <b class="warn">Taking it cuts off ' + lost + ' more of their territories.</b>' : '') + (pays || Campaign.liveCap(S, t) ? '' : ' It would not connect to your capital.') + '</div>';
        if (Campaign.canAttack(S, t)) act = '<button class="big go" id="p-attack">ATTACK</button>';
        else h += '<div class="p-row dim">' + (!mineTurn ? 'Wait for your turn.' : Campaign.shielded(S, t) ? 'Just taken: safe until ' + S.factions[t.owner].name + '\u2019s next turn.' : !t.adj.some(j => S.terr[j].owner === 0) ? 'Not on your border.' : 'Not enough supplies for another attack.') + '</div>'; h += more; }
      else if (Campaign.mode(S).fortify) { if (Campaign.canFortify(S, t)) act = '<button class="big" id="p-fort">FORTIFY ' + this.sup(CAMP.fortCost) + '</button>'; else h += '<div class="p-row dim">' + (t.fort >= CAMP.maxFort ? 'Fully fortified.' : S.fortified ? 'You have already fortified this turn.' : 'Fortifying (+1 tier 1 tank on defense) costs ' + this.sup(CAMP.fortCost) + '.') + '</div>'; }
    } else h += '<div class="p-row">' + (!mineTurn ? 'Night: the other teams are moving.' : !afford ? 'Not enough supplies for another attack. End the day when you are ready.' : any ? 'Tap a red arrow to attack. Attack as often as you can pay for' + this.priceNote(S) : 'Nothing to attack today.') + '</div>' +
        (mineTurn && nx > 0 ? '<div class="p-row dim">After you: <b style="color:' + S.factions[nx].col + '">' + S.factions[nx].name + '</b>, ' + this.sup(S.factions[nx].cash) + ' in store, +' + Campaign.income(S, nx) + ' when its turn starts.</div>' : '');
    el.innerHTML = h + '</div><div class="p-act">' + act + (mineTurn ? '<button class="big' + (afford && any ? ' quiet' : '') + '" id="p-end">END DAY</button>' : '') + '</div>';
    const a = this.$('p-attack'); if (a) a.onclick = () => this.sheetAttack(t);
    const f = this.$('p-fort'); if (f) f.onclick = () => { Campaign.fortify(S, t); S.seenN = S.logN; Campaign.save(S); this.paint(); };
    const pe = this.$('p-end'); if (pe) pe.onclick = () => { if (!this.busy && !this.anim) this.endDay(); };
  },
  // the board is the 3D scene (09c_campscene.js); this canvas carries the sun / moon, the place names and the replay arrow on top of it
  draw() {
    const S = this.S; if (!S || !CampScene.scene) return; const cv = this.$('c-map'), W = window.innerWidth, H = window.innerHeight, dpr = Math.min(window.devicePixelRatio || 1, 2), b = this.$('c-wrap').getBoundingClientRect(), A = this.anim;
    if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); }
    const V = this.vic && !this.vic.ended ? this.vic : null;
    CampScene.sync(S, this.sel, { owners: A ? A.owners : V ? V.owners : null, quiet: !!A || this.busy || !!V, suggest: S.draft && !this.busy && this.sel < 0 ? this.sug : -1 }); CampScene.fit({ x: b.left, y: b.top, w: b.width, h: b.height });
    const c = cv.getContext('2d'); c.setTransform(dpr, 0, 0, dpr, 0, 0); c.clearRect(0, 0, W, H); this.drawSky(c, b); c.textAlign = 'center'; c.lineJoin = 'round'; c.lineCap = 'round';
    for (const T of CampScene.tiles) { const t = T.t, p = CampScene.px(t.x, t.y + Math.min(5.2, T.inr * 0.6) + 1.6, T.h + 0.6 + (t.id === this.sel ? 1.6 : 0)), cap = t.cap >= 0;
      if (p[0] < -60 || p[0] > W + 60 || p[1] < -30 || p[1] > H + 30) continue;
      if (T.cut) { c.font = '900 10px system-ui,sans-serif'; c.lineWidth = 3.5; c.strokeStyle = 'rgba(8,14,20,0.8)'; c.strokeText('CUT OFF', p[0], p[1]); c.fillStyle = '#ffb066'; c.fillText('CUT OFF', p[0], p[1]); } }
    if (V) for (const f of V.fw) { const k = 1 - f.age / f.life; c.globalAlpha = Math.max(0, k); c.strokeStyle = f.col; c.lineWidth = 2.2; c.beginPath(); c.moveTo(f.x - f.vx * 0.045, f.y - f.vy * 0.045); c.lineTo(f.x, f.y); c.stroke(); c.fillStyle = f.col; c.beginPath(); c.arc(f.x, f.y, 1.8 + k, 0, 7); c.fill(); c.globalAlpha = 1; }
    // v54: the attack this sheet is about - an arrow from the attacker's land to the target (stays while the sheet is swiped down)
    const AF = !A && this.arrowFor; if (AF && AF.src != null && CampScene.tiles[AF.src] && CampScene.tiles[AF.tid]) this.arrow(c, CampScene.tiles[AF.src], CampScene.tiles[AF.tid], S.factions[AF.by].col, 1, true);
    // v48 sea routes were drawn here (a dashed line and an anchor); v54 builds them in 3D on the water (09c_campscene.js)
    if (false) for (const pr of S.sea || []) { const [a, b] = pr, ta = CampScene.tiles[a], tb = CampScene.tiles[b]; if (!ta || !tb) continue;
      // bow the route out over the water: push the curve's middle away from the board centre until it clears every other region's land
      if (!pr.c) { const A = ta.t, B = tb.t, mx0 = (A.x + B.x) / 2, my0 = (A.y + B.y) / 2, cx0 = CAMP.W / 2, cy0 = CAMP.H / 2, L = Math.hypot(mx0 - cx0, my0 - cy0) || 1, ux = (mx0 - cx0) / L, uy = (my0 - cy0) / L;
        const inP = (x, y, P) => { let k = false; for (let i = 0, j = P.length - 1; i < P.length; j = i++) if ((P[i][1] > y) !== (P[j][1] > y) && x < (P[j][0] - P[i][0]) * (y - P[i][1]) / (P[j][1] - P[i][1]) + P[i][0]) k = !k; return k; };
        let cp = { x: mx0, y: my0 }; for (let s = 0; s <= 90; s += 5) { cp = { x: mx0 + ux * s, y: my0 + uy * s }; let hit = false;
          for (let k = 1; k < 24 && !hit; k++) { const q = k / 24, x = (1 - q) * (1 - q) * A.x + 2 * q * (1 - q) * cp.x + q * q * B.x, y = (1 - q) * (1 - q) * A.y + 2 * q * (1 - q) * cp.y + q * q * B.y; hit = S.terr.some(t => t.id !== A.id && t.id !== B.id && inP(x, y, t.poly)); } if (!hit) break; }
        pr.c = cp; }
      const A = ta.t, B = tb.t, cp = pr.c, pts = []; for (let k = 0; k <= 24; k++) { const q = k / 24, x = (1 - q) * (1 - q) * A.x + 2 * q * (1 - q) * cp.x + q * q * B.x, y = (1 - q) * (1 - q) * A.y + 2 * q * (1 - q) * cp.y + q * q * B.y; pts.push(CampScene.px(x, y, k === 0 ? ta.h + 0.5 : k === 24 ? tb.h + 0.5 : 0.3)); }
      c.setLineDash([9, 7]); c.lineWidth = 5; c.strokeStyle = 'rgba(10,30,50,0.75)'; c.beginPath(); pts.forEach((p, i) => i ? c.lineTo(p[0], p[1]) : c.moveTo(p[0], p[1])); c.stroke(); c.lineWidth = 2.6; c.strokeStyle = '#f4fbff'; c.stroke(); c.setLineDash([]);
      const mx = pts[12][0], my = pts[12][1]; c.fillStyle = 'rgba(10,30,50,0.85)'; c.beginPath(); c.arc(mx, my, 11, 0, 7); c.fill(); c.font = '900 13px system-ui'; c.fillStyle = '#f4fbff'; c.textBaseline = 'middle'; c.fillText('\u2693', mx, my + 1); c.textBaseline = 'alphabetic'; }
    if (A && A.evs[A.i] && A.evs[A.i].k !== 'fort' && A.evs[A.i].src != null) {   // attack arrow growing from the attacker's land to the target
      const ev = A.evs[A.i]; this.arrow(c, CampScene.tiles[ev.src], CampScene.tiles[ev.tid], S.factions[ev.by].col, clamp(A.t / 0.45, 0, 1));
    }
  },
  // an attack arrow from tile s to tile d in color col, grown to k (0-1); held = the arrow for an open sheet, which pulses gently
  arrow(c, s, d, col, k, held) {
    const p0 = CampScene.px(s.t.x, s.t.y, s.h + 1.2 + (s.t.id === this.sel ? 1.6 : 0)), p1 = CampScene.px(d.t.x, d.t.y, d.h + 1.2 + (d.t.id === this.sel ? 1.6 : 0)), e = 1 - (1 - k) * (1 - k);
    const x = p0[0] + (p1[0] - p0[0]) * e, y = p0[1] + (p1[1] - p0[1]) * e, a = Math.atan2(p1[1] - p0[1], p1[0] - p0[0]), pu = held ? 1.1 : 1;
    for (const [w, st] of [[11 * pu, 'rgba(8,14,20,0.85)'], [6.5 * pu, col]]) { c.strokeStyle = st; c.fillStyle = st; c.lineWidth = w; c.beginPath(); c.moveTo(p0[0], p0[1]); c.lineTo(x, y); c.stroke(); const h = (w > 9 ? 17 : 13) * pu; c.beginPath(); c.moveTo(x + Math.cos(a) * h, y + Math.sin(a) * h); c.lineTo(x + Math.cos(a + 2.5) * h, y + Math.sin(a + 2.5) * h); c.lineTo(x + Math.cos(a - 2.5) * h, y + Math.sin(a - 2.5) * h); c.closePath(); c.fill(); }
  },
  // sun by day, moon by night, in the top right corner of the map: the sun sinks as night falls and the moon rises (and back at dawn)
  drawSky(c, b) {
    const s = this.sky, x = b.right - 38, y0 = b.top + 66;
    if (s > 0.02) { const y = y0 + (1 - s) * 70; c.save(); c.globalAlpha = s; const g = c.createRadialGradient(x, y, 3, x, y, 34); g.addColorStop(0, 'rgba(255,238,160,0.95)'); g.addColorStop(0.42, 'rgba(255,204,90,0.5)'); g.addColorStop(1, 'rgba(255,190,60,0)'); c.fillStyle = g; c.beginPath(); c.arc(x, y, 34, 0, 7); c.fill(); c.fillStyle = '#ffe27a'; c.beginPath(); c.arc(x, y, 13, 0, 7); c.fill(); c.restore(); }
    if (s < 0.98) { const y = y0 + s * 70; c.save(); c.globalAlpha = 1 - s; const g = c.createRadialGradient(x, y, 3, x, y, 30); g.addColorStop(0, 'rgba(205,220,255,0.45)'); g.addColorStop(1, 'rgba(205,220,255,0)'); c.fillStyle = g; c.beginPath(); c.arc(x, y, 30, 0, 7); c.fill();
      c.beginPath(); c.arc(x, y, 12, 0, 7); c.clip(); c.fillStyle = '#e9efff'; c.fillRect(x - 13, y - 13, 26, 26); c.fillStyle = 'rgba(5,10,20,0.94)'; c.beginPath(); c.arc(x + 6, y - 4, 11, 0, 7); c.fill(); c.restore(); }
  },
  tap(x, y) {
    if (this.vic) { this.campEnd(); return; }
    if (this.anim) { this.skipAnim(); return; } if (this.busy || !CampScene.scene || !this.$('c-sheet').classList.contains('hidden')) return; const got = CampScene.pick(x, y);
    this.sel = got === this.sel ? -1 : got; this.paintPanel(); this.draw();
  },
  // ---------- replay: what happened is played back on the board, one move at a time (tap to skip) ----------
  play(evs, owners, done) { if (!evs.length) { done(); return; } this.anim = { evs: evs, i: 0, t: 0, owners: owners, done: done, hit: false }; this.sel = -1; this.closeSheet(); this.paintPanel(); },
  applyEv(A, ev) {
    const S = this.S, by = S.factions[ev.by], t = S.terr[ev.tid], me = ev.by === 0; let txt;
    const kd = Campaign.kind(S, t).replace(/^your /, 'a ').replace(/^a a/, 'an a');   // as the board shows it during the replay
    if (ev.k === 'fort') txt = by.name + ' fortifies ' + kd + '.';
    else if (ev.k === 'hit') txt = by.name + ' attacks ' + (ev.from === 0 ? Campaign.yours(S, t) : kd) + '!';
    else if (!ev.won) txt = me ? 'Your attack fails.' : ev.from === 0 ? 'You hold against ' + by.name + '.' : by.name + ' is beaten back.';
    else { if (ev.out != null) { for (let i = 0; i < A.owners.length; i++) if (A.owners[i] === ev.out) { A.owners[i] = ev.by; CampScene.pop(i); } }
      A.owners[ev.tid] = ev.by; txt = (me ? 'You take ' : by.name + ' takes ') + kd + (ev.out != null ? ': ' + S.factions[ev.out].name + ' surrenders!' : ev.from === 0 ? ' from you.' : ' from ' + S.factions[ev.from].name + '.'); }
    CampScene.pop(ev.tid); this.toast(txt); this.paintSide();
  },
  tick(dt) {
    if (this.skyTo !== this.sky) { this.skyT += dt; const k = clamp(this.skyT / (App.params.has('fast') ? 0.05 : 1.3), 0, 1), e = k * k * (3 - 2 * k); this.sky = k >= 1 ? this.skyTo : this.skyFrom + (this.skyTo - this.skyFrom) * e; CampScene.setSky(this.sky); this.draw(); if (k >= 1) { const cb = this.skyCb; this.skyCb = null; if (cb) cb(); } }
    if (this.vic && !this.vic.ended) return this.vicTick(dt);
    if (this.arrowFor && this.arrowT < 0.6) { this.arrowT += dt; this.draw(); }   // follow the selected tile as it lifts, then stop
    const A = this.anim; if (!A) return; const ev = A.evs[A.i]; A.t += dt;
    if (!A.hit && A.t >= (ev.k === 'fort' ? 0.05 : 0.45)) { A.hit = true; this.applyEv(A, ev); }
    if (A.t >= (ev.k === 'fort' ? 0.8 : 1.15)) { A.i++; A.t = 0; A.hit = false; if (A.i >= A.evs.length) return this.endAnim(); this.paintSide(); }
    this.draw();
  },
  skipAnim() { const A = this.anim; if (!A) return; for (; A.i < A.evs.length; A.i++) { if (!A.hit) this.applyEv(A, A.evs[A.i]); A.hit = false; } this.endAnim(); },
  endAnim() { const A = this.anim; this.anim = null; this.paintSide(); if (A) A.done(); },
  toast(s) { const el = this.$('c-toast'); el.textContent = s; el.classList.remove('hidden'); clearTimeout(this.toastT); this.toastT = setTimeout(() => el.classList.add('hidden'), 3200); },
  // ---------- force sheet ----------
  closeSheet() { const el = this.$('c-sheet'); el.classList.add('hidden'); el.classList.remove('mini'); el.innerHTML = ''; if (this.arrowFor) { this.arrowFor = null; this.draw(); } },
  // v54 (Logan): attack / defend / battle sheets can be swiped down (or the handle tapped) to a strip, so the board and the turn-order
  // panel show; an arrow marks who attacks where. Tap the strip or swipe it up to bring the sheet back.
  grab(el, arrow) {
    const sh = el.querySelector('.sh'); if (!sh) return; el.classList.remove('mini'); this.arrowFor = arrow || null; this.arrowT = 0; this.draw();
    const g = document.createElement('div'); g.className = 'sh-grab'; g.innerHTML = '<i></i><span class="c">Swipe down to see the map</span><span class="o">Tap to open</span>'; sh.prepend(g);
    let y0 = null; const down = e => { y0 = e.clientY; }, up = e => { if (y0 == null) return; const dy = e.clientY - y0; y0 = null; if (dy > 30) el.classList.add('mini'); else if (dy < -30) el.classList.remove('mini'); else if (Math.abs(dy) < 10) el.classList.toggle('mini'); };
    for (const t of [g, sh.querySelector('.sh-t')]) if (t) { t.addEventListener('pointerdown', down); t.addEventListener('pointerup', up); t.addEventListener('pointercancel', () => { y0 = null; }); }
    sh.addEventListener('click', e => { if (el.classList.contains('mini')) { e.stopPropagation(); e.preventDefault(); el.classList.remove('mini'); } }, true);
  },
  bars(mine, theirs, note) { const m = Math.max(mine, theirs, 1); return '<div class="bars"><div><i>You</i><b style="width:' + (mine / m * 100).toFixed(0) + '%;background:' + this.S.factions[0].col + '"></b></div><div><i>Them</i><b style="width:' + (theirs / m * 100).toFixed(0) + '%;background:' + (this.foeCol || '#c2402f') + '"></b></div><small>' + note + '</small></div>'; },
  // shared slider sheet. o = { title, info, slots, fort (yours), atk (attack prices), min1 (needs a bought tank), enemyS(), enemyNote, okText,
  // cancelText, onOk(F), onCancel(), altText + onAlt(F) (auto-resolve) }. Odds include your crews' difficulty (CAMP.diffMul).
  // v43 (Logan): ONE slider = how much you spend. It buys the best force for that money: tier 1 tanks until every slot is filled, then
  // upgrades them to tier 2 one at a time (so there is never a lone tier 2). The force is built in front of you as you slide - light,
  // medium and heavy rows with the same 3D side views as the tank pickers.
  // v54: the same ladder the rivals buy from - a step costing no less than the next, stronger one is left out
  forceSteps(S, o) { const me = S.factions[0], st = Campaign.ladder(S, 0, o.slots, o.atk); let lim = 0; st.forEach((F, i) => { if (F.cost <= me.cash) lim = i; }); return { st: st, lim: lim }; },
  // v54 (Logan): a force with its free tanks named - '4 tier 2 tanks + 3 tier 1 from walls' (a capital looked like it had bought 7)
  // v70 (Logan): a team's makeup is listed by tier only - walls and guard tanks count with its tier 1 tanks (the slider still tags them WALLS)
  forceLine(F, fd) { return Campaign.countText(F, fd | 0); },
  forceRows(nation, F, fort, guard) {
    const N = NATIONS[nation], R = { light: [{ k: N.l, tier: 0 }], medium: [], heavy: [] }, n8 = F.n8 | 0;
    for (let i = 0; i < n8; i++) (i < Math.ceil(n8 / 2) ? R.heavy : R.medium).push({ k: i < Math.ceil(n8 / 2) ? N.h8 : N.m8, tier: 3 });   // v59
    for (let i = 0; i < F.n7; i++) (i < Math.ceil(F.n7 / 2) ? R.heavy : R.medium).push({ k: i < Math.ceil(F.n7 / 2) ? N.h7 : N.m7, tier: 2 });
    for (let i = 0; i < F.n6; i++) (i < Math.ceil(F.n6 / 2) ? R.heavy : R.medium).push({ k: i < Math.ceil(F.n6 / 2) ? N.h6 : N.m6, tier: 1 });
    for (let i = 0; i < (fort || 0); i++) R.heavy.push({ k: N.h6, tier: 1, wall: i < (guard || 0) ? 'GUARD' : 'WALLS' }); return R;
  },
  // v53: what an attack costs under this campaign's rules, for the side panel; free defenders of a territory, for its panel
  priceNote(S) { const R = Campaign.rule(S); if (R.fee) return S.atkN ? ': your next attack costs ' + this.sup(Campaign.fee(S)) + ' on top of its tanks.' : R.fee[0] ? '. Each attack costs ' + this.sup(R.fee[0]) + ' on top of its tanks, ' + this.sup(R.fee[1]) + ' more for each extra attack this turn.' : '. Your first attack this turn has no fee; each extra one costs ' + this.sup(R.fee[1]) + ' more than the one before.';   /* v68: a free first attack */
    return R.brake ? (S.atkN ? ': supply lines are stretched, your next attack costs +' + Campaign.surcharge(S) + ' per tank.' : '; each extra attack this turn costs +' + R.brake + ' more per tank.') : '.'; },
  // v67 (Logan): the strongest defense the owner could put up there with everything it holds (+ walls / guard), for its panel
  bestLine(S, t) { const wc = Campaign.worstCase(S, t); return this.forceLine(wc, Campaign.dw(S, t), Campaign.guard(S, t)); },
  // v67 (Logan): before an attack that would leave your capital open to a rival - Back (the sheet as it was) or attack anyway
  capWarn(t, F, rk, go) {
    const S = this.S, el = this.$('c-sheet'), e = S.factions[rk.by], pc = Math.min(99, Math.round(100 * rk.p)), nm = '<b style="color:' + e.col + '">' + e.name + '</b>';
    el.classList.remove('mini', 'hidden');
    el.innerHTML = '<div class="sh cw"><div class="sh-t warn">Your capital would be exposed</div><div class="sh-i">After this attack you would have <b>' + this.sup(rk.bank) + '</b> left. ' + nm + ' can spend up to <b>' + this.sup(rk.funds) + '</b> on its turn and ' + (rk.via >= 0 ? 'can reach your capital by taking the territory next to it' : 'borders your capital') + '. That is enough to beat the best defense you could buy there: about <b>' + pc + '%</b> for ' + e.name + '.</div>' +
      '<div class="sh-i">' + (rk.keep == null ? 'Even keeping everything would not make it safe, but this attack makes it worse.' : 'Keep <b>' + this.sup(rk.keep) + '</b> to stay safe.') + '</div><div class="rowb"><button class="btn" id="cw-no">Back</button><button class="big go" id="cw-go">ATTACK ANYWAY</button></div></div>';
    this.$('cw-no').onclick = () => { this.sheetAttack(t); if (this.sheetSet) this.sheetSet(F.n6, F.n7, F.n8 | 0); };
    this.$('cw-go').onclick = () => go();
  },
  freeText(S, t) { if (t.owner < 0) return t.fort ? ' \u00b7 walls level ' + t.fort : ''; const g = Campaign.guard(S, t), n = Campaign.dw(S, t), p = []; if (t.fort) p.push('walls level ' + t.fort); if (g) p.push('guard'); return n ? ' \u00b7 ' + p.join(' + ') + ': +' + Campaign.countText({ n6: n, n7: 0 }) + ' on defense' : ''; },
  forceSheet(o) {
    const S = this.S, el = this.$('c-sheet'), me = S.factions[0], dm = CAMP.diffMul[S.diff], FS = this.forceSteps(S, o), st = FS.st, col = me.col;
    let cap = { medium: 0, heavy: 0 }; for (const F of st) { const R = this.forceRows(me.nation, F, o.fort, o.guard); cap.medium = Math.max(cap.medium, R.medium.length); cap.heavy = Math.max(cap.heavy, R.heavy.length); }
    const img = k => { try { return Preview.still('slot:' + k + ':' + col, 132, 74, () => Preview.tank(k, col), 0.3); } catch (e) { return ''; } }; for (const k of NATIONS[me.nation].tanks) img(k);   // warm the cache: sliding stays snappy
    el.innerHTML = '<div class="sh fsh"><div class="sh-t">' + o.title + '</div><div class="fs-spend"><b id="fs-cost"></b></div>' + (o.info ? '<div class="sh-i">' + o.info + '</div>' : '') +
      '<div id="fs-rows"></div><div class="fs-price" id="fs-price">Tier 1 ' + this.sup(CAMP.cost[6] + (o.atk ? Campaign.surcharge(S) : 0)) + ' \u00b7 Tier 2 ' + this.sup(CAMP.cost[7] + (o.atk ? Campaign.surcharge(S) : 0)) + (Campaign.t3(S) ? ' \u00b7 Tier 3 ' + this.sup(CAMP.cost[8] + (o.atk ? Campaign.surcharge(S) : 0)) : '') + ' a tank' + (o.atk && Campaign.fee(S) ? ' + ' + this.sup(Campaign.fee(S)) + ' attack fee' : '') + (o.atk && Campaign.surcharge(S) ? ' (supply lines stretched)' : '') + '</div><div id="fs-sl"></div><div class="rowb">' + (o.cancelText ? '<button class="btn" id="sh-no">' + o.cancelText + '</button>' : '') + (o.altText ? '<button class="big alt2" id="sh-alt"></button>' : '') + '<button class="big go" id="sh-ok"></button></div></div>';
    el.classList.remove('hidden'); this.grab(el, o.arrow);
    const rowsEl = this.$('fs-rows'), names = { light: 'Light tanks', medium: 'Medium tanks', heavy: 'Heavy tanks' }, prev = {};
    rowsEl.innerHTML = ['light', 'medium', 'heavy'].filter(r => r === 'light' || cap[r]).map(r => '<div class="fs-row"><div class="fs-lab">' + names[r] + '</div><div class="fs-slots" id="fs-' + r + '">' + Array.from({ length: r === 'light' ? 1 : cap[r] }, (_, i) => '<div class="fs-slot" data-i="' + i + '"></div>').join('') + '</div></div>').join('');
    let F = st[o.min1 ? Math.min(1, FS.lim) : 0];
    const paintRows = () => { const R = this.forceRows(me.nation, F, o.fort, o.guard);
      for (const r of ['light', 'medium', 'heavy']) { const box = this.$('fs-' + r); if (!box) continue; box.querySelectorAll('.fs-slot').forEach((s, i) => { const t = R[r][i], id = t ? t.k + ':' + t.tier + (t.wall ? 'w' : '') : '';
        if ((prev[r + i] || '') === id) return; prev[r + i] = id;
        s.innerHTML = t ? '<img alt="" src="' + img(t.k) + '"><i class="fs-t' + t.tier + '">' + (t.wall ? t.wall : t.tier ? 'TIER ' + t.tier : 'FREE') + '</i>' : ''; s.classList.toggle('on', !!t); if (t) { s.classList.remove('drop'); void s.offsetWidth; s.classList.add('drop'); } }); } };
    const upd = () => {
      const none = o.min1 && Campaign.nT(F) === 0; this.$('fs-cost').innerHTML = 'Spend ' + this.sup(F.cost);
      const ok = this.$('sh-ok'); ok.innerHTML = none ? 'ADD A TANK' : o.okText + ' ' + this.sup(F.cost); ok.disabled = none; ok.style.opacity = none ? 0.5 : 1;
      if (o.altText) this.$('sh-alt').innerHTML = o.altText + ' ' + Math.round(100 * Campaign.win(Campaign.strength(F, o.fort || 0) * dm, o.enemyS())) + '%'; paintRows();
    };
    const sl = mkSlider(this.$('fs-sl'), { min: 0, max: st.length - 1, value: st.indexOf(F), labels: st.map(() => ''), limit: () => FS.lim, onChange: v => { F = st[v]; upd(); } }); this.$('fs-sl').classList.add('noticks');
    Object.defineProperty(this, 'sheetF', { configurable: true, get: () => Campaign.fz(F), set: () => { } });   // tests read the current force
    this.sheetSet = (a, c, e) => { const i = st.findIndex(X => X.n6 === a && X.n7 === c && (X.n8 | 0) === (e | 0)); if (i >= 0 && i <= FS.lim) { sl.set(i); F = st[i]; upd(); } };
    if (o.cancelText) this.$('sh-no').onclick = () => o.onCancel(); this.$('sh-ok').onclick = () => { if (o.min1 && Campaign.nT(F) === 0) return; o.onOk(Campaign.fz(F)); };
    if (o.altText) this.$('sh-alt').onclick = () => o.onAlt(Campaign.fz(F));
    upd();
  },
  srcFor(t, f) { const S = this.S, sup = Campaign.supplied(S, f), near = t.adj.filter(j => S.terr[j].owner === f); const s = near.find(j => sup.has(j)); return s === undefined ? near[0] : s; },
  sheetAttack(t) {
    this.coinsDone();
    const S = this.S, D = t.owner >= 0 ? S.factions[t.owner] : null, wc = Campaign.worstCase(S, t), sur = Campaign.surcharge(S); this.foeCol = D ? D.col : CAMP.neutralCol;
    this.forceSheet({ title: 'Attack: ' + Campaign.title(S, t), slots: CAMP.maxTanks, fort: 0, okText: 'ATTACK', cancelText: 'Cancel', atk: true, min1: true, arrow: { src: this.srcFor(t, 0), tid: t.id, by: 0 },
      info: '',
      enemyS: () => wc.s, enemyNote: D ? 'If they spend everything:' : 'Against the garrison:',
      onCancel: () => this.closeSheet(), onOk: F => { const rk = Campaign.capRisk(S, Campaign.atkCost(S, 0, F)); if (Campaign.exposed(rk)) this.capWarn(t, F, rk, () => this.doAttack(t, F)); else this.doAttack(t, F); } });
  },
  doAttack(t, F) { const S = this.S; { this.closeSheet(); const owners = S.terr.map(q => q.owner), src = this.srcFor(t, 0), B = Campaign.playerAttack(S, t, F); S.seenN = S.logN; Campaign.save(S);
        if (B.walkover) { this.sel = -1; this.coinHold = B.backMine | 0; this.paint(); const prev = owners.slice(); prev[t.id] = 0; this.play([{ k: 'atk', by: 0, tid: t.id, src: src, from: B.foe, won: true }], owners, () => { if (S.over) return this.finish(prev); this.paint(); this.flyCoins(t); this.toast(S.log[S.log.length - 1].txt); }); } else this.sheetBattle(B); }
  },
  // v37: both forces are known - fight it, or auto-resolve it at the odds shown
  sheetBattle(B) {
    const S = this.S, t = S.terr[B.tid], foe = B.foe >= 0 ? S.factions[B.foe] : null, att = B.kind === 'attack', p = Campaign.autoOdds(S, B), el = this.$('c-sheet');
    el.innerHTML = '<div class="sh"><div class="sh-t">' + (att ? 'Attack: ' + Campaign.title(S, t) : 'Defense: ' + Campaign.yours(S, t)) + '</div><div class="sh-i">You: <b>' + this.forceLine(B.mine, att ? 0 : B.fort, att ? 0 : B.guard, att ? 0 : t.fort) + '</b><br>' + (foe ? foe.name : 'Garrison') + ': <b>' + this.forceLine(B.theirs, att ? B.fort : 0, att ? B.guard : 0, att ? t.fort : 0) + '</b></div>' +
      '<div class="rowb"><button class="big alt2" id="sh-auto">AUTO ' + Math.round(100 * p) + '%</button><button class="big go" id="sh-ok">FIGHT</button></div></div>';
    el.classList.remove('hidden'); this.grab(el, att ? { src: this.srcFor(t, 0), tid: t.id, by: 0 } : { src: B.src, tid: t.id, by: B.foe });
    this.$('sh-ok').onclick = () => { this.closeSheet(); this.fight(B); };
    this.$('sh-auto').onclick = () => { this.closeSheet(); this.autoBattle(); };
  },
  // v35 (Logan): when a rival attacks you decide to fight or give the place up BEFORE seeing its force (you know what it had in
  // supplies). Once you fight, its lineup is shown and you pick yours - no pulling out after that.
  sheetDefend() {
    this.coinsDone();
    const S = this.S, B = S.pending, t = S.terr[B.tid], foe = S.factions[B.foe]; this.sel = t.id; this.foeCol = foe.col; this.paint();
    if (B.committed) return this.sheetDefend2();
    const el = this.$('c-sheet');
    // v54 (Logan): what they spent and have left (the turn panel already shows what is left), and the force they bring - before you
    // decide (a rival defending sees your force too)
    const spent = Math.max(0, (B.had | 0) - foe.cash); let pics = ''; try { pics = Campaign.keys(foe.nation, B.theirs, 0).map(k => '<img alt="" src="' + Preview.tankImg(k, foe.col, 96, 54) + '">').join(''); } catch (e) { }
    el.innerHTML = '<div class="sh"><div class="sh-t">' + foe.name + ' attacks ' + Campaign.yours(S, t) + '!</div><div class="sh-i">' + foe.name + ' brings <b>' + Campaign.countText(B.theirs, 0) + '</b>.</div>' + (pics ? '<div class="sh-pics">' + pics + '</div>' : '') +
      '<div class="sh-i">It spent ' + this.sup(spent) + ' and has ' + this.sup(foe.cash) + ' left. You have ' + this.sup(S.factions[0].cash) + (Campaign.rule(S).feeTo && B.fee ? ', with its ' + this.sup(B.fee) + ' attack fee' : '') + '.' + (t.cap === 0 ? ' <b>This is your capital.</b>' : '') + '</div><div class="rowb"><button class="btn" id="sh-no">Give it up</button><button class="big go" id="sh-ok">DEFEND</button></div></div>';
    el.classList.remove('hidden'); this.grab(el, { src: B.src, tid: t.id, by: B.foe });
    this.$('sh-no').onclick = () => { if (t.cap === 0 && !confirm('Give up your capital? The campaign will be lost.')) return; this.closeSheet(); Campaign.playerDefend(S, null); S.seenN = S.logN; Campaign.save(S); if (S.over) return this.finish(); this.sel = -1; this.paint(); this.continueEnemy(); };
    this.$('sh-ok').onclick = () => { B.committed = true; Campaign.save(S); this.sheetDefend2(); };
  },
  sheetDefend2() {
    const S = this.S, B = S.pending, t = S.terr[B.tid], foe = S.factions[B.foe], sa = Campaign.strength(B.theirs, 0);
    const fd = B.fort == null ? t.fort : B.fort, g = B.guard | 0;
    this.forceSheet({ title: 'Defend ' + Campaign.yours(S, t), slots: CAMP.defTanks, fort: fd, guard: g, okText: 'TO BATTLE', cancelText: '', altText: 'AUTO', arrow: { src: B.src, tid: t.id, by: B.foe },
      info: foe.name + ' attacks with <b>' + Campaign.countText(B.theirs, 0) + '</b>.' + (fd ? ' Your ' + (g && fd > g ? 'walls and guard add ' : g ? 'guard adds ' : 'walls add ') + Campaign.countText({ n6: fd, n7: 0 }) + '.' : ''),
      enemyS: () => sa, enemyNote: 'This battle:',
      onOk: F => { this.closeSheet(); const R = Campaign.playerDefend(S, F); Campaign.save(S); this.fight(R); },
      onAlt: F => { this.closeSheet(); Campaign.playerDefend(S, F); Campaign.save(S); this.autoBattle(); } });
  },
  rules(S) { const R = Campaign.rule(S || { rules: this.pick.rules }), rf = R.refund || {}, t3 = S ? (Campaign.t3(S) ? ', tier 3 ' + this.sup(CAMP.cost[8]) : '') : ', tier 3 ' + this.sup(CAMP.cost[8]) + ' (Offensive and Total War)';
    const home = rf.atk && rf.def ? 'tanks you bought that live through a battle pay back what they cost' : rf.def ? 'tanks you bought to defend that live through the battle pay back what they cost. Tanks you attack with are spent, win or lose' : rf.atk ? 'tanks you bought to attack that live through the battle pay back what they cost' : '';
    return ['<b>Goal:</b> take every rival capital (the castles). A team that loses its capital hands you all its land; the capital itself is razed to plain land. Lose yours and it is over.',
    '<b>Dice</b> set the turn order, which never changes. In Blitz and Offensive teams then pick a region, lowest roll first; in Total War they draft territory by territory. Every capital pays 3 a turn, whatever your place in the order.',
    '<b>Supplies ' + this.sup('') + '</b> come at the start of your turn: each territory pays the number on it, if roads link it to your capital.',
    '<b>Attack</b> as often as you can pay: tier 1 tanks ' + this.sup(CAMP.cost[6]) + ', tier 2 ' + this.sup(CAMP.cost[7]) + t3 + (R.fee ? (R.fee[0] ? ', plus ' + this.sup(R.fee[0]) + ' for the attack itself and ' + this.sup(R.fee[1]) + ' more for each extra attack in a turn' : ', and your first attack each turn has no fee; each extra attack costs ' + this.sup(R.fee[1]) + ' more than the one before') + (R.feeTo ? ' (the fee goes to the defender)' : '') : R.brake ? '. Each extra attack in a turn costs +' + R.brake + ' more per tank' : '') + '. Defenders see your force, then answer with up to ' + CAMP.defTanks + ' tanks or pull out.',
    '<b>Defending:</b> you see the attacking force, then fight or give it up. Attackers bring up to ' + CAMP.maxTanks + ' tanks; defenders up to ' + CAMP.defTanks + ', plus their walls (the same for you and the rivals). <b>Walls</b> add a free tier 1 tank per level' + (R.guard ? '; every territory also has ' + (R.guard > 1 ? R.guard + ' free <b>guard</b> tanks' : 'a free <b>guard</b> tank') : '') + '.',
    home ? '<b>Survivors come home:</b> ' + home + '.' + (rf.atk ? ' If the defender gives up, nothing comes back: those tanks stay to hold the ground.' : '') : '<b>Tanks you buy are spent</b> in the battle, win or lose.',
    '<b>Tank factories</b> take ' + this.sup(CAMP.factoryOff) + ' off one of their owner\'s tanks in every battle (two factories, two tanks). <b>Sea routes</b> (dashes with a boat) join two coasts like a border.',
    '<b>Auto-resolve</b> any battle at the odds shown.',
    'End your day and the others move at night. Land that changes hands is safe until the next day.']; },
  sheetHelp() { const el = this.$('c-sheet'), R = Campaign.rule(this.S); el.innerHTML = '<div class="sh"><div class="sh-t">How the campaign works</div>' + this.rules(this.S).map(r => '<div class="rp">' + r + '</div>').join('') + '<div class="rowb"><button class="big" id="sh-ok">OK</button></div></div>'; el.classList.remove('hidden'); this.$('sh-ok').onclick = () => this.closeSheet(); },
  // ---------- battles ----------
  fight(B) {
    const S = this.S, t = S.terr[B.tid], cap0 = t.cap === 0 && t.owner === 0;
    const foeN = B.foe >= 0 ? S.factions[B.foe].nation : t.gar ? t.gar.nation : S.factions[0].nation;
    App.battle = { kind: 'campaign', enemyText: 'Enemy: ' + Campaign.countText(B.theirs, B.kind === 'attack' ? B.fort : 0), endNote: g => { const k = Campaign.kind(S, t), y = Campaign.yours(S, t); return (B.kind === 'attack' ? (g.result === 'win' ? 'You took ' + k + '.' : g.result === 'draw' ? 'Time ran out: the defenders hold.' : 'The attack failed.') : (g.result === 'loss' ? (cap0 ? 'Your capital has fallen.' : 'You lost ' + y + '.') : (g.result === 'draw' ? 'Time ran out: you hold ' : 'You hold ') + y + '.')) + this.homeNote(B, g); } };
    // v43 (Logan): you start in your strongest tank (tier 2 before tier 1, heavy before medium before light); you can still switch
    const pw = q => { const d = TANKS[q.key]; return (d.tier >= 8 ? 30 : d.tier >= 7 ? 20 : d.cls === 'light' ? 0 : 10) + (d.cls === 'heavy' ? 2 : d.cls === 'medium' ? 1 : 0) + d.hp / 1e4; }; let pi = 0; B.a.forEach((q, i) => { if (pw(q) > pw(B.a[pi])) pi = i; });
    App.launch({ map: Campaign.battleMap(S, t), teams: { a: B.a, b: B.b, player: pi }, colors: { a: S.factions[0].col, b: B.foe >= 0 ? S.factions[B.foe].col : CAMP.neutralCol } }, { pick: true });
  },
  // the replay event for the battle in S.pending (worked out before the result changes the owners)
  battleEv(B) { const S = this.S; return B.kind === 'attack' ? { k: 'atk', by: 0, tid: B.tid, src: this.srcFor(S.terr[B.tid], 0), from: B.foe } : { k: 'atk', by: B.foe, tid: B.tid, src: B.src, from: 0 }; },
  // show a finished battle on the board (the tile flips, or holds), then carry on: your turn after an attack, the night after a defence
  afterBattle(B, won, owners, ev, pre) {
    const S = this.S, t = S.terr[B.tid]; ev.won = B.kind === 'attack' ? won : !won; if (B.kind === 'attack' && won && B.foe >= 0 && !S.factions[B.foe].alive && S.over !== 'win') ev.out = B.foe;
    const prev = owners.slice(); if (S.over === 'win') prev[B.tid] = 0;   // v54: the victory wave takes the rest of the map
    this.coinsDone(); this.coinHold = S.over ? 0 : B.backMine | 0;   // v52: the survivors' supplies fly home from the battlefield once the board has caught up
    this.open(); this.play([ev], owners, () => { if (pre && S.log.length) this.toast(pre + S.log[S.log.length - 1].txt); else if (B.backMine) this.toast(Campaign.homeText(B.sv && B.sv.mine, B.backMine)); if (S.over) return this.finish(prev); this.paint(); this.flyCoins(t); if (B.kind === 'defend') this.continueEnemy(); });
  },
  // v52: bought tanks (the first n8 + n7 + n6 of a side's lineup) still alive at the end of a played battle
  survOf(g, team, F) { let s7 = 0, s6 = 0, s8 = 0; if (!g || !F) return { s7: 0, s6: 0, s8: 0 }; const a = F.n8 | 0, b = a + F.n7, c = b + F.n6; g.tanks.filter(q => q.team === team).forEach((q, j) => { if (!q.alive) return; if (j < a) s8++; else if (j < b) s7++; else if (j < c) s6++; }); return { s7: s7, s6: s6, s8: s8 }; },
  // v57: no supply cap any more - show ' / N \u00b7' only if a cap is set
  capTxt(S, f) { const c = Campaign.capOf(S, f); return isFinite(c) ? ' / ' + c + ' \u00b7' : ''; },
  homeNote(B, g) { const me = this.S.factions[0], sv = this.survOf(g, 0, B.mine), n = Math.min(Campaign.capOf(this.S, me) - me.cash, Campaign.refundOf(this.S, B.mine, B.paidMine, sv, B.kind === 'attack' ? 'atk' : 'def')); return n > 0 ? ' ' + Campaign.homeText(sv, n) : ''; },
  // a forfeit (battle left before the end) brings nobody of yours home; whoever is still standing on their side goes home
  battleSv(B, g) { return g ? { mine: g.over ? this.survOf(g, 0, B.mine) : { s7: 0, s6: 0, s8: 0 }, theirs: this.survOf(g, 1, B.theirs) } : null; },
  // v56 (Logan lost a won defense): the result is saved the moment the battle ends, before the end screen, so a reload or the
  // app closing there cannot lose it - resume() settles a battle that already has a result
  battleEnded(g) { const S = this.S, B = S && S.pending; if (!B || !g || !g.over || B.done) return; B.done = { r: g.result, sv: this.battleSv(B, g) }; Campaign.save(S); },
  battleDone(result, g) {
    const S = this.S, B = S.pending; if (!B) { this.open(); return; }
    if (B.done) return this.settle(B.done.r, B.done.sv);
    this.settle(result, this.battleSv(B, g));
  },
  settle(result, sv) {
    const S = this.S, B = S.pending, owners = S.terr.map(t => t.owner), won = B.kind === 'attack' ? result === 'win' : result !== 'loss', ev = this.battleEv(B);
    Campaign.finishBattle(S, won, false, sv); S.seenN = S.logN; Campaign.save(S);
    if (S.over === 'loss') return this.finish();
    this.afterBattle(B, won, owners, ev);
  },
  autoBattle() {
    const S = this.S, B = S.pending; if (!B) return; const owners = S.terr.map(t => t.owner), ev = this.battleEv(B), R = Campaign.autoResolve(S); S.seenN = S.logN; Campaign.save(S);
    if (S.over === 'loss') return this.finish();
    this.afterBattle(B, R.won, owners, ev, 'Auto-resolved at ' + Math.round(100 * R.p) + '%: ');
  },
  endDay() { const S = this.S; if (S.phase !== 'player' || S.draft || this.busy) return; this.coinsDone(); this.sel = -1; Campaign.endPlayerPhase(S); Campaign.save(S); this.busy = true; this.paint(); this.banner('NIGHT', true); this.setSky(0, () => this.continueEnemy()); },
  continueEnemy() {
    const S = this.S, owners = S.terr.map(t => t.owner), n0 = (S.ev || []).length, r = Campaign.enemyStep(S), evs = (S.ev || []).slice(n0); Campaign.save(S);
    /* v70 (Logan: the new total showed, went away, then the coins flew in and added it back): when the night ends your turn has
       already begun and its supplies are in your store - hold them back from the panels now, not only when the day comes */
    if (r.type === 'done' && !S.over && S.phase === 'player') this.coinHold = S.factions[0].paid | 0;
    this.busy = true; this.paint();
    this.play(evs, owners, () => { this.busy = false; if (S.over) return this.finish(); if (r.type === 'defend') return this.sheetDefend(); S.seenN = S.logN; Campaign.save(S); this.sel = -1; this.paint(); this.dawn(); });
  },
  // v54 (Logan): winning gets a real finale - a wave rolls out from your capital, every territory pops up, flashes gold and turns your
  // colour, ring after ring; then the camera pulls back over the whole map, fireworks burst over it and THE MAP IS YOURS comes up.
  // prev = owners to start the wave from (the board just before the final battle, its tile already yours). Tap to skip.
  finish(prev) {
    const S = this.S; if (S.over === 'win' && CampScene.scene && !this.vic) return this.victory(prev || S.terr.map(t => t.owner)); this.campEnd();
  },
  victory(prev) {
    const S = this.S, me = S.factions[0], cap = S.terr.find(t => t.cap === 0) || S.terr.find(t => t.owner === 0) || S.terr[0], hop = { [cap.id]: 0 }, q = [cap.id]; Campaign.clear();
    for (let h = 0; h < q.length; h++) for (const j of S.terr[q[h]].adj) if (hop[j] == null) { hop[j] = hop[q[h]] + 1; q.push(j); }
    const lv = []; for (const t of S.terr) { const k = hop[t.id] == null ? 0 : hop[t.id]; (lv[k] = lv[k] || []).push(t.id); }
    this.closeSheet(); this.sel = -1; this.busy = true; this.coinsDone();
    const fast = App.params.has('fast'); this.vic = { t: 0, lv: lv.filter(Boolean), i: 0, owners: prev.slice(), fw: [], fwT: 0, step: fast ? 0.03 : 0.17, tail: fast ? 1.2 : 4.3, col: me.col };
    this.$('c-panel').innerHTML = '<div class="p-info"><div class="p-name">Victory<span style="color:' + me.col + '">' + me.name + ' team</span></div><div class="p-row">Every rival has surrendered. Tap the map to skip.</div></div>';
    this.$('c-side').classList.add('hidden'); CampScene.resetView(); this.viewChanged();
  },
  vicTick(dt) {
    const V = this.vic, S = this.S; V.t += dt; const tw = 0.45 + V.lv.length * V.step;
    while (V.i < V.lv.length && V.t >= 0.45 + V.i * V.step) { for (const id of V.lv[V.i]) { V.owners[id] = 0; CampScene.pop(id); CampScene.flash(id); } V.i++; }
    if (V.t >= tw && !V.ban) { V.ban = true; const el = this.$('c-vic'); el.classList.remove('hidden'); }
    if (V.t >= tw - 0.3 && V.t < tw + 3.4) { V.fwT -= dt; if (V.fwT <= 0) { V.fwT = 0.22 + Math.random() * 0.22; const t = S.terr[(Math.random() * S.terr.length) | 0], T = CampScene.tiles[t.id], p = CampScene.px(t.x, t.y, T.h + 9 + Math.random() * 8), cols = [V.col, '#ffd23f', '#ffffff', '#ffe9a6'];
      for (let k = 0; k < 44; k++) { const a = Math.random() * Math.PI * 2, s = 70 + Math.random() * 130; V.fw.push({ x: p[0], y: p[1], vx: Math.cos(a) * s, vy: Math.sin(a) * s - 30, life: 1.1 + Math.random() * 0.6, age: 0, col: cols[k % cols.length] }); } } }
    for (const f of V.fw) { f.age += dt; f.vy += 110 * dt; f.vx *= 0.985; f.vy *= 0.985; f.x += f.vx * dt; f.y += f.vy * dt; } V.fw = V.fw.filter(f => f.age < f.life);
    this.draw(); if (V.t >= tw + V.tail) this.campEnd();
  },
  campEnd() {
    const V = this.vic; if (V && V.ended) return; if (V) { V.ended = true; this.$('c-vic').classList.add('hidden'); this.$('c-side').classList.remove('hidden'); this.busy = false; }
    const S = this.S, st = S.stats, win = S.over === 'win'; Campaign.clear();
    this.$('ce-body').innerHTML = '<div class="res ' + (win ? 'win' : 'loss') + '">' + (win ? 'THE MAP IS YOURS' : 'CAMPAIGN LOST') + '</div><div class="sub" style="font-size:14px">' + (win ? 'Every rival has surrendered.' : 'Your capital has fallen.') + '</div>' +
      '<div class="row"><b>Campaign</b> ' + Campaign.mode(S).name + ', ' + DIFFS[S.diff].name + '</div><div class="row"><b>Days</b> ' + S.day + '</div><div class="row"><b>Battles</b> ' + st.battles + ' (' + st.wins + ' won' + (st.auto ? ', ' + st.auto + ' auto-resolved' : '') + ')</div><div class="row"><b>Attacks / defenses</b> ' + st.attacks + ' / ' + st.defences + '</div>';
    App.show('campend'); this.vic = null;
  },
};

// ==== 09c_campscene.js ====
// ===== campaign board (v34): a low-poly 3D war table - chunky land tiles on a sea, toy buildings, team colours.
// Drawn with the battle renderer's WebGL canvas, only when something changes (no idle animation = no battery cost). =====
const CampScene = {
  S: null, scene: null, cam: null, tiles: [], dirty: false, moving: false, M: null, view: { z: 1, x: 0, y: 0 }, base: null, sky: 1,
  mat(col, o) { const k = col + (o ? JSON.stringify(o) : ''); let m = this.M.get(k); if (!m) { m = new THREE.MeshLambertMaterial(Object.assign({ color: col, flatShading: true }, o || {})); this.M.set(k, m); } return m; },
  dispose() { if (!this.scene) return; this.scene.traverse(o => { if (o.geometry) o.geometry.dispose(); if (o.material) for (const m of (Array.isArray(o.material) ? o.material : [o.material])) m.dispose(); }); this.scene = null; this.tiles = []; this.S = null; },
  shape(poly, cx, cy, inset, grow) {
    const s = new THREE.Shape();
    poly.forEach((p, i) => { let x = p[0], y = p[1]; const dx = cx - x, dy = cy - y, d = Math.hypot(dx, dy) || 1; if (inset) { x += dx / d * inset; y += dy / d * inset; } if (grow) { x = cx + (x - cx) * grow; y = cy + (y - cy) * grow; }
      const X = x - CAMP.W / 2, Y = -(y - CAMP.H / 2); if (i) s.lineTo(X, Y); else s.moveTo(X, Y); });
    s.closePath(); return s;
  },
  add(g, geo, col, x, y, z, o) { const m = new THREE.Mesh(geo, typeof col === 'number' || typeof col === 'string' ? this.mat(col) : col); m.position.set(x, y, z); m.castShadow = true; m.receiveShadow = true; if (o && o.ry) m.rotation.y = o.ry; if (o && o.rx) m.rotation.x = o.rx; if (o && o.s) m.scale.set(o.s[0], o.s[1], o.s[2]); g.add(m); return m; },
  build(S) {
    this.dispose(); this.S = S; this.M = new Map(); this.selKey = null; this.selRib = []; this.regRib = null; this.selM = null; this.capM = null; this.arrowM = null; this.arrowO = null; this.crownK = null; const sc = this.scene = new THREE.Scene(), W2 = CAMP.W / 2, H2 = CAMP.H / 2;
    sc.background = new THREE.Color(0x0e1c28); sc.fog = new THREE.Fog(0x0e1c28, 300, 620);
    const hemi = this.hemi = new THREE.HemisphereLight(0xfff6e0, 0x35506a, 1.75); sc.add(hemi);
    const sun = this.sun = new THREE.DirectionalLight(0xfff0d0, 2.3); sun.position.set(-70, 130, 60); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048);
    const sh = sun.shadow.camera; sh.left = -95; sh.right = 95; sh.top = 125; sh.bottom = -125; sh.near = 10; sh.far = 420; sun.shadow.bias = -0.0008; sun.shadow.normalBias = 0.06; sc.add(sun); sc.add(sun.target);
    const sea = this.sea = new THREE.Mesh(new THREE.PlaneGeometry(1400, 1400), new THREE.MeshLambertMaterial({ color: 0x235a7c })); sea.rotation.x = -Math.PI / 2; sea.receiveShadow = true; sc.add(sea);
    this.cam = new THREE.PerspectiveCamera(26, 1, 20, 1200); this.base = null; this.view = { z: 1, x: 0, y: 0 };
    const box = new THREE.BoxGeometry(1, 1, 1), cyl = new THREE.CylinderGeometry(1, 1, 1, 10), cone = new THREE.ConeGeometry(1, 1, 7), pyr = new THREE.ConeGeometry(1, 1, 4); pyr.rotateY(Math.PI / 4);
    this.geo = { box: box, cyl: cyl, cone: cone, pyr: pyr };
    const VP = this.coast(S);
    for (const t of S.terr) {
      const r = mulberry32((S.seed ^ (t.id * 2654435761)) >>> 0), h = 1.5 + r() * 1.7, G = new THREE.Group(), vp = VP[t.id].pts; G.position.y = 0.6;
      // shallows + dark base (the gaps between tiles read as borders), then the bevelled tile itself
      const shal = new THREE.Mesh(new THREE.ShapeGeometry(this.shape(vp, t.x, t.y, 0, 1.13)), this.mat(0x3f8fb0)); shal.rotation.x = -Math.PI / 2; shal.position.y = 0.06; shal.receiveShadow = true; sc.add(shal);
      const bg = new THREE.ExtrudeGeometry(this.shape(vp, t.x, t.y, 0, 1.01), { depth: 0.6, bevelEnabled: false }); bg.rotateX(-Math.PI / 2); const base = new THREE.Mesh(bg, this.mat(0x2a2f25)); base.receiveShadow = true; sc.add(base);
      const tg = new THREE.ExtrudeGeometry(this.shape(vp, t.x, t.y, 0.75), { depth: h, bevelEnabled: true, bevelSize: 0.5, bevelThickness: 0.5, bevelSegments: 1, steps: 1 }); tg.rotateX(-Math.PI / 2);
      const top = new THREE.MeshLambertMaterial({ color: 0xffffff, flatShading: true }), side = new THREE.MeshLambertMaterial({ color: 0xffffff, flatShading: true });
      const mesh = new THREE.Mesh(tg, [top, side]); mesh.castShadow = true; mesh.receiveShadow = true; G.add(mesh);
      const P = new THREE.Group(), topY = h + 0.5; P.position.set(t.x - W2, topY, t.y - H2); P.scale.setScalar(1.9); G.add(P);
      const T = { t: t, G: G, top: top, side: side, P: P, h: topY, flags: [], lift: 0, r: r, vp: vp, vpT: VP[t.id].tag };
      let inr = 99; for (let i = 0; i < t.poly.length; i++) { const a = t.poly[i], b = t.poly[(i + 1) % t.poly.length], L = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1; inr = Math.min(inr, Math.abs((b[0] - a[0]) * (a[1] - t.y) - (a[0] - t.x) * (b[1] - a[1])) / L); }
      T.inr = inr; this.props(T, S); this.walls(T); this.numDecal(T);
      // attack marker (ring on the ground + arrow above) and selection ring
      const ring = new THREE.Mesh(new THREE.TorusGeometry(Math.min(3.0, inr * 0.42), 0.2, 6, 28), new THREE.MeshBasicMaterial({ color: 0xffffff })); ring.rotation.x = Math.PI / 2; ring.position.y = 0.2; P.add(ring);
      // v45: a big attack arrow (head + shaft, dark outline) that bobs; a gold crown floats over capitals
      // v48: the attack arrow is a flat, camera-facing sprite (a 3D cone read badly from the tilted camera) - bold red, dark outline
      const arrow = new THREE.Sprite(this.arrowMat()); arrow.scale.set(4.6, 5.6, 1); arrow.center.set(0.5, 0); arrow.renderOrder = 12;
      arrow.position.y = 6.4; P.add(arrow);
      if (T.castle) { const cr = this.crown(); cr.position.set(0, 8.4, -1); cr.visible = false; P.add(cr); T.crown = cr; }
      T.ring = ring; T.arrow = arrow; sc.add(G); this.tiles[t.id] = T;
    }
    this.bnd = []; for (const T of this.tiles) if (T) for (const p of T.vp) this.bnd.push(p);   // v58: what the whole-board view must show
    this.seaRoutes(S);
    this.built = false; this.sync(S, -1); this.built = true; this.setSky(this.sky); for (const T of this.tiles) this.wallSet(T);
  },
  // v58 (Logan: the board's outer edge doesn't need to be a perfect rectangle - looks only): the shape every tile is DRAWN with. Rim
  // edges (on the board's rectangle) are cut into ~2-long pieces and pushed out or in by a smooth seeded wave of the place on the rim -
  // so two tiles that meet at the rim move their shared corner alike - and the board's corners are rounded. Lake and bay shores get a
  // gentle bulge per edge (ends fixed). Neighbours, roads, battles and the rules still use t.poly. Returns per tile { pts, tag }:
  // tag = rim side 0-3 (top, right, bottom, left) for rim points, -2 for shore points, -1 for the rest
  coast(S) {
    const W = CAMP.W, H = CAMP.H, Pm = 2 * (W + H), E = 0.01, Rc = 12, rr = mulberry32((S.seed ^ 0x2c1b3c6d) >>> 0), ph = [rr(), rr(), rr()].map(v => v * Math.PI * 2);
    const on = (p, s) => s === 0 ? p[1] < E : s === 1 ? p[0] > W - E : s === 2 ? p[1] > H - E : p[0] < E, side = p => { for (let s = 0; s < 4; s++) if (on(p, s)) return s; return -1; };
    const per = p => p[1] < E ? p[0] : p[0] > W - E ? W + p[1] : p[1] > H - E ? W + H + (W - p[0]) : 2 * W + H + (H - p[1]);
    const wave = s => { const u = 2 * Math.PI * s / Pm; return clamp(0.5 + 2.4 * Math.sin(7 * u + ph[0]) + 1.4 * Math.sin(16 * u + ph[1]) + 0.7 * Math.sin(33 * u + ph[2]), -2.2, 4.5); };
    const move = p => { const s = side(p); if (s < 0) return p; let x = p[0], y = p[1], nx = [0, 1, 0, -1][s], ny = [-1, 0, 1, 0][s];
      const cx = x < Rc ? Rc : x > W - Rc ? W - Rc : null, cy = y < Rc ? Rc : y > H - Rc ? H - Rc : null;
      if (cx != null && cy != null) { const dx = x - cx, dy = y - cy, L = Math.hypot(dx, dy) || 1; nx = dx / L; ny = dy / L; x = cx + nx * Rc; y = cy + ny * Rc; }
      const d = wave(per(p)); return [x + nx * d, y + ny * d]; };
    const near = (p, q) => Math.hypot(p[0] - q[0], p[1] - q[1]) < 0.06, water = S.water || [], T = S.terr;
    const shared = (t, a, b) => T.some(o => o !== t && o.poly.some(p => near(p, a)) && o.poly.some(p => near(p, b)));
    const shore = (a, b) => water.some(P => P.some(p => near(p, a)) && P.some(p => near(p, b)));
    const out = [];
    for (const t of T) { const P = t.poly, pts = [], tag = [];
      for (let i = 0; i < P.length; i++) { const a = P[i], b = P[(i + 1) % P.length], L = Math.hypot(b[0] - a[0], b[1] - a[1]); pts.push(move(a)); tag.push(side(a));
        const s = [0, 1, 2, 3].find(k => on(a, k) && on(b, k));
        if (s != null) { const n = Math.ceil(L / 2); for (let k = 1; k < n; k++) { pts.push(move([a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n])); tag.push(s); } }
        else if (L > 2 && !shared(t, a, b) && shore(a, b)) { const A = move(a), B = move(b), n = Math.max(2, Math.ceil(L / 2.2)), mx = (a[0] + b[0]) / 2, my = (a[1] + b[1]) / 2, h = Math.sin(mx * 12.9898 + my * 78.233) * 43758.5453, w = (h - Math.floor(h)) * 1.5 - 0.5;
          let nx = -(b[1] - a[1]) / L, ny = (b[0] - a[0]) / L; if (nx * (mx - t.x) + ny * (my - t.y) < 0) { nx = -nx; ny = -ny; } const amp = Math.min(2.0, 0.15 * L) * w;
          for (let k = 1; k < n; k++) { const f = k / n, bulge = amp * Math.sin(Math.PI * f); pts.push([A[0] + (B[0] - A[0]) * f + nx * bulge, A[1] + (B[1] - A[1]) * f + ny * bulge]); tag.push(-2); } } }
      out[t.id] = { pts: pts, tag: tag }; }
    return out;
  },
  // v54 (Logan): sea routes as part of the toy board - a wooden pier on the facing coast of each of the two territories, a dashed
  // track across the water from pier to pier (bowed round any land in the way), and a little sailboat bobbing halfway. The track
  // turns gold while either end is selected. (v48 drew a 2D dashed line from tile centre to tile centre with an anchor icon.)
  // v58: each end gets a proper dock - a long plank pier on a dark underlay (reads against the sea from the whole-board view), posts, a
  // crate stack and a lantern at the tip, and a little boathouse with a slate roof on the shore. Piers sit on the stretch
  // of rim coast both territories share (the route runs round the outside of the board); routes saved before v58 that cross a lake
  // use any shore. The track is a curve between the pier tips, bowed outward until it clears every tile.
  // v63: a route across one lake or bay (S.seaW >= 0) gets piers on its two shores facing each other, shorter piers, a gently bowed
  // track over open water and a smaller boat; every boat sails from pier to pier (boatAt).
  seaRoutes(S) {
    this.routes = []; const W2 = CAMP.W / 2, H2 = CAMP.H / 2, G = this.geo, deck = this.mat(0xcf9f62), under = this.mat(0x2a1c10), post = this.mat(0x5b4028), crate = this.mat(0xa77b45);
    const inP = (x, y, P) => { let k = false; for (let i = 0, j = P.length - 1; i < P.length; j = i++) if ((P[i][1] > y) !== (P[j][1] > y) && x < (P[j][0] - P[i][0]) * (y - P[i][1]) / (P[j][1] - P[i][1]) + P[i][0]) k = !k; return k; };
    const grow = (T, k) => T.vp.map(p => [T.t.x + (p[0] - T.t.x) * k, T.t.y + (p[1] - T.t.y) * k]);
    const polys = this.tiles.filter(Boolean).map(T => grow(T, 1.1));
    // candidate pier roots: rim points on a side both share, else any shore / rim point, else every point of the drawn shape
    const cands = (T, sides) => { let c = T.vp.filter((p, i) => sides.includes(T.vpT[i])); if (!c.length) c = T.vp.filter((p, i) => T.vpT[i] !== -1); return c.length ? c : T.vp; };
    const segD = (p, a, b) => { const dx = b[0] - a[0], dy = b[1] - a[1], L2 = dx * dx + dy * dy || 1, f = clamp(((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2, 0, 1); return Math.hypot(p[0] - a[0] - dx * f, p[1] - a[1] - dy * f); };
    const edgeD = (p, P) => { let d = 1e9; for (let i = 0; i < P.length; i++) d = Math.min(d, segD(p, P[i], P[(i + 1) % P.length])); return d; };
    const tip = (p, d, k) => [p[0] + d[0] * k, p[1] + d[1] * k];
    (S.sea || []).forEach((pr, ri) => {
      const TA = this.tiles[pr[0]], TB = this.tiles[pr[1]]; if (!TA || !TB) return; const A = TA.t, B = TB.t;
      const WP = S.seaW && S.seaW[ri] >= 0 && S.water ? S.water[S.seaW[ri]] : null; let a0, a1, b0, b1, da, db, pts = null, lake = false;
      if (WP) {   // v63: straight across one lake or bay - piers on the two shores facing each other, a gently bowed track over open water
        const others = this.tiles.filter(T => T && T !== TA && T !== TB).map(T => grow(T, 1.05)), sA = TA.vp.filter(p => edgeD(p, WP) < 2.4), sB = TB.vp.filter(p => edgeD(p, WP) < 2.4); let best = null;
        for (const p of sA) for (const q of sB) { const d = Math.hypot(p[0] - q[0], p[1] - q[1]); if (best && d >= best.d) continue; let hit = false;
          for (let k = 1; k < 12 && !hit; k++) { const x = p[0] + (q[0] - p[0]) * k / 12, y = p[1] + (q[1] - p[1]) * k / 12; hit = others.some(P => inP(x, y, P)); }
          if (!hit && inP((p[0] + q[0]) / 2, (p[1] + q[1]) / 2, WP)) best = { d: d, p: p, q: q }; }
        if (best) { lake = true; const L = best.d || 1, u = [(best.q[0] - best.p[0]) / L, (best.q[1] - best.p[1]) / L], k = clamp(0.18 * L, 2, 6.2), bz = (c, q) => [(1 - q) * (1 - q) * a1[0] + 2 * q * (1 - q) * c[0] + q * q * b1[0], (1 - q) * (1 - q) * a1[1] + 2 * q * (1 - q) * c[1] + q * q * b1[1]];
          da = u; db = [-u[0], -u[1]]; a0 = tip(best.p, da, 0.4); a1 = tip(best.p, da, k); b0 = tip(best.q, db, 0.4); b1 = tip(best.q, db, k);
          const m = [(a1[0] + b1[0]) / 2, (a1[1] + b1[1]) / 2], n = [-u[1], u[0]]; let cp = m;
          for (const s of [0.14, -0.14, 0.07, -0.07]) { const c = [m[0] + n[0] * s * L, m[1] + n[1] * s * L]; let ok = true; for (let j = 1; j < 20 && ok; j++) { const x = bz(c, j / 20); ok = inP(x[0], x[1], WP) && edgeD(x, WP) > 1.2 && !others.some(P => inP(x[0], x[1], P)); } if (ok) { cp = c; break; } }
          pts = []; for (let j = 0; j <= 40; j++) pts.push(bz(cp, j / 40)); } }
      if (!lake) {   // round the outside (v58), or a lake route saved before v63
      const common = [0, 1, 2, 3].filter(s => TA.vpT.includes(s) && TB.vpT.includes(s)); let best = null;
      for (const p of cands(TA, common)) for (const q of cands(TB, common)) { const d = Math.hypot(p[0] - q[0], p[1] - q[1]); if (!best || d < best.d) best = { d: d, p: p, q: q }; }
      // pier direction: straight out from the rim (or away from the tile's centre on a shore)
      const dir = (T, p) => { const s = common.find(k => T.vp.some((v, i) => T.vpT[i] === k && v === p)); if (s != null) return [[0, 1, 0, -1][s], [-1, 0, 1, 0][s]]; const dx = p[0] - T.t.x, dy = p[1] - T.t.y, L = Math.hypot(dx, dy) || 1; return [dx / L, dy / L]; };
      da = dir(TA, best.p); db = dir(TB, best.q); a0 = tip(best.p, da, 0.4); b0 = tip(best.q, db, 0.4); a1 = tip(best.p, da, 6.2); b1 = tip(best.q, db, 6.2);
      const mx = (a1[0] + b1[0]) / 2, my = (a1[1] + b1[1]) / 2, ux = -(b1[1] - a1[1]), uy = b1[0] - a1[0], uL = Math.hypot(ux, uy) || 1;
      const away = ((mx - W2) * ux + (my - H2) * uy) >= 0 ? 1 : -1, at = (cp, q) => [(1 - q) * (1 - q) * a1[0] + 2 * q * (1 - q) * cp[0] + q * q * b1[0], (1 - q) * (1 - q) * a1[1] + 2 * q * (1 - q) * cp[1] + q * q * b1[1]];
      const sA = common.find(k => TA.vp.some((v, i) => TA.vpT[i] === k && v === best.p));
      if (sA != null) {   // along one side: hug the coast - 3.2 outside the furthest land near each point, eased, then smoothed
        const n = [[0, -1], [1, 0], [0, 1], [-1, 0]][sA], tv = [-n[1], n[0]], dot = (p, v) => p[0] * v[0] + p[1] * v[1], uA = dot(a1, tv), uB = dot(b1, tv), all = [];
        for (const T of this.tiles) if (T) for (const p of T.vp) all.push(p);
        const N = Math.max(8, Math.ceil(Math.abs(uB - uA) / 1.5)), ws = [];
        for (let k = 0; k <= N; k++) { const u = uA + (uB - uA) * k / N; let w = -1e9; for (const p of all) if (Math.abs(dot(p, tv) - u) < 4) w = Math.max(w, dot(p, n)); ws.push(w); }
        const wm = ws.map((w, i) => Math.max(...ws.slice(Math.max(0, i - 3), i + 4))), wa = wm.map((w, i) => { const q = wm.slice(Math.max(0, i - 2), i + 3); return q.reduce((x, y) => x + y, 0) / q.length; });
        pts = [a1]; for (let k = 1; k < N; k++) { const u = uA + (uB - uA) * k / N; if (Math.abs(u - uA) < 3 || Math.abs(u - uB) < 3) continue; const w = wa[k] + 2.7; pts.push([tv[0] * u + n[0] * w, tv[1] * u + n[1] * w]); } pts.push(b1);
        for (let it = 0; it < 3; it++) { const q = [pts[0]]; for (let i = 0; i < pts.length - 1; i++) { const p0 = pts[i], p1 = pts[i + 1]; q.push([0.75 * p0[0] + 0.25 * p1[0], 0.75 * p0[1] + 0.25 * p1[1]], [0.25 * p0[0] + 0.75 * p1[0], 0.25 * p0[1] + 0.75 * p1[1]]); } q.push(pts[pts.length - 1]); pts = q; } }
      else {   // across a lake (routes saved before v58): a curve bowed sideways until it clears every tile
        let cp = [mx, my];
        search: for (let s = 0; s <= 90; s += 3) for (const sg of [away, -away]) { const c = [mx + ux / uL * s * sg, my + uy / uL * s * sg]; let hit = false;
          for (let k = 1; k < 40 && !hit; k++) { const p = at(c, k / 40); hit = polys.some(P => inP(p[0], p[1], P)); } if (!hit) { cp = c; break search; } if (!s) break; }
        pts = []; for (let k = 0; k <= 160; k++) pts.push(at(cp, k / 160)); } }
      for (const p of pts) this.bnd.push(p);
      const g = new THREE.Group(), dashM = new THREE.MeshBasicMaterial({ color: 0xfff3cf }), edgeM = this.seaEdgeM = this.seaEdgeM || new THREE.MeshBasicMaterial({ color: 0x0b2233 }); this.scene.add(g);
      // dashes every 3.2 units along the track, flat on the water
      let acc = 0, next = 0.6;
      for (let k = 1; k < pts.length; k++) { const p = pts[k - 1], q = pts[k], L = Math.hypot(q[0] - p[0], q[1] - p[1]); while (acc + L >= next) { const f = (next - acc) / L, x = p[0] + (q[0] - p[0]) * f, y = p[1] + (q[1] - p[1]) * f;
          const ry = -Math.atan2(q[1] - p[1], q[0] - p[0]), e = new THREE.Mesh(G.box, edgeM); e.scale.set(2.3, 0.1, 1.15); e.position.set(x - W2, 0.16, y - H2); e.rotation.y = ry; g.add(e);
          const m = new THREE.Mesh(G.box, dashM); m.scale.set(1.9, 0.12, 0.72); m.position.set(x - W2, 0.24, y - H2); m.rotation.y = ry; g.add(m); next += 3.2; } acc += L; }
      // the docks
      for (const [T, c0, c1, d] of [[TA, a0, a1, da], [TB, b0, b1, db]]) {
        const L = Math.hypot(c1[0] - c0[0], c1[1] - c0[1]) + 0.8, ang = -Math.atan2(d[1], d[0]), cx = (c0[0] + c1[0]) / 2, cy = (c0[1] + c1[1]) / 2, sx = -d[1], sy = d[0];
        const box = (m, l, h, w, x, y, z) => { const q = new THREE.Mesh(G.box, m); q.scale.set(l, h, w); q.position.set(x - W2, y, z - H2); q.rotation.y = ang; q.castShadow = true; q.receiveShadow = true; g.add(q); return q; };
        box(under, L + 0.6, 0.24, 3.3, cx, 0.72, cy); box(deck, L, 0.3, 2.7, cx, 0.95, cy);
        for (let i = 0; i <= 2; i++) { const f = 0.12 + 0.38 * i, x = c0[0] + (c1[0] - c0[0]) * f, y = c0[1] + (c1[1] - c0[1]) * f; for (const s of [-1.25, 1.25]) { const m = new THREE.Mesh(G.cyl, post); m.scale.set(0.2, 1.3, 0.2); m.position.set(x + sx * s - W2, 0.5, y + sy * s - H2); g.add(m); } }
        const tx = c1[0] - d[0] * 0.9, ty = c1[1] - d[1] * 0.9; box(crate, 0.95, 0.95, 0.95, tx + sx * 0.6, 1.58, ty + sy * 0.6); box(crate, 0.8, 0.8, 0.8, tx + sx * 0.6 - d[0] * 1.1, 1.5, ty + sy * 0.6 - d[1] * 1.1);
        const lp = new THREE.Mesh(G.cyl, post); lp.scale.set(0.13, 2.6, 0.13); lp.position.set(tx - sx * 0.8 - W2, 2.4, ty - sy * 0.8 - H2); g.add(lp);
        const bulb = new THREE.Mesh(G.box, this.mat(0xffd76a, { emissive: 0x8a5a00 })); bulb.scale.set(0.5, 0.55, 0.5); bulb.position.set(tx - sx * 0.8 - W2, 3.85, ty - sy * 0.8 - H2); g.add(bulb);
        // boathouse on the shore, set back inside the walls, door to the water, roof in the owner's color (recolored with the flags)
        const hx = c0[0] - d[0] * 3.9, hy = c0[1] - d[1] * 3.9, hg = new THREE.Group(); hg.position.set(hx - W2, T.h, hy - H2); hg.rotation.y = ang; T.G.add(hg);
        const hb = new THREE.Mesh(G.box, this.mat(0xeadfc4)); hb.scale.set(2.3, 1.5, 2.6); hb.position.y = 0.75; hb.castShadow = true; hg.add(hb);
        const door = new THREE.Mesh(G.box, this.mat(0x3a2a1a)); door.scale.set(0.08, 1.0, 1.1); door.position.set(1.16, 0.5, 0); hg.add(door);
        const roof = new THREE.Mesh(G.pyr, this.mat(0x46596b)); roof.scale.set(1.95, 1.15, 2.1); roof.position.y = 2.05; roof.castShadow = true; hg.add(roof); }   // slate: an owner-colored roof vanished on its own tile
      // v63: the boat sails from pier to pier and back (boatAt); a smaller one on a lake
      const cum = [0]; for (let k = 1; k < pts.length; k++) cum.push(cum[k - 1] + Math.hypot(pts[k][0] - pts[k - 1][0], pts[k][1] - pts[k - 1][1]));
      const len = cum[cum.length - 1], bsc = lake ? 1.15 : 1.9, boat = this.boat(bsc), s0 = Math.min(0.6 + 2.3 * bsc, len * 0.35); g.add(boat);
      const R = { a: A.id, b: B.id, g: g, dashM: dashM, boat: boat, ph: A.id * 1.7, piers: [a0, b0], pts: pts, cum: cum, len: len, s0: s0, leg: clamp((len - 2 * s0) / 4.5, 3, 16), dwell: 1.8, lake: lake };
      this.boatAt(R, 0); this.routes.push(R);
    });
  },
  // v63 (Logan: the boat looked odd parked in one spot): it sails from pier to pier and back - eases out, glides, eases in, then turns
  // round beside the pier. One cycle: wait at a, sail to b, wait at b, sail back. Bow on +x, so heading h gives rotation.y = -h
  boatAt(R, now) {
    const P = R.pts, C = R.cum, run = Math.max(0, R.len - 2 * R.s0), D = R.dwell, L = R.leg, cyc = 2 * (L + D), t = ((now + R.ph * 2.3) % cyc + cyc) % cyc, ease = x => x * x * (3 - 2 * x);
    const at = d => { let lo = 0, hi = C.length - 1; while (hi - lo > 1) { const m = (lo + hi) >> 1; if (C[m] <= d) lo = m; else hi = m; } const f = clamp((d - C[lo]) / ((C[hi] - C[lo]) || 1), 0, 1); return { x: P[lo][0] + (P[hi][0] - P[lo][0]) * f, y: P[lo][1] + (P[hi][1] - P[lo][1]) * f, h: Math.atan2(P[hi][1] - P[lo][1], P[hi][0] - P[lo][0]) }; };
    let d, h;
    if (t < D) { d = R.s0; h = at(d).h + Math.PI * (1 - ease(t / D)); }   // at a, turning from facing a to facing b
    else if (t < D + L) { d = R.s0 + run * ease((t - D) / L); h = at(d).h; }
    else if (t < 2 * D + L) { d = R.len - R.s0; h = at(d).h + Math.PI * ease((t - D - L) / D); }
    else { d = R.len - R.s0 - run * ease((t - 2 * D - L) / L); h = at(d).h + Math.PI; }
    const q = at(d), b = R.boat; b.position.set(q.x - CAMP.W / 2, 0.25 + Math.sin(now * 1.6 + R.ph) * 0.12, q.y - CAMP.H / 2); b.rotation.x = Math.sin(now * 1.3 + R.ph) * 0.05; b.rotation.y = -h;
  },
  boat(sc) {
    const g = new THREE.Group(), G = this.geo, hull = this.mat(0xe9e1cf), trim = this.mat(0x9b3b2e), add = (geo, m, sx, sy, sz, x, y, z) => { const q = new THREE.Mesh(geo, m); q.scale.set(sx, sy, sz); q.position.set(x, y, z); q.castShadow = true; g.add(q); return q; };
    // v58 (Logan: the boat flashed red and white): the red band's top sat exactly on the hull's top (both 0.70) and the two fought for
    // the same pixels as the boat bobbed - the band now runs lower down the sides, clear of the deck
    add(G.box, hull, 2.6, 0.7, 1.2, 0, 0.35, 0); add(G.box, trim, 2.64, 0.16, 1.24, 0, 0.5, 0);
    const bow = add(G.cone, hull, 0.6, 1.1, 0.6, 1.75, 0.35, 0); bow.rotation.z = -Math.PI / 2; bow.scale.set(0.62, 1.0, 0.62);
    add(G.cyl, this.mat(0x6b4a2a), 0.08, 3.0, 0.08, 0.1, 2.0, 0);
    const sh = new THREE.Shape(); sh.moveTo(0, 0); sh.lineTo(1.7, 0); sh.lineTo(0, 2.4); sh.closePath();
    const sail = new THREE.Mesh(new THREE.ShapeGeometry(sh), new THREE.MeshBasicMaterial({ color: 0xfffaf0, side: THREE.DoubleSide })); sail.position.set(0.18, 0.95, 0); sail.castShadow = true; g.add(sail);
    g.scale.setScalar(sc || 1.9); return g;
  },
  // v57: towers (and their caps) grow with the wall; the crest (battlements) rides on top of it; the shield shows the level
  wallSet(T) { const h = T.wallH, on = h > 0.03, lv = T.wallLv | 0, k = clamp(h / (this.wallHeight(lv) || 1), 0, 1.4), tH = h + this.towerExtra(lv) * k;
    T.wall.visible = T.crest.visible = on; T.wall.scale.y = Math.max(0.01, h); T.crest.position.y = T.h + Math.max(0.01, h);
    T.tow.visible = T.towTop.visible = on && lv >= 2; T.tow.scale.y = Math.max(0.01, tH); T.towTop.position.y = T.h + tH; T.roofs.visible = lv >= 3;
    const B = T.badge; B.visible = on && lv > 0; B.position.y = T.h + Math.max(0.7, h * 0.55); if (lv > 0 && T.badgeLv !== lv) { B.material.map = this.badgeTex(lv); B.material.needsUpdate = true; T.badgeLv = lv; } },
  // v37 day and night: v = 1 is full day, 0 is night (moonlight). Only the lights, sky and sea change - the tiles keep their colours
  setSky(v) {
    this.sky = v; if (!this.scene) return; const L = (a, b) => a + (b - a) * v, C = (a, b) => new THREE.Color(a).lerp(new THREE.Color(b), v);
    this.hemi.intensity = L(0.62, 1.75); this.hemi.color.copy(C(0x8096c8, 0xfff6e0)); this.hemi.groundColor.copy(C(0x121a2a, 0x35506a));
    this.sun.intensity = L(0.55, 2.3); this.sun.color.copy(C(0xaec0ff, 0xfff0d0));
    this.scene.background.copy(C(0x03060b, 0x0e1c28)); this.scene.fog.color.copy(this.scene.background); this.sea.material.color.copy(C(0x0c2134, 0x235a7c)); this.dirty = true;
  },
  // ---------- v37 zoom and pan: view.z = zoom (1 = whole board), view.x / view.y = the board point in the middle (world units) ----------
  // v48 (Logan): pan until any edge of the board sits in the middle of the screen (plus a little margin), at any zoom
  clampView() { const v = this.view, mx = CAMP.W / 2 + 8, my = CAMP.H / 2 + 8; v.x = clamp(v.x, -mx, mx); v.y = clamp(v.y, -my, my); },
  zoomTo(z) { this.view.z = clamp(z, 1, 4); this.clampView(); this.applyView(); },
  // drag by (dx, dy) screen px: the board follows the finger
  panBy(dx, dy) {
    if (!this.base) return; const v = this.view, bx = v.x + CAMP.W / 2, by = v.y + CAMP.H / 2, a = this.px(bx, by, 0), b = this.px(bx + 10, by, 0), c = this.px(bx, by + 10, 0);
    const kx = 10 / ((b[0] - a[0]) || 1), ky = 10 / ((c[1] - a[1]) || 1); v.x -= dx * kx; v.y -= dy * ky; this.clampView(); this.applyView();
  },
  resetView() { this.view = { z: 1, x: 0, y: 0 }; this.applyView(); },
  applyView() {
    const B = this.base; if (!B) return; const cam = this.cam, p = 52 * DEG, v = this.view, d = B.d / v.z; cam.aspect = B.W / B.H; cam.clearViewOffset();
    cam.position.set(v.x, d * Math.sin(p), v.y + d * Math.cos(p)); cam.lookAt(v.x, 0, v.y); cam.setViewOffset(B.W, B.H, B.ox, B.oy, B.W, B.H); cam.updateProjectionMatrix(); cam.updateMatrixWorld(); this.dirty = true;
  },
  // toy buildings: capital keep, fortress bunker, depot drums, factory; trees on the rest; small bunkers for fort levels
  props(T, S) {
    const t = T.t, P = T.P, G = this.geo, r = T.r; let add = (geo, col, x, y, z, o) => this.add(P, geo, col, x, y, z, o); const flag = (x, z, big) => { const k = big ? 1.5 : 1; add(G.cyl, 0x3a3a3a, x, 1.9 * k, z, { s: [0.09, 3.8 * k, 0.09] }); const f = new THREE.Mesh(G.box, new THREE.MeshLambertMaterial({ color: 0xffffff })); f.scale.set(2.0 * k, 1.15 * k, 0.1); f.position.set(x + 1.0 * k, 3.15 * k, z); f.castShadow = true; P.add(f); T.flags.push(f.material); };
    const tree = (x, z, s) => { add(G.cyl, 0x6b4a2a, x, 0.35 * s, z, { s: [0.17 * s, 0.7 * s, 0.17 * s] }); add(G.cone, r() < 0.5 ? 0x3f7d3a : 0x4f9446, x, 1.55 * s, z, { s: [0.85 * s, 2.0 * s, 0.85 * s] }); };
    const cap = !t.special;   // any plain tile may be picked as a capital in the draft: the castle is built hidden and shown when it is
    if (cap) { const n0 = P.children.length; add(G.box, 0xdcd5c0, 0, 1.3, -1, { s: [3.2, 2.6, 3.2] }); for (const [sx, sz] of [[-1, -1], [1, -1], [1, 1], [-1, 1]]) add(G.box, 0xc9c1aa, sx * 1.7, 1.7, -1 + sz * 1.7, { s: [1.0, 3.4, 1.0] });
      const roof = new THREE.Mesh(G.pyr, new THREE.MeshLambertMaterial({ color: 0xffffff, flatShading: true })); roof.scale.set(2.3, 1.7, 2.3); roof.position.set(0, 3.45, -1); roof.castShadow = true; P.add(roof); T.flags.push(roof.material); flag(0, -1, true);
      T.hallCaps = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([sx, sz]) => add(G.cone, 0xe6b83c, sx * 1.7, 3.85, -1 + sz * 1.7, { s: [0.62, 0.9, 0.62] })); T.hallCaps.forEach(m => { m.visible = false; });
      const cg = new THREE.Group(); for (const ch of P.children.splice(n0)) cg.add(ch); P.add(cg); T.castle = cg;
      const rg = new THREE.Group(); for (const [x, z, w, h, d, ry] of [[-0.8, -1.2, 1.4, 0.7, 1.0, 0.3], [0.7, -0.6, 1.1, 0.5, 0.9, -0.5], [0.2, -1.9, 0.9, 1.1, 0.8, 0.9], [-1.6, -0.2, 0.7, 0.4, 0.7, 0.2], [1.5, -1.8, 0.8, 0.9, 0.6, -0.2]]) { const m = new THREE.Mesh(G.box, this.mat(0x8e8676)); m.scale.set(w, h, d); m.position.set(x, h / 2, z); m.rotation.y = ry; m.castShadow = true; rg.add(m); }
      rg.visible = false; P.add(rg); T.rubble = rg; }   // v40: a razed capital leaves rubble
    else if (t.special === 'fort') { add(G.box, 0x8f928a, 0, 0.8, -1, { s: [4.4, 1.6, 3.2] }); add(G.box, 0x74776f, 0, 1.8, -1, { s: [4.8, 0.45, 3.6] }); for (const x of [-1.3, 0, 1.3]) add(G.box, 0x23241f, x, 0.95, 0.62, { s: [0.7, 0.35, 0.1] }); flag(-1.9, -2.2); }
    else if (t.special === 'depot') { add(G.cyl, 0xb8442f, -1.1, 0.8, -1, { s: [0.75, 1.6, 0.75] }); add(G.cyl, 0xe2dfd2, 0.5, 0.8, -1.5, { s: [0.75, 1.6, 0.75] }); add(G.cyl, 0x3d6b8a, 0.2, 0.8, 0.1, { s: [0.75, 1.6, 0.75] }); add(G.box, 0xa07a45, 1.8, 0.6, -0.2, { s: [1.2, 1.2, 1.2], ry: 0.4 }); flag(-2.2, -2.2); }
    else if (t.special === 'factory') { add(G.box, 0xb9785a, 0, 1.0, -1, { s: [4.2, 2.0, 2.8] }); for (const x of [-1.05, 1.05]) add(G.pyr, 0x6d7278, x, 2.45, -1, { s: [1.5, 0.9, 2.0] }); add(G.cyl, 0x7a5a4a, 1.7, 2.6, -2.0, { s: [0.36, 3.6, 0.36] }); add(G.cyl, 0x2a2a2a, 1.7, 4.5, -2.0, { s: [0.44, 0.3, 0.44] }); flag(-2.4, -2.2); }
    const tg = new THREE.Group(); P.add(tg); if (cap) T.trees = tg; const padd = add; add = (geo, col, x, y, z, o) => this.add(tg, geo, col, x, y, z, o);
    const n = t.special ? 2 : 3 + ((r() * 3) | 0), R = Math.max(1.6, T.inr * 0.33);
    for (let i = 0; i < n; i++) { const a = Math.PI + (r() - 0.5) * 2.4 + (i % 2 ? 0.9 : -0.9), d = R * (0.75 + r() * 0.3), x = Math.cos(a) * d * 1.1, z = Math.sin(a) * d * 0.55 - (t.special ? 0.6 : 0); if (!t.special || Math.abs(x) > 3.3) tree(x, z - 1.2, 0.8 + r() * 0.5); }
    if (!t.special && r() < 0.6) add(new THREE.DodecahedronGeometry(1, 0), 0x8d8b80, (r() - 0.5) * R, 0.25, -1.5 - r() * 1.5, { s: [1.1, 0.6, 0.9], ry: r() * 3 });
    add = padd;
  },
  // v38 (Logan): fort levels are walls round the whole tile - low at level 1, taller with towers at 2, tallest at 3. They spring up when
  // the level rises. Built once at unit height and scaled.
  // v57 (Logan: make the wall level easier to see): cream walls 0.55 thick, 1 / 1.75 / 2.5 tall, were a few pixels on the whole board
  // and blended into the tan land. Now: dark stone with light battlements, almost twice as thick, and every level looks different -
  // 1 = a low battlemented wall, 2 = taller with round towers on the corners, 3 = tallest, the towers capped with roofs in the owner's
  // color - plus a shield on the front wall with 1-3 bars for the level. Instanced meshes: 6 draw calls per walled tile, none otherwise.
  walls(T) {
    const t = T.t, W2 = CAMP.W / 2, H2 = CAMP.H / 2, inset = 1.75, th = 1.0, light = this.mat(0xebe2c8);
    if (!this.wallG) { const b = new THREE.BoxGeometry(1, 1, 1); b.translate(0, 0.5, 0); this.wallG = b; const c = new THREE.CylinderGeometry(1, 1.08, 1, 10); c.translate(0, 0.5, 0); this.towG = c; const r = new THREE.ConeGeometry(1, 1, 10); r.translate(0, 0.5, 0); this.roofG = r; }
    const pts = T.vp.map(p => { const dx = t.x - p[0], dy = t.y - p[1], d = Math.hypot(dx, dy) || 1; return [p[0] + dx / d * inset, p[1] + dy / d * inset]; });
    const segs = []; for (let i = 0; i < pts.length; i++) { const a = pts[i], b = pts[(i + 1) % pts.length], L = Math.hypot(b[0] - a[0], b[1] - a[1]); if (L >= 0.4) segs.push({ a: a, b: b, L: L, ry: -Math.atan2(b[1] - a[1], b[0] - a[0]) }); }
    const M4 = new THREE.Matrix4(), Q = new THREE.Quaternion(), UP = new THREE.Vector3(0, 1, 0), P3 = new THREE.Vector3(), S3 = new THREE.Vector3();
    const inst = (geo, mat, list) => { const m = new THREE.InstancedMesh(geo, mat, Math.max(1, list.length)); list.forEach((e, i) => { Q.setFromAxisAngle(UP, e.ry || 0); P3.set(e.x, e.y || 0, e.z); S3.set(e.sx, e.sy, e.sz); M4.compose(P3, Q, S3); m.setMatrixAt(i, M4); }); m.count = list.length; m.castShadow = true; m.receiveShadow = true; return m; };
    const wl = [], cl = [], ml = [];
    for (const s of segs) { const mx = (s.a[0] + s.b[0]) / 2 - W2, mz = (s.a[1] + s.b[1]) / 2 - H2; wl.push({ x: mx, z: mz, ry: s.ry, sx: s.L + th * 0.5, sy: 1, sz: th }); cl.push({ x: mx, z: mz, ry: s.ry, sx: s.L + th * 0.62, sy: 0.2, sz: th + 0.2 });
      const n = Math.max(1, Math.round(s.L / 1.3)); for (let k = 0; k < n; k++) { const f = (k + 0.5) / n; ml.push({ x: s.a[0] + (s.b[0] - s.a[0]) * f - W2, y: 0.2, z: s.a[1] + (s.b[1] - s.a[1]) * f - H2, ry: s.ry, sx: Math.min(0.68, s.L / n * 0.55), sy: 0.55, sz: th + 0.12 }); } }
    // towers on the sharpest corners (at least 7 apart); evenly spaced round the wall if the tile has fewer than 3 such corners
    const turn = i => { const p = pts[(i + pts.length - 1) % pts.length], c = pts[i], n = pts[(i + 1) % pts.length]; let d = Math.abs(Math.atan2(n[1] - c[1], n[0] - c[0]) - Math.atan2(c[1] - p[1], c[0] - p[0])); if (d > Math.PI) d = 2 * Math.PI - d; return d; };
    let tp = []; for (const c of pts.map((p, i) => ({ p: p, a: turn(i) })).filter(c => c.a > 0.45).sort((x, y) => y.a - x.a)) if (tp.length < 7 && tp.every(q => Math.hypot(q[0] - c.p[0], q[1] - c.p[1]) >= 7)) tp.push(c.p);
    if (tp.length < 3) { const per = segs.reduce((a, s) => a + s.L, 0), K = clamp(Math.round(per / 12), 4, 7); tp = []; for (let k = 0; k < K; k++) { let d = per * k / K; for (const s of segs) { if (d <= s.L) { tp.push([s.a[0] + (s.b[0] - s.a[0]) * d / s.L, s.a[1] + (s.b[1] - s.a[1]) * d / s.L]); break; } d -= s.L; } } }
    const tl = tp.map(p => ({ x: p[0] - W2, z: p[1] - H2, sx: 1.25, sy: 1, sz: 1.25 }));
    const g = new THREE.Group(); g.add(inst(this.wallG, this.mat(0x8a8273), wl));
    const crest = new THREE.Group(); crest.add(inst(this.wallG, light, cl)); crest.add(inst(this.wallG, light, ml));
    const tw = new THREE.Group(); tw.add(inst(this.towG, this.mat(0x7a7365), tl));
    const roofM = new THREE.MeshLambertMaterial({ color: 0xffffff, flatShading: true }); T.roofM = roofM;   // a darker shade of the owner's color (set in sync)
    const tTop = new THREE.Group(); tTop.add(inst(this.towG, light, tl.map(e => ({ x: e.x, z: e.z, sx: 1.5, sy: 0.32, sz: 1.5 }))));
    const roofs = inst(this.roofG, roofM, tl.map(e => ({ x: e.x, y: 0.32, z: e.z, sx: 1.65, sy: 2.2, sz: 1.65 }))); tTop.add(roofs);
    // the shield sits on the front (camera side) of the wall, in the middle of the tile
    let fz = null; for (const s of segs) { const a = s.a, b = s.b; if (a[0] !== b[0] && (a[0] - t.x) * (b[0] - t.x) <= 0) { const y = a[1] + (b[1] - a[1]) * (t.x - a[0]) / (b[0] - a[0]); if (fz == null || y > fz) fz = y; } }
    if (fz == null) fz = t.y + T.inr - inset;
    const badge = new THREE.Sprite(new THREE.SpriteMaterial({ map: this.badgeTex(1), transparent: true, depthTest: false })); badge.scale.set(4.0, 4.65, 1); badge.renderOrder = 6; badge.position.set(t.x - W2, 0, fz - H2 + th * 0.5 + 0.3);
    g.position.y = tw.position.y = T.h; for (const o of [g, crest, tw, tTop, badge]) { o.visible = false; T.G.add(o); }
    Object.assign(T, { wall: g, crest: crest, tow: tw, towTop: tTop, roofs: roofs, badge: badge, badgeLv: 1, wallH: 0, wallV: 0, wallTo: 0, wallLv: 0 });
  },
  wallHeight(level) { return [0, 1.2, 2.1, 3.0][level] || 0; },
  towerExtra(level) { return [0, 0, 1.25, 2.0][level] || 0; },
  // v57: the wall-level shield - light stone rim, dark slate field, 1-3 bold bars (reads as I / II / III even when small)
  badgeTex(lv) {
    this.badT = this.badT || {}; if (this.badT[lv]) return this.badT[lv];
    const cv = document.createElement('canvas'); cv.width = 128; cv.height = 148; const c = cv.getContext('2d');
    const sh = () => { c.beginPath(); c.moveTo(10, 10); c.lineTo(118, 10); c.lineTo(118, 68); c.quadraticCurveTo(116, 116, 64, 140); c.quadraticCurveTo(12, 116, 10, 68); c.closePath(); };
    c.save(); c.translate(4, 5); sh(); c.fillStyle = 'rgba(0,0,0,0.4)'; c.fill(); c.restore();
    sh(); c.fillStyle = '#ebe2c8'; c.fill(); c.save(); c.translate(64, 72); c.scale(0.8, 0.8); c.translate(-64, -72); sh(); c.fillStyle = '#353c47'; c.fill(); c.restore();
    const w = 16, gap = 10, x0 = 64 - (lv * w + (lv - 1) * gap) / 2; c.fillStyle = '#fff6dc'; for (let i = 0; i < lv; i++) c.fillRect(x0 + i * (w + gap), 40, w, 58);
    const tex = new THREE.CanvasTexture(cv); tex.colorSpace = THREE.SRGBColorSpace; tex.anisotropy = 4; return (this.badT[lv] = tex);
  },
  // the supplies a turn a territory pays, embossed on the tile (a light rim above, a dark one below, on whatever colour the tile is)
  numTex(n) {
    this.numT = this.numT || {}; if (this.numT[n]) return this.numT[n];
    const cv = document.createElement('canvas'); cv.width = cv.height = 128; const c = cv.getContext('2d'); c.font = '900 112px system-ui,-apple-system,sans-serif'; c.textAlign = 'center'; c.textBaseline = 'middle';
    c.fillStyle = 'rgba(0,0,0,0.62)'; c.fillText(String(n), 68, 72); c.fillStyle = 'rgba(255,255,255,0.95)'; c.fillText(String(n), 61, 63); c.fillStyle = 'rgba(255,255,255,0.62)'; c.fillText(String(n), 64, 67);
    const tex = new THREE.CanvasTexture(cv); tex.colorSpace = THREE.SRGBColorSpace; tex.anisotropy = 4; return (this.numT[n] = tex);
  },
  numDecal(T) {
    const t = T.t, s = clamp(T.inr * 1.05, 3.4, 5.4), m = new THREE.Mesh(new THREE.PlaneGeometry(s, s), new THREE.MeshLambertMaterial({ map: this.numTex(1), transparent: true, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -2 }));
    m.rotation.x = -Math.PI / 2; m.position.set(t.x - CAMP.W / 2, T.h + 0.1, t.y - CAMP.H / 2 + clamp(T.inr * 0.5, 2.2, 4.2)); m.renderOrder = 2; T.G.add(m); T.num = m; T.numV = 1;
  },
  // owner colours, supply roads, fort level, markers, selection. o = { owners: what to show while a replay runs (else the real
  // owners), quiet: no attack markers, suggest: territory to ring during the draft }
  sync(S, sel, o) {
    if (!this.scene) return; o = o || {}; const own = t => (o.owners ? o.owners[t.id] : t.owner), alt = o.owners ? Object.fromEntries(S.terr.map(t => [t.id, o.owners[t.id]])) : null;
    const sup = S.factions.map(f => Campaign.supplied(S, f.id, alt)), grey = new THREE.Color(0x77776f);
    // v40 region draft: free regions in muted tints, their capital castles already standing, the selected region lifted as a whole
    const regD = S.draft && S.draft.kind === 'region', REG = ['#c2b38e', '#9fb58e', '#bf9e8e', '#97a9bb', '#b3a3c4', '#a9b39f'], selReg = regD && sel >= 0 ? S.terr[sel].reg : null, regCap = t => regD && S.regions && S.regions[t.reg] && S.regions[t.reg].cap === t.id;
    for (const T of this.tiles) { const t = T.t, ow = own(t), col = new THREE.Color(ow < 0 ? CAMP.neutralCol : S.factions[ow].col);   // v47: unclaimed land is plain tan (region tints looked like a rival's color) T.cut = ow >= 0 && !sup[ow].has(t.id); T.ow = ow;
      if (T.cut) col.lerp(grey, 0.6);   // cut off from its capital: washed out, no road
      T.top.color.copy(col); T.side.color.copy(col).multiplyScalar(0.55); for (const m of T.flags) m.color.copy(col).multiplyScalar(ow < 0 ? 0.8 : 1.0); if (T.roofM) T.roofM.color.copy(col).multiplyScalar(0.5);
      T.wallLv = t.fort | 0; const wh = this.wallHeight(t.fort); if (T.wallTo !== wh) { if (T.wallTo == null || !this.built) { T.wallH = wh; T.wallV = 0; } T.wallTo = wh; this.anim = true; }
      // v41: an unclaimed region's castle already shows what it will pay
      const nv = Campaign.terrIncome(t) + (regCap(t) && t.cap < 0 ? 2 : 0); if (T.numV !== nv) { T.num.material.map = this.numTex(nv); T.num.material.needsUpdate = true; T.numV = nv; }
      if (T.hallCaps) T.hallCaps.forEach((m, i) => { m.visible = t.cap >= 0 && i < (t.hall || 1) - 1; });
      // v45 fix: must be a real boolean - three.js only hides objects whose visible is exactly false, so a null here (no draft
      // running) drew a castle on every castle-capable tile since v40, and capitals stopped standing out
      const showCastle = !!(t.cap >= 0 || regCap(t)); if (T.castle) T.castle.visible = showCastle;
      if (T.crown) { T.crown.visible = showCastle; if (showCastle && !T.capB) { T.capB = this.ribbon(T, null, 0.6, 1.9, this.capBorderM()); T.G.add(T.capB); } if (T.capB) T.capB.visible = showCastle; } if (T.trees) T.trees.visible = !showCastle; if (T.rubble) T.rubble.visible = !!t.razed;
      const can = !o.quiet && !S.draft && Campaign.canAttack(S, t), isSel = t.id === sel || (selReg != null && t.reg === selReg), sug = t.id === o.suggest; T.arrow.visible = can && !isSel; T.ring.visible = can || isSel || sug;
      T.ring.material.color.set(isSel ? 0xffd23f : sug ? 0x8dff9a : 0xffffff); T.top.emissive.set(isSel ? 0x2a2400 : 0x000000); T.lift = isSel ? 1.6 : 0; }
    // v47: during the region draft a thin dark line outlines every region (the land itself stays plain tan)
    if (regD && !this.regRib) { this.regRib = []; const mat = new THREE.MeshBasicMaterial({ color: 0x3e3322, side: THREE.DoubleSide, transparent: true, opacity: 0.8, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -2 });
      for (const g of S.regions) { const set = g.terr.map(id => S.terr[id]); for (const id of g.terr) { const m = this.ribbon(this.tiles[id], set, 0.2, 0.75, mat); this.tiles[id].G.add(m); this.regRib.push(m); } } }
    if (this.regRib) for (const m of this.regRib) m.visible = !!regD;
    this.setSel(sel < 0 ? [] : selReg != null ? this.tiles.filter(T => T.t.reg === selReg).map(T => T.t.id) : [sel]);
    for (const R of this.routes || []) { const on = sel === R.a || sel === R.b; R.dashM.color.set(on ? 0xffd23f : 0xfff3cf); }
    // supply roads: a tree of links from every capital through its team's connected land
    for (const m of this.roadM || []) m.parent.remove(m); this.roadM = []; const mat = this.mat(0xefe4bd);
    for (const f of S.factions) { const cap = S.terr.find(t => t.cap === f.id); if (!cap || own(cap) !== f.id) continue; const seen = new Set([cap.id]), q = [cap.id];
      for (let h = 0; h < q.length; h++) { const A = S.terr[q[h]]; for (const j of A.adj) { const B = S.terr[j]; if (seen.has(j) || own(B) !== f.id) continue; seen.add(j); q.push(j); if (!Campaign.isSea(S, A.id, j)) this.road(A, B, mat); } } }
    this.dirty = true;
  },
  // a road from A's centre to B's centre, in two flat pieces that meet at the middle of their shared border (the tiles differ in height)
  road(A, B, mat) {
    const com = A.poly.filter(p => B.poly.some(q => Math.hypot(p[0] - q[0], p[1] - q[1]) < 0.06)); if (com.length < 2) return;
    const mx = (com[0][0] + com[1][0]) / 2, my = (com[0][1] + com[1][1]) / 2;
    for (const t of [A, B]) { const T = this.tiles[t.id], dx = mx - t.x, dy = my - t.y, L = Math.hypot(dx, dy) - 0.7; if (L <= 0.5) continue; const ux = dx / (L + 0.7), uy = dy / (L + 0.7);
      const m = new THREE.Mesh(this.geo.box, mat); m.scale.set(L, 0.12, 1.15); m.position.set(t.x + ux * L / 2 - CAMP.W / 2, T.h + 0.07, t.y + uy * L / 2 - CAMP.H / 2); m.rotation.y = -Math.atan2(uy, ux); m.receiveShadow = true; T.G.add(m); this.roadM.push(m); }
  },
  // v45: a flat ribbon just inside a tile's edge, on its top face. set = the tiles selected together (a region): edges shared with
  // another tile of the set are skipped, so a region gets one border round its outside
  ribbon(T, set, i0, i1, mat) {
    const t = T.t, W2 = CAMP.W / 2, H2 = CAMP.H / 2, Pn = T.vp, n = Pn.length, pos = [], uv = [], idx = [], near = (p, q) => Math.hypot(p[0] - q[0], p[1] - q[1]) < 0.06, y = T.h + 0.16, vpOf = o => (this.tiles[o.id] || {}).vp || o.poly;
    for (let i = 0; i < n; i++) { const a = Pn[i], b = Pn[(i + 1) % n];
      if (set && set.some(o => o !== t && vpOf(o).some(p => near(p, a)) && vpOf(o).some(p => near(p, b)))) continue;
      let ex = b[0] - a[0], ey = b[1] - a[1]; const L = Math.hypot(ex, ey) || 1; ex /= L; ey /= L; let nx = -ey, ny = ex; if (nx * (t.x - a[0]) + ny * (t.y - a[1]) < 0) { nx = -nx; ny = -ny; }
      const k0 = pos.length / 3; for (const [p, k] of [[a, i0], [b, i0], [b, i1], [a, i1]]) pos.push(p[0] + nx * k - W2, y, p[1] + ny * k - H2);
      uv.push(0, 0, L / 2.4, 0, L / 2.4, 1, 0, 1); idx.push(k0, k0 + 1, k0 + 2, k0, k0 + 2, k0 + 3); }
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2)); g.setIndex(idx);
    const m = new THREE.Mesh(g, mat); m.renderOrder = 3; return m;
  },
  // a royal crown: open gold band with five points tipped with pearls, a red cushion inside, gems round the band, and a gold halo
  crown() {
    const C = this.crownK = this.crownK || { band: new THREE.CylinderGeometry(1, 1, 1, 18, 1, true), cush: new THREE.SphereGeometry(1, 14, 8, 0, Math.PI * 2, 0, Math.PI / 2), pearl: new THREE.SphereGeometry(1, 8, 6), halo: new THREE.TorusGeometry(1, 0.07, 6, 36),
      gold: new THREE.MeshLambertMaterial({ color: 0xffc533, emissive: 0x5a3a00, side: THREE.DoubleSide }), red: new THREE.MeshLambertMaterial({ color: 0xc81e32, emissive: 0x2a0006 }), white: new THREE.MeshLambertMaterial({ color: 0xfffbea, emissive: 0x333022 }),
      haloM: new THREE.MeshBasicMaterial({ color: 0xffe27a, transparent: true, opacity: 0.75 }) };
    const g = new THREE.Group(), add = (geo, m, sx, sy, sz, x, y, z) => { const q = new THREE.Mesh(geo, m); q.scale.set(sx, sy, sz); q.position.set(x, y, z); g.add(q); return q; };
    add(C.band, C.gold, 1.25, 0.75, 1.25, 0, 0, 0); add(C.cush, C.red, 1.12, 0.9, 1.12, 0, -0.2, 0);
    for (let i = 0; i < 5; i++) { const a = i / 5 * Math.PI * 2, c = Math.cos(a), s2 = Math.sin(a); add(this.geo.cone, C.gold, 0.36, 1.05, 0.36, c * 1.17, 0.88, s2 * 1.17); add(C.pearl, C.white, 0.2, 0.2, 0.2, c * 1.17, 1.48, s2 * 1.17);
      add(this.geo.box, this.mat(i % 2 ? 0xe2384a : 0x3b7be8), 0.26, 0.26, 0.12, Math.cos(a + 0.63) * 1.27, 0, Math.sin(a + 0.63) * 1.27).rotation.y = -(a + 0.63) + Math.PI / 2; }
    add(C.pearl, C.white, 0.26, 0.26, 0.26, 0, 0.82, 0); const h = add(C.halo, C.haloM, 2.0, 2.0, 2.0, 0, -0.95, 0); h.rotation.x = Math.PI / 2; g.userData.halo = h;
    g.scale.setScalar(1.25); return g;
  },
  arrowMat() {
    if (this.arrowM) return this.arrowM; const cv = document.createElement('canvas'); cv.width = 128; cv.height = 156; const c = cv.getContext('2d');
    const path = () => { c.beginPath(); c.moveTo(40, 8); c.lineTo(88, 8); c.lineTo(88, 72); c.lineTo(118, 72); c.lineTo(64, 146); c.lineTo(10, 72); c.lineTo(40, 72); c.closePath(); };
    c.lineJoin = 'round'; path(); c.lineWidth = 14; c.strokeStyle = '#2a0503'; c.stroke();
    const gr = c.createLinearGradient(0, 8, 0, 146); gr.addColorStop(0, '#ff7a5e'); gr.addColorStop(0.55, '#ff3b2b'); gr.addColorStop(1, '#c21e12'); path(); c.fillStyle = gr; c.fill();
    c.fillStyle = 'rgba(255,255,255,0.38)'; c.beginPath(); c.moveTo(48, 16); c.lineTo(60, 16); c.lineTo(60, 76); c.lineTo(48, 76); c.closePath(); c.fill();
    const tex = new THREE.CanvasTexture(cv); tex.colorSpace = THREE.SRGBColorSpace;
    return this.arrowM = new THREE.SpriteMaterial({ map: tex, depthTest: false, depthWrite: false, transparent: true });
  },
  capBorderM() { return this.capM = this.capM || new THREE.MeshBasicMaterial({ color: 0xffc533, side: THREE.DoubleSide, transparent: true, opacity: 0.95, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -3 }); },
  // marching gold chevrons: a small canvas texture scrolled along the ribbons each frame
  selBorderM() {
    if (this.selM) return this.selM; const cv = document.createElement('canvas'); cv.width = 64; cv.height = 16; const c = cv.getContext('2d');
    c.fillStyle = '#ffcf33'; c.fillRect(0, 0, 64, 16); c.fillStyle = '#fff6c4'; for (const x of [0, 32]) { c.beginPath(); c.moveTo(x, 0); c.lineTo(x + 12, 0); c.lineTo(x + 22, 8); c.lineTo(x + 12, 16); c.lineTo(x, 16); c.lineTo(x + 10, 8); c.closePath(); c.fill(); }
    const tex = this.selTex = new THREE.CanvasTexture(cv); tex.wrapS = THREE.RepeatWrapping; tex.colorSpace = THREE.SRGBColorSpace;
    return this.selM = new THREE.MeshBasicMaterial({ map: tex, side: THREE.DoubleSide, transparent: true, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -4 });
  },
  setSel(ids) {
    const key = ids.join(','); if (key === this.selKey) return; this.selKey = key;
    for (const m of this.selRib || []) { m.parent.remove(m); m.geometry.dispose(); } this.selRib = [];
    const set = ids.map(id => this.tiles[id].t); for (const id of ids) { const T = this.tiles[id], m = this.ribbon(T, set, 0.55, 1.85, this.selBorderM()); T.G.add(m); this.selRib.push(m); }
    this.dirty = true;
  },
  pop(id) { const T = this.tiles[id]; if (T) { T.bump = 0.45; this.dirty = true; } },
  flash(id) { const T = this.tiles[id]; if (T) { T.flash = 0.7; this.dirty = true; } },   // v54: a gold glow that fades (the victory wave)
  // place the camera so the board fills the free rectangle (CSS px) between the top and bottom panels
  fit(rect) {
    // v58: fit what is drawn - the wavy coast and the sea routes round the outside - not just the 100 x 170 rectangle
    const Bd = { x0: -1, x1: CAMP.W + 1, y0: -1, y1: CAMP.H + 1 }; for (const p of this.bnd || []) { Bd.x0 = Math.min(Bd.x0, p[0] - 1.5); Bd.x1 = Math.max(Bd.x1, p[0] + 1.5); Bd.y0 = Math.min(Bd.y0, p[1] - 1.5); Bd.y1 = Math.max(Bd.y1, p[1] + 1.5); }
    const cam = this.cam, W = window.innerWidth, H = window.innerHeight, p = 52 * DEG, v = new THREE.Vector3(), key = [W, H, rect.x, rect.y, rect.w, rect.h, Bd.x0, Bd.x1, Bd.y0, Bd.y1].map(Math.round).join(',');
    if (this.base && this.base.key === key) return; this.rect = rect; cam.aspect = W / H; cam.clearViewOffset();
    const box = d => { cam.position.set(0, d * Math.sin(p), d * Math.cos(p)); cam.lookAt(0, 0, 0); cam.updateProjectionMatrix(); cam.updateMatrixWorld(); let x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
      for (const X of [Bd.x0, Bd.x1]) for (const Z of [Bd.y0, Bd.y1]) for (const y of [0, 7]) { v.set(X - CAMP.W / 2, y, Z - CAMP.H / 2).project(cam); const px = (v.x + 1) / 2 * W, py = (1 - v.y) / 2 * H; x0 = Math.min(x0, px); x1 = Math.max(x1, px); y0 = Math.min(y0, py); y1 = Math.max(y1, py); }
      return { x0: x0, x1: x1, y0: y0, y1: y1 }; };
    let lo = 120, hi = 900, b; for (let i = 0; i < 18; i++) { const d = (lo + hi) / 2; b = box(d); if (b.x1 - b.x0 > rect.w - 10 || b.y1 - b.y0 > rect.h - 14) lo = d; else hi = d; }
    b = box(hi); this.scene.fog.near = hi * 1.3; this.scene.fog.far = hi * 3.2;   // only the far sea fades into the dark
    this.base = { key: key, d: hi, W: W, H: H, ox: (b.x0 + b.x1) / 2 - (rect.x + rect.w / 2), oy: (b.y0 + b.y1) / 2 - (rect.y + rect.h / 2) }; this.clampView(); this.applyView();
  },
  // board point -> screen px (y = height above the table)
  px(x, y, hgt) { const v = new THREE.Vector3(x - CAMP.W / 2, hgt, y - CAMP.H / 2).project(this.cam); return [(v.x + 1) / 2 * window.innerWidth, (1 - v.y) / 2 * window.innerHeight]; },
  pick(sx, sy) {
    let got = -1, gy = -1e9;
    for (const T of this.tiles) { const t = T.t, P = T.vp.map(q => this.px(q[0], q[1], T.h + 0.6 + T.G.position.y - 0.6)); let ins = false;
      for (let i = 0, j = P.length - 1; i < P.length; j = i++) if ((P[i][1] > sy) !== (P[j][1] > sy) && sx < (P[j][0] - P[i][0]) * (sy - P[i][1]) / (P[j][1] - P[i][1]) + P[i][0]) ins = !ins;
      if (ins && t.y > gy) { gy = t.y; got = t.id; } }
    return got;
  },
  // called every frame while the campaign map is on screen: eases the selected tile up, draws only when needed
  frame(gl, dt) {
    if (!this.scene) return false; let mv = false; const dtt = Math.min(dt || 0.016, 0.05);
    for (const T of this.tiles) if (T.wallH !== T.wallTo || T.wallV) { T.wallV += ((T.wallTo - T.wallH) * 170 - T.wallV * 11) * dtt; T.wallH += T.wallV * dtt; if (Math.abs(T.wallTo - T.wallH) < 0.004 && Math.abs(T.wallV) < 0.02) { T.wallH = T.wallTo; T.wallV = 0; } this.wallSet(T); mv = true; }
    for (const T of this.tiles) if (T.flash > 0) { T.flash -= dtt; const k = Math.max(0, T.flash / 0.7); T.top.emissive.setRGB(0.62 * k, 0.46 * k, 0.06 * k); mv = true; }
    for (const T of this.tiles) { let ex = 0; if (T.bump > 0) { T.bump -= dt || 0.016; ex = T.bump > 0 ? Math.sin(Math.PI * (1 - T.bump / 0.45)) * 2.6 : 0; mv = true; }
      T.base = T.base == null ? 0.6 : T.base; const y = 0.6 + T.lift, d = y - T.base; if (Math.abs(d) > 0.01) { T.base += d * Math.min(1, (dt || 0.016) * 14); mv = true; } else T.base = y; T.G.position.y = T.base + ex; }
    // v45 ambient motion: attack arrows bob, crowns turn, the selection border marches and pulses - redrawn ~30 times a second
    const now = performance.now() / 1000; let amb = false;
    for (const T of this.tiles) { if (T.arrow.visible) { T.arrow.position.y = (T.crown && T.crown.visible ? 11.2 : 4.2) + Math.abs(Math.sin(now * 3.2 + T.t.id * 0.9)) * 1.6; amb = true; } if (T.crown && T.crown.visible) { T.crown.rotation.y = now * 0.8; T.crown.position.y = 8.4 + Math.sin(now * 1.7 + T.t.id) * 0.22; const hl = T.crown.userData.halo; if (hl) hl.scale.setScalar(2.0 + Math.sin(now * 2.6) * 0.15); amb = true; } }
    for (const R of this.routes || []) { this.boatAt(R, now); amb = true; }   // v63: boats sail pier to pier
    if (this.selRib && this.selRib.length) { this.selTex.offset.x = -(now * 0.9 % 1); this.selM.opacity = 0.72 + 0.28 * Math.sin(now * 5.5); amb = true; }
    this.ambT = (this.ambT || 0) + (dt || 0.016); if (amb && this.ambT >= (localStorage.getItem('tk_saver') === '1' ? 1 / 15 : 1 / 30)) { this.ambT = 0; mv = true; }
    if (!mv && !this.dirty) return false; this.dirty = false; gl.render(this.scene, this.cam); return true;
  },
};

// ==== 09d_preview.js ====
// ===== v38: 3D tank previews for the setup screens - the battle's own tank models (Renderer.buildTankMesh), seen more from the side.
// Two small WebGL canvases: one renders stills (cards, the nation line-up) to images, one turns the selected tank slowly.
// The turntable only runs while its screen is open. =====
const Preview = {
  rs: null, rl: null, cache: new Map(), spinS: null,
  scene() {
    const sc = new THREE.Scene(); sc.add(new THREE.HemisphereLight(0xffffff, 0x3b4a58, 1.7));
    const sun = new THREE.DirectionalLight(0xfff2dc, 2.4); sun.position.set(6, 12, 9); sc.add(sun);
    const back = new THREE.DirectionalLight(0xbfd4ff, 0.7); back.position.set(-8, 5, -6); sc.add(back); return sc;
  },
  renderer(still) { const r = new THREE.WebGLRenderer({ antialias: true, alpha: true, preserveDrawingBuffer: !!still }); r.setClearColor(0x000000, 0); r.outputColorSpace = THREE.SRGBColorSpace; return r; },
  tank(key, col) {
    const o = App.r.buildTankMesh({ d: TANKS[key], x: 0, y: 0 }, col), g = o.g; g.traverse(m => { if (m.isMesh) { m.castShadow = false; m.receiveShadow = false; } });
    const sh = new THREE.Mesh(new THREE.CircleGeometry(1, 28), new THREE.MeshBasicMaterial({ color: 0x000000, transparent: true, opacity: 0.28, depthWrite: false })); sh.rotation.x = -Math.PI / 2; sh.scale.set(TANKS[key].len * 0.62, TANKS[key].wid * 0.75, 1); sh.position.y = 0.02; g.add(sh);
    o.tg.rotation.y = 0.18; return g;
  },
  // a side-on three-quarter view that fits the group, nose to the right
  frame(cam, g, w, h, tight) {
    const b = new THREE.Box3().setFromObject(g), c = b.getCenter(new THREE.Vector3()), s = b.getSize(new THREE.Vector3()), r = Math.max(s.x, s.z * 1.3, s.y * 2) * (tight || 0.62);
    cam.aspect = w / h; const d = r / Math.tan(cam.fov * Math.PI / 360) / Math.min(1, cam.aspect) * 1.05; cam.position.set(c.x + d * 0.42, c.y + d * 0.34, c.z + d * 0.84); cam.lookAt(c.x, c.y - s.y * 0.08, c.z); cam.updateProjectionMatrix();
  },
  still(id, w, h, build, tight) {
    if (this.cache.has(id)) return this.cache.get(id);
    if (!this.rs) this.rs = this.renderer(true); const dpr = Math.min(window.devicePixelRatio || 1, 2), r = this.rs; r.setPixelRatio(dpr); r.setSize(w, h, false);
    const sc = this.scene(), g = build(); sc.add(g); const cam = new THREE.PerspectiveCamera(30, w / h, 0.5, 400); this.frame(cam, g, w, h, tight); r.render(sc, cam);
    const url = r.domElement.toDataURL('image/png'); this.cache.set(id, url); this.dispose(g); return url;
  },
  dispose(g) { const shared = new Set(App.r.mats.values()); g.traverse(m => { if (m.isMesh) { m.geometry.dispose(); if (m.material && !shared.has(m.material)) m.material.dispose(); } }); },
  tankImg(key, col, w, h) { return this.still('t:' + key + ':' + col + ':' + w + 'x' + h, w, h, () => this.tank(key, col), 0.4); },
  // the five tanks of a nation side by side, heavies at the back
  lineupImg(nation, col, w, h) {
    const N = NATIONS[nation], ks = [N.h8, N.m8, N.h7, N.m7, N.h6, N.m6, N.l], c = (ks.length - 1) / 2;   // v59: + tier 3
    return this.still('l:' + nation + ':' + col + ':' + w + 'x' + h, w, h, () => { const g = new THREE.Group(); ks.forEach((k, i) => { const t = this.tank(k, col); t.position.set((i - c) * -2.4, 0, (i - c) * 3.3); g.add(t); }); return g; }, 0.36);
  },
  // the turntable: the selected tank turns slowly in el (a div). Call again to change tank or color; stopSpin() when leaving
  spin(el, key, col) {
    if (!this.rl) { this.rl = this.renderer(false); this.rl.domElement.className = 'pv-spin'; }
    const r = this.rl, w = el.clientWidth || 320, h = el.clientHeight || 190, dpr = Math.min(window.devicePixelRatio || 1, 2); r.setPixelRatio(dpr); r.setSize(w, h, false);
    if (r.domElement.parentNode !== el) el.appendChild(r.domElement);
    const prev = this.spinS; if (prev && prev.g) this.dispose(prev.g);
    const sc = this.scene(), g = this.tank(key, col), cam = new THREE.PerspectiveCamera(30, w / h, 0.5, 400); sc.add(g); this.frame(cam, g, w, h, 0.56);
    const S = this.spinS = { el: el, sc: sc, g: g, cam: cam, a: prev && prev.el === el ? prev.a : -0.5, last: performance.now(), raf: 0 }; if (prev) cancelAnimationFrame(prev.raf);
    const step = now => { if (this.spinS !== S) return; if (!el.isConnected || el.offsetParent === null) { this.spinS = null; return; }
      const dt = Math.min(0.05, (now - S.last) / 1000); S.last = now; S.a += dt * 0.55; g.rotation.y = Math.sin(S.a) * 0.9 - 0.35; r.render(sc, cam); S.raf = requestAnimationFrame(step); };
    S.raf = requestAnimationFrame(step);
  },
  stopSpin() { if (this.spinS) { cancelAnimationFrame(this.spinS.raf); this.spinS = null; } },
  // v43 home-screen icon (rendered once by test/cdp.mjs icon, saved as PNGs): a chunky toy tank - big turret, short hull - on a sunny
  // background. The tank is the game's own model, squashed into chibi proportions.
  icon(size, key, col, bg, turA) {
    const S = size, cv = document.createElement('canvas'); cv.width = cv.height = S; const c = cv.getContext('2d');
    const gr = c.createRadialGradient(S * 0.5, S * 0.4, S * 0.05, S * 0.5, S * 0.5, S * 0.78); gr.addColorStop(0, bg[0]); gr.addColorStop(0.55, bg[1]); gr.addColorStop(1, bg[2]); c.fillStyle = gr; c.fillRect(0, 0, S, S);
    c.save(); c.globalAlpha = 0.17; c.fillStyle = '#ffffff'; for (let i = 0; i < 12; i++) { const q = i / 12 * Math.PI * 2 + 0.13; c.beginPath(); c.moveTo(S * 0.5, S * 0.47); c.arc(S * 0.5, S * 0.47, S, q, q + Math.PI / 24); c.closePath(); c.fill(); } c.restore();   // sun rays
    // render the tank big on its own canvas, then crop it to its pixels and fit it into the icon
    const RS = S * 2, r = new THREE.WebGLRenderer({ antialias: true, alpha: true, preserveDrawingBuffer: true }); r.setClearColor(0, 0); r.outputColorSpace = THREE.SRGBColorSpace; r.setPixelRatio(1); r.setSize(RS, RS, false);
    const sc = this.scene(), o = App.r.buildTankMesh({ d: TANKS[key], x: 0, y: 0 }, col), g = o.g;
    g.scale.set(0.78, 1.12, 1.0); o.tg.scale.set(1.34, 1.3, 1.34); o.tg.rotation.y = turA == null ? 0.85 : turA; sc.add(g); g.updateMatrixWorld(true);
    const cam = new THREE.PerspectiveCamera(26, 1, 0.5, 400), b = new THREE.Box3().setFromObject(g), ctr = b.getCenter(new THREE.Vector3()), sz = b.getSize(new THREE.Vector3()), d = Math.max(sz.x, sz.z) * 3;
    cam.position.set(ctr.x + d * 0.55, ctr.y + d * 0.45, ctr.z + d * 0.7); cam.lookAt(ctr); cam.updateProjectionMatrix(); r.render(sc, cam);
    const tmp = document.createElement('canvas'); tmp.width = tmp.height = RS; const tc = tmp.getContext('2d'); tc.drawImage(r.domElement, 0, 0); const px = tc.getImageData(0, 0, RS, RS).data;
    let x0 = RS, y0 = RS, x1 = 0, y1 = 0; for (let y = 0; y < RS; y++) for (let x = 0; x < RS; x++) if (px[(y * RS + x) * 4 + 3] > 20) { if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y; }
    const w = x1 - x0 + 1, h = y1 - y0 + 1, k = Math.min(S * 0.8 / w, S * 0.7 / h), dw = w * k, dh = h * k, dx = (S - dw) / 2, dy = S * 0.5 - dh * 0.46;
    c.fillStyle = 'rgba(40,20,0,0.28)'; c.beginPath(); c.ellipse(S * 0.5, dy + dh * 0.93, dw * 0.46, S * 0.06, 0, 0, 7); c.fill();
    c.drawImage(tmp, x0, y0, w, h, dx, dy, dw, dh);
    // a white star on the side of the turret that faces us
    const tb = new THREE.Box3().setFromObject(o.tg), v = new THREE.Vector3((tb.min.x + tb.max.x) / 2, tb.min.y + (tb.max.y - tb.min.y) * 0.42, tb.max.z).project(cam);
    const sx = dx + (((v.x + 1) / 2 * RS) - x0) * k, sy = dy + (((1 - v.y) / 2 * RS) - y0) * k; r.dispose();
    c.fillStyle = '#ffffff'; c.strokeStyle = 'rgba(0,0,0,0.18)'; c.lineWidth = S / 200; c.beginPath(); for (let i = 0; i < 10; i++) { const q = -Math.PI / 2 + i * Math.PI / 5, rr = (i % 2 ? 0.4 : 1) * S * 0.045; c.lineTo(sx + Math.cos(q) * rr, sy + Math.sin(q) * rr); } c.closePath(); c.fill(); c.stroke();
    return cv.toDataURL('image/png');
  },
};

// ==== 10_main.js ====
// ===== small UI helpers =====
// v32 difficulty: veterans on your side (of 5 bots) / against you (of 6); everyone else is a regular
const DIFFS = [{ name: 'Easy', vets: [4, 0], note: 'Veteran crews: 4 on your side, none against you.' }, { name: 'Normal', vets: [2, 2], note: 'Veteran crews: 2 on your side, 2 against you.' },
  { name: 'Hard', vets: [1, 4], note: 'Veteran crews: 1 on your side, 4 against you.' }, { name: 'Brutal', vets: [0, 6], note: 'Veteran crews: none on your side, all 6 against you.' }];
function rateBars(d) { return '<div class="rate">' + [['mobility', 'Mobility'], ['damage', 'Damage'], ['reload', 'Reload'], ['camo', 'Camo'], ['armor', 'Armor']].map(([c, n]) => '<span><i>' + n + '</i>' + [1, 2, 3].map(i => '<b class="' + (i <= d.rating[c] ? 'on' : '') + '"></b>').join('') + '</span>').join('') + '</div>'; }
function tankCardHTML(k) { const d = TANKS[k]; return '<div class="tn">' + d.name + '<span class="cls">' + (d.cls === 'light' ? 'Light' : 'Tier ' + tierNo(d.tier) + ' ' + d.cls) + '</span></div>' + rateBars(d) + '<div class="note">' + d.note + '</div>'; }
// stepped slider (touch-drag or tap): o = { min, max, value, labels?, limit?() -> highest allowed value, onChange(v) }
function mkSlider(el, o) {
  el.classList.add('sl'); el.innerHTML = '<div class="sl-track"><div class="sl-fill"></div><div class="sl-knob"></div></div><div class="sl-ticks"></div>';
  const tr = el.firstChild, fill = tr.firstChild, knob = tr.lastChild, ticks = el.lastChild, S = { value: o.value, min: o.min, max: o.max };
  S.paint = () => {
    const n = S.max - S.min || 1, f = (S.value - S.min) / n, lim = o.limit ? o.limit() : S.max; fill.style.width = f * 100 + '%'; knob.style.left = f * 100 + '%'; ticks.innerHTML = '';
    for (let v = S.min; v <= S.max; v++) { const s = document.createElement('span'); s.textContent = o.labels ? o.labels[v - S.min] : v; s.style.left = (v - S.min) / n * 100 + '%'; if (v === S.value) s.className = 'on'; else if (v > lim) s.style.opacity = 0.35; ticks.appendChild(s); }
  };
  S.set = (v, quiet) => { v = clamp(Math.round(v), S.min, Math.max(S.min, o.limit ? Math.min(S.max, o.limit()) : S.max)); const ch = v !== S.value; S.value = v; S.paint(); if (ch && !quiet && o.onChange) o.onChange(v); };
  const at = e => { const r = tr.getBoundingClientRect(); S.set(S.min + (e.clientX - r.left) / r.width * (S.max - S.min)); };
  let down = false;
  el.addEventListener('pointerdown', e => { down = true; try { el.setPointerCapture(e.pointerId); } catch (er) { } at(e); });
  el.addEventListener('pointermove', e => { if (down) at(e); });
  const up = () => { down = false; }; el.addEventListener('pointerup', up); el.addEventListener('pointercancel', up);
  S.paint(); return S;
}
// ===== app shell =====
const App = {
  init() {
    this.params = new URLSearchParams(location.search);
    if (!localStorage.getItem('tk_v47drive')) { localStorage.setItem('tk_drive', 'point'); localStorage.setItem('tk_v47drive', '1'); }   // v47 (Logan): everyone starts on Point & go once
    this.debug = this.params.has('debug') ? this.params.get('debug') !== '0' : localStorage.getItem('tk_debug') === '1';
    this.r = new Renderer(document.getElementById('c3d')); this.hud = new Hud(document.getElementById('hud')); this.inp = new Input(document.getElementById('hud'));
    this.inp.onPause = () => this.setPaused(true);
    this.inp.onSpec = () => { const n = this.nextAlly(this.spec); if (n) { this.spec = n; this.specDeadT = 0; } };
    this.measureSafe();
    window.addEventListener('resize', () => { this.r.resize(); this.hud.resize(); this.measureSafe(); if (this.screen === 'camp') CampUI.draw(); });
    document.addEventListener('visibilitychange', () => { if (document.hidden && this.game && !this.game.over) this.setPaused(true); });
    document.addEventListener('gesturestart', e => e.preventDefault());
    document.addEventListener('touchmove', e => { if (e.target.closest && !e.target.closest('.scroll')) e.preventDefault(); }, { passive: false });
    window.TK = { TANKS: TANKS, TANK_KEYS: TANK_KEYS, SIMF: TKF_SIM, NATIONS: NATIONS, Game: Game };   // test/debug access (SIMF: sim test switches)
    window.CampUI = CampUI; window.Campaign = Campaign; window.CAMP = CAMP; window.CampScene = CampScene;
    this.buildMenu();
    const tank = this.params.get('tank'); if (tank || this.params.has('auto')) this.start(tankKey(tank || 'e8'));
    else if (this.params.get('go') === 'camp' && Campaign.load()) { try { history.replaceState(null, '', location.pathname + location.search.replace(/[?&]go=camp/, '').replace(/^&/, '?')); } catch (e) { } CampUI.resume(); }   // v56: back into the campaign after an update
    else this.show('menu');
    this.last = performance.now(); requestAnimationFrame(t => this.loop(t));
    this.checkVersion(); document.addEventListener('visibilitychange', () => { if (!document.hidden) this.checkVersion(); }); this.registerSW();
    if (this.params.has('selftest')) setTimeout(() => this.selfTest(), 200);
  },
  // synthetic-touch test: right stick drives north, left stick aims east, release fires
  selfTest() {
    const el = document.getElementById('hud'), W = innerWidth, H = innerHeight, g = this.game, me = g.player, out = document.getElementById('st');
    const P = (type, id, x, y) => el.dispatchEvent(new PointerEvent(type, { pointerId: id, pointerType: 'touch', isPrimary: id === 1, clientX: x, clientY: y, bubbles: true, cancelable: true }));
    const y0 = me.y, x0 = me.x, s0 = me.stats.shots, t0 = g.time;
    P('pointerdown', 2, W * 0.75, H * 0.8); P('pointermove', 2, W * 0.75, H * 0.8 - 60);
    P('pointerdown', 1, W * 0.25, H * 0.8); P('pointermove', 1, W * 0.25 + 60, H * 0.8);
    const iv = setInterval(() => {
      if (g.time - t0 < 2.6) return; clearInterval(iv);
      const r = { dy: +(me.y - y0).toFixed(1), dx: +(me.x - x0).toFixed(1), turDeg: Math.round(me.tur / DEG), aimSticks: this.inp.aim.active, reloadBefore: +me.reload.toFixed(2) };
      P('pointerup', 1, W * 0.25 + 60, H * 0.8);
      setTimeout(() => { P('pointerup', 2, W * 0.75, H * 0.8 - 60); r.shotsFired = me.stats.shots - s0; r.gameTime = +g.time.toFixed(1); out.textContent = 'SELFTEST ' + JSON.stringify(r); }, 300);
    }, 50);
  },
  // v47: offline play - a service worker keeps the last good copy of the game (network first, so online you always get the newest)
  registerSW() { if ('serviceWorker' in navigator && /^https?:$/.test(location.protocol)) navigator.serviceWorker.register('sw.js').catch(() => { }); },
  // Safari/home-screen caching: ask the server which version is live; reload onto it on the main menu.
  // v56 (Logan lost a won defense): it used to reload on the end screen too, before a campaign battle's result was saved. Now it
  // reloads by itself only on the menu; anywhere else outside a battle an 'Update ready' pill offers it (and puts you back in the campaign)
  checkVersion() {
    fetch('version.json?t=' + Date.now(), { cache: 'no-store' }).then(r => r.ok ? r.json() : null).then(j => {
      if (!j || !j.v || j.v === VERSION) return; this.updateTo = j.v; this.safeUpdate();
    }).catch(() => { });
  },
  safeUpdate() { if (!this.updateTo) return; if (this.screen === 'menu') return this.applyUpdate(); this.updPill(); },
  updPill() { const b = document.getElementById('upd'); if (!b) return; const v = this.updateTo, on = !!v && !sessionStorage.getItem('tk_upd_' + v) && (this.screen === 'camp' || this.screen === 'end');
    b.classList.toggle('hidden', !on); b.onclick = () => { const camp = this.screen === 'camp' || (this.screen === 'end' && this.battle && this.battle.kind === 'campaign');
      if (this.screen === 'end' && camp && this.game) CampUI.battleEnded(this.game); b.classList.add('hidden'); this.applyUpdate(camp ? 'camp' : ''); }; },
  applyUpdate(go) { const v = this.updateTo; if (!v) return; const key = 'tk_upd_' + v; if (sessionStorage.getItem(key)) return; sessionStorage.setItem(key, '1'); location.replace(location.pathname + '?v=' + encodeURIComponent(v) + (go ? '&go=' + go : '')); },
  measureSafe() { const d = document.getElementById('safe'); const cs = getComputedStyle(d); this.hud.safeTop = parseFloat(cs.paddingTop) || 0; this.hud.safeBot = parseFloat(cs.paddingBottom) || 0; this.inp.pauseRect.y = 4 + this.hud.safeTop; },
  show(id) { document.querySelectorAll('.ov').forEach(e => e.classList.toggle('hidden', e.id !== id)); this.screen = id; if (id === 'menu') setTimeout(() => this.menuSpin(), 30); if (id !== 'none') document.getElementById('pick').classList.add('hidden'); if (this.updateTo) this.safeUpdate(); else this.updPill(); if (id === 'menu') this.paintHome(); },
  // v47 home screen: a tank from the roster turns slowly on the hero stage, in your team color
  menuSpin() { const el = document.getElementById('m-spin'); if (!el || el.offsetParent === null) return; const pool = TANK_KEYS.filter(k => TANKS[k].cls !== 'light'); this.heroKey = pool[(Math.random() * pool.length) | 0]; try { Preview.spin(el, this.heroKey, this.colOf(localStorage.getItem('tk_color') || 'blue')); } catch (e) { } },
  paintHome() { const s = Campaign.load(), b = document.getElementById('m-cont'); b.classList.toggle('hidden', !s); if (s) document.getElementById('m-cont-s').textContent = Campaign.summary(s); },
  buildMenu() {
    const $ = id => document.getElementById(id);
    document.querySelectorAll('[data-go]').forEach(b => { b.onclick = () => this.show(b.dataset.go); });
    $('m-play').onclick = () => { this.pn.page = 1; this.show('playnow'); this.paintPlayNow(); };
    $('m-set').onclick = () => this.show('settings'); $('m-help').onclick = () => this.show('help');
    CampUI.init(); $('m-camp').onclick = () => CampUI.openNew(); $('m-cont').onclick = () => CampUI.resume();
    // ---- play now (v38 wizard, Logan): page 1 color + tank (3D), page 2 difficulty ----
    const pn = this.pn = { nation: localStorage.getItem('tk_nation') || 'USA', tank: localStorage.getItem('tk_tank') || '', diff: clamp(+(localStorage.getItem('tk_diff') || 1) | 0, 0, 3), color: localStorage.getItem('tk_color') || 'blue', page: 1 };
    if (!NATIONS[pn.nation]) pn.nation = 'USA'; if (!CAMP.colors.some(c => c.key === pn.color)) pn.color = 'blue';
    const note = () => { const d = DIFFS[pn.diff]; $('pn-diffnote').textContent = d.note; };
    this.pnSlider = mkSlider($('pn-diff'), { min: 0, max: 3, value: pn.diff, labels: DIFFS.map(d => d.name), onChange: v => { pn.diff = v; localStorage.setItem('tk_diff', v); note(); } }); note();
    $('pn-start').onclick = () => { if (pn.page === 1) { pn.page = 2; this.paintPlayNow(); } else this.startQuick(); };
    $('pn-back').onclick = () => { if (pn.page > 1) { pn.page--; this.paintPlayNow(); } else { Preview.stopSpin(); this.show('menu'); } };
    // ---- settings ----
    const sw = $('swap'), db = $('dbg'), dm = $('dmode');
    const MODES = { point: 'Point & go', tank: 'Tank stick', tap: 'Tap to move', one: 'One thumb, auto-fire', one2: 'One thumb, fire on release' }, ORDER = ['point', 'tank', 'tap', 'one', 'one2'];
    const nextMode = () => { this.inp.mode = ORDER[(ORDER.indexOf(this.inp.mode) + 1) % ORDER.length]; localStorage.setItem('tk_drive', this.inp.mode); this.inp.reset(); this.goal = null; this.goalPath = null; upd(); };
    dm.onclick = nextMode; $('p-dmode').onclick = nextMode;   // v40 (Logan): switch controls from the pause menu too
    const upd = () => { dm.textContent = 'Driving: ' + (MODES[this.inp.mode] || MODES.point); $('p-dmode').textContent = 'Controls: ' + (MODES[this.inp.mode] || MODES.point); sw.style.display = this.inp.mode === 'tap' || this.inp.oneThumb() ? 'none' : ''; sw.textContent = 'Aim/fire stick: ' + (this.inp.aimRight ? 'RIGHT thumb' : 'LEFT thumb'); db.textContent = 'Hit details: ' + (this.debug ? 'ON' : 'OFF'); };
    sw.onclick = () => { this.inp.aimRight = !this.inp.aimRight; localStorage.setItem('tk_aimside', this.inp.aimRight ? 'right' : 'left'); upd(); };
    db.onclick = () => { this.debug = !this.debug; localStorage.setItem('tk_debug', this.debug ? '1' : '0'); upd(); };
    upd();
    this.showTier = localStorage.getItem('tk_showtier') === '1';
    const bs = $('saver'), bsp = () => { bs.textContent = 'Battery saver: ' + (this.saver ? 'ON (30 fps)' : 'OFF (60 fps)'); };
    this.saver = localStorage.getItem('tk_saver') === '1'; this.r.setSaver(this.saver);
    bs.onclick = () => { this.saver = !this.saver; localStorage.setItem('tk_saver', this.saver ? '1' : '0'); this.r.setSaver(this.saver); bsp(); }; bsp();
    const st = $('showtier'), stp = () => { st.textContent = 'Show bot skill in battle: ' + (this.showTier ? 'ON' : 'OFF'); };
    st.onclick = () => { this.showTier = !this.showTier; localStorage.setItem('tk_showtier', this.showTier ? '1' : '0'); stp(); }; stp();
    $('ver').textContent = VERSION;
    // ---- in-battle overlays ----
    $('resume').onclick = () => this.setPaused(false);
    $('restart').onclick = () => this.replay();
    $('quit').onclick = () => this.leaveBattle(true);
    $('again').onclick = () => { if (this.battle && this.battle.kind === 'campaign') this.leaveBattle(false); else this.replay(); };
    $('change').onclick = () => { this.game = null; this.show('menu'); };
    // ---- pick your tank in the arena (campaign) ----
    $('pick-prev').onclick = () => this.pickStep(-1); $('pick-next').onclick = () => this.pickStep(1);
    $('pick-go').onclick = () => { if (!this.pre || this.pre.phase !== 'pick') return; $('pick').classList.add('hidden'); this.pre = { phase: 'count', t: 3, total: 3, z0: this.pre.z0 }; };
  },
  paintPlayNow() {
    const $ = id => document.getElementById(id), pn = this.pn, N = NATIONS[pn.nation], col = this.colOf(pn.color);
    if (!N.tanks.includes(pn.tank)) pn.tank = N.m6;
    $('pn-p1').classList.toggle('hidden', pn.page !== 1); $('pn-p2').classList.toggle('hidden', pn.page !== 2);
    $('pn-h').textContent = pn.page === 1 ? 'Your tank' : 'Difficulty'; $('pn-stepn').textContent = pn.page + ' / 2'; $('pn-start').textContent = pn.page === 1 ? 'NEXT' : 'START BATTLE';
    if (pn.page !== 1) { Preview.stopSpin(); return; }
    const cs = $('pn-colors'); cs.innerHTML = '';
    for (const c of CAMP.colors) { const b = document.createElement('button'); b.id = 'pc-' + c.key; b.className = 'sw' + (c.key === pn.color ? ' on' : ''); b.style.background = c.col; b.title = c.name; b.onclick = () => { pn.color = c.key; localStorage.setItem('tk_color', c.key); this.paintPlayNow(); }; cs.appendChild(b); }
    const seg = $('pn-nations'); seg.innerHTML = '';
    for (const n of Object.keys(NATIONS)) { const b = document.createElement('button'); b.textContent = n.toUpperCase(); b.id = 'nat-' + n; if (n === pn.nation) b.className = 'on'; b.onclick = () => { pn.nation = n; localStorage.setItem('tk_nation', n); this.paintPlayNow(); }; seg.appendChild(b); }
    const d = TANKS[pn.tank]; $('pn-name').innerHTML = '<small>' + (d.cls === 'light' ? 'Light tank' : 'Tier ' + tierNo(d.tier) + ' ' + d.cls) + '</small>' + d.name; $('pn-rate').innerHTML = rateBars(d) + (this.autoCannonNote(pn.tank) ? '<div class="pk-auto">' + this.autoCannonNote(pn.tank) + '</div>' : '');
    try { Preview.spin($('pn-spin'), pn.tank, col); } catch (e) { console.warn('preview', e); }
    const el = $('pn-cards'); el.innerHTML = ''; el.classList.add('t7');   // v59: one row per tier - light + tier 1, then tier 2, then tier 3
    for (const k of N.tanks) { const t = TANKS[k], c = document.createElement('button'); c.className = 'tcard' + (k === pn.tank ? ' on' : '') + (t.tier >= 7 ? ' wide' : ''); c.id = 'card-' + k; let img = ''; try { img = Preview.tankImg(k, col, 150, 84); } catch (e) { }
      c.innerHTML = (img ? '<img alt="" src="' + img + '">' : '') + '<b>' + t.name + '</b><small>' + (t.cls === 'light' ? 'Light' : 'Tier ' + tierNo(t.tier) + ' ' + t.cls) + '</small>' + (this.autoCannonNote(k) ? '<em class="autoc">AUTO CANNON</em>' : ''); c.onclick = () => { pn.tank = k; localStorage.setItem('tk_tank', k); this.paintPlayNow(); }; el.appendChild(c); }
  },
  // v44: with 'one thumb, fire on release' a light tank fires by itself - say so wherever you pick a tank
  autoCannonNote(key) { return this.inp.mode === 'one2' && TANKS[key].cls === 'light' ? 'Light tanks have auto cannons and with your control selection will fire automatically.' : ''; },
  colOf(key) { return (CAMP.colors.find(c => c.key === key) || CAMP.colors[4]).col; },
  // the enemy team wears the color furthest from yours
  oppOf(key) { return { red: 'blue', orange: 'blue', green: 'red', blue: 'red', purple: 'orange' }[key] || 'red'; },   // v47: yellow removed (clashed with the gold 'your turn' highlight)
  startQuick() { const pn = this.pn; Preview.stopSpin(); this.battle = { kind: 'quick' }; this.launch({ map: MAP_KINDS[(Math.random() * MAP_KINDS.length) | 0], playerTank: pn.tank, vets: DIFFS[pn.diff].vets, colors: { a: this.colOf(pn.color), b: this.colOf(this.oppOf(pn.color)) } }, { countdown: 3 }); },
  // debug / tests: ?tank=e8 starts straight away with the old 2/2/2 bot mix (add &cd=1 for the countdown)
  start(key) { this.battle = { kind: 'debug', key: key }; this.lastKey = key; this.launch({ playerTank: key }, { countdown: this.params.has('cd') ? 3 : 0 }); },
  replay() { const b = this.battle; if (!b || b.kind === 'quick') this.startQuick(); else if (b.kind === 'debug') this.start(b.key); },
  // o.countdown = seconds of 3-2-1 before the start; o.pick = first choose which of your tanks to drive (arrows + GO)
  launch(gopt, o) {
    o = o || {}; const seed = this.params.get('seed') ? +this.params.get('seed') : undefined;
    if (this.params.get('map')) gopt = Object.assign({}, gopt, { map: this.params.get('map') });   // tests: ?map=castle
    this.game = new Game(Object.assign({ autoplay: this.params.has('auto'), seed: seed }, gopt));
    this.r.setGame(this.game); this.hud.setGame(this.game); this.inp.reset();
    const ff = +this.params.get('ff') || 0; for (let i = 0; i < ff * 30 && !this.game.over; i++) this.game.update(1 / 30); this.game.events.length = 0; // test: fast-forward
    this.lockT = null; this.goal = null; this.goalPath = null; this.paused = false; this.endShown = false; this.endT = 0; this.spec = null; this.deadT = 0; this.specDeadT = 0; this.goT = 0;
    this.pre = o.pick ? { phase: 'pick', z0: 1.3 } : o.countdown ? { phase: 'count', t: o.countdown, total: o.countdown, z0: 1.7 } : null;
    this.show('none');
    const camp = this.battle && this.battle.kind === 'campaign';
    document.getElementById('restart').classList.toggle('hidden', camp); document.getElementById('quit').textContent = camp ? 'Forfeit battle (counts as a loss)' : 'Quit to menu';
    document.getElementById('again').textContent = camp ? 'CONTINUE' : 'PLAY AGAIN'; document.getElementById('change').classList.toggle('hidden', camp);
    if (o.pick) { document.getElementById('pick').classList.remove('hidden'); this.paintPick(); }
  },
  pickStep(d) { const g = this.game; if (!g || !this.pre || this.pre.phase !== 'pick') return; const L = g.tanks.filter(t => t.team === g.playerTeam), i = L.indexOf(g.player); g.setPlayer(L[(i + d + L.length) % L.length]); this.r.recolorTanks(); this.paintPick(); },
  paintPick() { const g = this.game, L = g.tanks.filter(t => t.team === g.playerTeam); document.getElementById('pick-info').innerHTML = '<div class="pk-map">' + MAP_NAMES[g.map.kind] + '</div><div class="pk-h">Choose your tank \u00b7 ' + (L.indexOf(g.player) + 1) + ' of ' + L.length + '</div>' + tankCardHTML(g.player.key) + (this.autoCannonNote(g.player.key) ? '<div class="pk-auto">' + this.autoCannonNote(g.player.key) + '</div>' : '') + (this.battle && this.battle.enemyText ? '<div class="pk-e">' + this.battle.enemyText + '</div>' : ''); },
  // leave the battle: back to the menu (play now) or report the result to the campaign (a forfeit is a loss)
  leaveBattle(forfeit) {
    const b = this.battle, g = this.game; this.game = null; this.pre = null; document.getElementById('pick').classList.add('hidden');
    if (b && b.kind === 'campaign') CampUI.battleDone(forfeit || !g ? 'loss' : g.result, g); else this.show('menu');
  },
  setPaused(p) { if (!this.game || this.game.over) return; this.paused = p; this.inp.reset(); this.show(p ? 'pause' : 'none'); if (!p && this.pre && this.pre.phase === 'pick') document.getElementById('pick').classList.remove('hidden'); },
  showEnd() {
    this.endShown = true; const g = this.game;
    const title = { win: 'VICTORY', loss: 'DEFEAT', draw: 'DRAW' }[g.result];
    const el = document.getElementById('endbody'), C = g.colors || { a: '#3f8fe0', b: '#d9483e' };
    // v54 (Logan): a scoreboard instead of your own stats - every tank on both teams, the damage it did, survived or destroyed
    const team = (tm, label) => { const col = tm === 0 ? C.a : C.b, L = g.tanks.filter(t => t.team === tm).sort((a, b) => b.stats.dmg - a.stats.dmg), tot = L.reduce((s, t) => s + t.stats.dmg, 0);
      return '<div class="sb"><div class="sb-h" style="border-color:' + col + '"><b style="color:' + col + '">' + label + '</b><span>' + L.filter(t => t.alive).length + ' of ' + L.length + ' left \u00b7 ' + tot + ' damage</span></div>' +
        L.map(t => { let img = ''; try { img = Preview.tankImg(t.d.key, col, 96, 54); } catch (e) { }
          return '<div class="sb-r' + (t.alive ? '' : ' dead') + (t === g.player ? ' me' : '') + '">' + (img ? '<img alt="" src="' + img + '">' : '<span class="sb-i"></span>') + '<div class="sb-n">' + t.d.name + (t === g.player ? ' <i>YOU</i>' : '') +
            '<small>' + (t.alive ? 'Survived' : 'Destroyed') + (t.stats.kills ? ' \u00b7 ' + t.stats.kills + ' kill' + (t.stats.kills > 1 ? 's' : '') : '') + '</small></div><div class="sb-d">' + t.stats.dmg + '<small>damage</small></div></div>'; }).join('') + '</div>'; };
    el.innerHTML = '<div class="res ' + g.result + '">' + title + '</div>' + (this.battle && this.battle.endNote ? '<div class="sub" style="font-size:14px">' + this.battle.endNote(g) + '</div>' : '') +
      team(g.playerTeam, 'Your team') + team(1 - g.playerTeam, 'Enemy team') +
      '<div class="sub">Battle time ' + Math.floor(g.endTime / 60) + ':' + String(Math.floor(g.endTime % 60)).padStart(2, '0') + '</div>';
    this.show('end');
  },
  // spectating after death: next living ally after cur (wraps); null when nobody is left
  nextAlly(cur) { const g = this.game, L = g.tanks.filter(t => t.team === g.playerTeam && t !== g.player && (t.alive || t === cur)); if (!L.length) return null; const i = L.indexOf(cur); for (let k = 1; k <= L.length; k++) { const t = L[(i + k + L.length) % L.length]; if (t.alive) return t; } return null; },
  loop(ts) {
    requestAnimationFrame(t => this.loop(t));
    // v19 battery: never draw faster than 60 fps (120 Hz iPhones), 30 fps in battery-saver mode; skipped frames carry their time over
    if (ts - this.last < (this.saver ? 1000 / 30 : 1000 / 60) - 4) return;
    const dt = Math.min(this.saver ? 0.07 : 0.05, Math.max(0, (ts - this.last) / 1000)); this.last = ts;
    const g = this.game; if (!g) { if (this.screen === 'camp') { try { CampUI.tick(dt); CampScene.frame(this.r.gl, dt); } catch (err) { showErr(err); this.screen = 'err'; } } return; }
    try {
      // v18: once the player is dead (match still running) a big button runs the game fast while held
      // v19: 10x, on the aim-thumb side (right by default) where the thumb already rests
      const dead = !g.player.alive && !g.over, inp = this.inp, pre = this.pre;
      const th = inp.thumb, W = window.innerWidth, H = window.innerHeight, sx = inp.aimRight ? W * 0.75 : W * 0.25;
      inp.ffBtn = dead && !this.paused ? { x: th && (inp.aimRight ? th.x > W / 2 : th.x < W / 2) ? clamp(th.x, 60, W - 60) : sx, y: clamp(th ? th.y : H - this.hud.safeBot - 150, H * 0.55, H - this.hud.safeBot - 60), r: 50 } : null;
      if (!inp.ffBtn) inp.ff.active = false;
      // v32: NEXT TANK button on the other thumb while dead (shown when there is another living ally to watch)
      const nx = inp.ffBtn ? this.nextAlly(this.spec) : null; inp.specBtn = nx && nx !== this.spec ? { x: W - inp.ffBtn.x, y: inp.ffBtn.y, r: 40 } : null;
      // v32: 3-2-1 before the start (camera eases in from above); nothing moves until it ends
      if (pre && !this.paused && pre.phase === 'count') { pre.t -= dt; if (pre.t <= 0) { this.pre = null; this.goT = 1; this.r.shFit = null; } }
      if (this.goT > 0 && !this.paused) this.goT -= dt;
      { const q = this.pre; let z = 1; if (q) { const f = q.phase === 'pick' ? 1 : clamp(q.t / q.total, 0, 1); z = 1 + (q.z0 - 1) * f * f * (3 - 2 * f); } this.r.zoom = z; }
      const speed = inp.ffBtn && inp.ff.active ? 10 : 1, sdt = dt * speed; this.speed = speed;
      if (!this.paused && !this.pre) { this.applyInput(g); const n = Math.ceil(sdt / 0.034); for (let i = 0; i < n; i++) g.update(sdt / n); } else inp.consumeFire();
      const evs = g.events.splice(0, g.events.length), me = g.player;
      let focus = me;
      // v32: stay on your wreck for 5 s, then watch an ally (NEXT TANK switches sooner / to another); a watched tank that dies is held 2 s
      if (!me.alive) {
        const adv = this.paused || g.over ? 0 : sdt; this.deadT += adv;
        if (this.spec && !this.spec.alive) { this.specDeadT += adv; if (this.specDeadT > 2) { this.spec = this.nextAlly(this.spec) || this.spec; this.specDeadT = 0; } }
        else if (!this.spec && this.deadT > 5) this.spec = this.nextAlly(null);
        focus = this.spec || me;
      }
      this.hud.onEvents(evs, me, this.debug);
      const pdt = this.paused ? 0 : this.pre ? dt : sdt;
      // v19 battery: paused / end screen -> redraw at ~2 fps instead of 60 (the overlay covers the view anyway)
      const idle = this.paused || this.endShown; this.idleT = idle ? (this.idleT || 0) + dt : 0;
      if (idle && this.idleT < 0.5 && this.drewIdle) { window.__state && (window.__state.idle = true); return; }
      this.drewIdle = idle; if (idle) this.idleT = 0;
      this.r.frame(pdt, evs, g.playerTeam, focus, focus.alive ? focus.tur : focus.h);
      this.hud.draw(pdt, this.r, me, focus, this.inp, { debug: this.debug, showTier: this.showTier, goal: this.goal, path: this.goalPath, pathI: this.pathI, pre: this.pre, go: this.goT, specIn: !me.alive && !this.spec && !g.over && this.nextAlly(null) ? Math.max(0, 5 - this.deadT) : 0 });
      if (g.over && !this.endShown) { if (this.battle && this.battle.kind === 'campaign') CampUI.battleEnded(g); this.endT += dt; if (this.endT > 2.2) this.showEnd(); }   // v56: the campaign keeps the result at once
      window.__state = { pre: this.pre ? this.pre.phase : null, t: g.time, over: g.over, result: g.result, alive: [g.alive(0), g.alive(1)], hp: me.hp, frames: (window.__state ? window.__state.frames : 0) + 1 };
    } catch (err) { showErr(err); this.game = null; }
  },
  // tap-to-move: drive along a nav path to the tapped point; short moves backwards reverse (front stays toward the enemy)
  tapDrive(g, me, c) {
    const d = this.inp.dest;
    if (d.fresh) { d.fresh = false; const w = this.r.screenToGround(d.x, d.y); if (w) { const gx = clamp(w.x, 2, g.map.W - 2), gy = clamp(w.y, 2, g.map.H - 2); if (!this.goal || Math.hypot(gx - this.goal.x, gy - this.goal.y) > 1.5) { this.goal = { x: gx, y: gy }; if (!this.pathT || g.time - this.pathT > 0.25) { this.goalPath = g.nav.findPath(me.x, me.y, gx, gy); this.pathI = 0; this.pathT = g.time; } } } }
    c.throttle = 0; if (!this.goal) return;
    if (!this.goalPath || (g.time - this.pathT > 1.5)) { this.goalPath = g.nav.findPath(me.x, me.y, this.goal.x, this.goal.y); this.pathI = 0; this.pathT = g.time; }
    const path = this.goalPath; if (!path || !path.length) { this.goal = null; return; }
    let p = path[Math.min(this.pathI, path.length - 1)];
    while (this.pathI < path.length - 1 && Math.hypot(p.x - me.x, p.y - me.y) < 2.5) { this.pathI++; p = path[this.pathI]; }
    const dg = Math.hypot(this.goal.x - me.x, this.goal.y - me.y);
    if (dg < 1.8) { this.goal = null; this.goalPath = null; return; }
    c.moveAngle = Math.atan2(p.y - me.y, p.x - me.x); c.throttle = dg < 6 ? 0.5 : 1;
    c.revIn = dg < 14 ? 110 : 175; c.revOut = dg < 14 ? 70 : 150;
  },
  applyInput(g) {
    const me = g.player; if (!me.alive || me.brain) { this.inp.consumeFire(); return; }
    const c = me.ctrl, mode = this.inp.mode; c.holdHeading = null; c.drive = null; c.revIn = 135; c.revOut = 125;   // v23: back up only when pushing within 45 deg of straight behind (10 deg hysteresis)
    if (mode === 'tank') { c.drive = this.inp.driveTank(); c.throttle = 0; }
    else if (mode === 'tap') this.tapDrive(g, me, c);
    else { const dc = this.inp.driveCmd(); if (dc) { c.moveAngle = dc.angle; c.throttle = dc.throttle; } else c.throttle = 0; }
    // auto-aim (v8): lock the closest spotted enemy we can actually hit; keep it while it stays hittable.
    // If it ducks behind cover (no shot for 0.5 s) and another enemy can be hit, switch automatically.
    // Tap an enemy tank or the SWITCH button to pick manually (Q/E on keyboard).
    const tp = g.turretPos(me), targets = g.tanks.filter(e => e.alive && e.team !== me.team && g.visibleTo(me.team, e) && g.inViewBox(me, e) && Math.hypot(e.x - tp.x, e.y - tp.y) < CFG.shellRange);
    if (!this.shotT || g.time - this.shotT > 0.15 || g.time < this.shotT) { this.shotT = g.time; this.shots = new Map(); for (const e of targets) this.shots.set(e, g.softSpot(me, e)); }
    const spotOf = e => (this.shots && this.shots.get(e)) || null, hasShot = e => !!spotOf(e);
    const closest = list => { let best = null, bd = 1e9; for (const e of list) { const d = Math.hypot(e.x - me.x, e.y - me.y); if (d < bd) { bd = d; best = e; } } return best; };
    if (this.lockT && !targets.includes(this.lockT)) this.lockT = null;
    if (targets.length && !this.lockT) this.lockT = closest(targets.filter(hasShot)) || closest(targets);
    this.inp.pickTank = (sx, sy) => { let best = null, bd = 38; for (const e of targets) { if (e === this.lockT) continue; const q = this.r.project(e.x, e.y, 1.2); const d = Math.hypot(q.x - sx, q.y - sy); if (q.ok && d < bd) { bd = d; best = e; } } return best; };
    if (this.inp.picked) { if (targets.includes(this.inp.picked)) { this.lockT = this.inp.picked; this.pickT = g.time; } this.inp.picked = null; }
    const sw = this.inp.consumeSwipe();
    if (sw && targets.length > 1) { const s = targets.slice().sort((a, b) => a.x - b.x), i = s.indexOf(this.lockT); this.lockT = s[((i + Math.sign(sw)) % s.length + s.length) % s.length]; this.pickT = g.time; }
    if (this.lockT !== this.lockPrev) { this.lockPrev = this.lockT; this.lockShotT = g.time; }
    if (this.lockT) {
      if (hasShot(this.lockT)) this.lockShotT = g.time;
      else if (g.time - this.lockShotT > 0.5 && g.time - (this.pickT || -99) > 1.5) { const alt = closest(targets.filter(e => e !== this.lockT && hasShot(e))); if (alt) { this.lockT = this.lockPrev = alt; this.lockShotT = g.time; } }
    }
    this.inp.autoAim = targets.length > 0; this.inp.showSwitch = false;   // v15: switch button removed at Logan's request - tap a tank to switch
    this.hud.lock = this.lockT; this.hud.nTargets = targets.length; this.hud.targets = targets; this.hud.lockShot = this.lockT ? hasShot(this.lockT) : false;
    if (this.lockT) {
      // aim at the softest exposed part; if it just ducked out of sight, keep aiming where it was last exposed
      const e = this.lockT, sp = spotOf(e);
      if (sp) this.lastSpot = { e: e, fx: sp.fx, fy: sp.fy, t: g.time };
      const ls = sp || (this.lastSpot && this.lastSpot.e === e && g.time - this.lastSpot.t < 4 ? this.lastSpot : null);
      const c2 = Math.cos(e.h), s2 = Math.sin(e.h), hl = e.d.len / 2 * (ls ? ls.fx : 0), hw = e.d.wid / 2 * (ls ? ls.fy : 0);
      const ax = e.x + c2 * hl - s2 * hw, ay = e.y + s2 * hl + c2 * hw, d = Math.hypot(ax - tp.x, ay - tp.y), tt = d / (me.d.gun.shellV * CFG.shellSpeedScale);
      c.aimAngle = Math.atan2(ay + e.vy * tt - tp.y, ax + e.vx * tt - tp.x); c.turnRate = null; c.aimRate = 1;
      // v44: your heavy, a light circling within 25 m and you're not driving: the hull swings with the turret to keep up (drive to override)
      if (me.d.cls === 'heavy' && e.d.cls === 'light' && !c.drive && c.throttle <= 0.12 && Math.hypot(e.x - me.x, e.y - me.y) < 25 && Math.abs(angNorm(me.tur - c.aimAngle)) > 8 * DEG) c.holdHeading = c.aimAngle;
    } else if (this.inp.oneThumb()) { c.aimAngle = me.h; c.aimRate = 0.5; c.turnRate = null;   // v40 one thumb: with nothing to shoot at, the gun faces where the hull points
    } else {
      // no targets: right thumb is a joystick again - push the way the gun should point, further = faster, dead zone in the middle
      const ac = this.inp.aimCmd();
      if (ac) { c.aimAngle = ac.a; c.aimRate = ac.rate; c.turnRate = null; }
      else if (this.inp.aim.active) { c.turnRate = 0; c.aimAngle = null; }
      else { c.turnRate = this.inp.aimTurn(); c.aimAngle = null; }
    }
    // v44 (Logan): on 'one thumb, fire on release' a LIGHT tank uses the auto cannon instead (it is usually circling - no time to let go)
    const autoCannon = mode === 'one' || (mode === 'one2' && me.d.cls === 'light'); this.inp.noReleaseFire = mode === 'one2' && me.d.cls === 'light';
    if (this.inp.consumeFire()) { if (me.reload > 0) this.hud.warn = 0.8; else c.fire = true; }
    // v40 (Logan): one thumb + auto-fire - loaded, and the aim shows green or yellow on an enemy (pen chance over 30%): it fires
    if (autoCannon && me.reload <= 0 && !c.fire) { const tr = g.aimTrace(me, me.team); if (tr.tank && tr.p > 0.3) c.fire = true; }
    // v28 lights fire by themselves: loaded, the shot would hit the locked target, and the aim circle there is under ~1.3 m
    // v39 (Logan): no more auto-fire for the player's light tank - it fires on your tap like the rest (v28-v38 fired by itself)
  },
};
function showErr(err) { const el = document.getElementById('err'); el.style.display = 'block'; el.textContent = 'ERROR (screenshot this): ' + (err && (err.stack || err.message) || err); }
window.addEventListener('error', e => showErr(e.error || e.message));
window.addEventListener('unhandledrejection', e => showErr(e.reason));
window.App = App; window.Preview = Preview;
try { App.init(); } catch (err) { showErr(err); }
