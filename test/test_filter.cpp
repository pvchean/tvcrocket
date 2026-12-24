// Host test of the filter alone: Monte Carlo runs with known truth.
// "consistency" is mean (velocity error^2 / P): about 1 = honest covariance.
#include <stdio.h>
#include <deque>
#include <random>
#include <thread>
#include <vector>
#include "../eskf_core.h"
using namespace eskf;
struct Case {
  const char* name; bool check = true;
  float F = 50, dip = 60, hardUt = 0, decl = 0;  // field [uT, deg, uT, deg]
  float bgDrift = 0, scale = 0;                  // deg/s per s, fraction
  int lag = 0, lagErr = 0;                       // GPS delay, and unknown part [5 ms samples]
  float lever = 0;                               // GPS antenna offset along body x and z [m]
  float outlier = 0, gap = 0;                    // share of 30 m / 8 m/s bad fixes; GPS outage [s]
  float vib = 0;                                 // accel vibration, extra white noise [m/s^2 rms]
  bool mag = true;
  float limT = .7f, limY = 3, limV = .12f, limC = 2.5f;
};
static EskfConfig cfg() {   // same values as makeConfig() in landingrocket.ino
  EskfConfig c{}; c.arw = .01f * kDeg2Rad; c.vrw = 300e-6f * kGravity; c.bg_rw = 4e-4f; c.ba_rw = 5e-4f;
  c.r_gps_pos = 2.12f; c.r_gps_vel = .074f; c.r_yaw = 5 * kDeg2Rad; c.p0_att = .1f; c.p0_vel = .5f;
  c.p0_pos = 5; c.p0_bg = .2f * kDeg2Rad; c.p0_ba = .06f * kGravity;
#ifndef BASELINE
  c.vrw = 900e-6f * kGravity; c.gyro_sf = .03f; c.accel_sf = .01f; c.gate_sigma = 5; c.max_reject = 10;
#endif
  return c;
}
struct Result { double T, M, Y, V, C, W; bool sane, ok; };
static Result run(const Case& c, int seeds) {
  const float dt = .005f; double st = 0, sy = 0, sv = 0, cons = 0, mt = 0, wv = 0; long n = 0; bool sane = true;
  for (int r = 0; r < seeds; ++r) {
    std::mt19937 g(100 + r); std::normal_distribution<float> G(0, 1); std::uniform_real_distribution<float> U(0, 1);
    auto V = [&](float s) { const float a = G(g), b = G(g), d = G(g); return v3(s * a, s * b, s * d); };
    const Vec3 bg0 = V(1.5f * kDeg2Rad), ba = V(.2f), hi = normalized(V(1)) * c.hardUt, sf = V(c.scale), as = V(c.scale);
    const Vec3 lev = v3(c.lever, 0, -c.lever); const float I = c.dip * kDeg2Rad, D = c.decl * kDeg2Rad;
    const Vec3 mn = v3(c.F * cosf(I) * cosf(D), c.F * cosf(I) * sinf(D), c.F * sinf(I));
    Quat q = quatFromEuler(.05f, -.04f, .7f); Vec3 v{0, 0, 0}, p{0, 0, 0};
    EskfConfig k0 = cfg();
#ifndef BASELINE
    k0.gps_lever = lev;
#endif
    Eskf f(k0); std::deque<Vec3> hp, hv;
    f.init(p, v, qRotate(qConj(q), v3(0, 0, -kGravity)) + ba, qRotate(qConj(q), mn) + hi + V(.6f), D, bg0 + V(3e-4f));
    for (int k = 0; k < 90 * 200; ++k) {
      const float t = k * dt, s = t > 5 ? t - 5 : 0, A = t > 5 ? 1 : 0;
      const Quat q2 = quatFromEuler(.05f + .15f * sinf(.9f * s), -.04f + .12f * sinf(.7f * s), .7f + .5f * sinf(.2f * s));
      Quat d = qMul(qConj(q), q2); if (d.w < 0) d = {-d.w, -d.x, -d.y, -d.z};
      const Vec3 w = v3(d.x, d.y, d.z) * (2 / dt), a = v3(1.5f * cosf(.5f * s), cosf(.8f * s), .8f * cosf(.6f * s)) * A;
      q = q2; v = v + a * dt; p = p + v * dt;
      const Vec3 bg = bg0 + v3(1, -1, 1) * (c.bgDrift * kDeg2Rad * t), ws = v3(w.x * (1 + sf.x), w.y * (1 + sf.y), w.z * (1 + sf.z));
      const Vec3 sa = qRotate(qConj(q), a - v3(0, 0, kGravity));
      f.predict(ws + bg + V(.01f * kDeg2Rad / sqrtf(dt)), v3(sa.x * (1 + as.x), sa.y * (1 + as.y), sa.z * (1 + as.z)) + ba + V(300e-6f * kGravity / sqrtf(dt)) + V(c.vib), dt);
      hp.push_back(p + qRotate(q, lev)); hv.push_back(v + qRotate(q, cross(w, lev)));
      if ((int)hp.size() > c.lag + 1) { hp.pop_front(); hv.pop_front(); }
      if (k % 40 == 39 && !(c.gap > 0 && t > 50 && t < 50 + c.gap)) {
        Vec3 mp = hp.front() + V(2.12f), mv = hv.front() + V(.074f);
        if (U(g) < c.outlier) { mp = mp + normalized(V(1)) * 30.0f; mv = mv + normalized(V(1)) * 8.0f; }
#ifdef BASELINE
        f.updateGps(mp, mv);
#else
        f.updateGps(mp, mv, 0, 0, 0, (c.lag - c.lagErr) * dt);
#endif
      }
      if (c.mag && k % 25 == 24) f.updateMag(qRotate(qConj(q), mn) + hi + V(.6f), D);
      if (k > 6000 && k % 20 == 0) {
        Quat z = qMul(q, qConj(f.attitude())); if (z.w < 0) z = {-z.w, -z.x, -z.y, -z.z};
        const double tt = 4.0 * (z.x * z.x + z.y * z.y); st += tt; mt = fmax(mt, tt); sy += 4.0 * z.z * z.z;
        const Vec3 dv = v - f.velocity(); sv += dot(dv, dv); wv = fmax(wv, norm(dv));
        cons += (dv.x * dv.x / f.cov()[3][3] + dv.y * dv.y / f.cov()[4][4] + dv.z * dv.z / f.cov()[5][5]) / 3; n++;
        for (int i = 0; i < kNx; ++i) if (!(f.cov()[i][i] > 0)) sane = false;
      }
    }
  }
  Result R{sqrt(st / n) * 57.3, sqrt(mt) * 57.3, sqrt(sy / n) * 57.3, sqrt(sv / n), cons / n, wv, sane, false};
  R.ok = sane && R.T < c.limT && R.Y < c.limY && R.V < c.limV && R.C < c.limC; return R;
}
int main() {
  std::vector<Case> cs; auto add = [&](const char* n) -> Case& { cs.push_back(Case{}); cs.back().name = n; return cs.back(); };
  add("ideal field");
  { Case& c = add("48 uT, dip 66 deg"); c.F = 48; c.dip = 66; }
  add("declination 12 deg").decl = 12;
  add("gyro drift 0.6 deg/s/min").bgDrift = .01f;
  { Case& c = add("no magnetometer"); c.mag = false; }
  add("IMU scale error 3 %").scale = .03f;
  add("vibration 1 m/s^2 rms").vib = 1;
  add("GPS 120 ms late, known").lag = 24;
  add("GPS antenna 0.5 m off").lever = .5f;
  add("GPS 3 % bad fixes").outlier = .03f;
  { Case& c = add("GPS outage 10 s"); c.gap = 10; c.limV = .6f; c.limT = 1.2f; }
  { Case& c = add("info: hard iron 5 uT"); c.hardUt = 5; c.check = false; }
  { Case& c = add("info: GPS delay 50 ms wrong"); c.lag = 24; c.lagErr = 10; c.check = false; }
  std::vector<Result> rs(cs.size()); std::vector<std::thread> th;
  unsigned W = std::thread::hardware_concurrency() / 2; if (W < 1) W = 1;
  for (unsigned w = 0; w < W; ++w) th.emplace_back([&, w] { for (size_t i = w; i < cs.size(); i += W) rs[i] = run(cs[i], 20); });
  for (auto& t : th) t.join();
  int fails = 0;
  for (size_t i = 0; i < cs.size(); ++i) {
    const Result& r = rs[i]; if (cs[i].check && !r.ok) fails++;
    printf("%-28s tilt rms %.2f max %.2f | yaw rms %.2f deg | vel rms %.3f max %.2f m/s | consistency %.1f  %s\n",
           cs[i].name, r.T, r.M, r.Y, r.V, r.W, r.C, !cs[i].check ? "" : r.ok ? "PASS" : "FAIL");
  }
  return fails != 0;
}
