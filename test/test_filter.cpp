// Host test of the filter alone: Monte Carlo runs with known truth.
// "consistency" is mean (velocity error^2 / P): about 1 = honest covariance.
#include <stdio.h>
#include <deque>
#include <random>
#include "../eskf_core.h"
using namespace eskf;
struct Case { const char* name; float F, dip, hardUt, decl, bgDrift; int gpsLag; bool mag, check; };
static EskfConfig cfg() {   // same values as makeConfig() in landingrocket.ino
  EskfConfig c{}; c.arw = .01f * kDeg2Rad; c.vrw = 300e-6f * kGravity; c.bg_rw = 2e-4f; c.ba_rw = 5e-4f;
  c.r_gps_pos = 2.12f; c.r_gps_vel = .074f; c.r_yaw = 5 * kDeg2Rad; c.p0_att = .1f; c.p0_vel = .5f;
  c.p0_pos = 5; c.p0_bg = .2f * kDeg2Rad; c.p0_ba = .06f * kGravity; return c;
}
int main() {
  const float dt = .005f; int fails = 0;
  const Case cs[] = {
    {"ideal field", 50, 60, 0, 0, 0, 0, true, true}, {"48 uT, dip 66 deg", 48, 66, 0, 0, 0, 0, true, true},
    {"declination 12 deg", 50, 60, 0, 12, 0, 0, true, true}, {"gyro drift 0.6 deg/s/min", 50, 60, 0, 0, .01f, 0, true, true},
    {"no magnetometer", 50, 60, 0, 0, 0, 0, false, true},
    {"info: hard iron 5 uT", 50, 60, 5, 0, 0, 0, true, false}, {"info: GPS 100 ms late", 50, 60, 0, 0, 0, 20, true, false}};
  for (const Case& c : cs) {
    double st = 0, sy = 0, sv = 0, cons = 0, mt = 0, jump = 0; long k2 = 0, nj = 0; bool sane = true;
    for (int r = 0; r < 20; ++r) {
      std::mt19937 g(100 + r); std::normal_distribution<float> G(0, 1);
      auto V = [&](float s) { const float a = G(g), b = G(g), d = G(g); return v3(s * a, s * b, s * d); };
      const Vec3 bg0 = V(1.5f * kDeg2Rad), ba = V(.2f), hi = normalized(V(1)) * c.hardUt;
      const float I = c.dip * kDeg2Rad, D = c.decl * kDeg2Rad;
      const Vec3 mn = v3(c.F * cosf(I) * cosf(D), c.F * cosf(I) * sinf(D), c.F * sinf(I));
      Quat q = quatFromEuler(.05f, -.04f, .7f); Vec3 v{0, 0, 0}, p{0, 0, 0}; Eskf f(cfg());
      std::deque<Vec3> hp, hv;
      f.init(p, v, qRotate(qConj(q), v3(0, 0, -kGravity)) + ba, qRotate(qConj(q), mn) + hi + V(.6f), D, bg0 + V(3e-4f));
      for (int k = 0; k < 90 * 200; ++k) {
        const float t = k * dt, s = t > 5 ? t - 5 : 0, A = t > 5 ? 1 : 0;
        const Quat q2 = quatFromEuler(.05f + .15f * sinf(.9f * s), -.04f + .12f * sinf(.7f * s), .7f + .5f * sinf(.2f * s));
        Quat d = qMul(qConj(q), q2); if (d.w < 0) d = {-d.w, -d.x, -d.y, -d.z};
        const Vec3 w = v3(d.x, d.y, d.z) * (2 / dt), a = v3(1.5f * cosf(.5f * s), cosf(.8f * s), .8f * cosf(.6f * s)) * A;
        q = q2; v = v + a * dt; p = p + v * dt;
        const Vec3 bg = bg0 + v3(1, -1, 1) * (c.bgDrift * kDeg2Rad * t);
        f.predict(w + bg + V(.01f * kDeg2Rad / sqrtf(dt)), qRotate(qConj(q), a - v3(0, 0, kGravity)) + ba + V(300e-6f * kGravity / sqrtf(dt)), dt);
        hp.push_back(p); hv.push_back(v); if ((int)hp.size() > c.gpsLag + 1) { hp.pop_front(); hv.pop_front(); }
        if (k % 40 == 39) { const Vec3 b = f.position(); f.updateGps(hp.front() + V(2.12f), hv.front() + V(.074f));
          if (k > 8000) { jump += norm(f.position() - b); nj++; } }
        if (c.mag && k % 25 == 24) f.updateMag(qRotate(qConj(q), mn) + hi + V(.6f), D);
        if (k > 6000 && k % 20 == 0) {
          Quat z = qMul(q, qConj(f.attitude())); if (z.w < 0) z = {-z.w, -z.x, -z.y, -z.z};
          const double tt = 4.0 * (z.x * z.x + z.y * z.y); st += tt; mt = fmax(mt, tt); sy += 4.0 * z.z * z.z;
          const Vec3 dv = v - f.velocity(); sv += dot(dv, dv);
          cons += (dv.x * dv.x / f.cov()[3][3] + dv.y * dv.y / f.cov()[4][4] + dv.z * dv.z / f.cov()[5][5]) / 3; k2++;
          for (int i = 0; i < kNx; ++i) if (!(f.cov()[i][i] > 0)) sane = false;
        }
      }
    }
    const double T = sqrt(st / k2) * 57.3, Y = sqrt(sy / k2) * 57.3, S = sqrt(sv / k2), C = cons / k2;
    const bool ok = sane && T < .5 && Y < 3 && S < .12 && C < 2; if (c.check && !ok) fails++;
    printf("%-26s tilt rms %.2f max %.2f | yaw rms %.2f deg | vel %.3f m/s | consistency %.1f | GPS pos step %.3f m  %s\n",
           c.name, T, sqrt(mt) * 57.3, Y, S, C, jump / nj, !c.check ? "" : ok ? "PASS" : "FAIL");
  }
  return fails != 0;
}
