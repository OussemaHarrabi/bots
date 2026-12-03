#pragma once
#include "sim.hpp"
// Greedy spread-aware policy. Works on the "me" side of State.
struct GP {
    double wNeutral = 1.0, wEnemy = 2.0, wTie = 1.0;
    double survEnemyNb = 0.6;   // value factor for a captured planet touching enemy territory
    double degBonus = 0.04;     // per non-mine neighbour (future expansion)
    double spreadMin = 1.5;     // minimal net gain for a spread
    double keepBias = 0.3;
    double noise = 0.0;
};

static inline unsigned xrs(unsigned& x) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; return x; }

struct GreedyCtx {
    int ctrl[MAXP];
    int cm[MAXP], co[MAXP];
    bool opReach[MAXP];
};

static inline int ctrlOf(int mu, int ou) { return mu > ou ? 1 : (ou > mu ? -1 : 0); }

// value of changing a planet from (mu,ou) to (mu2,ou): in "planet diff" units
static inline double flipVal(int mu, int ou, int mu2, const GP& g) {
    int a = ctrlOf(mu, ou), b = ctrlOf(mu2, ou);
    if (a == b) return 0;
    if (a == -1 && b == 1) return g.wEnemy;
    if (a == -1 && b == 0) return g.wEnemy * 0.5;
    if (a == 0 && b == 1) return (ou == 0 ? g.wNeutral : g.wTie);
    return 0;
}

static inline Action greedyAct(const State& s, const GP& g, unsigned& rng) {
    const int P = s.P;
    GreedyCtx c;
    for (int v = 0; v < P; v++) c.ctrl[v] = ctrlOf(s.myU[v], s.opU[v]);
    for (int v = 0; v < P; v++) {
        int a = 0, b = 0;
        for (int n : s.adj[v]) { if (c.ctrl[n] == 1) a++; else if (c.ctrl[n] == -1) b++; }
        c.cm[v] = a; c.co[v] = b;
        c.opReach[v] = s.opT[v] > 0 && (s.opU[v] > 0 || b > 0);
    }
    auto noiseF = [&]() -> double {
        if (g.noise <= 0) return 0;
        return g.noise * ((xrs(rng) & 1023) / 1023.0 - 0.5);
    };
    // per-planet worth of controlling it (future)
    double worth[MAXP];
    for (int v = 0; v < P; v++) {
        int nonMine = 0;
        for (int n : s.adj[v]) if (c.ctrl[n] != 1) nonMine++;
        double w = 1.0 + g.degBonus * nonMine;
        worth[v] = w;
    }
    // survival factor for a planet where I'd have `mu` units vs ou, given neighbours
    auto surv = [&](int v, int mu) -> double {
        if (!c.opReach[v]) return 1.0;
        int margin = mu - s.opU[v];
        double f = 1.0;
        if (c.co[v] > c.cm[v]) f *= (mu <= 1 ? 0.35 : 0.7);   // attrition
        if (margin <= 1) f *= g.survEnemyNb;
        else if (margin <= 3) f *= 0.85;
        return f;
    };

    Action best; double bestVal = -1e18;
    // spread options: (src, k)  k units assigned to src (0..5)
    struct SO { int x; int k; double val; };
    vector<SO> sopts; sopts.push_back({-1, 0, 0.0});
    for (int x = 0; x < P; x++) {
        if (s.adj[x].empty()) continue;
        for (int keep = 0; keep <= 1; keep++) {
            int k = max(0, 5 + keep - s.myU[x]);
            if (k > 5) continue;
            if (k > 0 && !s.canMe[x]) continue;
            if (keep == 1 && s.myU[x] >= 6) continue;
            double v = 0;
            for (int n : s.adj[x]) {
                double fv = flipVal(s.myU[n], s.opU[n], s.myU[n] + 1, g);
                if (fv > 0) v += fv * worth[n] * surv(n, s.myU[n] + 1);
                else if (c.ctrl[n] == 1) v += 0.08; // reinforcement
            }
            int after = s.myU[x] + k - 5;
            double lossX = 0;
            if (c.ctrl[x] == 1 && ctrlOf(after, s.opU[x]) != 1) lossX = (s.opU[x] > after ? g.wEnemy : 1.0) * worth[x];
            if (c.ctrl[x] != 1 && ctrlOf(after, s.opU[x]) == 1) v += flipVal(s.myU[x], s.opU[x], after, g) * worth[x];
            v -= lossX;
            if (keep == 1) v += g.keepBias * 0;
            v += noiseF();
            if (v >= g.spreadMin) sopts.push_back({x, k, v});
        }
    }
    sort(sopts.begin() + 1, sopts.end(), [](const SO& a, const SO& b) { return a.val > b.val; });
    if (sopts.size() > 7) sopts.resize(7);

    int addU[MAXP];
    for (auto& so : sopts) {
        for (int v = 0; v < P; v++) addU[v] = 0;
        double total = so.val;
        int left = 5;
        Action a; int t = 0;
        if (so.x >= 0) {
            for (int q = 0; q < so.k; q++) a.ids[t++] = so.x;
            left -= so.k; a.spread = so.x;
            for (int n : s.adj[so.x]) addU[n]++;
            addU[so.x] += so.k - 5;
        }
        // fill with captures greedily by value per unit
        bool used[MAXP] = {false};
        if (so.x >= 0 && so.k > 0) used[so.x] = true;
        while (left > 0) {
            double br = 0; int bv = -1, bneed = 0; double bval = 0;
            for (int v = 0; v < P; v++) {
                if (!s.canMe[v] || used[v]) continue;
                int mu = s.myU[v] + addU[v];
                int ou = s.opU[v];
                if (mu > ou) continue;
                int need = ou - mu + 1;
                if (need > left) {
                    // partial: break a tie / reduce enemy lead to 0
                    continue;
                }
                double val = flipVal(s.myU[v] + addU[v], ou, mu + need, g) * worth[v] * surv(v, mu + need) + noiseF() * 0.3;
                double r = val / need;
                if (r > br) { br = r; bv = v; bneed = need; bval = val; }
            }
            if (bv < 0 || br < 0.15) break;
            for (int q = 0; q < bneed; q++) a.ids[t++] = bv;
            left -= bneed; used[bv] = true; addU[bv] += bneed; total += bval;
        }
        // leftovers: reinforce threatened own planets, or stack toward a future spread
        while (left > 0) {
            int bv = -1; double bs = -1e9;
            for (int v = 0; v < P; v++) {
                if (!s.canMe[v]) continue;
                int mu = s.myU[v] + addU[v];
                if (mu <= s.opU[v]) {
                    // contested & behind: add to get closer
                    double sc = 0.5 + 0.1 * (int)s.adj[v].size() - 0.2 * (s.opU[v] - mu);
                    if (sc > bs) { bs = sc; bv = v; }
                    continue;
                }
                double sc = 0;
                int margin = mu - s.opU[v];
                if (c.opReach[v]) sc += 1.5 / (1 + margin);
                int nonMine = 0;
                for (int n : s.adj[v]) if (c.ctrl[n] != 1) nonMine++;
                sc += 0.25 * nonMine;           // spread staging
                if (mu >= 5) sc -= 0.5;
                if (used[v]) sc += 0.4;          // stack on the same planet (no extra tolerance)
                else sc -= 0.3 * (s.myT[v] <= 1 ? 1 : 0);
                if (sc > bs) { bs = sc; bv = v; }
            }
            if (bv < 0) break;
            a.ids[t++] = bv; left--; used[bv] = true; addU[bv]++;
            total += 0.05;
        }
        { int fb = (t > 0 ? a.ids[0] : 0); while (t < 5) a.ids[t++] = fb; }
        if (total > bestVal) { bestVal = total; best = a; }
    }
    for (int k = 0; k < 5; k++) if (best.ids[k] < 0) best.ids[k] = 0;
    return best;
}
