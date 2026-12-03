#pragma once
#include "sim.hpp"

// Policy mimic of the #1 bot ("Insomniacc"), reconstructed from logs/top/6951910_*.txt,
// logs/ins_dbg1.txt and the other logged top bots (see research/findings.md).
//
// Shape being imitated:
//   * turn 0: 5 units on the start-neighbour that is graph-closest to the enemy start, then spread it;
//   * later: one primary target with all 5 units (occasionally 4/1 or 3/2), biased 4:1 toward planets
//     where we already dominate the neighbourhood (attrition-positive);
//   * spread nearly every turn from a legal source (>=5 units after assignment, keeps control),
//     preferably a >=6 stack, degree >= 3;
//   * last 3 turns: planets only, neutrals ignored, deep-enemy planets allowed.
namespace mimic {

static inline void bfsFrom(const State& s, int src, int* d) {
    for (int i = 0; i < s.P; i++) d[i] = 1000000;
    if (src < 0) return;
    int q[MAXP], qh = 0, qt = 0;
    d[src] = 0; q[qt++] = src;
    while (qh < qt) {
        int u = q[qh++];
        for (int n : s.adj[u]) if (d[n] > d[u] + 1) { d[n] = d[u] + 1; q[qt++] = n; }
    }
}

// class of a planet from the acting side's point of view
enum { CL_NEUTRAL = 0, CL_OWN = 1, CL_CONTESTED = 2, CL_ENEMY = 3 };

inline Action act(const State& s) {
    Action a;
    const int P = s.P;
    int myStart = -1, foeStart = -1;
    for (int i = 0; i < P; i++) {
        if (s.myU[i] > 0 && myStart < 0) myStart = i;
        if (s.opU[i] > 0 && foeStart < 0) foeStart = i;
    }

    // ---- turn 0: the deterministic top-bot opening ----
    if (s.turn == 0 && myStart >= 0 && foeStart >= 0) {
        int dE[MAXP];
        bfsFrom(s, foeStart, dE);
        int best = -1, bd = 1000000, bdeg = -1;
        for (int n : s.adj[myStart]) {
            if (!s.canMe[n]) continue;
            int d = dE[n], deg = (int)s.adj[n].size();
            bool better = (d < bd) ||
                          (d == bd && deg > bdeg) ||
                          (d == bd && deg == bdeg && (best < 0 || n > best));
            if (better) { bd = d; bdeg = deg; best = n; }
        }
        if (best >= 0) {
            for (int k = 0; k < 5; k++) a.ids[k] = best;
            a.spread = best;
            return a;
        }
    }

    // ---- neighbourhood dominance + planet classes ----
    int cm[MAXP], co[MAXP], cls[MAXP];
    for (int p = 0; p < P; p++) {
        int m = 0, o = 0;
        for (int n : s.adj[p]) {
            if (s.myU[n] > s.opU[n]) m++;
            else if (s.opU[n] > s.myU[n]) o++;
        }
        cm[p] = m; co[p] = o;
        if (s.myU[p] > 0 && s.opU[p] > 0) cls[p] = CL_CONTESTED;
        else if (s.myU[p] > 0) cls[p] = CL_OWN;
        else if (s.opU[p] > 0) cls[p] = CL_ENEMY;
        else cls[p] = CL_NEUTRAL;
    }

    const int turnsLeft = s.P - s.turn;
    const bool endgame = turnsLeft <= 3;

    auto scorePlanet = [&](int p) -> double {
        double sc = 0;
        int gap = s.opU[p] - s.myU[p];
        // attrition bias: top bots put 81% of their units where they already dominate
        if (cm[p] > co[p]) sc += 120.0; else if (co[p] > cm[p]) sc -= 40.0;
        if (cls[p] == CL_CONTESTED) sc += 60.0;
        else if (cls[p] == CL_NEUTRAL) sc += endgame ? -120.0 : 40.0;
        else if (cls[p] == CL_OWN) sc += 30.0;
        else sc += endgame ? 30.0 : 10.0;
        if (gap >= 5) sc -= endgame ? 0.0 : 40.0;       // hopeless outside the endgame
        if (s.myU[p] - s.opU[p] >= 5) sc -= 200.0;      // already safe: wasted unit
        sc += 6.0 * (double)s.adj[p].size();
        sc -= 15.0 * (double)(gap > 0 ? gap : 0);
        sc += 2.0 * (double)s.myT[p];
        return sc;
    };

    int best1 = -1, best2 = -1;
    double s1 = -1e18, s2 = -1e18;
    for (int p = 0; p < P; p++) {
        if (!s.canMe[p]) continue;
        double sc = scorePlanet(p);
        if (sc > s1) { s2 = s1; best2 = best1; s1 = sc; best1 = p; }
        else if (sc > s2) { s2 = sc; best2 = p; }
    }
    if (best1 < 0) { for (int k = 0; k < 5; k++) a.ids[k] = (myStart >= 0 ? myStart : 0); return a; }

    // ---- allocation: mostly 5/0, sometimes 4/1 or 3/2 ----
    int assigned[MAXP] = {0};
    int need1 = s.opU[best1] - s.myU[best1] + 1;      // units to flip best1
    if (need1 < 1) need1 = 1;
    if (need1 > 5) need1 = 5;
    int put1 = 5;
    if (best2 >= 0) {
        int need2 = s.opU[best2] - s.myU[best2] + 1;
        if (need2 < 1) need2 = 1;
        // 5/0 dominates (45-72% of top-bot turns); split only for a cheap second capture
        if (need2 == 1 && need1 <= 4) put1 = 4;                 // 4/1
        else if (need1 <= 3 && need2 <= 2 && need1 + need2 <= 5) put1 = 3;  // 3/2
    }
    if (put1 > 5) put1 = 5;
    int put2 = 5 - put1;
    for (int k = 0; k < put1; k++) a.ids[k] = best1;
    for (int k = 0; k < put2 && k < 5; k++) a.ids[put1 + k] = best2;
    assigned[best1] += put1;
    if (best2 >= 0) assigned[best2] += put2;

    // ---- spread: legal source, keeps control, prefer >=6 stacks / high degree ----
    int src = -1;
    double srcScore = -1e18;
    for (int p = 0; p < P; p++) {
        int ua = s.myU[p] + assigned[p];
        if (ua < 5) continue;
        if (ua - 5 <= s.opU[p]) continue;             // would give the planet away
        int deg = (int)s.adj[p].size();
        if (deg < 3) continue;
        // early game they spread rarely; mid/late nearly every turn
        bool early = turnsLeft > (2 * s.P) / 3;
        if (early && ua < 8) continue;   // early: only real batteries
        double sc = 10.0 * (double)deg + 20.0 * (ua >= 6 ? 1 : 0) + (cm[p] > co[p] ? 10.0 : 0.0);
        if (p == best1) sc += 8.0;                    // 43% of top-bot spreads come from the main target
        if (sc > srcScore) { srcScore = sc; src = p; }
    }
    a.spread = src;
    return a;
}

} // namespace mimic
