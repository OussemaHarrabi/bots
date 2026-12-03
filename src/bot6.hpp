#pragma once
#include "sim.hpp"
#include "bot5.hpp"
#include "mimic.hpp"
#include <chrono>
static inline double nowMs6() {
    using namespace std::chrono;
    return duration<double, milli>(steady_clock::now().time_since_epoch()).count();
}

struct RP {
    double timeMs = 40.0;
    int horizon = 4;
    double unitW = 0.1;     // terminal eval: units diff weight (planet = 1)
    double rollNoise = 0.6;
    int maxCand = 40;
    GP gp;
    int rollPol = 0;
    int evalMode = 0;  // 1: ramp (units ~ planets early, planets late)
    int rampTurns = 10;
    double rampMax = 100.0;   // 0 greedy, 1 mimic, 2 mix
    int mimicCand = 1;
    int pickAlive = 0;
    int nOpp = 6;
    int attrK = 0;
    int battCand = 0;
    int ucap = 0;
    double uwRamp = 0;    // >0: unit weight scaled by min(1, turnsLeftAtEnd/uwRamp)
    double uwEarly = -1;  // >=0: unitW used before contact
    int earlyTurns = 0;   // also treat first N turns as early       // >0: units per planet counted up to ucap in terminal eval   // add 'greedy + spread existing >=5 stack' candidates      // >0: project attrition K turns at rollout end
    double minMix = 0.0;
};

// terminal eval from my perspective
static inline double termEval(const State& s, const RP& r, bool final) {
    int me = 0, op = 0, mu = 0, ou = 0, tm = 0, to = 0;
    for (int v = 0; v < s.P; v++) {
        if (s.myU[v] > s.opU[v]) me++; else if (s.opU[v] > s.myU[v]) op++;
        tm += s.myU[v]; to += s.opU[v];
        if (r.ucap > 0) { mu += min(s.myU[v], r.ucap); ou += min(s.opU[v], r.ucap); }
        else { mu += s.myU[v]; ou += s.opU[v]; }
    }
    if (tm == 0 && to > 0) return -1000;
    if (to == 0 && tm > 0) return 1000;
    if (mu == 0 && ou > 0) return -1000;
    if (ou == 0 && mu > 0) return 1000;
    double sc = me - op;
    if (!final) sc += r.unitW * (mu - ou);
    return sc;
}

static inline bool sameAct(const Action& a, const Action& b) {
    int x[5], y[5];
    for (int k = 0; k < 5; k++) { x[k] = a.ids[k]; y[k] = b.ids[k]; }
    sort(x, x + 5); sort(y, y + 5);
    for (int k = 0; k < 5; k++) if (x[k] != y[k]) return false;
    return a.spread == b.spread;
}

// candidate generation: greedy with several noise seeds + simple structured moves
static inline void genCands(const State& s, const RP& r, vector<Action>& out, unsigned& rng) {
    out.clear();
    auto push = [&](const Action& a) {
        for (auto& b : out) if (sameAct(a, b)) return;
        out.push_back(a);
    };
    GP g0 = r.gp; g0.noise = 0;
    if (r.mimicCand) push(mimic::act(s));
    push(greedyAct(s, g0, rng));
    // variants of greedy
    {
        GP g1 = g0; g1.spreadMin = 1e9; push(greedyAct(s, g1, rng));   // no spread
        GP g2 = g0; g2.survEnemyNb = 1.0; push(greedyAct(s, g2, rng));
        GP g3 = g0; g3.wEnemy = 3.0; push(greedyAct(s, g3, rng));
        GP g4 = g0; g4.spreadMin = 0.5; push(greedyAct(s, g4, rng));
    }
    // structured: 5 on one planet, 5 on one + spread it, 1 each over top singles
    vector<pair<double,int>> tg;
    for (int v = 0; v < s.P; v++) if (s.canMe[v]) {
        double sc = 0;
        if (s.myU[v] <= s.opU[v]) sc += 2 - 0.2 * (s.opU[v] - s.myU[v]);
        int nm = 0; for (int n : s.adj[v]) if (s.myU[n] <= s.opU[n]) nm++;
        sc += 0.3 * nm;
        if (s.opU[v] > 0) sc += 0.5;
        tg.push_back({sc, v});
    }
    sort(tg.rbegin(), tg.rend());
    int T = min((int)tg.size(), 8);
    for (int i = 0; i < T; i++) {
        int v = tg[i].second;
        Action a; for (int k = 0; k < 5; k++) a.ids[k] = v; push(a);
        if (s.myU[v] + 5 >= 5) { a.spread = v; push(a); }
    }
    for (int i = 0; i < T; i++) for (int j = i + 1; j < T && j < 6; j++) {
        Action a; int t = 0; int x = tg[i].second, y = tg[j].second;
        for (int q = 0; q < 3; q++) a.ids[t++] = x; while (t < 5) a.ids[t++] = y; push(a);
        Action b; t = 0; for (int q = 0; q < 2; q++) b.ids[t++] = x; while (t < 5) b.ids[t++] = y; push(b);
    }
    if (r.battCand) {
        GP g1 = g0; g1.spreadMin = 1e9; Action base = greedyAct(s, g1, rng);
        for (int x = 0; x < s.P; x++) {
            if (s.myU[x] < 5 || s.adj[x].size() < 2) continue;
            Action a = base; a.spread = x; push(a);
            // also: top up x by 1 to keep it
            if (s.canMe[x] && s.myU[x] < 6) { Action b = base; b.ids[4] = x; b.spread = x; push(b); }
        }
    }
    // noisy greedy samples
    GP gn = r.gp; gn.noise = 1.0;
    for (int k = 0; k < 12 && (int)out.size() < r.maxCand; k++) push(greedyAct(s, gn, rng));
    if ((int)out.size() > r.maxCand) out.resize(r.maxCand);
}

static inline double termEvalRamp(const State& s, const RP& r, int tlEnd) {
    int me = 0, op = 0, mu = 0, ou = 0;
    for (int v = 0; v < s.P; v++) {
        if (s.myU[v] > s.opU[v]) me++; else if (s.opU[v] > s.myU[v]) op++;
        mu += s.myU[v]; ou += s.opU[v];
    }
    if (mu == 0 && ou > 0) return -1e6;
    if (ou == 0 && mu > 0) return 1e6;
    if (tlEnd <= 0) return 1000.0 * (me - op) + (mu - ou);
    double f = tlEnd >= r.rampTurns ? 0.0 : (double)(r.rampTurns - tlEnd) / r.rampTurns;
    double pw = 1.0 + (r.rampMax - 1.0) * f;
    return pw * (me - op) + (mu - ou);
}
static inline double termEvalAttr(const State& s, const RP& r, int tlEnd) {
    int K = min(r.attrK, max(0, tlEnd));
    int mu[MAXP], ou[MAXP];
    for (int v = 0; v < s.P; v++) { mu[v] = s.myU[v]; ou[v] = s.opU[v]; }
    for (int k = 0; k < K; k++) {
        int dm[MAXP], dop[MAXP];
        for (int v = 0; v < s.P; v++) {
            int cm = 0, co = 0;
            for (int n : s.adj[v]) { if (mu[n] > ou[n]) cm++; else if (ou[n] > mu[n]) co++; }
            dm[v] = (co > cm && mu[v] > 0); dop[v] = (cm > co && ou[v] > 0);
        }
        for (int v = 0; v < s.P; v++) { mu[v] -= dm[v]; ou[v] -= dop[v]; }
    }
    int me = 0, op = 0, smu = 0, sou = 0;
    for (int v = 0; v < s.P; v++) {
        if (mu[v] > ou[v]) me++; else if (ou[v] > mu[v]) op++;
        smu += mu[v]; sou += ou[v];
    }
    if (smu == 0 && sou > 0) return -1000;
    if (sou == 0 && smu > 0) return 1000;
    double sc = me - op;
    if (tlEnd > 0) sc += r.unitW * (smu - sou);
    return sc;
}
static inline double rollout(State t, const RP& r, int turnsLeft, unsigned& rng) {
    GP g = r.gp; g.noise = r.rollNoise;
    int H = min(r.horizon, turnsLeft);
    for (int h = 0; h < H; h++) {
        State o = t.swapped();
        Action a, b;
        if (r.rollPol == 0) { a = greedyAct(t, g, rng); b = greedyAct(o, g, rng); }
        else if (r.rollPol == 1) { a = mimic::act(t); b = mimic::act(o); }
        else {
            a = (xrs(rng) & 1) ? mimic::act(t) : greedyAct(t, g, rng);
            b = (xrs(rng) & 1) ? mimic::act(o) : greedyAct(o, g, rng);
        }
        applyTurn(t, a, b);
        if (t.myDead() ) break;
    }
    if (r.evalMode == 1) return termEvalRamp(t, r, turnsLeft - H);
    if (r.attrK > 0) return termEvalAttr(t, r, turnsLeft - H);
    if (r.uwRamp > 0) { RP r2 = r; r2.unitW = r.unitW * min(1.0, (turnsLeft - H) / r.uwRamp); return termEval(t, r2, H == turnsLeft); }
    return termEval(t, r, H == turnsLeft);
}

static inline bool inContact(const State& s) {
    for (int v = 0; v < s.P; v++) if (s.myU[v] > s.opU[v])
        for (int n : s.adj[v]) if (s.opU[n] > s.myU[n]) return true;
    return false;
}
static long g_rollouts = 0, g_cands = 0;
static inline Action searchActImpl(const State& s, const RP& r, unsigned& rng, int turnsLeft);
static inline Action searchAct(const State& s, const RP& r0, unsigned& rng, int turnsLeft) {
    RP r = r0;
    if (r0.uwEarly >= 0 && (s.turn < r0.earlyTurns || !inContact(s))) r.unitW = r0.uwEarly;
    return searchActImpl(s, r, rng, turnsLeft);
}
static inline Action searchActImpl(const State& s, const RP& r, unsigned& rng, int turnsLeft) {
    double t0 = nowMs6();
    double dl = t0 + r.timeMs;
    vector<Action> cand; genCands(s, r, cand, rng);
    State o = s.swapped();
    vector<Action> opp; RP ro = r; genCands(o, ro, opp, rng);
    int NC = cand.size(), NO = min((int)opp.size(), 6); g_cands += NC;
    // opponent model: distribution over first NO opponent candidates (greedy first)
    vector<double> sum(NC, 0.0); vector<int> cnt(NC, 0);
    vector<double> so(NC * 8, 0.0); vector<int> co(NC * 8, 0);
    // successive halving style: round robin
    int round = 0;
    vector<int> alive(NC); for (int i = 0; i < NC; i++) alive[i] = i;
    while (nowMs6() < dl) {
        for (int idx = 0; idx < (int)alive.size(); idx++) {
            int i = alive[idx];
            int oj = (round + idx) % NO;
            State t = s;
            applyTurn(t, cand[i], opp[oj]);
            double v = rollout(t, r, turnsLeft - 1, rng); g_rollouts++;
            sum[i] += v; cnt[i]++; so[i * 8 + oj] += v; co[i * 8 + oj]++;
            if (nowMs6() > dl) break;
        }
        round++;
        if (round % 4 == 0 && alive.size() > 4) {
            sort(alive.begin(), alive.end(), [&](int a, int b) { return sum[a] / max(1, cnt[a]) > sum[b] / max(1, cnt[b]); });
            alive.resize(max(4, (int)alive.size() / 2));
        }
    }
    int bi = 0; double bv = -1e18;
    auto score = [&](int i) {
        double m = sum[i] / cnt[i];
        if (r.minMix > 0) {
            double mn = 1e18;
            for (int j = 0; j < NO; j++) if (co[i * 8 + j] > 0) mn = min(mn, so[i * 8 + j] / co[i * 8 + j]);
            m = (1 - r.minMix) * m + r.minMix * mn;
        }
        return m;
    };
    if (r.pickAlive) {
        for (int i : alive) if (cnt[i] > 0) { double v = score(i); if (v > bv) { bv = v; bi = i; } }
    } else {
        for (int i = 0; i < NC; i++) if (cnt[i] > 0) { double v = score(i); if (v > bv) { bv = v; bi = i; } }
    }
#ifdef SDBG
    { vector<int> ord(NC); for(int i=0;i<NC;i++) ord[i]=i; sort(ord.begin(),ord.end(),[&](int a,int b){return (cnt[a]?sum[a]/cnt[a]:-1e9)>(cnt[b]?sum[b]/cnt[b]:-1e9);});
      for(int k=0;k<NC;k++){int i=ord[k]; fprintf(stderr,"%2d [%d %d %d %d %d sp%d] n=%d v=%.2f\n",i,cand[i].ids[0],cand[i].ids[1],cand[i].ids[2],cand[i].ids[3],cand[i].ids[4],cand[i].spread,cnt[i],cnt[i]?sum[i]/cnt[i]:0);} }
#endif
    return cand[bi];
}
