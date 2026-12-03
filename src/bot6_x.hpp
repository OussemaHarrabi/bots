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
    int battCand = 0;   // add 'greedy + spread existing >=5 stack' candidates      // >0: project attrition K turns at rollout end
    double minMix = 0.0;
    int unitCap = 0;      // >0: units above cap on a planet count capW instead of 1
    double capW = 0.3;
    double domW = 0.0;    // weight of (#planets I dominate the neighbourhood - # he does)
    double expW = 0.0;
    int forceSpread = 0;
    double tolW = 0;
    double frontTolW = 0;
    double vorW = 0;
    double doomW = 0;
    int rmIters = 0;
    int crn = 0;          // common random numbers per (round, opp)
    int candFam = 0;      // extra action families
    double softVorW = 0, softVorL = 1.0;      // >0: regret-matching (RM+) over alive x opponent payoff matrix     // penalty per own unit on planets where enemy dominates neighbourhood      // weight of (#neutral planets closer to me - closer to him) // weight of remaining tolerance on frontier planets      // weight of remaining-tolerance difference
    double uRamp = 0;     // >0: unit weight scaled by min(1, turnsLeftAfterRollout / uRamp)  // >0: add a battery spread to the chosen action when it has none and gain >= forceSpread    // weight of neutral planets adjacent to my controlled planets (expansion frontier)
};

// terminal eval from my perspective
static inline double termEval(const State& s, const RP& r, bool final) {
    int me = 0, op = 0, mu = 0, ou = 0;
    for (int v = 0; v < s.P; v++) {
        if (s.myU[v] > s.opU[v]) me++; else if (s.opU[v] > s.myU[v]) op++;
        mu += s.myU[v]; ou += s.opU[v];
    }
    if (mu == 0 && ou > 0) return -1000;
    if (ou == 0 && mu > 0) return 1000;
    double sc = me - op;
    if (!final) {
        if (r.unitCap > 0) {
            double eu = 0;
            for (int v = 0; v < s.P; v++) {
                int a = s.myU[v], b = s.opU[v];
                eu += (a > r.unitCap ? r.unitCap + r.capW * (a - r.unitCap) : a);
                eu -= (b > r.unitCap ? r.unitCap + r.capW * (b - r.unitCap) : b);
            }
            sc += r.unitW * eu;
        } else sc += r.unitW * (mu - ou);
        if (r.doomW != 0) {
            double d = 0;
            for (int v = 0; v < s.P; v++) {
                int cm = 0, co = 0;
                for (int n : s.adj[v]) { if (s.myU[n] > s.opU[n]) cm++; else if (s.opU[n] > s.myU[n]) co++; }
                if (co > cm) d -= s.myU[v]; else if (cm > co) d += s.opU[v];
            }
            sc += r.doomW * d;
        }
        if (r.softVorW != 0) {
            int dM[MAXP], dO[MAXP], q[MAXP];
            for (int side = 0; side < 2; side++) {
                int* d = side ? dO : dM; int qh = 0, qt = 0;
                for (int v = 0; v < s.P; v++) {
                    bool own = side ? (s.opU[v] > s.myU[v]) : (s.myU[v] > s.opU[v]);
                    d[v] = own ? 0 : 1000; if (own) q[qt++] = v;
                }
                while (qh < qt) { int u = q[qh++]; for (int n : s.adj[u]) if (d[n] > d[u] + 1) { d[n] = d[u] + 1; q[qt++] = n; } }
            }
            double pot = 0;
            for (int v = 0; v < s.P; v++) if (s.myU[v] == 0 && s.opU[v] == 0) {
                int a = min(dM[v], 50), b = min(dO[v], 50);
                pot += 1.0 / (1.0 + exp(-r.softVorL * (b - a))) - 0.5;
            }
            sc += r.softVorW * 2.0 * pot;
        }
        if (r.vorW != 0) {
            int dM[MAXP], dO[MAXP], q[MAXP];
            for (int side = 0; side < 2; side++) {
                int* d = side ? dO : dM; int qh = 0, qt = 0;
                for (int v = 0; v < s.P; v++) {
                    bool own = side ? (s.opU[v] > s.myU[v]) : (s.myU[v] > s.opU[v]);
                    d[v] = own ? 0 : 1000; if (own) q[qt++] = v;
                }
                while (qh < qt) { int u = q[qh++]; for (int n : s.adj[u]) if (d[n] > d[u] + 1) { d[n] = d[u] + 1; q[qt++] = n; } }
            }
            int vd = 0;
            for (int v = 0; v < s.P; v++) if (s.myU[v] == 0 && s.opU[v] == 0) { if (dM[v] < dO[v]) vd++; else if (dO[v] < dM[v]) vd--; }
            sc += r.vorW * vd;
        }
        if (r.frontTolW != 0) {
            int d = 0;
            for (int v = 0; v < s.P; v++) {
                bool mN = s.myU[v] > 0, oN = s.opU[v] > 0;
                for (int n : s.adj[v]) { if (s.myU[n] > s.opU[n]) mN = true; else if (s.opU[n] > s.myU[n]) oN = true; }
                if (mN && oN) d += s.myT[v] - s.opT[v];
            }
            sc += r.frontTolW * d;
        }
        if (r.tolW != 0) {
            int d = 0;
            for (int v = 0; v < s.P; v++) d += s.myT[v] - s.opT[v];
            sc += r.tolW * d;
        }
        if (r.domW != 0) {
            int d = 0;
            for (int v = 0; v < s.P; v++) {
                int cm = 0, co = 0;
                for (int n : s.adj[v]) { if (s.myU[n] > s.opU[n]) cm++; else if (s.opU[n] > s.myU[n]) co++; }
                if (cm > co) d++; else if (co > cm) d--;
            }
            sc += r.domW * d;
        }
    }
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
    if (r.candFam) {
        int T5 = min((int)tg.size(), 5);
        for (int i = 0; i < T5; i++) for (int j = 0; j < T5; j++) for (int k = j + 1; k < T5; k++) {
            if (i == j || i == k) continue;
            int x = tg[i].second, y = tg[j].second, z = tg[k].second;
            { Action a; int t = 0; for (int q = 0; q < 3; q++) a.ids[t++] = x; a.ids[t++] = y; a.ids[t++] = z; push(a); }
            { Action a; int t = 0; for (int q = 0; q < 2; q++) a.ids[t++] = x; a.ids[t++] = y; a.ids[t++] = y; a.ids[t++] = z; push(a); }
        }
        // frontier fan-out: 1 unit on up to 5 neutrals ranked by #neutral neighbours (territory opening)
        vector<pair<int,int>> fn;
        for (int v = 0; v < s.P; v++) if (s.canMe[v] && s.myU[v] == 0 && s.opU[v] == 0) {
            int nn = 0; for (int n : s.adj[v]) if (s.myU[n] == 0 && s.opU[n] == 0) nn++;
            fn.push_back({nn, v});
        }
        sort(fn.rbegin(), fn.rend());
        if (!fn.empty()) {
            Action a; for (int q = 0; q < 5; q++) a.ids[q] = fn[q % fn.size()].second; push(a);
            if (fn.size() >= 4) { Action b; for (int q = 0; q < 4; q++) b.ids[q] = fn[q].second; b.ids[4] = fn[0].second; push(b); }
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
    if (r.uRamp > 0) { RP r2 = r; r2.unitW *= min(1.0, (turnsLeft - H) / r.uRamp); return termEval(t, r2, H == turnsLeft); }
    return termEval(t, r, H == turnsLeft);
}

static long g_rollouts = 0, g_cands = 0;
static inline Action searchAct(const State& s, const RP& r, unsigned& rng, int turnsLeft) {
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
            double v;
            if (r.crn) { unsigned rr = 0x9E3779B9u ^ (unsigned)(round * 7919 + oj * 104729 + 1); v = rollout(t, r, turnsLeft - 1, rr); }
            else v = rollout(t, r, turnsLeft - 1, rng);
            g_rollouts++;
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
    if (r.rmIters > 0 && alive.size() >= 2 && NO >= 2) {
        int K = alive.size();
        vector<double> M(K * NO);
        for (int a = 0; a < K; a++) {
            int i = alive[a]; double rowm = sum[i] / max(1, cnt[i]);
            for (int j = 0; j < NO; j++) M[a * NO + j] = co[i * 8 + j] > 0 ? so[i * 8 + j] / co[i * 8 + j] : rowm;
        }
        vector<double> rA(K, 0), rB(NO, 0), sA(K, 0), pA(K), pB(NO);
        for (int it = 0; it < r.rmIters; it++) {
            double tA = 0, tB = 0;
            for (int a = 0; a < K; a++) tA += rA[a];
            for (int j = 0; j < NO; j++) tB += rB[j];
            for (int a = 0; a < K; a++) pA[a] = tA > 0 ? rA[a] / tA : 1.0 / K;
            for (int j = 0; j < NO; j++) pB[j] = tB > 0 ? rB[j] / tB : 1.0 / NO;
            vector<double> uA(K, 0), uB(NO, 0); double vA = 0;
            for (int a = 0; a < K; a++) for (int j = 0; j < NO; j++) { double m = M[a * NO + j]; uA[a] += pB[j] * m; uB[j] -= pA[a] * m; }
            for (int a = 0; a < K; a++) vA += pA[a] * uA[a];
            double vB = 0; for (int j = 0; j < NO; j++) vB += pB[j] * uB[j];
            for (int a = 0; a < K; a++) rA[a] = max(0.0, rA[a] + uA[a] - vA);
            for (int j = 0; j < NO; j++) rB[j] = max(0.0, rB[j] + uB[j] - vB);
            for (int a = 0; a < K; a++) sA[a] += pA[a];
        }
        int ba = 0; for (int a = 1; a < K; a++) if (sA[a] > sA[ba]) ba = a;
        bi = alive[ba];
    } else if (r.pickAlive) {
        for (int i : alive) if (cnt[i] > 0) { double v = score(i); if (v > bv) { bv = v; bi = i; } }
    } else {
        for (int i = 0; i < NC; i++) if (cnt[i] > 0) { double v = score(i); if (v > bv) { bv = v; bi = i; } }
    }
#ifdef SDBG
    { vector<int> ord(NC); for(int i=0;i<NC;i++) ord[i]=i; sort(ord.begin(),ord.end(),[&](int a,int b){return (cnt[a]?sum[a]/cnt[a]:-1e9)>(cnt[b]?sum[b]/cnt[b]:-1e9);});
      for(int k=0;k<NC;k++){int i=ord[k]; fprintf(stderr,"%2d [%d %d %d %d %d sp%d] n=%d v=%.2f\n",i,cand[i].ids[0],cand[i].ids[1],cand[i].ids[2],cand[i].ids[3],cand[i].ids[4],cand[i].spread,cnt[i],cnt[i]?sum[i]/cnt[i]:0);} }
#endif
    Action res = cand[bi];
    if (r.forceSpread > 0) {
        int add[MAXP] = {0};
        for (int k = 0; k < 5; k++) if (res.ids[k] >= 0 && res.ids[k] < s.P && s.canMe[res.ids[k]]) add[res.ids[k]]++;
        bool eff = res.spread >= 0 && s.myU[res.spread] + add[res.spread] >= 5;
        if (!eff) {
            int bx = -1; double bg = 0;
            for (int x = 0; x < s.P; x++) {
                int u = s.myU[x] + add[x];
                if (u < 5) continue;
                double g = 0;
                for (int n : s.adj[x]) {
                    int a = s.myU[n] + add[n], b = s.opU[n];
                    if (a <= b && a + 1 > b) g += (b > 0 ? 1.5 : 1.0);
                    else if (a < b && a + 1 == b) g += 0.5;
                }
                int a = u - 5, b = s.opU[x];
                if (u > b && a <= b) g -= (a < b ? 2.0 : 1.0);
                g -= 0.25 * max(0, 5 - (int)s.adj[x].size());
                if (g > bg) { bg = g; bx = x; }
            }
            if (bx >= 0 && bg >= r.forceSpread) res.spread = bx;
        }
    }
    return res;
}
