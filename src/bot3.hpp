#pragma once
#include "sim.hpp"
#include <chrono>
static inline double nowMs3() {
    using namespace std::chrono;
    return duration<double, milli>(steady_clock::now().time_since_epoch()).count();
}

// ---------------- graph analysis ----------------
struct GraphInfo {
    int P = 0;
    int dist[MAXP][MAXP];
    double ptr[MAXP];       // betweenness centrality, normalised
    bool isArt[MAXP];
    int artCut[MAXP];       // nodes unreachable from myBase when removed
    int choke = -1, finalPoint = -1;
    int myBase = -1, foeBase = -1;

    void build(const State& s) {
        P = s.P;
        for (int i = 0; i < P; i++) for (int j = 0; j < P; j++) dist[i][j] = (i == j ? 0 : 1000);
        for (int i = 0; i < P; i++) for (int n : s.adj[i]) dist[i][n] = 1;
        for (int k = 0; k < P; k++) for (int i = 0; i < P; i++) {
            int dik = dist[i][k]; if (dik >= 1000) continue;
            for (int j = 0; j < P; j++) { int v = dik + dist[k][j]; if (v < dist[i][j]) dist[i][j] = v; }
        }
        // betweenness (Brandes, unit weights, unweighted BFS)
        double bc[MAXP] = {0};
        for (int src = 0; src < P; src++) {
            vector<int> order; order.reserve(P);
            int d[MAXP], sigma[MAXP]; double delta[MAXP];
            vector<int> preds[MAXP];
            for (int i = 0; i < P; i++) { d[i] = -1; sigma[i] = 0; delta[i] = 0; preds[i].clear(); }
            d[src] = 0; sigma[src] = 1;
            vector<int> q; q.push_back(src);
            for (size_t qi = 0; qi < q.size(); qi++) {
                int v = q[qi]; order.push_back(v);
                for (int w : s.adj[v]) {
                    if (d[w] < 0) { d[w] = d[v] + 1; q.push_back(w); }
                    if (d[w] == d[v] + 1) { sigma[w] += sigma[v]; preds[w].push_back(v); }
                }
            }
            for (int i = (int)order.size() - 1; i >= 0; i--) {
                int w = order[i];
                for (int v : preds[w]) delta[v] += (double)sigma[v] / sigma[w] * (1.0 + delta[w]);
                if (w != src) bc[w] += delta[w];
            }
        }
        double mx = 0;
        for (int i = 0; i < P; i++) mx = max(mx, bc[i]);
        for (int i = 0; i < P; i++) ptr[i] = mx > 0 ? bc[i] / mx : 0;
        // bases
        myBase = foeBase = -1;
        for (int i = 0; i < P; i++) {
            if (s.myU[i] > 0 && myBase < 0) myBase = i;
            if (s.opU[i] > 0 && foeBase < 0) foeBase = i;
        }
        // articulation points with cut size from myBase
        for (int v = 0; v < P; v++) {
            bool seen[MAXP] = {false};
            int cnt = 0; vector<int> q2;
            if (v != myBase) { q2.push_back(myBase); seen[myBase] = true; cnt = 1; }
            for (size_t qi = 0; qi < q2.size(); qi++) {
                int u = q2[qi];
                for (int n : s.adj[u]) if (n != v && !seen[n]) { seen[n] = true; cnt++; q2.push_back(n); }
            }
            int reach = (v == myBase) ? 0 : cnt;
            artCut[v] = (v == myBase) ? 0 : (P - 1 - reach);
            isArt[v] = (artCut[v] > 0);
        }
        choke = -1; finalPoint = -1;
        int bestCut = 3; // require >= 4 unreachable
        for (int v = 0; v < P; v++) {
            if (!isArt[v]) continue;
            if (dist[v][myBase] != dist[v][foeBase]) continue;
            if (artCut[v] > bestCut) { bestCut = artCut[v]; choke = v; }
            else if (artCut[v] == bestCut && choke >= 0 && dist[v][myBase] < dist[choke][myBase]) choke = v;
        }
        if (choke < 0) {
            int bestD = 1000;
            for (int v = 0; v < P; v++) {
                if (!isArt[v] || artCut[v] < 2) continue;
                int dd = abs(dist[v][myBase] - dist[v][foeBase]);
                if (dd < bestD) { bestD = dd; choke = v; }
            }
        }
        for (int v = 0; v < P; v++)
            if (isArt[v] && 2 * artCut[v] > P) { finalPoint = v; break; }
    }
};

struct P3 {
    double own = 10;
    double owRampMax = 1000;
    int rampTurns = 10;
    double rampFrac = 0.0;  // >0: rampTurns = max(4, round(P*rampFrac))
    double unitW = 10;
    double tolW = 5;
    double vorW = 5;
    double ptrW = 2.0;
    double stackPenalty = 0.0;
    double killBonus = 0.0;
    double nbW = 0;
    double doomW = 0.0;   // penalty per own unit on a planet where the enemy dominates neighbours
    double expandBonus = 0;  // per distinct neutral planet captured   // neighbour dominance / attrition pressure
    double chokeKernel1 = 100.0, chokeKernel2 = 10.0, chokeKernel3 = 1.0;
    double chokeW = 0.0;
    int fullD = 0;
    int openTurns = 0;    // apply expandBonus only during the first N turns
    double openBonus = 0.0;
    double spreadBonus = 0.0;  // added to a move's score when it spreads   // >0: enumerate all multisets over top fullD candidates
    int endgameTurns = 3;
    int maxD = 14;
    int spreadSrc = 8;
    double timeMs = 38.0;
    int mode = 1;          // 0=maximin, 1=best-response iteration, 2=blend
    double meanMix = 0.35; // mode 2: weight of mean opponent reply
};

static inline void bfsDist(const State& s, bool mine, int* d) {
    int q[MAXP], qh = 0, qt = 0;
    for (int i = 0; i < s.P; i++) d[i] = 1000;
    for (int i = 0; i < s.P; i++) {
        bool own = mine ? (s.myU[i] > s.opU[i]) : (s.opU[i] > s.myU[i]);
        if (own) { d[i] = 0; q[qt++] = i; }
    }
    while (qh < qt) { int u = q[qh++]; for (int n : s.adj[u]) if (d[n] > d[u] + 1) { d[n] = d[u] + 1; q[qt++] = n; } }
}

static inline double eval3(const State& s, const P3& p, const GraphInfo& g, int turnsLeft) {
    double sc = 0;
    double own = p.own;
    int rt = p.rampTurns;
    if (p.rampFrac > 0) { rt = max(4, (int)(s.P * p.rampFrac + 0.5)); }
    if (turnsLeft <= rt) {
        int k = rt - turnsLeft;
        double f = (double)k / max(1, rt);
        own = p.own + (p.owRampMax - p.own) * f;
    }
    bool endgame = turnsLeft <= p.endgameTurns;
    if (endgame) {
        for (int v = 0; v < s.P; v++) {
            if (s.myU[v] > s.opU[v]) sc += 1000; else if (s.opU[v] > s.myU[v]) sc -= 1000;
        }
        for (int v = 0; v < s.P; v++) sc += p.unitW * (s.myU[v] - s.opU[v]) * 0.1;
        return sc;
    }
    int dMe[MAXP], dFoe[MAXP];
    bfsDist(s, true, dMe); bfsDist(s, false, dFoe);
    for (int v = 0; v < s.P; v++) {
        double w = 1.0 + p.ptrW * g.ptr[v];
        sc += w * (p.unitW * (s.myU[v] - s.opU[v]) + p.tolW * (s.myT[v] - s.opT[v]));
        if (s.myU[v] > s.opU[v]) sc += w * own;
        else if (s.opU[v] > s.myU[v]) sc -= w * own;
        if (dMe[v] < dFoe[v]) sc += p.vorW;
        else if (dFoe[v] < dMe[v]) sc -= p.vorW;
        int cm = 0, co = 0;
        for (int n : s.adj[v]) { if (s.myU[n] > s.opU[n]) cm++; else if (s.opU[n] > s.myU[n]) co++; }
        if (cm > co) sc += p.nbW; else if (co > cm) sc -= p.nbW;
        if (p.doomW > 0) {
            if (co > cm) sc -= p.doomW * s.myU[v];
            else if (cm > co) sc += p.doomW * s.opU[v];
        }
        if (p.killBonus > 0) {
            if (co > cm && s.opU[v] > 0) sc += p.killBonus * min(5, s.opU[v]);
            if (cm > co && s.myU[v] > 0) sc -= p.killBonus * min(5, s.myU[v]);
        }
    }
    if (g.choke >= 0) {
        if (s.myU[g.choke] > s.opU[g.choke]) sc += p.chokeW;
        else if (s.opU[g.choke] > s.myU[g.choke]) sc -= p.chokeW;
    }
    if (g.choke >= 0 && s.myU[g.choke] == s.opU[g.choke]) {
        for (int v = 0; v < s.P; v++) {
            int dd = g.dist[v][g.choke];
            if (dd > 3) continue;
            double k = dd == 0 ? 0 : (dd == 1 ? p.chokeKernel1 : (dd == 2 ? p.chokeKernel2 : p.chokeKernel3));
            if (k <= 0) continue;
            sc += k * (s.myU[v] + 6.0 * s.myT[v]);
            sc -= k * (s.opU[v] + 6.0 * s.opT[v]);
        }
    }
    return sc;
}

struct ML3 { Action m[1400]; int n = 0; };
static inline void addM(ML3& ml, const Action& a) { if (ml.n < 1400) ml.m[ml.n++] = a; }

static inline void gen3(const State& s, const GraphInfo& g, const P3& p, ML3& ml) {
    ml.n = 0;
    vector<pair<double,int>> cand;
    for (int v = 0; v < s.P; v++) {
        if (!s.canMe[v]) continue;
        bool neutral = (s.myU[v] == 0 && s.opU[v] == 0);
        bool enemyOwned = s.opU[v] > s.myU[v];
        bool mineContact = (s.myU[v] > s.opU[v]);
        if (mineContact) {
            bool enemyNb = false;
            for (int n : s.adj[v]) if (s.opU[n] > 0) { enemyNb = true; break; }
            if (!enemyNb) continue;
        }
        double score = 0;
        int deg = (int)s.adj[v].size();
        int empNb = 0, foeNb = 0, ownNb = 0;
        for (int n : s.adj[v]) {
            if (s.myU[n] > s.opU[n]) ownNb++;
            else if (s.opU[n] > s.myU[n]) foeNb++;
            else empNb++;
        }
        if (neutral) score = 300.0 + 8.0*empNb + 3.0*deg;
        else if (enemyOwned) {
            int gap = s.opU[v] - s.myU[v];
            score = (gap <= 4 ? 250.0 - 30.0*gap : 40.0) + 4.0*deg;
        } else {
            score = 60.0 + 6.0*foeNb + 2.0*empNb;
        }
        score += 3.0 * g.ptr[v] * 10.0;
        cand.push_back({score, v});
    }
    if (g.choke >= 0 && s.myU[g.choke] == s.opU[g.choke]) {
        // ensure planets adjacent to the choke are considered as targets
        for (int v = 0; v < s.P; v++) {
            if (!s.canMe[v]) continue;
            if (g.dist[v][g.choke] > 1) continue;
            bool have = false;
            for (auto& c : cand) if (c.second == v) { have = true; break; }
            if (!have) cand.push_back({400.0 + 10.0*g.ptr[v], v});
        }
        sort(cand.rbegin(), cand.rend());
    }
    if (cand.empty()) {
        Action a; int fb = (g.myBase >= 0 ? g.myBase : 0);
        for (int k = 0; k < 5; k++) a.ids[k] = fb;
        addM(ml, a); return;
    }
    sort(cand.rbegin(), cand.rend());
    int D = min((int)cand.size(), p.maxD);
    vector<int> ds; ds.reserve(D);
    for (int i = 0; i < D; i++) ds.push_back(cand[i].second);
    // 5/0
    for (int d : ds) { Action a; for (int k = 0; k < 5; k++) a.ids[k] = d; addM(ml, a); }
    // choke rush: all-in on a neutral reachable choke, with optional spread from a neighbour stack
    if (g.choke >= 0 && s.myU[g.choke] == s.opU[g.choke] && s.canMe[g.choke]) {
        Action a; for (int k = 0; k < 5; k++) a.ids[k] = g.choke; addM(ml, a);
        for (int n : s.adj[g.choke]) {
            if (s.myU[n] >= 5) {
                Action b; for (int k = 0; k < 5; k++) b.ids[k] = g.choke; b.spread = n; addM(ml, b);
            }
        }
        // 4 on choke + 1 on the best neighbour behind it
        int bestN = -1; double bv = -1e18;
        for (int n : s.adj[g.choke]) {
            if (!s.canMe[n]) continue;
            double v = (s.myU[n] == 0 && s.opU[n] == 0) ? 100 : 10;
            if (v > bv) { bv = v; bestN = n; }
        }
        if (bestN >= 0) { Action b; for (int k = 0; k < 4; k++) b.ids[k] = g.choke; b.ids[4] = bestN; addM(ml, b); }
    }
    // pairs
    int NP = min(D, 6);
    for (int i = 0; i < NP; i++) for (int j = 0; j < NP; j++) if (i != j) {
        int a1 = ds[i], b1 = ds[j];
        int cnt[4][2] = {{4,1},{1,4},{3,2},{2,3}};
        for (auto& c : cnt) {
            Action a; int k = 0;
            for (int t = 0; t < c[0]; t++) a.ids[k++] = a1;
            for (int t = 0; t < c[1]; t++) a.ids[k++] = b1;
            addM(ml, a);
        }
    }
    // 3-way and 4-way splits among top candidates
    {
        int NT = min(D, 5);
        for (int i = 0; i < NT; i++) for (int j = i+1; j < NT; j++) for (int k2 = j+1; k2 < NT; k2++) {
            int x = ds[i], y = ds[j], z = ds[k2];
            int pat[3][3] = {{3,1,1},{2,2,1},{1,3,1}};
            for (auto& pp : pat) {
                Action a; int t = 0;
                for (int q = 0; q < pp[0]; q++) a.ids[t++] = x;
                for (int q = 0; q < pp[1]; q++) a.ids[t++] = y;
                for (int q = 0; q < pp[2]; q++) a.ids[t++] = z;
                if (t == 5) addM(ml, a);
            }
            { Action a; a.ids[0]=x; a.ids[1]=y; a.ids[2]=z; a.ids[3]=z; a.ids[4]=z; addM(ml,a); }
            { Action a; a.ids[0]=x; a.ids[1]=y; a.ids[2]=z; a.ids[3]=y; a.ids[4]=z; addM(ml,a); }
        }
        for (int i = 0; i < NT; i++) for (int j = i+1; j < NT; j++) for (int k2 = j+1; k2 < NT; k2++) for (int l = k2+1; l < NT; l++) {
            Action a; a.ids[0]=ds[i]; a.ids[1]=ds[j]; a.ids[2]=ds[k2]; a.ids[3]=ds[l]; a.ids[4]=ds[l];
            addM(ml, a);
            a.ids[4]=ds[i]; a.ids[3]=ds[i]; a.ids[0]=ds[i]; a.ids[1]=ds[j]; a.ids[2]=ds[k2]; a.ids[3]=ds[l];
            addM(ml, a);
        }
    }
    // breadth: 1 unit each on up to 5 distinct capturable planets
    {
        vector<int> cap;
        for (int v : ds) {
            if (s.myU[v] == 0 && s.opU[v] == 0) cap.push_back(v);
            else if (s.opU[v] > s.myU[v]) cap.push_back(v);
        }
        for (int v : ds) if ((int)cap.size() < 5) { if (s.myU[v] > s.opU[v]) cap.push_back(v); }
        Action a; for (int k = 0; k < 5; k++) a.ids[k] = cap.empty() ? ds[0] : cap[k % cap.size()];
        addM(ml, a);
    }
    // spread combos: pick sources whose spread flips neighbours
    {
        struct Sp { double v; int src; };
        vector<Sp> sp;
        for (int v = 0; v < s.P; v++) {
            if (s.myU[v] < 5) continue;
            int flip = 0, gain = 0;
            for (int n : s.adj[v]) {
                int after = s.myU[n] + 1;
                if (after > s.opU[n] && s.myU[n] <= s.opU[n]) flip++;
                if (after > s.opU[n] && s.myU[n] > s.opU[n]) gain++;
            }
            int deg = (int)s.adj[v].size();
            bool loseBase = (s.myU[v] - 5 <= s.opU[v]);
            if (flip == 0) continue;
            double val = flip * 3.0 + gain * 0.3 + (deg - 5) * 0.5 - (loseBase ? 2.0 : 0.0);
            sp.push_back({val, v});
        }
        sort(sp.begin(), sp.end(), [](const Sp& a, const Sp& b){ return a.v > b.v; });
        int NS = min((int)sp.size(), 4);
        int baseN = ml.n;
        for (int si = 0; si < NS; si++) {
            int src = sp[si].src;
            for (int i = 0; i < min(baseN, 14); i++) {
                Action a = ml.m[i];
                // drop units placed on the spread source itself (they would be consumed)
                int k = 0; int tmp[5];
                for (int q = 0; q < 5; q++) if (a.ids[q] != src) tmp[k++] = a.ids[q];
                while (k < 5) tmp[k++] = src;
                Action b; for (int q = 0; q < 5; q++) b.ids[q] = tmp[q];
                b.spread = src;
                addM(ml, b);
                (void)a;
            }
            { Action b; for (int q = 0; q < 5; q++) b.ids[q] = src; b.spread = src; addM(ml, b); }
        }
    }
}

static inline double evalOrder(const State& s, const GraphInfo& g, const P3& p, int turnsLeft, const Action& a, bool spreadMove) {
    State t = s;
    Action nul; // all -1
    applyTurn(t, a, nul);
    return eval3(t, p, g, turnsLeft - 1);
}

// ---------------- rollout policy + rollout search ----------------
static inline Action rollPolicy(const State& s, const GraphInfo& g) {
    struct C { double v; int p; };
    C cand[MAXP]; int n = 0;
    for (int v = 0; v < s.P; v++) {
        if (!s.canMe[v]) continue;
        int gap = s.opU[v] - s.myU[v];
        double sc;
        if (s.myU[v] == 0 && s.opU[v] == 0) sc = 100.0 + 3.0 * (int)s.adj[v].size();
        else if (gap >= 0) sc = 90.0 - 12.0 * gap + 2.0 * (int)s.adj[v].size();
        else {
            int foeNb = 0;
            for (int nb : s.adj[v]) if (s.opU[nb] > s.myU[nb]) foeNb++;
            sc = (gap == -1 ? 70.0 : 20.0) + 6.0 * foeNb;
        }
        sc += 5.0 * g.ptr[v];
        cand[n++] = {sc, v};
    }
    Action a;
    if (n == 0) { int fb = g.myBase >= 0 ? g.myBase : 0; for (int k = 0; k < 5; k++) a.ids[k] = fb; return a; }
    for (int i = 1; i < n; i++) { C t = cand[i]; int j = i - 1; while (j >= 0 && cand[j].v < t.v) { cand[j+1] = cand[j]; j--; } cand[j+1] = t; }
    for (int k = 0; k < 5; k++) a.ids[k] = cand[min(k, n-1)].p;
    // spread: flip >= 2 neighbours, keep control
    double bestV = 2.5; int bestS = -1;
    for (int v = 0; v < s.P; v++) {
        if (s.myU[v] < 6 || s.myU[v] - 5 <= s.opU[v]) continue;
        int deg = (int)s.adj[v].size();
        if (deg < 3) continue;
        int flip = 0;
        for (int nb : s.adj[v]) if (s.myU[nb] + 1 > s.opU[nb] && s.myU[nb] <= s.opU[nb]) flip++;
        double val = flip * 1.2 + (deg - 5) * 0.4;
        if (val > bestV) { bestV = val; bestS = v; }
    }
    a.spread = bestS;
    return a;
}

static inline int rolloutScore(const State& s0, const GraphInfo& g, int maxTurns) {
    State s = s0;
    int steps = 0;
    while (s.turn < s.P && steps < maxTurns) {
        Action a = rollPolicy(s, g);
        State o = s.swapped();
        Action b = rollPolicy(o, g);
        applyTurn(s, a, b);
        steps++;
    }
    int sc = 0;
    for (int i = 0; i < s.P; i++) { if (s.myU[i] > s.opU[i]) sc++; else if (s.opU[i] > s.myU[i]) sc--; }
    return sc;
}

// ---------------- full multiset move generation ----------------
static inline void genFull(const State& s, const GraphInfo& g, const P3& p, ML3& ml, int D) {
    ml.n = 0;
    vector<pair<double,int>> cand;
    for (int v = 0; v < s.P; v++) {
        if (!s.canMe[v]) continue;
        bool neutral = (s.myU[v] == 0 && s.opU[v] == 0);
        bool enemyOwned = s.opU[v] > s.myU[v];
        bool mineContact = (s.myU[v] > s.opU[v]);
        if (mineContact) {
            bool enemyNb = false;
            for (int n : s.adj[v]) if (s.opU[n] > 0) { enemyNb = true; break; }
            if (!enemyNb) continue;
        }
        double score;
        int deg = (int)s.adj[v].size();
        if (neutral) score = 300.0 + 3.0*deg;
        else if (enemyOwned) { int gap = s.opU[v]-s.myU[v]; score = (gap <= 4 ? 250.0 - 30.0*gap : 40.0) + 4.0*deg; }
        else score = 60.0;
        score += 30.0 * g.ptr[v];
        cand.push_back({score, v});
    }
    if (cand.empty()) { Action a; int fb = g.myBase >= 0 ? g.myBase : 0; for (int k=0;k<5;k++) a.ids[k]=fb; addM(ml, a); return; }
    sort(cand.rbegin(), cand.rend());
    int n = min((int)cand.size(), D);
    int ds[24]; for (int i = 0; i < n; i++) ds[i] = cand[i].second;
    int idx[5];
    // enumerate non-decreasing index tuples
    for (idx[0] = 0; idx[0] < n; idx[0]++)
    for (idx[1] = idx[0]; idx[1] < n; idx[1]++)
    for (idx[2] = idx[1]; idx[2] < n; idx[2]++)
    for (idx[3] = idx[2]; idx[3] < n; idx[3]++)
    for (idx[4] = idx[3]; idx[4] < n; idx[4]++) {
        Action a; for (int k = 0; k < 5; k++) a.ids[k] = ds[idx[k]];
        addM(ml, a);
    }
    // spread variants on the first few allocations
    struct Sp { double v; int src; };
    vector<Sp> sp;
    for (int v = 0; v < s.P; v++) {
        if (s.myU[v] < 5) continue;
        int flip = 0;
        for (int nb : s.adj[v]) if (s.myU[nb] + 1 > s.opU[nb] && s.myU[nb] <= s.opU[nb]) flip++;
        if (flip == 0) continue;
        bool loseBase = (s.myU[v] - 5 <= s.opU[v]);
        sp.push_back({flip * 3.0 + (int)s.adj[v].size() * 0.5 - (loseBase ? 3.0 : 0.0), v});
    }
    sort(sp.begin(), sp.end(), [](const Sp& a, const Sp& b){ return a.v > b.v; });
    int baseN = ml.n;
    int NS = min((int)sp.size(), 3);
    for (int si = 0; si < NS; si++) {
        int src = sp[si].src;
        for (int i = 0; i < min(baseN, 40); i++) {
            Action a = ml.m[i];
            int k = 0; int tmp[5];
            for (int q = 0; q < 5; q++) if (a.ids[q] != src) tmp[k++] = a.ids[q];
            while (k < 5) tmp[k++] = src;
            Action b; for (int q = 0; q < 5; q++) b.ids[q] = tmp[q];
            b.spread = src;
            addM(ml, b);
        }
    }
}

static inline Action decide3b(const State& s, const GraphInfo& g, const P3& p, int turnsLeft) {
    ML3 mine, theirs;
    State o = s.swapped();
    if (p.fullD > 0) { genFull(s, g, p, mine, p.fullD); genFull(o, g, p, theirs, p.fullD); }
    else { gen3(s, g, p, mine); gen3(o, g, p, theirs); }
    if (mine.n == 0) { Action a; return a; }
    // order my moves statically
    double dl = nowMs3() + p.timeMs;
    vector<pair<double,int>> myOrder(mine.n);
    for (int i = 0; i < mine.n; i++) myOrder[i] = {evalOrder(s, g, p, turnsLeft, mine.m[i], false), i};
    sort(myOrder.rbegin(), myOrder.rend());
    vector<pair<double,int>> opOrder(theirs.n);
    for (int j = 0; j < theirs.n; j++) opOrder[j] = {evalOrder(o, g, p, turnsLeft, theirs.m[j], false), j};
    sort(opOrder.rbegin(), opOrder.rend());

    if (p.mode == 3) {
        // rollout search over statically ordered candidates
        int K = min((int)myOrder.size(), 60);
        double dl2 = nowMs3() + p.timeMs;
        int bestR = myOrder[0].second; int bestV = -10000;
        for (int i = 0; i < K; i++) {
            int mi = myOrder[i].second;
            State t = s; applyTurn(t, mine.m[mi], Action());
            int sc = rolloutScore(t, g, 2000);
            if (sc > bestV) { bestV = sc; bestR = mi; }
            if (nowMs3() > dl2) break;
        }
        return mine.m[bestR];
    }
    int modeEff = (turnsLeft <= p.endgameTurns + 2) ? 0 : p.mode;
    if (modeEff != 0) {
        // best-response iteration (fictitious play) on the ordered move sets
        int K = min((int)myOrder.size(), 200);
        int M = min((int)opOrder.size(), 80);
        Action cur = mine.m[myOrder[0].second];
        Action oppBest = theirs.m[opOrder[0].second];
        int iters = (p.mode == 1) ? 3 : 2;
        double bestScore = -1e18; int bestIdx = myOrder[0].second;
        for (int it = 0; it < iters; it++) {
            double bo = -1e18;
            for (int j = 0; j < M; j++) {
                int oj = opOrder[j].second;
                State t = s; applyTurn(t, cur, theirs.m[oj]);
                State u = t.swapped();
                double v = eval3(u, p, g, turnsLeft - 1);
                if (v > bo) { bo = v; oppBest = theirs.m[oj]; }
            }
            double bm = -1e18;
            for (int i = 0; i < K; i++) {
                int mi = myOrder[i].second;
                State t = s; applyTurn(t, mine.m[mi], oppBest);
                double v = eval3(t, p, g, turnsLeft - 1);
                double eb = p.expandBonus;
            if (p.openTurns > 0) eb += (s.turn < p.openTurns ? p.openBonus : 0.0);
            if (eb > 0) {
                    bool seen[MAXP] = {false};
                    for (int q = 0; q < 5; q++) { int id = mine.m[mi].ids[q]; if (id >= 0 && id < s.P && !seen[id] && s.myU[id] == 0 && s.opU[id] == 0) { seen[id] = true; v += p.expandBonus; } }
                }
                if (p.spreadBonus > 0 && mine.m[mi].spread >= 0) v += p.spreadBonus;
                if (v > bm) { bm = v; cur = mine.m[mi]; bestIdx = mi; }
                if (nowMs3() > dl) break;
            }
            if (nowMs3() > dl) break;
        }
        return mine.m[bestIdx];
    }
    int widths[] = {8, 16, 32, 64, 128, 200};
    int opps[]   = {4, 6, 8, 12, 16, 24};
    if (modeEff == 0 && turnsLeft <= p.endgameTurns + 2) { for (int q = 0; q < 6; q++) opps[q] = max(opps[q], 16); }
    int bestIdx = myOrder.empty() ? 0 : myOrder[0].second;
    double bestScore = -1e18;
    for (int lvl = 0; lvl < 6; lvl++) {
        int K = min(widths[lvl], (int)myOrder.size());
        int M = min(opps[lvl], (int)opOrder.size());
        bool complete = true;
        for (int i = 0; i < K; i++) {
            int mi = myOrder[i].second;
            double worst = 1e18, sum = 0;
            for (int j = 0; j < M; j++) {
                int oj = opOrder[j].second;
                State t = s;
                applyTurn(t, mine.m[mi], theirs.m[oj]);
                double v = eval3(t, p, g, turnsLeft - 1);
                if (v < worst) worst = v;
                sum += v;
            }
            double worstS = (p.mode == 2) ? (worst * (1.0 - p.meanMix) + (sum / M) * p.meanMix) : worst;
            if (p.spreadBonus > 0 && mine.m[mi].spread >= 0) worstS += p.spreadBonus;
            double eb = p.expandBonus;
            if (p.openTurns > 0) eb += (s.turn < p.openTurns ? p.openBonus : 0.0);
            if (eb > 0) {
                bool seen[MAXP] = {false};
                for (int q = 0; q < 5; q++) { int id = mine.m[mi].ids[q]; if (id >= 0 && id < s.P && !seen[id] && s.myU[id] == 0 && s.opU[id] == 0) { seen[id] = true; worstS += p.expandBonus; } }
            }
            if (worstS > bestScore) { bestScore = worstS; bestIdx = mi; }
            if (nowMs3() > dl) { complete = false; break; }
        }
        if (!complete) break;
        if ((int)myOrder.size() <= widths[lvl] && (int)opOrder.size() <= opps[lvl]) break;
    }
    return mine.m[bestIdx];
}


