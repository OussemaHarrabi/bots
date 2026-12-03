#define RH 3
#define RPOL 2
#define RUW 0.8
#define RPICK 1
#define RTIME 30.0
#define RBIGP 50
#define RSVWBIG 1.0
#define RSVL 1.0
#define RCRN 1
#include <bits/stdc++.h>
using namespace std;

static const int MAXP = 128;

struct State {
    int P = 0;
    vector<vector<int>> adj;
    int myU[MAXP], opU[MAXP], myT[MAXP], opT[MAXP];
    unsigned char canMe[MAXP], canOp[MAXP];
    int turn = 0;
    int startMe = -1, startOp = -1;

    void initFromMap(int p, const vector<pair<int,int>>& edges, int sm, int so) {
        P = p; adj.assign(P, {});
        for (auto& e : edges) { adj[e.first].push_back(e.second); adj[e.second].push_back(e.first); }
        for (int i = 0; i < MAXP; i++) { myU[i]=opU[i]=0; myT[i]=opT[i]=5; canMe[i]=canOp[i]=0; }
        startMe = sm; startOp = so;
        myU[sm] = 5; myT[sm] = 4;
        opU[so] = 5; opT[so] = 4;
        turn = 0;
        recomputeCan();
    }
    void recomputeCanMe() {
        for (int p = 0; p < P; p++) {
            bool r1 = myU[p] > 0;
            if (!r1) for (int n : adj[p]) if (myU[n] > opU[n]) { r1 = true; break; }
            canMe[p] = (myT[p] > 0 && r1) ? 1 : 0;
        }
    }
    void recomputeCanOp() {
        for (int p = 0; p < P; p++) {
            bool r2 = opU[p] > 0;
            if (!r2) for (int n : adj[p]) if (opU[n] > myU[n]) { r2 = true; break; }
            canOp[p] = (opT[p] > 0 && r2) ? 1 : 0;
        }
    }
    void recomputeCan() { recomputeCanMe(); recomputeCanOp(); }
    int scoreMe() const { int c=0; for (int i=0;i<P;i++) if (myU[i]>opU[i]) c++; return c; }
    int scoreOp() const { int c=0; for (int i=0;i<P;i++) if (opU[i]>myU[i]) c++; return c; }
    State swapped() const {
        State t = *this;
        for (int i = 0; i < MAXP; i++) { swap(t.myU[i], t.opU[i]); swap(t.myT[i], t.opT[i]); swap(t.canMe[i], t.canOp[i]); }
        swap(t.startMe, t.startOp);
        return t;
    }
    bool myDead() const { for (int i=0;i<P;i++) if (myU[i]>0) return false; return true; }
};

struct Action { int ids[5]; int spread; Action(){ for(int&i:ids) i=-1; spread=-1; } };

inline void applyTurn(State& s, const Action& me, const Action& op) {
    bool tm[MAXP] = {false}, to[MAXP] = {false};
    for (int k = 0; k < 5; k++) {
        int id = me.ids[k];
        if (id >= 0 && id < s.P && s.canMe[id]) { s.myU[id]++; tm[id] = true; }
    }
    for (int k = 0; k < 5; k++) {
        int id = op.ids[k];
        if (id >= 0 && id < s.P && s.canOp[id]) { s.opU[id]++; to[id] = true; }
    }
    for (int p = 0; p < s.P; p++) {
        if (tm[p]) s.myT[p]--;
        if (to[p]) s.opT[p]--;
    }
    if (me.spread >= 0 && me.spread < s.P && s.myU[me.spread] >= 5) {
        s.myU[me.spread] -= 5;
        for (int n : s.adj[me.spread]) s.myU[n]++;
    }
    if (op.spread >= 0 && op.spread < s.P && s.opU[op.spread] >= 5) {
        s.opU[op.spread] -= 5;
        for (int n : s.adj[op.spread]) s.opU[n]++;
    }
    int dme[MAXP] = {0}, dop[MAXP] = {0};
    for (int p = 0; p < s.P; p++) {
        int cm = 0, co = 0;
        for (int n : s.adj[p]) {
            if (s.myU[n] > s.opU[n]) cm++;
            else if (s.opU[n] > s.myU[n]) co++;
        }
        if (co > cm && s.myU[p] > 0) dme[p] = 1;
        if (cm > co && s.opU[p] > 0) dop[p] = 1;
    }
    for (int p = 0; p < s.P; p++) { s.myU[p] -= dme[p]; s.opU[p] -= dop[p]; }
    s.turn++;
    s.recomputeCan();
}

// --- map corpus io ---
struct MapDef { int P; vector<pair<int,int>> edges; int sm, so; };

inline vector<MapDef> loadMaps(const string& path) {
    ifstream f(path);
    vector<MapDef> maps;
    int p, e, sm, so;
    while (f >> p >> e >> sm >> so) {
        MapDef md; md.P = p; md.sm = sm; md.so = so;
        for (int i = 0; i < e; i++) { int a,b; f >> a >> b; md.edges.push_back({a,b}); }
        maps.push_back(move(md));
    }
    return maps;
}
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
#ifndef RTIME
#define RTIME 35.0
#endif
#ifndef DECIDE
#define DECIDE(s, rng) searchAct(s, rp, rng, s.P - s.turn)
#endif
int main() {
    int P, E;
    if (scanf("%d %d", &P, &E) != 2) return 0;
    State s; s.P = P; s.adj.assign(P, {});
    for (int i = 0; i < E; i++) { int a,b; scanf("%d %d", &a, &b); s.adj[a].push_back(b); s.adj[b].push_back(a); }
    for (int i = 0; i < MAXP; i++) { s.myU[i]=s.opU[i]=0; s.myT[i]=s.opT[i]=5; s.canMe[i]=s.canOp[i]=0; }
    GP gp; unsigned rng = 12345; RP rp;
#ifdef RH
    rp.horizon = RH;
#endif
#ifdef RPOL
    rp.rollPol = RPOL;
#endif
#ifdef RPICK
    rp.pickAlive = RPICK;
#endif
#ifdef RMIN
    rp.minMix = RMIN;
#endif
#ifdef RUW
    rp.unitW = RUW;
#endif
#ifdef RCAP
    rp.unitCap = RCAP;
#endif
#ifdef RCW
    rp.capW = RCW;
#endif
#ifdef RDW
    rp.domW = RDW;
#endif
#ifdef RFS
    rp.forceSpread = RFS;
#endif
#ifdef RUR
    rp.uRamp = RUR;
#endif
#ifdef RBC
    rp.battCand = RBC;
#endif
#ifdef RCRN
    rp.crn = RCRN;
#endif
#ifdef RCF
    rp.candFam = RCF;
#endif
#ifdef RSVWBIG
    if (P >= RBIGP) { rp.softVorW = RSVWBIG; rp.softVorL = RSVL; }
#endif
#ifdef RRM
    rp.rmIters = RRM;
#endif
#ifdef RDM
    rp.doomW = RDM;
#endif
#ifdef RVWBIG
    if (P >= RBIGP) rp.vorW = RVWBIG;
#endif
#ifdef RVW
    rp.vorW = RVW;
#endif
#ifdef RFT
    rp.frontTolW = RFT;
#endif
#ifdef RTW
    rp.tolW = RTW;
#endif
#ifdef RAK
    rp.attrK = RAK;
#endif
    while (true) {
        for (int i = 0; i < P; i++) {
            int mu, mt, ou, ot, ca;
            if (scanf("%d %d %d %d %d", &mu, &mt, &ou, &ot, &ca) != 5) return 0;
            s.myU[i]=mu; s.myT[i]=mt; s.opU[i]=ou; s.opT[i]=ot; s.canMe[i]=ca;
        }
        s.recomputeCanOp();
#ifdef DBG_DUMP
        if (s.turn == 0) {
            fprintf(stderr, "MAP %d %d\n", P, E);
            for (int i = 0; i < P; i++) for (int n : s.adj[i]) if (n > i) fprintf(stderr, "E %d %d\n", i, n);
        }
        fprintf(stderr, "S %d", s.turn);
        for (int i = 0; i < P; i++) fprintf(stderr, " %d,%d,%d,%d,%d", s.myU[i], s.myT[i], s.opU[i], s.opT[i], (int)s.canMe[i]);
        fprintf(stderr, "\n");
#endif
        rp.timeMs = (s.turn == 0) ? 400.0 : RTIME;
        Action a = DECIDE(s, rng);
#ifdef DBG_DUMP
        fprintf(stderr, "A %d %d %d %d %d %d\n", a.ids[0], a.ids[1], a.ids[2], a.ids[3], a.ids[4], a.spread);
#endif
        for (int k = 0; k < 5; k++) printf("%d\n", (a.ids[k] >= 0 && a.ids[k] < P) ? a.ids[k] : 0);
        if (a.spread >= 0 && a.spread < P) printf("%d\n", a.spread); else printf("NONE\n");
        fflush(stdout);
        s.turn++;
    }
}
