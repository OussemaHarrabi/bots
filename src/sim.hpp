#pragma once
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
