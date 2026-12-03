#include "bot6_x.hpp"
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
