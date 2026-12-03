# Bots c5 and c15: handoff for merging

Two single-file C++17 bots for the ODC 2026 qualification (the "Amadeus" planets game).
Each `.cpp` in this folder is complete and can be pasted into CodinGame as is.

| File | What it is | Live result |
|---|---|---|
| `c5.cpp` | Rollout-search bot, our best-measured version | Settled 32.2, 30.4, 26.7 and 28.0 in four separate submissions (mean about 29.3) |
| `c15.cpp` | `c5` + territory term on big maps (50+ planets) + common random numbers | Won the fair head-to-head test against c5 on big maps; its two rating runs came out lower (25.6, and about 23 at 56% of the second run) |
| `src/` | The header files the two `.cpp` files were built from | Only needed if you want to change things |

**Rating noise warning:** the same code settles anywhere within about ±3 points from one submission to the next, because each submission plays only about 75 ranked battles. Never judge a change on one rating run. Compare bots on identical games instead (same opponents, same seeds, see "How we tested").

## 1. How the bot decides (both c5 and c15)

Each turn (30 ms budget, 400 ms on turn 0):

1. **Candidate moves** (`genCands` in `bot6.hpp` / `bot6_x.hpp`, up to 40 moves). They come from:
   - the greedy policy (`greedyAct`, `bot5.hpp`) and four variants of it;
   - an imitation of the top bots' style (`mimic::act`, `mimic.hpp`);
   - "5 units on one planet", with and without spreading it the same turn;
   - 3/2 and 2/3 splits over the 8 best targets;
   - noisy greedy samples.
2. **Opponent replies:** the same generator run from the opponent's side. The first 6 moves are used.
3. **Rollout evaluation** (`searchAct`): each candidate is played against the opponent replies in turn. After that first turn, both sides play 3 more turns, each turn chosen at random between the greedy and the mimic policy. The exact referee rules are simulated (`applyTurn` in `sim.hpp`): assignment, spread, attrition and tolerance.
4. **End-of-rollout score** (`termEval`): `(my planets − their planets) + 0.8 × (my units − their units)`. If the rollout reaches the end of the game, the score is planets only.
5. **Selection:** every 4 rounds, the worse half of the candidates is dropped (successive halving). The final pick is made only among the survivors (`pickAlive`).

### The key insight that took us from ~22 to ~30

Units are worth almost as much as planets (unit weight 0.8). Units only die through attrition or spreads, and units are what hold planets later. Weights 0.1, 0.2 and 0.3 played clearly worse. 1.2 was also worse live.

Also important:
- **Assign then spread in the same turn:** put 5 units on a high-degree planet and spread it immediately. This takes `degree` planets for 1 tolerance use. The top bots open the game exactly like this.
- Stay under 30 ms per turn. We still saw two timeouts in about 180 games at 30–35 ms.

## 2. What c15 adds on top of c5

All of it is switched on by `#define`s at the top of `c15.cpp`. The code is in `bot6_x.hpp` and `main_x.cpp`.

### a) Soft territory term, maps with at least 50 planets only (`RBIGP 50`, `RSVWBIG 1.0`, `RSVL 1.0`)

At the end of each rollout:

- Run a BFS from all my controlled planets and one from all the opponent's controlled planets.
- For every neutral planet `v`, compute `p(v) = 1 / (1 + exp(−λ·(dOpp(v) − dMe(v))))`.
- Add `weight × 2 × Σ (p(v) − 0.5)` to the score.

This makes the bot value racing into open regions before the opponent walls them off.

**Why:** we won 65–76% on maps under 50 planets but only about 31% on maps of 50+. On big maps the opponents took the open region and cut off our expansion: by turn 14 we could reach 2 neutral planets and they could reach 8.

### b) Common random numbers (`RCRN 1`)

All candidates in the same round use the same random seed for each opponent reply. Comparisons between candidates become fairer and less noisy.

### Evidence

**Big maps (identical games against `c5`):** 24 live test games on real seeds with 55–84 planets, against 4 opponents ranked near us.

| | Wins | Total planet margin |
|---|---|---|
| c5 | 7 | −245 |
| **c15** | **12** | **−100** |

**Medium maps (35–49 planets):** the territory term did not help there. We tested c15 with the threshold lowered to 35 planets:

| | Wins–losses | Margin |
|---|---|---|
| c5 | 8–5 | +35 |
| territory from 35 planets | 8–7 | −29 |

That is why `c15` keeps the threshold at 50.

## 3. Tried, and worse or no better (don't redo these)

Each change was tested on top of c5:

- **Capped unit value per planet:** −10 to −14 per game locally.
- **Projecting attrition at the end of a rollout:** neutral.
- **"Doom" penalty for units on planets where the enemy controls more neighbours:** −2 to −4.
- **Lower unit weight before the two sides touch (expand faster):** live 29.7, no gain.
- **Neighbourhood term plus forced battery spread:** live 26.9, worse.
- **Neighbourhood term alone:** live 29.7, no gain.
- **Frontier tolerance term:** live 22.7 at 44% of battles, worse.
- **Regret matching (RM+) over the move × reply matrix:** −1 to −12 locally.
- **Extra 3/1/1, 2/2/1 and 1×5 fan-out candidates:** −2 to −3 locally.
- **Hard (unsmoothed) territory count on big maps:** more wins but a worse margin than the soft version.

**Local self-play is not reliable here:** variants that beat c5 locally often lost against real players.

## 4. How we tested

Use live test games on identical setups: the same 4 opponent agent ids and the same seeds, with the seeds taken from real battle logs.

```
python tools/paired.py   # script lives in our repo: tools/paired.py c5:dist/c5.cpp c15:dist/c15.cpp --ranks 1 --ids <agent ids> --seeds <seeds>
```

The test-game limit is 300 per hour, and only one test game can run at a time.

## 5. Ideas for merging with your bot

- **Territory term:** if your bot has its own evaluation, try adding the soft territory term, on big maps only. It was the one clear gain against real opponents on big maps.
- **Opening:** turn 0 = 5 units on the start's neighbour closest to the enemy start, then spread it. All three top bots do this.
- **Unit weight:** if your evaluation values planets much more than units, try weighting units about 0.8 of a planet.

## 6. Building from sources

The single-file `.cpp` files are already built. To rebuild from `src/`:

- **c5:** concatenate `sim.hpp`, `bot3.hpp` (older search bot, included in `src/`), `bot5.hpp`, `mimic.hpp`, `bot6.hpp` and `main6.cpp`, with the `#define`s on top.
- **c15:** the same, with `bot6_x.hpp` and `main_x.cpp` instead of `bot6.hpp` and `main6.cpp`.

Easiest path: edit the single `.cpp` directly.
