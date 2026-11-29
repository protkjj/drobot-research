# Own offline-benchmark computations (NOT literature) — four planners on the same maps, 2026-11-29

Scope: these are the requesting team's own numbers, computed today with the repository's offline Python benchmark
(`benchmark/`: 0.1 m grid A* over states (x, y, mode, flight level) followed by shortcut smoothing; cost
C = wE·E/e_gnd + wS·n_switch + wT·T·v_g with wE/wS/wT = 0.5/0.2/0.3). They are model outputs, not measurements and not
taken from any paper. They are included so the report can connect the literature to the team's map design.

## Takeaway
With any physically plausible energy set, the proposed energy-aware hybrid planner coincides with ground-only planning
whenever a ground route exists and the detour is shorter than a break-even length L* of tens of metres; it flies only
where the ground is blocked or the detour exceeds L*. Its measurable advantage is therefore (a) mission success where
ground-only fails, (b) roughly 40-98 % less energy than flight-only (62-98 % on the 18 m maps), and (c) 55-91 % less
energy than a shortest-distance hybrid on maps that contain obstacles with a short detour. None of the twelve maps currently in the repository except one
(`hard_corridor`) separates the proposed planner from ground-only, and the repository's "derived" coefficient set makes
flight-only beat the proposed planner.

## Method
- Four planners on identical maps and identical energy model:
  - `rover_only` — ground only (stands in for Baseline 1, the 2D ground planner); may roll over obstacles <= 0.15 m.
  - `drone_only` — take off at the start, land only at the goal (Baseline 2).
  - `shortest_hybrid` — plans with a distance-only model (ground and air cost the same per metre, takeoff free), so it
    always flies straight over anything flyable, then its path is re-costed with the real energy model (Baseline 3).
  - `proposed` — minimum of C over the hybrid search result and the feasible baseline paths with every flight segment
    <= 5 m (the robot's per-hop limit). Shortcut smoothing is greedy, so this superset rule (already used in the
    repository's `modal_compare`) keeps the proposed planner from being reported worse than a path it could also take.
- Energy sets (per-metre coefficients at 0.3 m/s ground, 0.5 m/s air; takeoff 5 s, landing 4 s):

| Set | Ground (Wh/m) | Air (Wh/m) | Air/ground per metre | Takeoff + landing (Wh) | Hop cost in metres of driving |
|---|---|---|---|---|---|
| default (repository) | 0.5 | 2.0 | 4.0 | 5.0 + 3.0 (+2.0 Wh per m altitude, both ways) | 26.4 (at 1.3 m altitude) |
| derived (repository) | 0.5 | 0.6 | 1.2 | 0.5 + 0.3 (+0.4 Wh per m altitude, both ways) | 3.7 |
| lit_flightcheap (hotel 25 W, drive 4 W, flight 300 W) | 0.0269 | 0.181 | 6.7 | 0.45 + 0.36 | 30.3 |
| lit_gpuboard (hotel 50 W, drive 4 W, flight 650 W) | 0.0500 | 0.389 | 7.8 | 0.97 + 0.78 | 35.0 |
| lit_nominal (hotel 15 W, drive 2.5 W, flight 430 W) | 0.0162 | 0.247 | 15.3 | 0.62 + 0.49 | 68.7 |
| lit_flightcostly (hotel 10 W, drive 1 W, flight 600 W) | 0.0102 | 0.339 | 33.3 | 0.85 + 0.68 | 149.7 |

  The three `lit_*` cases nominal / flightcheap / flightcostly are the "three estimate cases" of the efficiency notes
  (`efficiency_metrics_power_models.md`, section 6). `lit_gpuboard` is an added case: electronics load of a GPU
  perception computer (30-90 W class in the platform notes, 50 W assumed) with the 650 W central flight power of the
  platform notes. Takeoff/landing = total flight-mode power x duration; altitude term = m·g/0.5 per metre (negligible).

## Findings (computed)

### 1. Closed-form break-even detour, checked against the grid search
For one obstacle that is flown over along d_f metres, flying beats a ground detour that is L metres longer than the
straight route when L > L*:

    c_g   = wE + wT                                  (cost of 1 m driving, = 0.8)
    c_air = wE·(e_air/e_gnd) + wT·(v_g/v_air)         (cost of 1 m flying)
    C_hop = wE·E_hop/e_gnd + 2·wS + wT·(t_TO + t_L)·v_g
    L*    = (C_hop + (c_air − c_g)·d_f) / c_g
    energy only:  L*_E = (E_hop + (e_air − e_gnd)·d_f) / e_gnd

| Set | L* (d_f = 1.1 m), weights 0.5/0.2/0.3 | L*_E energy only | Where the grid search flips from detour to flight (extra detour, 0.5 m high, 1 m deep) |
|---|---|---|---|
| default | 19.9 m | 29.7 m | between +15.2 and +22.9 m |
| derived | 3.8 m | 3.9 m | between +3.2 and +4.6 m |
| lit_flightcheap | about 24 m | about 37 m | between +24 and +35 m |
| lit_gpuboard | about 28 m | about 42 m | between +24 and +35 m (1 m deep); +37 and +49 m (4 m deep) |
| lit_nominal | about 54 m | about 84 m | between +46 and +66 m (1 m deep); +69 and +89 m (4 m deep) |
| lit_flightcostly | about 117 m | about 185 m | no flip up to +106 m |

L* is governed mainly by the hop cost expressed in metres of driving (H = E_hop/e_gnd); the per-metre ratio matters less
for short hops. With weights 0.5/0.2/0.3 and d_f = 1.1 m: H = 16 gives L* of 12-22 m, H = 50 gives 33-43 m and H = 100
gives 64-74 m over ratios 1.2-16. Weight presets on the default set: energy-first 0.7/0.2/0.1 -> 26.8 m; balanced
0.5/0.2/0.3 -> 19.9 m; time-first 0.3/0.1/0.6 -> 11.6 m; time only -> 2.3 m.

### 2. The twelve maps already in the repository
(6 benchmark maps easy/medium/hard x open/corridor, 17-21 m start-goal; 6 base maps, 9 m, one 4 x 3 m box of height
0.05-2.5 m with a 1.9 m side gap.)

- default and all four `lit_*` sets: the proposed planner equals `rover_only` on 11 of 12 maps (no flight). It flies only
  on `hard_corridor` (3 hops), where `rover_only` finds no path.
- Energy on `base_map_h0.5` (rover / drone / shortest / proposed, Wh): default 5.13 / 29.20 / 21.19 / 5.13;
  lit_nominal 0.17 / 3.38 / 2.10 / 0.17; lit_gpuboard 0.51 / 5.29 / 3.44 / 0.51.
- Energy on `hard_corridor` (drone / shortest / proposed): default 59.07 / 57.26 / 57.26; lit_nominal 6.71 / 4.67 / 4.40;
  lit_gpuboard 10.58 / 7.74 / 7.35.
- derived: `drone_only` has a lower cost C than the proposed planner on 5 of the 6 benchmark maps (e.g. medium_open
  17.9 vs 24.1, hard_open 19.6 vs 29.5) and lower energy on the four medium/hard maps (e.g. medium_open 13.28 vs
  15.04 Wh). Reason: 0.6 Wh/m flying vs 0.5 Wh/m driving at a higher speed makes a metre of flight cheaper than a metre
  of driving (0.78 vs 0.80 in C), and flight-only is not bound by the 5 m hop limit.

### 3. Candidate scenario maps (proposed today; dimensions tied to standard test-method sizes)
All 6 m x 20 m with 18 m start-goal unless noted; 0.5 m box / barricade, 0.2 m hurdle, 1.2 m side passage.

| Map | Layout |
|---|---|
| S0_open | no obstacle |
| S1_short_detour | one 0.5 m box, 1.2 m passage beside it |
| S2_blocked | 0.5 m barricade across the full width |
| S3_mixed | 0.2 m hurdle with passage + full-width 0.5 m barricade + 0.5 m box with passage |
| S4_loop | 34 m x 9 m floor, two parallel corridors joined at both ends; the near corridor is blocked by a 0.5 m barricade, so the ground route goes round the loop (about 60 m); start-goal 6 m apart |
| S5_tall | a 2.5 m wall (cannot be flown over), 1.2 m passage |

Energy in Wh (rover / drone / shortest / proposed) and what the proposed planner does:

| Map | default | lit_nominal | lit_gpuboard | lit_flightcheap | lit_flightcostly |
|---|---|---|---|---|---|
| S0_open | 9.00 / 47.20 / 9.00 / 9.00 ground | 0.29 / 5.59 / 0.29 / 0.29 ground | 0.90 / 8.77 / 0.90 / 0.90 ground | 0.48 / 4.09 / 0.48 / 0.48 ground | 0.18 / 7.65 / 0.18 / 0.18 ground |
| S1_short_detour | 9.25 / 47.20 / 22.18 / 9.25 ground | 0.30 / 5.60 / 1.72 / 0.30 ground | 0.92 / 8.79 / 3.11 / 0.92 ground | 0.50 / 4.10 / 1.52 / 0.50 ground | 0.19 / 7.66 / 2.15 / 0.19 ground |
| S2_blocked | none / 47.20 / 22.18 / 21.85 1 hop | none / 5.60 / 1.72 / 1.70 1 hop | none / 8.79 / 3.11 / 3.06 1 hop | none / 4.10 / 1.52 / 1.50 1 hop | none / 7.66 / 2.15 / 2.11 1 hop |
| S3_mixed | none / 47.20 / 47.31 / 22.86 1 hop | none / 5.60 / 4.41 / 1.72 1 hop | none / 8.79 / 7.26 / 3.16 1 hop | none / 4.10 / 3.47 / 1.56 1 hop | none / 7.66 / 5.83 / 2.13 1 hop |
| S4_loop | 30.18 / 23.20 / 16.18 / 15.85 1 hop | 0.98 / 2.63 / 1.53 / 0.98 ground | 3.02 / 4.12 / 2.51 / 2.46 1 hop | 1.62 / 1.93 / 1.20 / 1.18 1 hop | 0.61 / 3.60 / 2.03 / 0.61 ground |
| S5_tall | 9.25 / 48.32 / 9.25 / 9.25 ground | 0.30 / 5.72 / 0.30 / 0.30 ground | 0.92 / 9.04 / 0.93 / 0.92 ground | 0.50 / 4.18 / 0.50 / 0.50 ground | 0.19 / 7.76 / 0.19 / 0.19 ground |

Travel time (s), identical across the `lit_*` and default sets except where the choice changes: S0 60 / 45 / 60 / 60;
S1 62 / 45 / 68 / 62; S2 none / 45 / 68 / 68; S3 none / 45 / 83 / 73-74; S4 201 / 21 / 28 / 28 when the proposed planner
flies and 201 when it stays on the ground; S5 62 / 46 / 62 / 62.

Energy saving of the proposed planner, range over the four `lit_*` sets:
- vs flight-only: 88-98 % (S0, S1, S5), 63-73 % (S2), 62-72 % (S3), 39-83 % (S4).
- vs shortest-distance hybrid: 67-91 % (S1), 55-64 % (S3), 1-2 % (S2, both make the same single hop), 0 % (S0, S5).
- vs ground-only: 0 % wherever a ground route exists and the detour is below L*; on S4 it is 18-27 % for the two sets
  whose L* is below the 60 m loop (and travel time drops from 201 s to 28 s) and 0 % for the two sets whose L* is
  above it; ground-only fails on S2 and S3.
- derived set on S3: the proposed planner flies all three obstacles (13.79 Wh) and flight-only uses less energy
  (12.24 Wh), i.e. the proposed planner is 12.6 % worse than flight-only.

### 4. One-barrier sweep (detour length x depth x height), default and derived
0.5 m high, 1 m deep barrier, 1 m side passage, 9 m start-goal; extra detour varied from 2 to 46 m by widening the room.
- default: proposed = ground-only up to +15.2 m, flies from +22.9 m. Where it flies at +22.9 m it uses 8.7 % MORE energy
  than ground-only (17.35 vs 15.96 Wh) because C also contains time; from +34.6 m it saves 20-37 %.
  Versus flight-only it saves 41-81 %; versus shortest-hybrid 31-69 % while detouring and about 2 % once both fly.
- derived: flies from +4.6 m; saves only 10 % versus flight-only (1.8 % for a 4 m deep barrier), and flight-only has the
  lower cost C (9.67 vs 9.93).
- Blocked passage (no gap): ground-only finds no path; proposed is 0-5 % better than shortest-hybrid and 25-43 %
  (default) better than flight-only.

## Caveats
- The offline Python model differs from the C++ Nav2 planner: it has no path-clearance cost, does not enforce the 5 m
  hop limit inside the search (hops are only checked afterwards), and cannot fly over obstacles above 0.95 m (fixed
  0.8 m clearance under a 1.75 m altitude limit) whereas the C++ planner now flies over up to 1.55 m.
- The repository's `drone_only` mode never allows landing (its landing test requires ground mode to be allowed), so it
  always returned "no path"; the numbers here use a corrected copy in a scratch script, the repository file is unchanged.
- `rover_only` rolls over <= 0.15 m obstacles using the 2.5D map; a real 2D lidar planner would instead not see
  obstacles below its scan plane (0.30 m), which is a different failure mode not modelled here.
- Energy is the planner's own model applied to its own path (the same limitation the evaluation notes flag for
  published work); nothing here is measured.
- Each configuration was computed once (deterministic search); no Gazebo runs were made for the S* maps.
