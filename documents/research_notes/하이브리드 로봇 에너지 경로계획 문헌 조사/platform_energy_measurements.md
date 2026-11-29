# Measured energy and power of hybrid aerial-ground robots, small quadrotors and small wheeled rovers

Scope: empirical numbers for choosing energy parameters of a ~2.7 kg four-wheel skid-steer rover that also flies as a quadrotor (ground ~0.3 m/s, flight ~0.5 m/s, hops of at most ~5 m at ~0.8 m altitude).

Status tags used on every number:

- **M** = measured on hardware by the authors (method quoted where the paper states it)
- **E** = estimated by the authors from hardware quantities (e.g. average current x nominal voltage, or read off their own figure)
- **S** = simulated / model output
- **A** = assumed by the authors
- **C** = computed by me from numbers printed in the paper (arithmetic shown)
- **2nd** = taken from a secondary source (another paper's comparison table or related-work section); primary not opened

All PDFs were downloaded and text-extracted; figure-only numbers were read from rendered page images. Where a source could only be reached through a fetch-and-summarise tool or an abstract, that is stated.

---

## Key question 1: Hybrid aerial-ground platforms — reported ground power, flight power, and rolling-vs-flying ratio

### Takeaway

Fourteen hybrid platforms publish hardware power for both modes. The flight-to-ground **power** ratio splits cleanly by drive type: propeller-thrust-driven rolling on passive wheels gives roughly 2.6x to 14x (one outlier at 28.5x), while motor-driven wheels give roughly 30x to 100x on platforms of 0.8 kg and above (13x on a 41 g micro platform). Absolute ground power of motor-driven hybrids in the 0.8-2.8 kg class is 4-25 W; flight power in the 1.5-4.2 kg class is 450-990 W.

### Cited Findings

#### Table 1 — primary sources opened, hardware numbers for both modes

| Platform (mass) | Ground mode | Flight / hover | Speeds | Ratio claimed by authors | Status |
|---|---|---|---|---|---|
| Rollocopter, passive 2 wheels, thrust-driven (4.231 kg) | 194.5 W (sigma 17.6) | 971.9 W (sigma 66.3) | 0.3 m/s desired, both modes | "Rolling is 5x more efficient"; 3.5x in the autonomous run | M |
| TABV 2022, passive wheels (0.8477 kg) | not given in W; mean normalised thrust 0.138 | not given in W; mean normalised thrust 0.522 | velocity limit 1 m/s, both | energy ratio "approximately 1 : 7" | M (ratio only) |
| TABV 2025 exploration platform, passive wheels (1.85 kg) | 90 W | 648 W | hardware speeds not stated | "7.2 times higher" | reported for hardware; method not described |
| DoubleBee, bicopter + 2 active wheels (2.78 kg) | 10 W (ground mode, "power-saving"); 92 W (decoupled mode, "high-power") | 462 W; 421 W in ground effect | not stated | none stated (46x from the figure, C) | M (mean power, Fig. 5) |
| Qin et al., bicopter + 1 passive wheel (1.95 kg) | rolling 176 W; sitting still on wheel 106 W | hover 454.5 W | not stated | rolling and sitting "save 61, and 77% power" | M (mean over 10 s) |
| Roller-Quadrotor, unicycle servo drive (~1.5 kg) | 15.7 and 15.6 W **per kg** -> 23.5 W (C) | 657.8 W **per kg** -> 986.7 W (C) | roll 0.18 m/s (C: 518.4 m / 48 min); flight 2.0 m/s (C: 216 m / 1.8 min) | range "approximately 2.8 times greater", operating time "about 41.2 times longer" | M via battery mAh over timed runs |
| CapsuleBot, bicopter with actuated wheel-rotors (~1.8 kg) | 5.2 W | 480.6 W | ~0.5 m/s both | "comprehensive efficiency" 98.9% (= 92x, C) | M |
| Tilt-Ropter, tilt-rotor quad + passive wheels (~1.5 kg) | 47.38 W | 653.64 W | max 1.5 m/s in tracking tests | ground "only 7.2% of that in aerial flight" | M (battery voltage x ESC current) |
| BogieCopter, tilt-rotor quad + 4 passive wheels (2.7 +/- 0.1 kg) | 29.8 W at ~1 m/s; 169.5 W at ~4.1 m/s; 58.6 W at ~1 m/s with 2 kg payload | 850.3 W; 1497.2 W with 2 kg payload | 1 m/s both | "28.8x less energy than the flight"; "25.5x" with payload | M (current and battery voltage logged) |
| Duawlfin, quad whose motors drive wheels through one-way bearings (~0.8 kg) | 3.9 / 8.2 / 14.9 W at 1.0 / 1.5 / 2.0 m/s; 4.0-5.4 W at 0.5 m/s on 5-30 deg slopes | hover 124.35 W; 124.6 / 140.6 / 188.8 W at 1.0 / 1.5 / 2.0 m/s | as listed | "over 30 times higher" | M |
| Skater, bicopter + 2 passive wheels (0.835 kg) | 32 W above a 9 W standby | 226 W above a 9 W standby | vmax 1.0 m/s both | 85.8%; endurance "about 7 times longer" | M |
| FlyOrb, spherical shell, inertia-wheel drive (1.17 kg) | 7.22 W | hover 231.99 W | roll 0.3505 +/- 0.0137 m/s | "power saving efficiency is 96.8%" | "experimental measurements and calculations" |
| M4 morphobot (~6.0 kg; weight table totals 5.6 kg) | UGV 30 W flat, 100 W rough terrain or ramp | UAS 3000 W | not stated | none stated (100x, C) | E (average current x reference voltage) |
| "Flying car", Crazyflie + 2-wheel base (41.0 g) | 0.60 W at 0.1 m/s | 7.83 W at 0.3 m/s (bare Crazyflie 6.86 W) | as listed | wheel battery life "~8.4 times longer"; COT "87% lower" | M |
| HyTAQ, quad in rolling cage, thrust-driven (mass not in the source opened) | 50 min / 9.0 km on linoleum at 3 m/s -> ~18 W (C) | hover "about 110 W"; "about 160 W" at 11.30 m/s; 5.5 min / 3.6 km | roll 3-4 m/s optimum; flight 10.7 m/s optimum | "at least 10 times greater operation time and 2.5 times greater operation range"; 11x range at 2 m/s | M |

Source quotes for Table 1, one platform per bullet:

- Rollocopter: "The total mass of the system is 4.231 kg. The wheels, bearings, and mounting, weigh around 500g." "We collected rolling and flight data in the test course and log battery voltage and current levels. The desired velocity of both air and ground traversal was set at 0.3 m/s." Table I: "Rolling 194.5 17.6 / Flying 971.9 66.3 ... COMPARISON OF AVERAGE POWER USAGE DURING ROLLING VS. FLIGHT OVER 7 MINUTES. ROLLING IS 5X MORE EFFICIENT." In the autonomous comparison: "we observed about a 3.5x reduction in power consumption while rolling vs. flying, due to the use of a higher desired thrust while rolling. However, >5x power reductions are entirely feasible by using lower rolling thrust." — [Fan et al., arXiv 2009.05631](https://arxiv.org/abs/2009.05631)
- Rollocopter, assumed wheel-less baseline (A): "we approximate the average power consumption of an aerial vehicle without wheels to be roughly 650 W ... the minimum percentage of rolling time to total travel time to justify a hybrid vehicle configuration over a purely aerial one is calculated as 41.4%." — [Fan et al., arXiv 2009.05631](https://arxiv.org/abs/2009.05631)
- TABV 2022: "The wheels, bearings, and shafts weigh 140g. The overall weight of the robot is 847.7g, including a 2300 mAh - 14.8 V battery that weighs 235g." "It can hover up to 9 minutes in aerial locomotion." "the TABV passes through the environment in terrestrial and aerial locomotion with the same velocity limit 1m/s, respectively. ... The average thrust is 0.138 in terrestrial locomotion and 0.522 in aerial locomotion. ... We also experimentally measure that the corresponding energy consumption ratio is approximately 1 : 7." — [Zhang et al., arXiv 2109.04706](https://arxiv.org/abs/2109.04706)
- TABV 2022, sensitivity of thrust-driven rolling to the thrust setting (M): with a constant thrust "at 80% of the robot's gravity" versus their adaptive controller at "no more than 30% of that", "We experimentally test that the former consumes four times as much energy as the latter." — [Zhang et al., arXiv 2109.04706](https://arxiv.org/abs/2109.04706)
- TABV 2025: "The TABV weighs 1.85 kg, equipped with a Livox 360 and a Jetson Xavier NX. ... The TABV consumes 648 W in the aerial modality and 90 W in the terrestrial modality, making the aerial power consumption 7.2 times higher." — [Gao, Zhang et al., arXiv 2507.21338](https://arxiv.org/abs/2507.21338)
- DoubleBee: "The overall weight of the robot with a 5300mAh 6-cell lithium polymer battery is 2.78Kg." Fig. 5 bar labels (read from the rendered figure): aerial 421 (with ground effect) and 462; ground high-power 92; ground power-saving 10. "ground power-saving mode indicates the robot stays static or moves at a relatively slow speed. For DoubleBee, we consider the decoupled mode to be the high-power mode and the ground mode to be the power-saving mode. In the air, DoubleBee consumes the most power when flying at an altitude where the ground effect is negligible (above 0.5m)." — [Cao et al., arXiv 2303.05075](https://arxiv.org/abs/2303.05075)
- Qin et al.: "The total takeoff weight of the whole UAV is 1950 g." Fig. 13 bar labels (read from the rendered figure): H 454.5, R 176, S 106, with caption "The numbers above each bar are the mean power consumption of the state over 10 seconds." "when comparing to the H state, R state, and S states save 61, and 77% power, respectively." — [Qin et al., arXiv 2003.09242](https://arxiv.org/abs/2003.09242)
- Roller-Quadrotor, Table I "RESULTS OF ENERGY CONSUMPTION EXPERIMENTS", columns "Total Energy Consumption" and "Average Energy Consumption Per Unit kg": Group 1 rolling 48 min, 518.4 m, 1270 mah at 14.8 V, 15.7 W, 87.0 J/m; Group 2 rolling 40.33 min, 435.6 m, 1060 mah, 15.6 W, 86.4 J/m; Group 3 "Manual flying about 1.8 min 216 m", 2000 mah at 14.8 V, 657.8 W, 328.9 J/m. "Roller-Quadrotor has a weight of approximately 1.5 kg". Rolling test condition: "a fixed angular velocity of w = 1 rad/s and a circular trajectory radius of 25 cm". — [Zheng et al., arXiv 2303.00668](https://arxiv.org/abs/2303.00668)
- Roller-Quadrotor, my check that the table is per kilogram (C): 1.270 Ah x 14.8 V = 18.80 Wh = 67.7 kJ; / 2880 s = 23.5 W; / 1.5 kg = 15.7 W/kg, matching the table. The flight row uses the full nominal 2000 mAh over "about 1.8 min", so 986.7 W is an authors' battery-capacity estimate rather than a logged power. — [Zheng et al., arXiv 2303.00668](https://arxiv.org/abs/2303.00668)
- CapsuleBot: "The total mass of CapsuleBot is approximately 1.8 kg." "In wheel mode, the robot is programmed to roll at a velocity of approximately 0.5 m/s with a circular trajectory radius of about 1 m. The energy consumption of the robot in aerial mode is tested during manual control, with a flight speed of approximately 0.5 m/s". "The mean power of aerial mode, denoted as Pa, is about 480.6 W (with a weight-to-power ratio of 3.7 g/W ...), while the mean power of wheel mode, denoted as Pg, is about 5.2 W". — [Zheng et al., arXiv 2309.09224](https://arxiv.org/abs/2309.09224)
- Tilt-Ropter: "The fully assembled Tilt-Ropter, equipped with an ACE 5300 mAh 45C battery, weighs only about 1.5 kg". "The power consumption is calculated by multiplying the voltage and current of the battery measured during the experiments. ... We calculated the average power consumption during the aerial flight and ground locomotion phases, which are 653.64 W and 47.38 W, respectively. The results indicate that the power consumption of the robot in ground locomotion is only 7.2% of that in aerial flight." — [Wang et al., arXiv 2602.01700](https://arxiv.org/abs/2602.01700)
- BogieCopter: "The mass of BogieCopter without payload was determined to be 2.7 kg +/- 0.1 kg". "During all tests, the instantaneous current and battery voltage were logged". "comparing the flight without payload to the ground locomotion without payload, with the same speed of 1 m/s, the ground locomotion requires 28.8x less energy than the flight, only consuming 29.8 W." "Moving on the ground with a 2 kg payload at 1 m/s, only requires 58.6 W, 25.5x less than flying with the payload." Fig. 13 labels (read from the rendered figure): G_1 29.8, G_1_P 58.6, G_4.1 169.5, 14 deg 228.9, 22 deg 258.0, 33 deg 478.9, wall-climb 1524.3, F 850.3, F_P 1497.2 W. The figure means give 850.3 / 29.8 = 28.5 (C), slightly below the "28.8x" in the text. — [Dias et al., arXiv 2303.01933](https://arxiv.org/abs/2303.01933)
- BogieCopter drives on the ground with its rotors tilted 90 degrees so thrust is parallel to the surface; it is still propeller-driven, which is why its ratio is far above the other passive-wheel designs. Design text: "To switch from the flight to ground/surface locomotion mode, the two axles are simply tilted 90 deg inwards". — [Dias et al., arXiv 2303.01933](https://arxiv.org/abs/2303.01933)
- Duawlfin: "The entire vehicle weighs only about 800 g". Table II "AVERAGE POWER CONSUMPTION DURING CIRCULAR MOTION": speed 1.0 / 1.5 / 2.0 m/s, fly 124.6 / 140.6 / 188.8 W, drive 3.9 / 8.2 / 14.9 W. "At 1.0 m/s, ground-mode operation consumes only 3.9 W, whereas flight mode requires 124.6 W, which is over 30 times higher." Table IV: hover power baseline 120.57 W, Duawlfin 124.35 W; "Both hover power and figure-8 trajectory tracking power are only about 3.23% higher than those of the baseline". Table III (0.5 m/s on slopes): 5 deg 4.0 W, 10 deg 4.6 W, 15 deg 4.5 W, 20 deg 4.5 W, 25 deg 5.0 W, 30 deg 5.4 W. The circle is called "1-METER DIAMETER" in the table caption and "a radius of 1 meter" in the text; the printed lateral accelerations (0.20 g at 1.0 m/s) match a 0.5 m radius (C), so these are tight-turn powers. — [Duawlfin, arXiv 2505.13836](https://arxiv.org/abs/2505.13836)
- Skater: "The total weight of Skater is 835 g". "Both trajectories share the same maximum velocity vmax and acceleration amax of 1.0 m/s and 0.6 m/s2, respectively. We measure the standby power Ps of the vehicle, which is 9 W. Subtracting the standby power, the average power of the robot in aerial mode Pa is 226 W, while the average power in ground mode Pg is 32 W ... the endurance of the robot in ground locomotion mode is about 7 times longer than in aerial locomotion mode." — [Lin et al., arXiv 2403.01991](https://arxiv.org/abs/2403.01991)
- FlyOrb: "FlyOrb uses a 80 g inertial wheel to drive the full 1.17 kg system. ... Through experimental measurements and calculations, the average rolling power of FlyOrb is 7.22 W, and the power during aerial hovering is 231.99 W. So the power saving efficiency is 96.8%." "the calculated rolling speed was 0.3505+/-0.0137 m/s." This is a lab-hosted PDF whose file name suggests RA-L 2026; I did not verify the venue. — [FlyOrb, lab-hosted PDF](https://astar-lab.github.io/attaches/docs/journals/RAL2026.pdf)
- M4: "The robot weighs approximately 6.0 kg with all components"; Table 1 header "total weight = 5.6kg". Fig. 9 (read from the rendered figure), flat terrain: UGV 30, UAS 3000, legged 40, MIP 50, thruster-assisted MIP 50, tumbling 1500, crouching 45 W; caption "The power consumption is estimated based on the average current and reference voltages during the locomotion." "Each wheel motor operates at 12V and draws 1-3A while each propeller motor operates at 24V and draws 20-40A, depending on the load. Each joint servo operates at 7.4V and draws 0.1-0.3A to transform or hold position". — [Sihite et al., Nature Communications 2023](https://doi.org/10.1038/s41467-023-39018-y)
- Flying car: Table II "Energetics": "Crazyflie 0.3 [m/s] 5.7 [min] 103 [m] 6.86 [W] 81.8 [COT]; Flying Car 0.3 5.0 90 7.83 64.9; Wheels 0.1 42 252 0.60 14.9". Table I: total mass 41.0 g. "Adding wheels to the base of the Crazyflie reduced its flying time by ~12%. However, the battery life of the flying car using wheels was ~8.4 times longer than that of the flying car when it flew ... the flying car could travel 90 m by flying and 252 m by driving. The cost of transport of driving is 87% lower than that of flying". The table's own COT values give 1 - 14.9/64.9 = 77% (C), so the "87%" in the text does not match the table. Read from an archived copy of the MIT open-access PDF. — [Araki et al., ICRA 2017](https://doi.org/10.1109/ICRA.2017.7989657); [open copy](https://dspace.mit.edu/handle/1721.1/132592)
- HyTAQ, from the inventors' patent, which reproduces the journal experiments: "The quadrotor was tested inside a wind tunnel to measure the power consumption during flight ... the power was directly measured from the power source ... Hovering required about 110 W of power. ... At a pitch angle of 30 deg, which corresponded to a horizontal speed of 11.30 m/s, the quadrotor consumed about 160 W." Terrestrial: "Power consumption was measured directly from the battery output using voltage and current sensors." Table II "SUMMARY OF RESULTS FROM EXPERIMENTS": Flight, optimal speed 10.7 m/s, max range 3.6 km, max time 5.5 min; Linoleum Crr 0.015, 3 m/s, 9.0 km, 50 min; Carpet 0.030, 3 m/s, 8.5 km, 47 min; Turf 0.090, 4 m/s, 5.2 km, 22 min. Battery: "Lithium-Polymer 3S, 1350 mAh". "For instance at 2 m/s the rolling distance on linoleum is about 11 times greater than the flight range ... extrapolation of available experimental data (See FIG. 23) shows that beyond 8 m/s rolling on linoleum should be less efficient than flying." — [Kalantari and Spenko, US 9,061,558 B2](https://patents.google.com/patent/US9061558B2/en)
- HyTAQ, the two commonly repeated claims both appear in the patent: "Experimental results showed that the hybrid vehicle can travel a distance four times greater and operate almost six times longer than an aerial-only system" (the ICRA 2013 wording) and "the hybrid system has at least 10 times greater operation time and 2.5 times greater operation range" (the later linoleum tests). — [Kalantari and Spenko, US 9,061,558 B2](https://patents.google.com/patent/US9061558B2/en)

#### Additional hardware data points

- A 24.62 kg deformable land-air robot: "we measured and estimated the robot's average power consumption during hovering and driving. The result shows that the power consumption of driving (2840 W) is 54.75 % lower than that of flying (6276 W)." Too heavy to transfer, but it shows the ratio collapses to about 2x when ground mode keeps rotors loaded. — [arXiv 2210.16875](https://arxiv.org/abs/2210.16875)
- DoubleBee (m = 3.22 kg in this study) climbing two 6 cm steps with learned thrust assist, hardware Table V: "Distance travelled 1.26 m to 1.40 m; Duration (2.95 +/- 0.64) s; Mean electrical power (275 +/- 21) W; Integrated electrical energy (823 +/- 229) J". "The hardware figure is total battery power". — [Li et al., arXiv 2603.26687](https://arxiv.org/abs/2603.26687)

#### Table 2 — numbers that are simulated or assumed, not measured

| Source | What is given | Status |
|---|---|---|
| HyFDR (quad + 4 powered wheels), Gazebo | m = 1.477 kg, rolling friction 0.06, 1 m nodes; per-node cost: ground 0.89 J, fly-up 91.95 J, fly-down 76.54 J, fly-around 77.15 J at 1 m/s | S |
| Rollocopter 2019 concept paper | "Power consumption coeff." 1.0 W/N^2 and 0.1 W/N, mass 1.0 kg, radius 0.25 m, "used for the simulation results of the energy-efficiency analysis" | A + S |
| Suh et al. multi-modal planner | ground energy cost "found with Drivocopter parameters"; mode-switch costs "are constant takeoff and landing energy costs obtained via trajectory optimization" (values not printed) | S |
| M4 path-planning thesis | "Aerial travel cost: 60 W - Ground travel cost: 1 W - Morphing cost: 30 W", 1 m/s both modes, morphing 5 s | A |
| TABV 2025 simulations | "So we set PT = 1, and PA = 7"; "vT,max = 0.5 m/s, vA,max = 1.0 m/s" | A (from their 7.2x) |
| Rollocopter autonomy thesis, mid-level planner | "the cost of a node in the air five times greater than the cost of a node on the ground" | A (from the measured 5x) |

- HyFDR values and the statement "for v = 1m, we get the hovering energy per node equal to 77 joules" — [Sharif et al., ICINCO 2018](https://www.scitepress.org/Papers/2018/69126/69126.pdf)
- Rollocopter 2019 model parameters, Table 1 — [Sabet et al., IEEE Aerospace 2019](https://doi.org/10.1109/AERO.2019.8741685); [copy opened](https://list.cals.arizona.edu/pipermail/uas/attachments/20210129/e76d41ed/attachment.pdf)
- Suh et al. quotes — [Suh et al., arXiv 1909.10209](https://arxiv.org/abs/1909.10209)
- M4 thesis assumptions: "Time required for morphing between aerial and ground modes is assumed to be 5 seconds." "Travel speed for both aerial and ground modes is assumed to be 1 m/s." — [arXiv 2308.13972](https://arxiv.org/abs/2308.13972)
- TABV 2025 simulation settings — [arXiv 2507.21338](https://arxiv.org/abs/2507.21338)
- Rollocopter planner weight — [Bartlett thesis, arXiv 2409.09967](https://arxiv.org/abs/2409.09967)

#### Table 3 — secondary comparison tables (ratios only; primary papers not opened unless noted)

"Energy efficiency" here is defined by these authors as 1 - Pg/Pa.

| Platform | Value | Where tabulated |
|---|---|---|
| Skywalker (Pan et al. 2023) | 75.2% (= 4.0x); top ground speed 5 m/s | Skater Table III; FlyOrb Table II; Duawlfin related work |
| TABV with passive wheels (Zhang et al.) | 85.7% (= 7.0x) | Skater Table III; FlyOrb Table II |
| DoubleBee (Cao et al.) | 97.8%; 10 W / 462 W | Skater Table III; CapsuleBot Table II |
| SytaB (Yang et al.) | ground 19 W, aerial 290 W; 93.4% | CapsuleBot Table II; values "estimated from a figure" by the DoubleBee authors |
| Mintchev and Floreano | 96.2% | Skater Table III |
| Quadrolltor (Jia et al.) | 95.6% | Skater Table III |
| Tan et al. fly-drive vehicle | 58.3% | FlyOrb Table II |
| M4 | 96.6% | FlyOrb Table II |
| Drivocopter | MTOM 5.1 kg, payload 850 g, ground operating time ~11.25x flight | BogieCopter Table I |
| HyTAQ | MTOM 570 g, ground operating time up to ~6x; "weighs around 0.45 kg" | BogieCopter Table I; Roller-Quadrotor text |
| Quadroller | MTOM 1.3 kg, ground operating time ~2x | BogieCopter Table I |
| Flying STAR | MTOM 900 g, thrust-to-weight ~1.36, operating-time ratio "NS" | BogieCopter Table I |
| Pegasus | all energy fields "NS" (not specified) | BogieCopter Table I |

- Skater Table III and Duawlfin's sentence "Pan et al. (2023) demonstrated Skywalker ... up to a speed of 5 m/s and 75.2% energy savings on the ground" — [Lin et al., arXiv 2403.01991](https://arxiv.org/abs/2403.01991); [Duawlfin, arXiv 2505.13836](https://arxiv.org/abs/2505.13836)
- FlyOrb Table II — [FlyOrb, lab-hosted PDF](https://astar-lab.github.io/attaches/docs/journals/RAL2026.pdf)
- CapsuleBot Table II "POWER/EFFICIENCY OF AIR-GROUND BI-COPTER ROBOTS": ground power 5.2 / 10 / 19 / 106 W and aerial power 480.6 / 462 / 290 / 454.5 W for Proposed / Cao / Yang / Qin. — [Zheng et al., arXiv 2309.09224](https://arxiv.org/abs/2309.09224)
- The "106 W" that CapsuleBot and BogieCopter list as Qin's ground power is the sitting-still state in the primary figure; Qin's rolling state is 176 W. — [Qin et al., arXiv 2003.09242](https://arxiv.org/abs/2003.09242)
- DoubleBee's note on the provenance of its comparison bars: "The average power consumption of the single-wheel robot is obtained directly from [17], while the power consumption of SytaB is estimated from a figure in [13]." — [Cao et al., arXiv 2303.05075](https://arxiv.org/abs/2303.05075)
- BogieCopter Table I and its summary "The addition of a GAM allows an increase of between 1.33 to 11.25 times in the operating time when ground locomotion is used instead of aerial locomotion." — [Dias et al., arXiv 2303.01933](https://arxiv.org/abs/2303.01933)
- A later group summarises the passive-wheel literature the same way: "According to existing bimodal vehicle design papers [17, 22, 23], the average power in aerial modality is about 5 ~ 8x higher (7.2x for ours) than terrestrial modality." — [arXiv 2507.21338](https://arxiv.org/abs/2507.21338)
- FSTAR2 abstract (publisher abstract retrieved from the DOAJ record; full text not opened): "Experiments show that the clutch reduces the driving energy consumption by up to 52% and enables driving at higher speeds. ... the algorithm favors driving whenever possible (driving is almost three times more energy efficient at the considered speed - 2 m/s). ... drive at speeds of up to 4.5 m/s, which is an increase of 50% compared to FSTAR." — [Gefen and Zarrouk, IEEE Access 2022](https://doi.org/10.1109/ACCESS.2022.3218305); [DOAJ record](https://doaj.org/article/f9970776a35e42f48917dacccebe3311)

### Inferences

- Flight-to-ground power ratios computed from Table 1 (C). Thrust-driven passive wheels: Qin 2.6x rolling (4.3x sitting), Rollocopter 5.0x (3.5x in the autonomous run), TABV 7x, TABV 2025 7.2x, Skater 7.1x net of standby (5.7x including it), Tilt-Ropter 13.8x, BogieCopter 28.5x. Motor-driven wheels: flying car 13x, Duawlfin 32x, FlyOrb 32x, Roller-Quadrotor 42x, DoubleBee 46x, CapsuleBot 92x, M4 100x (estimate).
- A rover with four driven wheels belongs to the second group. Using a "5-7x" ratio, which is the figure most often repeated from the TABV and Rollocopter papers, would understate the driving advantage of the target platform by about an order of magnitude in power terms.
- The ratio of energy **per metre** is smaller than the ratio of power whenever the robot drives slower than it flies. Roller-Quadrotor shows this most clearly: 42x in power but only 3.8x per metre (C), because it rolled at 0.18 m/s and flew at 2 m/s. The target's planned speeds (0.3 m/s ground, 0.5 m/s flight) will shrink a power ratio by a factor of 0.6.
- Ground power of thrust-driven designs depends strongly on the thrust setpoint (4x between 80% and under 30% of weight in the TABV comparison; 3.5x versus 5x in the Rollocopter paper), so those ratios are controller-dependent and not a property of the hardware.

### Gaps

- Unverified in a primary source; do not present as fact:
  - Drivocopter ground and flight power. Only BogieCopter's survey row (5.1 kg, ~11.25x operating time) was seen. Primary: [Kalantari et al., IEEE Aerospace 2020](https://doi.org/10.1109/AERO47225.2020.9172782), not opened (paywalled).
  - Skywalker "75.2%" and "5 m/s". Seen in three secondary sources only. Primary: [Pan et al., RA-L 2023](https://doi.org/10.1109/LRA.2023.3256920), not opened.
  - Flying STAR (2019) "runs on the ground at up to 2.6 m/s to save energy". Seen only in a search-result snippet of the abstract. Primary: [Meiri and Zarrouk, ICRA 2019](https://doi.org/10.1109/ICRA.2019.8794260), not opened. No driving or flying wattage for FSTAR or FSTAR2 was found.
  - HyTAQ mass (0.45 kg, or 570 g with cage). Secondary only; the patent gives no mass. The "11 times range, 10 times operating time" abstract claim of [Kalantari and Spenko, T-RO 2014](https://doi.org/10.1109/TRO.2014.2337555) was confirmed through the patent text and through the Karydis and Kumar review, not through the journal PDF.
  - SytaB 19 W / 290 W, Quadrolltor 95.6%, Mintchev 96.2%, Tan et al. 58.3%, Quadroller ~2x: secondary tables only.
- No energy numbers were found for Pegasus-style commercial drive-fly vehicles; the one survey table that lists Pegasus marks every field "NS".
- The TABV 2023 model-based planning paper contains no power data. — [arXiv 2403.00322](https://arxiv.org/abs/2403.00322)
- Speeds are missing for DoubleBee, Qin, M4 and the TABV 2025 hardware runs, so their figures cannot be turned into energy per metre.
- Whether "ground power" includes the avionics and companion computer is stated only by Skater (9 W standby subtracted) and Tilt-Ropter and BogieCopter (battery-level measurement). For Duawlfin, CapsuleBot, FlyOrb and DoubleBee the measurement boundary is not described.

---

## Key question 2: Hover power per kilogram for 0.5-5 kg multirotors, and what it implies at ~2.7 kg with wheels

### Takeaway

Clean quadrotors in this class measure about 120-200 W/kg in hover or slow flight, in line with the review figure of "about 200 W/kg". Hybrid platforms carrying wheels, cages or tilt mechanisms measure higher, 155-435 W/kg with a median near 250 W/kg. For 2.7 kg this brackets hover power at roughly 450-900 W; the two measured platforms closest in mass are 462 W (2.78 kg bicopter) and 850 W (2.7 kg caged tilt-quad).

### Cited Findings

- Review statement: "At the same time, quadrotors have been found to consume about 200 W kg-1 on average [18, 43]." The cited references are Kumar and Michael (IJRR 2012) and Mulgaonkar et al. (SPIE 2014). Quote obtained through a fetch-and-extract tool on the PMC full text. — [Karydis and Kumar, Interface Focus 2017](https://doi.org/10.1098/rsfs.2016.0088)
- 752 g research quadrotor, 5.1-inch propellers, motion-capture arena (M): "It weighs 752 g and is equipped with 2400 KV HobbyWing XRotor 2306 motors and 5.1 inch Azure 5148 propellers." "an NVIDIA Jetson TX2 consumes <10 W while the research platform needs 130 W to hover." This is 173 W/kg (C). — [Bauersfeld and Scaramuzza, arXiv 2109.04741](https://arxiv.org/abs/2109.04741)
- Same paper, forward flight versus hover: "Pr/Ph = 1.092 +/- [0.0361], Pe/Ph = 0.914 +/- [0.0323]", i.e. the best-endurance speed needs about 9% less power than hover. At 0.5 m/s a multirotor is effectively hovering. — [Bauersfeld and Scaramuzza, arXiv 2109.04741](https://arxiv.org/abs/2109.04741)
- 3DR Solo, 1800 g, 14.8 V 5200 mAh (M): "The power consumption during the steady-state of hovering is approximately normally distributed with parameters mu = 262.7 W sigma = 5.2 W". Cross-check from the same paper: "Over a steady hover flight time of 8 min 48 s the multicopter consumed 37.46 W h." This is 146 W/kg (C). — [Dietrich, Krug and Zimmermann, SysCon 2017](https://www.tu-ilmenau.de/fileadmin/Bereiche/IA/sse/Pubilcations/2017/SysCon17-DietrichKrug-EmpiricalEnergyProfilesMulticopter.pdf)
- Quadrotor with 14-inch rotors, "Net weight without battery 1.64 kg" plus battery "Weight 1.36 kg ... Capacity 10000 mAh" (M): "when the flight speed is under 14 m/s, the energy consumption of the straight-and-level flight is about 350 ~ 500 W." At 3.0 kg total (C) this is 117-167 W/kg. — [Gao et al., arXiv 2005.01305](https://arxiv.org/abs/2005.01305)
- Intel Aero Ready-to-Fly drone, external power meter (M): hover "P = 13.0397H + 196.8490", with P in watts and H the relative hovering altitude in metres; horizontal flight at 3 m altitude "245.2815W with a standard deviation of 0.2540W". On the ground: idle "8.2412W", armed with propellers turning "27.7748W". The paper states only the maximum gross take-off weight, "1900g", so W/kg cannot be computed. — [Abeywickrama et al., VTC-Fall 2018](https://doi.org/10.1109/VTCFall.2018.8690666); [copy opened](https://opus.lib.uts.edu.au/bitstream/10453/133075/1/08690666.pdf)
- 3DR Iris quadcopter, 1073 outdoor flight segments (M): "the quadrotor operates at about two times the theoretical minimum energy (the best-fit power efficiency is 0.53)"; "flights lasted for 12 min with 0 payload weight". The measured energy per distance in Fig. 1a runs from roughly 85 J/m at about 1.5-2 m/s down to roughly 20 J/m near 10 m/s (my read-off from the figure). — [Stolaroff et al., Nature Communications 2018](https://doi.org/10.1038/s41467-017-02411-5)
- Crazyflie at 0.3 m/s: 6.86 W average at a cost of transport of 81.8, which corresponds to 28.5 g (C) and 241 W/kg (C); with the wheel base, 7.83 W at 41.0 g is 191 W/kg (C). — [Araki et al., ICRA 2017](https://doi.org/10.1109/ICRA.2017.7989657)
- Commercial drones, manufacturer specifications tabulated by Bauersfeld and Scaramuzza (not measurements): DJI Mavic 2 0.91 kg, 4S 3.9 Ah, 31 min; DJI Mavic 3 0.90 kg, 4S 5.0 Ah, 46 min; Skydio 2 0.78 kg, 3S 4.3 Ah, 23 min. Assuming 3.7 V per cell and full discharge these give about 123, 107 and 160 W/kg (C). — [Bauersfeld and Scaramuzza, arXiv 2109.04741](https://arxiv.org/abs/2109.04741)
- TABV 2022, upper bound from its battery (C): 2.3 Ah x 14.8 V = 34.0 Wh; a 9-minute hover on the full nominal capacity would average 227 W, or 268 W/kg at 847.7 g. The real figure is lower by whatever capacity was left unused. — [Zhang et al., arXiv 2109.04706](https://arxiv.org/abs/2109.04706)
- DJI Matrice 100 delivery dataset: take-off mass "totaling 3680 g" without payload, 209 flights; power is published as data and plots, and I did not extract a hover value. — [Rodrigues et al., arXiv 2103.13313](https://arxiv.org/abs/2103.13313)
- Ground effect, one data point: DoubleBee's aerial power is 421 W "with ground effect" versus 462 W where "the ground effect is negligible (above 0.5m)", a 9% reduction (C). — [Cao et al., arXiv 2303.05075](https://arxiv.org/abs/2303.05075)
- Cost of the ground mechanism in flight: Duawlfin's drivetrain adds "about 3.23%" to hover power; adding the wheel base to a Crazyflie "reduced its flying time by ~12%". — [Duawlfin, arXiv 2505.13836](https://arxiv.org/abs/2505.13836); [Araki et al., ICRA 2017](https://doi.org/10.1109/ICRA.2017.7989657)
- Propeller power scales as thrust to the 1.5: on DoubleBee's bench calibration "a power-law fit gives P proportional to T^1.49". — [Li et al., arXiv 2603.26687](https://arxiv.org/abs/2603.26687)

Flight power per kilogram of the hybrid platforms in Table 1 (all C, flight power divided by stated mass; sources as in Key question 1):

| Platform | W/kg | Platform | W/kg |
|---|---|---|---|
| Duawlfin (0.8 kg, hover) | 155 | CapsuleBot (1.8 kg) | 267 |
| DoubleBee (2.78 kg) | 166 | Skater (0.835 kg, incl. 9 W standby) | 281 |
| Flying car (41 g) | 191 | BogieCopter (2.7 kg; 4.7 kg with payload) | 315; 319 |
| HyTAQ (110 W; 0.45-0.57 kg from secondary sources) | 193-244 | TABV 2025 (1.85 kg, with LiDAR and Xavier NX) | 350 |
| FlyOrb (1.17 kg, hover) | 198 | Tilt-Ropter (1.5 kg) | 436 |
| Rollocopter (4.231 kg) | 230 | M4 (6.0 kg, estimate) | 500 |
| Qin et al. (1.95 kg, hover) | 233 | Roller-Quadrotor (1.5 kg, battery-capacity estimate) | 658 |

### Inferences

- Median of the 14 hybrid values above is about 250 W/kg, with the middle half between about 200 and 350 W/kg. Clean quadrotors (Bauersfeld 173, Solo 146, Gao 117-167, review 200) sit below that. A wheeled quadrotor should therefore be budgeted above the 200 W/kg rule of thumb.
- For 2.7 kg: 166 W/kg gives 450 W, 250 W/kg gives 675 W, 315 W/kg gives 850 W, 350 W/kg gives 945 W. A defensible central parameter is about 650 W with a sensitivity range of 450-900 W. The lower end requires large, unobstructed propellers (DoubleBee uses a bicopter layout); the upper end is what a caged 10-inch-propeller quad of exactly this mass measured (BogieCopter).
- Because power goes as thrust^1.5, each extra 10% of mass costs about 15% more hover power; a parameter chosen now should be re-scaled by (m / 2.7 kg)^1.5 if the mass changes.
- At 0.8 m altitude, ground effect may reduce power by up to about 9% for propellers of DoubleBee's size, but that paper places the limit of the effect at 0.5 m. No ground-effect credit should be assumed without measurement.
- Rollocopter's authors assumed a wheel-less vehicle would need about 650 W against the 972 W they measured with wheels in a covered maze. That 50% gap is an assumption on their side, not a measurement, and it is far larger than the 3-12% penalties measured by Duawlfin and Araki.

### Gaps

- Mulgaonkar et al. 2014, the origin of the 200 W/kg figure, was not opened: [SPIE 9083](https://doi.org/10.1117/12.2051112).
- No measured hover power was found for a quadrotor at 2.5-3 kg carrying a four-wheel driven chassis; the 450-900 W bracket is an interpolation across different architectures.
- The journal version of the Intel Aero study was not opened: [Abeywickrama et al., IEEE Access 2018](https://doi.org/10.1109/ACCESS.2018.2875040). The drone's actual flight mass is missing from the conference version.

---

## Key question 3: Measured driving power of small (1-10 kg) wheeled or skid-steer robots at ~0.3 m/s on flat floor

### Takeaway

I found no measured power for a four-wheel skid-steer robot in the 1-10 kg class at 0.3 m/s. The closest measurements say wheel traction itself costs only 1-6 W at this scale and speed, and total robot power is set mostly by electronics: about 8-10 W for a minimal robot and 30-90 W once a GPU computer runs perception.

### Cited Findings

- Pioneer 3DX, two-wheel differential drive, about 9 kg, power measured with a DAQ card (M): "The Pioneer 3DX weighs about 9kg". Straight-line motion power fits: "pm(v) = 0.29 + 7.4v" without load and "pm(v) = 0.19 + 13.1v" with a 9 kg load. Table I "THE POWER BREAKDOWN OF PIONEER 3DX ROBOT": "Motion 2.8W ~ 10.6W; sensing (sonar) 0.58W ~ 0.82W; Microcontroller 4.6W; Embedded Computer 8W ~ 15W", where "The motion power is estimated on the speed range from 0.2m/s to 0.8m/s when the robot have a 9kg load." Published in 2005, before the preferred date range; read from an archived copy of the authors' PDF. — [Mei et al., ICAR 2005](https://doi.org/10.1109/ICAR.2005.1507454); [archived PDF](https://web.archive.org/web/2015/https://engineering.purdue.edu/HELPS/Publications/papers/MeiLuHuLee2005ICAR.pdf)
- Same paper's headline: "The results show that motion consume less than 50%" of total power. — [Mei et al., ICAR 2005](https://doi.org/10.1109/ICAR.2005.1507454)
- Four-wheel-drive Mecanum robot, model parameter M = 6.5 (mass, unit not printed, presumably kg), accelerated to and held at 1 m/s, power-meter measurement (M): Table 5 "Total power of experiment results", six runs: maximum power 24.55-24.98 W, average operating power 18.45-18.98 W, "ghost power" 0.20-0.26 W. Sensor consumption "was between 600 and 700 mW". Read from an archived copy of the publisher PDF, whose text layer is duplicated; the table values are legible. — [Hou, Zhang and Kim, Energies 2019](https://doi.org/10.3390/en12010027)
- Small autonomous mobile robot with a Jetson board, per-component logging (M): "The robot's total power consumption is found to range from 30W to 90W, while the percentage of the motor's power consumption ranges from 16.6% to 54.6%." In autonomous navigation, "Motors are found to consume 16.6% of the total power, while GPU consumes over 37.3%." The robot's mass is not given in the part I read. — [Liu, Shi and Shin, arXiv 2511.20467](https://arxiv.org/abs/2511.20467)
- TurtleBot3, manufacturer specification, not a measurement: Burger 1 kg, maximum 0.22 m/s, battery "11.1V 1800mAh / 19.98Wh", "Expected operating time 2h 30m"; Waffle Pi 1.8 kg, 0.26 m/s, same battery, 2h. These imply about 8.0 W and 10.0 W average (C). Table retrieved through a fetch-and-extract tool. — [ROBOTIS e-Manual](https://emanual.robotis.com/docs/en/platform/turtlebot3/features/)
- Wheel-mode power of hybrid robots in the same mass class (M, from Key question 1): Duawlfin 0.8 kg, 4.0-5.4 W at 0.5 m/s on slopes and 3.9 W at 1.0 m/s on the flat; CapsuleBot 1.8 kg, 5.2 W at about 0.5 m/s; FlyOrb 1.17 kg, 7.22 W at 0.35 m/s; DoubleBee 2.78 kg, 10 W static or slow; Roller-Quadrotor 1.5 kg, 23.5 W at 0.18 m/s (C). — [Duawlfin](https://arxiv.org/abs/2505.13836); [CapsuleBot](https://arxiv.org/abs/2309.09224); [FlyOrb](https://astar-lab.github.io/attaches/docs/journals/RAL2026.pdf); [DoubleBee](https://arxiv.org/abs/2303.05075); [Roller-Quadrotor](https://arxiv.org/abs/2303.00668)
- Base electronic load of flight-capable platforms on the ground (M): Skater standby 9 W; Intel Aero idle 8.24 W and 27.77 W with propellers idling. — [Lin et al., arXiv 2403.01991](https://arxiv.org/abs/2403.01991); [Abeywickrama et al., VTC-Fall 2018](https://doi.org/10.1109/VTCFall.2018.8690666)
- Payload scaling on wheels (M): BogieCopter's rolling power at 1 m/s rises from 29.8 W to 58.6 W when a 2 kg payload is added to the 2.7 kg vehicle, and its authors note that "locomotion modes with a 2 kg payload require, approximately, 2 times more energy". — [Dias et al., arXiv 2303.01933](https://arxiv.org/abs/2303.01933)

### Inferences

- Evaluating the Pioneer fit at 0.3 m/s gives 2.5 W unloaded and 4.1 W with 18 kg total (C). The slope, 7.4 W per m/s for 9 kg, is an electrical rolling coefficient of 7.4 / (9 x 9.81) = 0.084 (C), about five times the mechanical rolling resistance one would assume for hard floor. Scaling by weight to 2.7 kg gives about 2.2 J/m, or 0.7 W at 0.3 m/s, for traction alone on a caster-type differential drive.
- A four-wheel skid-steer of the same mass will draw more than that, especially when turning, because the wheels scrub. The wheel-mode hybrids (4-10 W at 0.35-1.0 m/s for 0.8-2.8 kg) are the better anchor, and they suggest a few watts of drive power.
- A defensible total for the target while driving at 0.3 m/s is therefore: flight controller and radio about 8-10 W, plus drive about 2-6 W, giving 10-16 W without a perception computer. If a Jetson-class computer and LiDAR stay on, 30-90 W is the measured range, and then driving power is dominated by computing and is nearly independent of speed.
- The HyFDR simulation's ground cost of 0.89 J per metre for a 1.48 kg robot is pure friction work. Measured wheel-mode energy per metre of real hybrids is 4-130 J/m (Key question 5), so a friction-only model understates ground energy by one to two orders of magnitude.

### Gaps

- No primary measurement was found for a 1-10 kg four-wheel skid-steer robot at 0.3 m/s, either straight or turning.
- Skid-steer power models that would quantify the turning penalty were identified but not opened (paywalled): [Dogru and Marques, T-RO 2018](https://doi.org/10.1109/TRO.2017.2778278). A differential-drive measurement study was blocked by the publisher: [Jaramillo-Morales et al., IJARS 2020](https://doi.org/10.1177/1729881420909654).
- A measured component breakdown for TurtleBot3 was not found; only the manufacturer's runtime figure.

---

## Key question 4: Measured energy and duration of takeoff, landing, or ground-to-air transition

### Takeaway

No hybrid aerial-ground paper I opened reports a separately measured energy for takeoff, landing or mode transition. What exists is transition duration for a few platforms (0.1 s to 5 s), climb and descent power relative to hover for conventional quadrotors (about +15 to +20% and -5 to -10%), and totals for whole missions.

### Cited Findings

- Duawlfin, mode switch by reversing motor direction (M): "The mode switch is completed in 0.1s". The paper says its figure displays "motor speeds and power consumption over time", but the transition energy is not given as a number. — [Duawlfin, arXiv 2505.13836](https://arxiv.org/abs/2505.13836)
- 24.62 kg deformable land-air robot (M): "The robot only required 5 seconds to complete the deformation process." — [arXiv 2210.16875](https://arxiv.org/abs/2210.16875)
- Switching times tabulated by the FlyOrb authors (2nd, except their own): FlyOrb about 2.6 s, Skywalker about 0 s, Tan et al. about 5 s, TABV about 1 s, M4 about 5 s. The row is defined as "Time for the vehicle to complete aerial-ground mode transition." — [FlyOrb, lab-hosted PDF](https://astar-lab.github.io/attaches/docs/journals/RAL2026.pdf)
- M4 transition power (E): figure note "*Transitioning to and from upward MIP position costs 1500W"; morphing servos each draw "0.1-0.3A" at 7.4 V. The path planner's transition cost is defined as joint power integrated over the transition time, "the transition cost Ct between the two modes is determined based on the power consumption of the joints during the morphing process Pt". No measured transition energy is printed. — [Sihite et al., Nature Communications 2023](https://doi.org/10.1038/s41467-023-39018-y)
- M4 planning thesis uses assumed values: morphing "assumed to be 5 seconds" with a "Morphing cost: 30 W" against an aerial cost of 60 and a ground cost of 1. — [arXiv 2308.13972](https://arxiv.org/abs/2308.13972)
- Climb and descent power of conventional quadrotors, 3DR Solo with hover at 262.7 W (M): "more power is drawn at climbing angles than at declining angles ... consumption at +/-90 deg is even lower than at close-by sloped angles", because "While the 3DR Solo is traveling with 8 m/s at 0 deg, it is only traveling with 1.2 m/s in a -90 deg maneuver." My read-off from their Fig. 7: vertical climb about 300-325 W, vertical descent about 230-270 W. — [Dietrich, Krug and Zimmermann, SysCon 2017](https://www.tu-ilmenau.de/fileadmin/Bereiche/IA/sse/Pubilcations/2017/SysCon17-DietrichKrug-EmpiricalEnergyProfilesMulticopter.pdf)
- A review attributes similar percentages to two field studies (2nd): "Field tests in (Liu et al. 2017, Di Franco & Buttazzo 2015) showed that ascending takes 9.8% more power than hovering, and descending takes 8.5% less power than hovering." — [Beigi et al., arXiv 2206.10775](https://arxiv.org/abs/2206.10775)
- Intel Aero, energy of a vertical take-off at "a take-off velocity of 1m/s" to relative altitude H in metres (M, fitted): "E = -16.9396H^2 + 216.6944H - 157.9473" joules; energy to "fly vertically down and land on ground" from distance D: "E = 4.6817D^2 - 11.9708D + 135.3118" joules. — [Abeywickrama et al., VTC-Fall 2018](https://doi.org/10.1109/VTCFall.2018.8690666)
- Planner cost models treat takeoff differently. Flying cars: flight edges are costed at constant flight power over the edge, and "in the case of flight, we also consider the gain in potential energy during takeoff caused by lifting the mass m of the vehicle from z1 to z2". Suh et al.: "constant takeoff and landing energy costs obtained via trajectory optimization" for flight, and for ground mode switches "We assume no switching costs". HyFDR simulation: a 1 m fly-up node costs 91.95 J against 77.15 J for a horizontal node and 76.54 J for a fly-down node. — [Araki et al., ICRA 2017](https://doi.org/10.1109/ICRA.2017.7989657); [Suh et al., arXiv 1909.10209](https://arxiv.org/abs/1909.10209); [Sharif et al., ICINCO 2018](https://www.scitepress.org/Papers/2018/69126/69126.pdf)
- Only totals are given by the Rollocopter experiments: power and cumulative energy versus distance are plotted for rolling, hybrid and flying runs of an 18 m circuit in which "The hybrid planner flies over three obstacles", with no per-transition number. — [Fan et al., arXiv 2009.05631](https://arxiv.org/abs/2009.05631)
- DoubleBee shows a power trace through a mode sequence (upright, ground, take-off and short flight, landing, decoupled driving, idle) in its Fig. 4, without printed per-phase energies. — [Cao et al., arXiv 2303.05075](https://arxiv.org/abs/2303.05075)
- An alternative to a full hop, measured: DoubleBee crossing two 6 cm steps with partial thrust took "(2.95 +/- 0.64) s" at "(275 +/- 21) W" for "(823 +/- 229) J" over "1.26 m to 1.40 m". With propellers off "the robot does not climb a 6 cm step in any of the evaluated episodes". — [Li et al., arXiv 2603.26687](https://arxiv.org/abs/2603.26687)

### Inferences

- The Intel Aero take-off fit should not be reused. It gives 340 J for a 3 m climb and 529 J for 7 m (C); at 1 m/s those take at least 3 s and 7 s, implying under 115 W and 76 W average, well below the same paper's hover power of 197 W plus 13 W per metre of altitude. The fit also goes to about 5 J at 0.8 m (C). The quantity integrated is evidently not total battery power over the whole manoeuvre.
- The usable empirical rule is that vertical flight costs close to hover power for as long as it lasts: about 1.15-1.2 times hover while climbing and about 0.9-0.95 times hover while descending at around 1 m/s.
- Applied to the target at an assumed 650 W hover (Key question 2): climbing 0.8 m at 0.4 m/s takes 2 s at about 750 W, which is 1.5 kJ; descending 0.8 m at 0.3 m/s takes 2.7 s at about 600 W, which is 1.6 kJ. Motor spin-up before lift-off and settling after touchdown add perhaps 1-2 s each at partial power. A take-off and landing pair is therefore of order 3-5 kJ (0.8-1.4 Wh). This is my estimate, not a measurement.
- For comparison, the gravitational potential energy of the hop is 2.7 kg x 9.81 x 0.8 m = 21 J (C), under 1% of that. A cost model that adds only m g dz for takeoff needs the hover-power-times-duration term as well, or it will make short hops look free.
- A 5 m cruise at 0.5 m/s is 10 s, or about 6.5 kJ at 650 W. The take-off and landing overhead is thus roughly half to three quarters of the cruise energy for the longest planned hop and dominates for hops under about 3 m. In planner terms a fixed per-hop penalty equivalent to about 2.5-4 m of extra flight distance (or 60-100 m of driving at 50 J/m) reproduces this.
- Mechanical mode switching itself is cheap where it has been characterised: fractions of a second for motor reversal, and a few watts of servo power for a few seconds on M4 (8 servos x 7.4 V x 0.1-0.3 A = 6-18 W, C). For a rover that does not morph, transition cost is essentially the vertical-flight time.

### Gaps

- No measured take-off, landing or transition energy exists in the hybrid papers opened; every value above for the target is derived.
- No source measured spin-up or touchdown-settling duration for a wheeled multirotor.
- Liu et al. 2017 and Di Franco and Buttazzo 2015, the origin of the 9.8% and 8.5% figures, were not opened: [Di Franco and Buttazzo, ICARSC 2015](https://doi.org/10.1109/ICARSC.2015.17).
- The constant take-off and landing costs used by Suh et al. are not printed in the text of the paper.

---

## Key question 5: Which papers allow energy per metre to be computed for both modes, and the values

### Takeaway

Eight platforms publish power and speed (or distance and energy) for both modes. Ground energy per metre spans 4-650 J/m and flight 15-3240 J/m, almost entirely because of test speed: at walking pace or slower, energy per metre is just mode power divided by speed. The target's parameters should therefore be stored as two powers and two speeds, not as borrowed J/m values.

### Cited Findings

All J/m and Wh/m values below are **C** (power divided by speed, or energy divided by distance) unless marked as printed by the authors. Cost of transport is P / (m g v).

| Platform (mass) | Ground: speed -> J/m (Wh/m) | Flight: speed -> J/m (Wh/m) | Per-metre ratio | Basis |
|---|---|---|---|---|
| Rollocopter (4.231 kg) | 0.3 m/s -> 648 (0.180); COT 15.6 | 0.3 m/s -> 3240 (0.900); COT 78 | 5.0 | M power, desired speed |
| Roller-Quadrotor (~1.5 kg) | 0.18 m/s -> 130.5 (0.036); authors print 87.0 J/m per kg | 2.0 m/s -> 493 (0.137); authors print 328.9 J/m per kg | 3.8 | battery mAh, distance, time |
| CapsuleBot (~1.8 kg) | ~0.5 m/s -> 10.4 (0.0029) | ~0.5 m/s -> 961 (0.267) | 92 | M power, approximate speed |
| BogieCopter (2.7 kg) | ~1 m/s -> 29.8 (0.0083); ~4.1 m/s -> 41.3 (0.0115) | 1 m/s -> 850 (0.236) | 28.5 | M power |
| BogieCopter + 2 kg payload | ~1 m/s -> 58.6 (0.0163) | 1 m/s -> 1497 (0.416) | 25.5 | M power |
| Duawlfin (~0.8 kg) | 1.0 / 1.5 / 2.0 m/s -> 3.9 / 5.5 / 7.5; COT 0.50 at 1 m/s | 1.0 / 1.5 / 2.0 m/s -> 124.6 / 93.7 / 94.4; COT 15.9 at 1 m/s | 32 / 17 / 12.7 | M power on a 1 m circle |
| Flying car (41 g) | 0.1 m/s -> 6.0; COT 14.9 (authors) | 0.3 m/s -> 26.1; COT 64.9 (authors) | 4.4 | M |
| HyTAQ | linoleum 3 m/s -> 6.0; carpet 3 m/s -> 6.3; turf 4 m/s -> 10.4 | 10.7 m/s -> 15.0 | 2.5 at each mode's best speed; 11 at 2 m/s (authors) | 1350 mAh x 11.1 V over stated max range |
| Skater (0.835 kg) | at most 1.0 m/s -> at least 41 incl. standby | at most 1.0 m/s -> at least 235 incl. standby | 5.7 | M power, vmax only |

- Rollocopter inputs: 194.5 W and 971.9 W at 0.3 m/s, 4.231 kg. — [Fan et al., arXiv 2009.05631](https://arxiv.org/abs/2009.05631)
- Roller-Quadrotor inputs: Table I energy, time and distance; the per-kilogram J/m figures are the authors' own. — [Zheng et al., arXiv 2303.00668](https://arxiv.org/abs/2303.00668)
- CapsuleBot inputs: 5.2 W and 480.6 W at about 0.5 m/s. — [Zheng et al., arXiv 2309.09224](https://arxiv.org/abs/2309.09224)
- BogieCopter inputs: Fig. 13 means at about 1 m/s and 4.1 m/s. The authors' own range statement: "an operating distance of ~ 11.5 km while moving on flat surfaces at 1 m/s and ~ 8.2 km while moving at 4.1 m/s." — [Dias et al., arXiv 2303.01933](https://arxiv.org/abs/2303.01933)
- Duawlfin inputs: Table II. The authors also print energy per metre of height gained on slopes at 0.5 m/s: 50.9 J/m at 5 deg falling to 24.8 J/m at 20 deg. — [Duawlfin, arXiv 2505.13836](https://arxiv.org/abs/2505.13836)
- Flying car inputs: Table II, including the authors' COT column. — [Araki et al., ICRA 2017](https://doi.org/10.1109/ICRA.2017.7989657)
- HyTAQ inputs: Table II ranges and the 3S 1350 mAh battery; the values assume the full nominal 14.99 Wh was used, so they are upper bounds. — [Kalantari and Spenko, US 9,061,558 B2](https://patents.google.com/patent/US9061558B2/en)
- Skater inputs: 32 W and 226 W above a 9 W standby, both trajectories limited to 1.0 m/s. — [Lin et al., arXiv 2403.01991](https://arxiv.org/abs/2403.01991)
- One-mode only: FlyOrb rolling 7.22 W at 0.3505 m/s is 20.6 J/m (0.0057 Wh/m), the measurement closest to the target's ground speed; its flight figure is hover, with no speed. — [FlyOrb, lab-hosted PDF](https://astar-lab.github.io/attaches/docs/journals/RAL2026.pdf)
- Not computable from the paper: TABV 2022 (ratio only), TABV 2025 (hardware speeds not given; with its simulation limits of 0.5 and 1.0 m/s the 90 W and 648 W would be 180 and 648 J/m), DoubleBee, Qin, Tilt-Ropter, M4 (no speeds). — [arXiv 2109.04706](https://arxiv.org/abs/2109.04706); [arXiv 2507.21338](https://arxiv.org/abs/2507.21338); [arXiv 2303.05075](https://arxiv.org/abs/2303.05075); [arXiv 2003.09242](https://arxiv.org/abs/2003.09242); [arXiv 2602.01700](https://arxiv.org/abs/2602.01700); [Nature Communications 2023](https://doi.org/10.1038/s41467-023-39018-y)
- Conventional quadrotor reference, measured: 3DR Iris, roughly 85 J/m at 1.5-2 m/s falling to roughly 20 J/m near 10 m/s (figure read-off). — [Stolaroff et al., Nature Communications 2018](https://doi.org/10.1038/s41467-017-02411-5)
- Simulated reference: HyFDR, 0.89 J per metre driving and 77.15 J per metre flying at 1 m/s for 1.477 kg, an 87x ratio from ideal friction and ideal hover power (52 W/kg, C). — [Sharif et al., ICINCO 2018](https://www.scitepress.org/Papers/2018/69126/69126.pdf)

### Inferences

- Normalised by mass, flight energy per metre at about 1 m/s or below is 156 J/m/kg (Duawlfin at 1 m/s), 315 (BogieCopter at 1 m/s), 534 (CapsuleBot at 0.5 m/s) and 766 (Rollocopter at 0.3 m/s). These are simply W/kg divided by speed, which confirms that slow flight should be modelled as constant power.
- Target estimate, flight: 650 W / 0.5 m/s = 1300 J/m = 0.36 Wh/m, with a range of 900-1800 J/m (0.25-0.50 Wh/m) for 450-900 W.
- Target estimate, ground: 15 W / 0.3 m/s = 50 J/m = 0.014 Wh/m, with a range of 33-83 J/m (0.009-0.023 Wh/m) for 10-25 W. With a GPU computer running at 30-90 W it becomes 100-300 J/m.
- Target ratio per metre: about 26x at the central values (1300 / 50), with a plausible range of roughly 11x to 55x. The corresponding power ratio is about 43x (650 / 15). Both sit inside the measured band for motor-driven-wheel hybrids (13x to 92x in power) and well above the 5-7x of thrust-driven passive-wheel designs.
- Where ground power is dominated by constant electronics load, driving faster lowers energy per metre almost in proportion. Duawlfin shows the opposite trend (3.9 to 7.5 J/m from 1 to 2 m/s on a tight circle), which indicates its reported drive power contains little fixed load; a platform carrying a 10 W avionics load would instead see J/m fall with speed until traction losses take over.
- For a single 5 m crossing: driving costs about 0.25 kJ (5 m x 50 J/m); flying costs about 6.5 kJ of cruise plus 3-5 kJ of take-off and landing (Key question 4), so 9.5-11.5 kJ in total. Flying a 5 m hop is then about 40x the energy of driving the same 5 m, and the hop breaks even only against a ground detour of roughly 190-230 m. These are estimates built on the parameter choices above.

### Gaps

- No platform was measured at the target's exact operating point (0.3 m/s ground, 0.5 m/s flight, 2.7 kg). Rollocopter was measured at 0.3 m/s but is thrust-driven and 4.2 kg; FlyOrb rolls at 0.35 m/s but is 1.17 kg and inertia-driven; CapsuleBot matches both speeds roughly at 1.8 kg.
- Speeds in several papers are commanded or maximum values (Rollocopter "desired", Skater "vmax"), so the J/m figures built on them are approximations.
- The HyTAQ and Roller-Quadrotor values rest on nominal battery capacity rather than logged energy.
- Every target value in the Inferences sections should be replaced by a bench measurement of hover power and of driving power at 0.3 m/s as soon as hardware allows; the literature only fixes the plausible range.
