# Corrections to the dynamic network loading

This fork replaces one file of the DTA package, `DYNAMIC_NETWORK_LOADING.m`, in every network folder, and makes the
stored outputs again with it. The model is still the one of the paper (Han, Eve and Friesz 2019, section 3), with the
same network files, inputs and outputs. What changed is how a time step is computed.

## The problem

Equations (3.15)–(3.17) of the paper decide at every moment how much an origin or a link can send and how much a link
can accept, and equations (3.19)–(3.20) carry the route shares of the vehicles from link to link. The
equations are continuous in time. The original file evaluates them once, at the start of each time step, and uses the
answer for the whole step. It does so exactly as the time-stepping scheme of the paper's Fig. 1 prescribes, so the
problems below come from that scheme, not from a programming error. Three problems follow. The line numbers are those
of the original file in the
[Nguyen folder](https://github.com/DrKeHan/DTA/blob/4dcd7e7c5c26711f26a476d6044f452509e2740e/DUE%20Nguyen%20network/DYNAMIC_NETWORK_LOADING.m);
they are one lower in the Sioux Falls, Anaheim and Chicago Sketch folders.

1. **Vehicles leave a link they never entered**
   ([lines 101–105](https://github.com/DrKeHan/DTA/blob/4dcd7e7c5c26711f26a476d6044f452509e2740e/DUE%20Nguyen%20network/DYNAMIC_NETWORK_LOADING.m#L101-L105);
   origins: [lines 119–122](https://github.com/DrKeHan/DTA/blob/4dcd7e7c5c26711f26a476d6044f452509e2740e/DUE%20Nguyen%20network/DYNAMIC_NETWORK_LOADING.m#L119-L122)).
   If any vehicle is waiting at the end of a link, the link's demand is its full capacity for the whole step, even if
   fewer vehicles are waiting. An origin with a queue has infinite demand. The vehicles that leave without being there are
   created.
2. **Vehicles leave their paths**
   ([lines 140–161](https://github.com/DrKeHan/DTA/blob/4dcd7e7c5c26711f26a476d6044f452509e2740e/DUE%20Nguyen%20network/DYNAMIC_NETWORK_LOADING.m#L140-L161)
   and [171–176](https://github.com/DrKeHan/DTA/blob/4dcd7e7c5c26711f26a476d6044f452509e2740e/DUE%20Nguyen%20network/DYNAMIC_NETWORK_LOADING.m#L171-L176)).
   All vehicles leaving a link in a step get the route shares of the vehicles that entered at one moment: the group at
   the front when the step starts. If the vehicles behind that group have other routes, they are sent along the front
   group's routes, and some arrive at another destination.
3. **Links take in more than they hold**
   ([lines 112–115](https://github.com/DrKeHan/DTA/blob/4dcd7e7c5c26711f26a476d6044f452509e2740e/DUE%20Nguyen%20network/DYNAMIC_NETWORK_LOADING.m#L112-L115)).
   If a link has any room left, its supply is its full capacity for the whole step, even if fewer vehicles fit. It can
   then hold more vehicles than its jam storage.

![The three problems, and what the corrected file does instead](doc/shortcuts.png)

Travel times are also read in whole time steps
([lines 210–257](https://github.com/DrKeHan/DTA/blob/4dcd7e7c5c26711f26a476d6044f452509e2740e/DUE%20Nguyen%20network/DYNAMIC_NETWORK_LOADING.m#L210-L257)):
a vehicle leaves a link in the step whose count is closest to its own. A trip still on the network when the simulation
ends gets a time that leaves out the links still ahead of it, and later departures on the same path get the same value.

The errors grow with the time step, which is 180 s in `MAIN.m`. The original file prints its own check at the end of
every loading
([lines 287–290](https://github.com/DrKeHan/DTA/blob/4dcd7e7c5c26711f26a476d6044f452509e2740e/DUE%20Nguyen%20network/DYNAMIC_NETWORK_LOADING.m#L287-L290)),
and in the last loading of the DUE runs of `MAIN.m` more vehicles arrive than depart. The table gives that check and two
counts read from the original's own cumulative counts, for the same departures in both files: the equilibrium of the
original `MAIN.m` (run again for Braess, Nguyen and Sioux Falls; for Anaheim the `DUE_out.mat` of the original
repository) and, on Chicago Sketch, `MAIN.m`'s initial path flows.

| network | departures | arrivals, original | arrivals, corrected | left a link or origin without entering it, original (most at one time) | fullest link, share of its jam storage, original / corrected |
|---|---:|---:|---:|---:|---:|
| Braess | 2,399.0 | 2,440.1 | 2,399.0 | 41.8 | 0.17 / 0.17 |
| Nguyen | 4,000.0 | 4,041.8 | 4,000.0 | 45.1 | 0.19 / 0.18 |
| Sioux Falls | 17,000.0 | 17,186.5 | 17,000.0 | 191.0 | 0.18 / 0.17 |
| Anaheim | 28,568.7 | 28,905.7 | 28,568.7 | 337.7 | 0.75 / 0.68 |
| Chicago Sketch | 75,000.0 | 66,906.6 | 66,356.2 | 820.0 | 0.97 / 0.90 |

On Chicago Sketch not every vehicle arrives within the 5 h, so the totals cannot show the problem there, but the counts
can. In the corrected file no vehicle leaves a link or an origin it has not entered, and no link holds more than its jam
storage. Problem 2 does not change the totals: it moves vehicles to other paths. Problem 3 does not occur in these runs,
where no link reaches its jam storage; on random networks with more congestion (25 s steps) the original put a link
above its jam storage in half of about 9,600 departure profiles, by up to 23 %.

## What the corrected file does

It computes every step from the vehicles that are actually there. Problems 1 and 3 are solved with the sending and
receiving flows of the link transmission model, which the paper names as the discrete form of its link model
(section 3.3; Yperman et al. 2005). With *t* the start of a step, *L/v* the free-flow time and *L/w* = 3 *L/v* the
backward-wave time, as in the original:

1. A link sends only vehicles that can reach its end by the end of the step: at most N<sup>up</sup>(t + dt − L/v) −
   N<sup>dn</sup>(t).
2. A link accepts only what fits by the end of the step: at most min(C dt, N<sup>dn</sup>(t + dt − L/w) +
   N<sup>jam</sup> − N<sup>up</sup>(t)).
3. The vehicles at the end of a link leave in the order in which they entered. The vehicles that entered in one step
   form a group with its own route shares. Each group leaves at the rate the original junction rule
   ([lines 165–166](https://github.com/DrKeHan/DTA/blob/4dcd7e7c5c26711f26a476d6044f452509e2740e/DUE%20Nguyen%20network/DYNAMIC_NETWORK_LOADING.m#L165-L166))
   gives for its own shares, min(C<sub>i</sub>, min<sub>j</sub> S<sub>j</sub> / α<sub>ij</sub>); the signal priority
   η<sub>i</sub> is the part of the step during which link i may send. If the step ends while a group is leaving, the
   rest of the group leaves in the next step.
4. Every vehicle stays on its path: the vehicles of each path leave a link in the order in which they entered it.
5. Travel times are read from the cumulative counts between time steps (equations 3.13–3.14), without rounding. A trip
   that has not finished when the simulation ends gets the earliest time at which it could still finish: it cannot leave
   its link before the end, and it needs at least the free-flow time of each link still ahead.

## How it was checked

* **Conservation and storage.** In every loading, departures equal arrivals plus the vehicles still on the network, to
  rounding, and no link holds more than its jam storage. This holds in all runs reported here. It also holds in about
  220,000 loadings of random departure profiles on random networks, computed by a separate compiled implementation of
  the same rules (not part of this repository). That implementation agrees with this MATLAB file to 2·10<sup>−7</sup> s
  on 3.8 million travel times on 50 networks.
* **Convergence.** On random networks the travel times converge as the time step shrinks, and the cell transmission
  model, solved inside every link, converges to the same answer, although it uses neither the sending nor the receiving
  rule. Average absolute difference (s) of the path travel times from those of the corrected loading on 1.6 s steps
  (4 departure profiles on each of 202 networks, travel times read the same way for all):

  | time step | 25 s | 12.5 s | 6.25 s | 3.1 s | 1.6 s |
  |---|---:|---:|---:|---:|---:|
  | original | 32.5 | 19.8 | 14.4 | 11.5 | 10.1 |
  | problems 1 and 2 corrected, 3 kept | 11.8 | 10.2 | 9.5 | 9.2 | 9.0 |
  | corrected | 5.6 | 2.6 | 1.1 | 0.4 | (reference) |
  | cell transmission model inside the links | 20.0 | 9.4 | 4.4 | 2.0 | 0.8 |

  The corrected loading halves its distance with every halving of the step. With the original's receiving rule
  (problem 3) the travel times settle about 9 s away, however short the step.
* **Smoothness.** If every departure rate is changed by a relative 10<sup>−6</sup>, the corrected travel times change by
  10<sup>−4</sup> s on average, and the change grows in proportion to the change in departures. The original's travel
  times jump, by 0.17 s for the same change. The DUE iterations rely on small changes in departures causing small
  changes in delays.

## What changes for users

* **Drop-in replacement.** The call and the output are the same:
  `delay = DYNAMIC_NETWORK_LOADING(pathDepartures, nt, dt, processedDataFile)`. `MAIN.m`, `DUE_solver.m` and `Update.m`
  are unchanged. Two optional additions: a fifth input `verbose` (`false` silences the printout), and a second output
  `out` with the counts and flows of links, origins and destinations (as the GUI script saves them) and `out.arrived`,
  which marks the trips that finish within the simulation.
* **The network is loaded once.** The file keeps it between calls, since the DUE solver loads the same file in every
  iteration, and loads it again when the file changes.
* **The equilibrium changes.** `MAIN.m` with each file, run on the same machine, original → corrected (relative change
  of the equilibrium path flows: ‖h<sub>corrected</sub> − h<sub>original</sub>‖ / ‖h<sub>original</sub>‖):

  | network | DUE iterations | mean OD gap (h) | equilibrium path flows, relative change |
  |---|---:|---:|---:|
  | Braess | 57 → 55 | 0.123 → 0.124 | 4.2 % |
  | Nguyen | 54 → 54 | 0.169 → 0.167 | 0.8 % |
  | Sioux Falls | 73 → 61 | 0.076 → 0.069 | 15.2 % |
  | Anaheim | 45 → 39 | 0.131 → 0.121 | 18.5 % |

  The original runs reproduce the iteration counts of the paper (54, 73 and 45). The DUE on Chicago Sketch was not run
  again: one loading takes about 40 s with either file, and the paper reports 69 iterations.

* **Speed.** One loading with `MAIN.m`'s settings and initial path flows, as the DUE solver calls it (the original reads
  the network file in every call), median after a warm-up call, MATLAB R2026b on an AMD Ryzen 7 7700:

  | network | paths | original | corrected |
  |---|---:|---:|---:|
  | Braess | 8 | 0.022 s | 0.009 s |
  | Nguyen | 24 | 0.038 s | 0.014 s |
  | Sioux Falls | 6,180 | 0.90 s | 0.42 s |
  | Anaheim | 30,719 | 5.8 s | 6.4 s |
  | Chicago Sketch | 250,000 | 37.7 s | 38.6 s |

* **Outputs made again.** `DUE_out.mat` in the Braess, Nguyen, Sioux Falls and Anaheim folders and `Braess_out.mat` in
  `DNL Braess Network` were made again with the corrected file, by the unchanged `MAIN.m` and the GUI script.
* **`DNL Braess Network`.** The script works as before: run `DYNAMIC_NETWORK_LOADING`, then `OPEN_NETWORK_GUI`. It
  saves the same variables. It now contains the corrected loading as a local function, which needs MATLAB R2016b or
  later. Its last line printed the path of the saved file as a format string, so on Windows the backslashes were read
  as escape characters; it now prints the path as it is.

## Notes

* `MAIN.m` calls `range`, which is part of the Statistics and Machine Learning Toolbox. Without the toolbox, use
  `diff(time_horizon)` instead. This fork leaves `MAIN.m` unchanged.
* With dt = 180 s, free-flow times are rounded to multiples of 180 s, as in the original, which warns when dt is longer
  than a free-flow time. The corrected loading conserves vehicles at any dt, and shorter steps are more accurate.
* Tested with MATLAB R2026b on Windows.

## Credit

The DTA package, its model, the network data and all files not named above are the work of Ke Han, Gabriel Eve and
Terry L. Friesz. If you use the package, cite their paper:

Han, K., Eve, G., Friesz, T.L. (2019). Computing dynamic user equilibria on large-scale networks with software
implementation. *Networks and Spatial Economics* 19(3), 869–902. https://doi.org/10.1007/s11067-018-9433-y

Yperman, I., Logghe, S., Immers, L. (2005). The link transmission model: an efficient implementation of the kinematic
wave theory in traffic networks. In: *Proceedings of the 10th EWGT Meeting and 16th Mini-EURO Conference*, Poznan.
