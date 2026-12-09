# DTA, with a corrected dynamic network loading

This is a fork of [DrKeHan/DTA](https://github.com/DrKeHan/DTA), the MATLAB package of Han, Eve and Friesz (2019) for
dynamic user equilibrium. It replaces one file, `DYNAMIC_NETWORK_LOADING.m`, in every network folder.

* The original loading computes each time step from the state at its start. With the package's 180 s steps it lets
  vehicles leave links they never entered and sends vehicles along other paths, and it can put more vehicles on a link
  than the link holds. In the Nguyen DUE of `MAIN.m`, 4,000 vehicles depart and 4,041.8 arrive.
* The corrected file keeps the paper's model, the network data, the inputs and the outputs, and keeps every vehicle on
  its path and every link within its storage. It is a drop-in replacement: `MAIN.m`, the DUE solver and the GUI work as
  before.

What was wrong, what changed, how it was checked and how the results change: **[CORRECTIONS.md](CORRECTIONS.md)**.

---
# DTA
This repository documents a MATLAB package for computing large-scale Dynamic User Equilibrium models. 

# Documentation
Han, K, Eve, G, Friesz, TL, 2019. Computing dynamic user equilibria on large-scale networks with software implementation. Networks and Spatial Economics, Volume 19, Issue 3, pp 869–902. Open-access URL: https://doi.org/10.1007/s11067-018-9433-y.
