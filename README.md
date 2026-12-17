# Passivity-based Error-L_2 String Stability Analysis for Vehicle Platoons under Various Information Flow Topologies

## Overview

This repository contains the hardware experiments that validate the error-L2 string stability
results of my master's thesis on a platoon of five 1/10-scale autonomous vehicles
(Traxxas chassis, Jetson Orin Nano, Hokuyo LiDAR, VESC), built on the ForzaETH race stack
(ROS 2 Humble). Each vehicle follows a common track with a pure pursuit steering controller,
while its speed is set by the distributed longitudinal controller of the thesis,
u_i = k Σ_{j∈P_i} (y_j − y_i), using the outputs of its predecessors received over wireless
communication; the first vehicle tracks a user-defined virtual leader. Two cases are tested:
passive vehicles with velocity output under predecessor-following (PF) and
multi-predecessor-following (mPF) topologies, and passivity-short vehicles with position output
under PF and two-predecessor-following (TPF) topologies. The time constant and passivity-shortage
index of each vehicle are identified from measured speed responses, the gains are chosen from the
conditions derived in the thesis, and string stability is evaluated by checking that the L2 norm
of the error e_i = y_{i−1} − y_i does not grow along the platoon.

## Citing ForzaETH Race Stack

If you found our race stack helpful in your research, we would appreciate if you cite it as follows:
```
@article{baumann2024forzaeth,
  title={ForzaETH Race Stack—Scaled Autonomous Head-to-Head Racing on Fully Commercial Off-the-Shelf Hardware},
  author={Baumann, Nicolas and Ghignone, Edoardo and K{\"u}hne, Jonas and Bastuck, Niklas and Becker, Jonathan and Imholz, Nadine and Kr{\"a}nzlin, Tobias and Lim, Tian Yi and L{\"o}tscher, Michael and Schwarzenbach, Luca and others},
  journal={Journal of Field Robotics},
  year={2024},
  publisher={Wiley Online Library}
}
```
