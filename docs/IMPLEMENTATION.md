# Implementation notes

## Shared experiment

The three controller comparisons use the same physical initial conditions,
leader motion, sensing topology and sensing interval (0.012 s). Each planner
receives its own closed-loop sampled measurements. All plants include the
manuscript's multiplicative actuator faults, additive actuator faults (scale 20),
sensor faults with a nonzero additive terminal value, and slope coefficient 0.1.
The planner gains are (9.38, 3.5). `system_F*.m` defines each physical plant;
`estimator_F*.m` defines each planner and its measurement faults.

## Proposed method

The controller gains are (25, 15). Each controller has seven continuous
parameter-estimate states. Initial values, adaptive gains, leakage coefficients
and the projection implementation are retained in `controller_F*.m` exactly as
used for the recorded paper experiment.

## Qian-based methods

The nominal and FTC methods use gains (2, 6), transverse parameters (0.1, 0.8),
and the same reference interface. The heading-filter bandwidths for F1–F4 are
(4, 4, 8, 8) rad/s. The interface converts the forward-point reference to an
axle-center reference. The transverse function uses `sin(2*xi)`.
Both implementations use the plant's nominal dynamic parameters in the torque
calculation. Each independent controller file contains the complete calculation.

The FTC uses seven Gaussian-product nodes per wheel and zero initial weights.
Inputs are the two nominal wheel commands encoded as `asinh(command/scale)/3`
and time `t/50`; the scale is 20 for F2 and 100 for the other followers.
Weight learning rates are (10, 30, 10, 10); center and width rates are 1e-6.
Direct leakage rates are (0.01, 1e-4, 1e-4). Exact centers and widths are stored
in each controller's local `cmnnParameters` function. There are 101 states per
FTC controller and three states per nominal controller.

The legacy callback `assert_no_fault_case` checks function paths. Its historical
name does not mean that faults are disabled: the public model retains the callback
name so that the `.slx` file can remain identical to the recorded model.

## References

M. Qian, C. Sun, B. Jiang, R. Wang, and J. Shi, “Event-based adaptive fault
tolerant control and collision avoidance of wheel mobile robots with
communication limits,” *IEEE Transactions on Industrial Electronics*,
vol. 71, no. 11, pp. 14832–14841, Nov. 2024.

Qian et al., “Cerebellar Model Articulation Neural
Network-Based Distributed Fault Tolerant Tracking Control With Obstacle
Avoidance for Fixed-Wing UAVs,” *IEEE Transactions on Aerospace and Electronic
Systems*, vol. 59, no. 5, pp. 6841–6852, 2023.
DOI: [10.1109/TAES.2023.3283237](https://doi.org/10.1109/TAES.2023.3283237).
This reference supplies the CMNN basis-function construction cited by the robot paper.
