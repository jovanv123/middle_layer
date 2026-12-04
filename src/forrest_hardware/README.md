# forrest_hardware

ros2_control hardware plugin `forrest_hardware/ForrestSystem` (work in progress, all stubs).

It will expose joint-space interfaces to the controllers (state: position, velocity;
command: position) and do the conversion to and from the motors inside:
- `read()`: bus → motor SI units → joint space
- `write()`: joint position targets → motor positions → bus (the drives do the PD)

`transmission.hpp` holds the hip differential (two motors drive swing + lateral); ratio and signs
are parameters until confirmed with the hardware team.

Until this is implemented, the URDF uses `mock_components/GenericSystem` instead
(see `forrest_bringup/urdf/forrest.urdf.xacro`).

**Tests:** `test_transmission` (round trip is `DISABLED_` until `transmission.cpp` is implemented).
