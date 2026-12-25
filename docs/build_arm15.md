# ARM-15 build

All future builds on ARM-15 use `build-arm`.
The PCI/CAN archive is `lib/libbxi_pci_drv_arm.a` (AArch64).
Pinocchio 4.1.0 is installed independently in `/home/bxi/bxi_ws/elf3_dynamics/.venv`.

```bash
cd /home/bxi/bxi_ws/bxi_pci_drv_testmotor
cmake -S . -B build-arm -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
cmake --build build-arm --parallel 2
ctest --test-dir build-arm --output-on-failure
```

The configured dependency prefix is `/home/bxi/bxi_ws/elf3_dynamics/.venv/lib/python3.10/site-packages/cmeel.prefix`.
The executable is `build-arm/motor_console`. Its Pinocchio runtime libraries resolve through the generated RPATH; Python environment activation is not required to load them.

The existing RT profile is still applied at launch:

```bash
sudo bash -c 'set -a; . config/rt_arm15.env; set +a; exec ./build-arm/motor_console'
```

Gravity feedforward remains disabled unless `BXI_PINOCCHIO_GRAVITY=1` is present in the console process environment.
Offline builds/tests do not validate robot encoder coordinates, inertial parameters, torque limits, or control timing on hardware.
