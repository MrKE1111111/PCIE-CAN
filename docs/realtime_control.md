# Optional 1 kHz thread configuration

No option is enabled automatically. On 113/46, existing commands keep inherited
CPU affinity and scheduling. PID gains, trajectories, arbitrary group sizes,
1,000 us period and 50,000 us feedback timeout are unchanged.

| Environment variable | Default | Meaning |
| --- | --- | --- |
| `BXI_PCI_RX_CPU` | `-1` | CPU passed to the driver's I/O-thread initialization |
| `BXI_HW_CONTROL_CPU` | `-1` | Bind the joint worker; -1 inherits the parent mask |
| `BXI_HW_CONTROL_RT_PRIO` | `0` | FIFO priority; 0 inherits scheduling |
| `BXI_HW_MLOCK` | `0` | 1 locks current and future process memory |

Numeric options are validated. FIFO requires an explicit control CPU. No CPU
number is assumed for other computers. CPU availability is checked before PCI
initialization; affinity and policy are read back in the control worker.
The driver CPU option depends on the driver's implementation; confirm its actual
mask using `/proc/<pid>/task/<tid>/status`, not just a PSR sample.

## Build on 113

```sh
cmake -S . -B build-rt -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
cmake --build build-rt -j4
ctest --test-dir build-rt --output-on-failure
./build-rt/motor_console --check-rt
```

`--check-rt` performs memory setup and starts a disposable thread with the same
name/affinity/FIFO setup as the controller. It joins that thread and exits.
It never initializes PCI, changes motor power, or sends CAN frames. It cannot
exercise or prove the driver's CPU binding or robot timing. FIFO/memory locking
require suitable permissions and limits; failures return a nonzero exit code.
Use `--check-rt` separately from `--check-config`.

## ARM-15 profile, when the board is available

Verify CPU 2 and 7 are online, reserved and permitted by the effective cpuset,
and available for this test. Affinity inherited from systemd can be widened by
the worker only if the effective cpuset allows it. Check the real contents of
`/etc/bxi/rt_pinning.env` and do not assume shell variables are exported.
`config/rt_arm15.env` is an explicit example: I/O CPU 2, controller CPU 7,
FIFO 85, memory locking enabled. It is never sourced automatically.

```sh
cmake -S . -B build-arm-rt -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DBXI_PCI_CTL_LIB="$PWD/lib/libbxi_pci_drv_arm.a"
cmake --build build-arm-rt -j4
sudo bash -c 'set -a; . config/rt_arm15.env; set +a; exec ./build-arm-rt/motor_console --check-rt'
```

The probe exits without hardware access. An actual motor test is a separate
operation, once the driver/device is available and ownership of the robot has
been established. Loading the profile without `--check-rt` starts the ordinary
interactive console, still requiring the usual power/enable/control commands.
Do not run `chrt` or `taskset` on the whole program to implement this profile:
main and CSV threads should keep ordinary scheduling on their inherited CPUs.

## Lifecycle and locks

Memory locking is process-wide, occurs outside the periodic worker, and remains
in effect until process exit. Recording allocations and future thread stacks
are therefore subject to RLIMIT_MEMLOCK too. The worker touches 32 KiB of stack
with volatile page writes before raising priority. This reduces first-touch
faults in that region; it does not prove all possible execution paths are fault-free.

The worker binds before enabling FIFO. Its startup result is acknowledged to
the command thread before the command reports success. Configuration failure
rejects the new group controller without issuing its torque/disable frames.
The 1 ms timer and initial feedback acquisition start after configuration.
`frame_ring.lock` and `group->lock` use priority inheritance. Single-motor CSV
recording has an atomic inactive fast path so idle recording does not lock the
driver callback. These changes do not replace the frame ring or change protocols.

This phase applies real-time scheduling to the group worker only. The existing
single-motor `position`/`speed` loop runs in the terminal thread and is not
permanently raised to FIFO by this change.

## Observability

`joint_status` prints the worker TID, verified affinity CPU (-1 for a multi-CPU
mask), startup CPU sample, actual policy/priority and the enabled memory setting.
The startup CPU sample is not a continuous execution trace.

The group CSV preserves the existing 37 columns and appends:

- `wake_late_us`: actual wake time minus the intended absolute deadline, clipped
  at zero; the existing overrun count is kept with its original meaning.
- `compute_us`: wake through feedback collection, planning, PID and checks, up
  to the beginning of the group-send loop. Includes scheduling delays there.
- `send_us`: wall time for all selected joints' send calls; successful queue
  submission is not proof of transmission on the CAN wire or of a motor reply.

The timing excludes status publication and CSV enqueue after the send loop;
their costs can still affect the next wake. Failed terminal rows retain timings
from the last complete published cycle; use `valid=1` rows for cycle statistics.
`joint_status` shows last and maximum timings over this worker's lifetime.

Validate both scheduling and feedback before claiming improvement: distribution
of wake lateness, control period, send time, feedback age, timeouts and dropped
recording frames. An enabled FIFO policy is not proof of a hard 1 ms deadline.
