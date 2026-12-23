# BrickCell

A native Python and Qt 6 desktop simulator for a FANUC R-2000iB/165F-scale brick transfer cell. It runs locally using PySide6, a Matplotlib Qt 3D canvas and NumPy. The robot geometry, interlock and TP dialect are offline educational approximations. Certification, safety-rated operation and compatibility with a physical R-J3iB controller are outside its scope. The application has no controller, PLC, network or AI command interface.

## Install and run on Windows

Extract the ZIP. Open PowerShell in the folder containing `fanuc_sim_app.py`. Use 64-bit Python 3.10 or newer. These commands create an isolated environment and use precompiled wheels. The Essentials distribution provides the PySide6 Qt modules used by the application.

```powershell
py -3 -m venv .venv
.\.venv\Scripts\python.exe -m pip install --only-binary=:all: "PySide6-Essentials>=6.6,<7" "numpy>=1.26,<3" "matplotlib>=3.9,<4" "pyinstaller>=6.9,<7"
.\.venv\Scripts\python.exe fanuc_sim_app.py
```

On macOS or Linux, use `python3 -m venv .venv` and substitute `.venv/bin/python` for the Windows interpreter path. A desktop session is needed for interactive use.

## Make a standalone Windows executable

Run the following from the same folder on Windows. Distribute the resulting `dist\BrickCell.exe`. Python and the source files are bundled. Telemetry is written to the current user's application data directory.

```powershell
.\.venv\Scripts\python.exe -m PyInstaller --noconfirm --clean --onefile --windowed --name BrickCell --hidden-import matplotlib.backends.backend_qtagg fanuc_sim_app.py
```

## First cycle

1. Click **Run**. The four virtual input switches start on. Watch the pickup, lift, transit, release and retreat. A successful cycle leaves the brick on the taller station, increments R[1] and lights DO[3].
2. Click **Reset** to restock one brick, clear execution state and unlock editing. Reset preserves joints, taught data, numeric registers, switch positions, manual injections and the interlock latch.
3. In **Teach data**, select **P[7] Place** and click **Compare J / L**. The pink dashed path and turquoise dotted path start from the same joints. The preview leaves the arm in place. Use **TCP trail** to see the path actually executed by a run or jog.
4. In **Jog**, sliders and spin boxes set a target. **Move joint target** executes a J move. Change X/Y/Z or W/P/R, choose J or L, then click **Move Cartesian target**. **Read current** copies the actual pose into both panels. World and UFRAME 1 differ by the station origin. The near-limit indicator appears within 2° of a stop. The posture indicator reports the smallest scaled Jacobian singular value.
5. In **Teach data**, select a P or PR and use **Teach current pose** to store the actual joint configuration and its corresponding TCP. Double-click a row or click **Edit row** to enter world pose values or change a register. Editing a pose runs IK before committing the row. Data edits last for this application session. **Save as** and **Open** exchange program text.
6. **Step 1 line** completes one instruction. A motion reaches its endpoint before the debugger pauses. A WAIT stays on its source line until feedback arrives or the deadline expires. **Pause** freezes the current motion or wait. **Run** resumes it. The yellow highlight marks the executing or last executed source line. The readout below the editor identifies the instruction pointer.

The default P table contains Home, Pick_Approach, Pick, Lift, Transit, Place_Approach, Place and Retreat in P[1]–P[8]. PR[1] starts as a copy of Retreat and is used directly by the default program. P[9]–P[10] and PR[2]–PR[5] are available to teach. An instruction referencing an untaught position raises a program fault.

## Digital I/O and fault exercises

These virtual addresses are specific to BrickCell. The first four input switches represent supplied sensor or PLC levels. The LEDs show the effective signals, including restrictions from the physical state of the simulated brick.

| Input | Meaning | Output | Meaning |
|---|---|---|---|
| DI[1] | Part_Present, enabled and brick at pickup | DO[1] | Gripper_Close |
| DI[2] | Gripper_Pressure_OK, adjusted by injection | DO[2] | Robot_Busy |
| DI[3] | PLC_Start, level-sensitive | DO[3] | Cycle_Complete |
| DI[4] | PLC_Permissive | DO[4] | Fault_Lamp |
| DI[5] | Grip_Confirmed, attached with pressure | | |
| DI[6] | Place_Confirmed, released at destination | | |

| Try this | Expected result |
|---|---|
| Turn Part_Present off before Run | CHECK_PICK writes diagnostic 10 to R[3]. The fault branch increments R[2]. |
| Disable pressure before Run | Diagnostic 20. When both part and pressure are absent, the part check takes priority. |
| Disable PLC_Start or PLC_Permissive before Run | Its handshake WAIT branches to diagnostic 40 after 3 simulated seconds. |
| Enable Sensor timeout before Run | Grip feedback stays off. The WAIT expires with diagnostic 30 and the routine releases the brick. |
| Enable Sensor timeout after the grip WAIT has completed | Place feedback stays off. The release WAIT expires with diagnostic 50. |
| Inject pressure loss while carrying | The brick is detached and settles onto a support or the floor. The controller cancels motion and latches a fault with diagnostic 20. |
| Remove PLC_Permissive while Robot_Busy is on | Motion stops with diagnostic 40. |
| Press E-STOP / Interlock during a J move, L move, WAIT or jog | The in-flight motion is discarded and joints freeze. The gripper retains its current state. Release the interlock and press Reset to start a fresh exercise. |

R[1] counts successful default cycles. R[2] counts visits to the default TP fault handler. A controller-level interruption such as E-stop can terminate the cycle before the handler runs. R[3] contains the diagnostic, with 0 for initialization and 1 for a successful pick precheck. Clear the injected condition before repeating a success run.

The virtual brick is 235 × 135 × 105 mm. Pickup requires DO[1] on, effective part and pressure signals, a TCP within 18 mm of the top-center pickup point and an orientation within 0.12 rad of the target. The controller stores the brick transform relative to the TCP and updates its world transform at every motion tick. Release checks the same distance and angular tolerances at the place zone. An early release settles the brick on a support or floor and leaves place confirmation off. The model uses kinematics and simplified support heights. It omits inertia, pneumatic dynamics and mesh collision checking.

## Kinematics and frames

The world origin is the pedestal center at floor level. UFRAME 1 is world-aligned with origin (1150, −900, 480) mm. UTOOL is a 140 mm translation along flange +Z to the vacuum-pad contact plane. At pick and place the TCP's +Z points down. The scene renders all three frames with red X, green Y and blue Z.

For standard Denavit–Hartenberg row *i*, the transform is
`Aᵢ = Rz(qᵢ + offsetᵢ) · Tz(dᵢ) · Tx(aᵢ) · Rx(αᵢ)`.
Here q is the revolute joint angle, a is the common-normal length, d is the axial offset and α is the twist. R denotes a rotation and T a translation about or along the indicated axis. The product A₁…A₆ gives world-from-flange. Postmultiplying by the tool translation gives world-from-TCP. Internal angles are radians. UI angles and this table use degrees. Distances are millimeters.

| Axis | a (mm) | d (mm) | α (°) | θ offset (°) | Teaching limits (°) |
|---|---:|---:|---:|---:|---:|
| J1 | 300 | 670 | 90 | 0 | −180 … 180 |
| J2 | 1075 | 0 | 0 | 90 | −90 … 46 |
| J3 | 0 | 0 | 90 | 0 | −181 … 181 |
| J4 | 0 | 1280 | −90 | 0 | −360 … 360 |
| J5 | 0 | 0 | 90 | 0 | −125 … 125 |
| J6 | 0 | 215 | 0 | 0 | −360 … 360 |

The supplied *R-2000iB series* brochure, PDF page 2, gives 2,655 mm reach, six axes and the joint travel spans. The surrogate uses 300 + 1075 + 1280 = 2655 mm as its extended wrist-center radius. The 215 mm flange offset and 140 mm learning tool can extend the TCP beyond this radius. Link shape, axis zeros and the split of travel into positive/negative angles are modeling choices. The simplified elbow and wrist omit mechanical coupling and posture-dependent limits. This application constructs its own geometry and runs independently of RoboDK and its robot/station files.

W, P and R are rotations about X, Y and Z. The world-from-tool rotation matrix is `Rz(R) Ry(P) Rx(W)`. Equivalent Euler triples can describe the same orientation. At pitch ±90° the display chooses W = 0. The motion solver works with rotation matrices.

**IK.** The six-component residual e contains the world translation error and the rotation-vector error of the target relative to the current orientation. The rotation is scaled by 400 mm/rad. Perturbing each joint by 0.00001 rad yields one column of the numerical Jacobian J. Each damped update is `Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e`, evaluated by a linear solve. I is the 6×6 identity and λ = 3 in the scaled Jacobian units. The solver clips trial joints to their limits and uses a line search. Success requires less than 0.15 mm position error and 0.0006 rad angular error. A failed local solve reports the seed/limit issue and leaves that tick's joints unchanged. Singular values below the teaching threshold of 18 mm/rad trigger a posture warning.

**J and L.** J advances a common interpolation fraction across all six joint angles. L interpolates world XYZ along the line segment, follows the shortest rotation between endpoint orientations and solves IK from the preceding posture at each tick. The L step is shortened when required by the teaching joint-rate limits. The override scales motion rates from 10% to 100%. It leaves WAIT timeouts unchanged. Elapsed times use the 40 ms simulation tick. A slow machine can take longer in wall time.

## TP subset

Each `/PROG NAME` has its own instruction list and label map. MAIN is the entry point. A listing without a header begins in MAIN. The compiler checks the entire source, including address ranges, duplicate labels, missing branch targets, unknown callees and a final END, before the first instruction executes. Instructions are case-insensitive. Blank lines and text after `!` are ignored.

| Example | Effect |
|---|---|
| `J P[2]`, `L P[3]`, `L PR[1]` | Move to the stored pose with joint or Cartesian interpolation. |
| `DO[1]=ON`, `DO[1]=OFF` | Set a virtual output. |
| `WAIT DI[5]=ON TIMEOUT LBL[81]` | Test every active tick. Matching feedback advances immediately. The 75th consecutive unmatched tick branches to the local label. Pausing freezes the count. |
| `IF DI[2]=OFF, JMP LBL[20]` | Jump when the input has the specified state. |
| `IF R[3]=20, JMP LBL[90]` | Branch on a diagnostic captured by the subprogram. |
| `LBL[99]`, `JMP LBL[99]` | Mark a local destination or transfer execution to it. A label by itself continues to the next line. |
| `CALL CHECK_PICK`, `END` | Push the return location and enter the named program. END returns to the caller. END in MAIN finishes execution. Call depth is limited to 16. |
| `R[3]=10`, `R[4]=R[3]`, `R[1]=R[1]+1` | Assign a finite literal, copy a register or add/subtract one literal. |

In CHECK_PICK, the successful path writes 1 and jumps to LBL[99]. The no-part path writes 10 and also jumps there. Without that second jump, execution would enter the pressure-fault block and overwrite 10 with 20. This follows the branching exercise in the supplied *Lesson 02 Digital I/O & Robot Decision-Making*, section 6. The simulator uses its own text dialect and virtual I/O map.

## Telemetry and verification

**CSV folder** opens the directory containing the per-session UTC-named CSV. Each tick records UTC, monotonic tick index, simulation time, cycle ID, active cycle time, state, editor line, both injection switches, interlock, speed override, held/placed status, diagnostic, six joint angles, TCP XYZ/WPR, and effective DI/DO. Latch/release events produce an immediate additional row, so two rows can share a tick. Cycle time includes program waits and excludes manual pause. Reset clears the active-cycle duration. UTC timestamps depend on the system clock.

The Qt timer advances a deterministic, fixed-step control object. Screens and plots observe its state. A separate CSV thread consumes immutable tuples in FIFO order, flushes periodically and drains its queue on normal exit. The logger holds no controller reference. Analyze the CSV independently. The simulated interlock cancels motion without consulting TP or waiting for the logger. The Qt event loop and operating system set actual input latency.

To run the included headless and native-widget regression tests from the project folder:

```powershell
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
```

The modules are `kinematics.py` (DH and IK), `controller.py` (fixed-step motion, brick, interlocks and execution), `pendant.py` (compiler and lesson program), `viewport.py` (Qt 3D rendering), `telemetry.py` (CSV) and `fanuc_sim_app.py` (desktop window and controls).
