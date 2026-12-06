# Rebel Robotics — Team 2638 | 2026 REBUILT

[![WPILib](https://img.shields.io/badge/WPILib-2026.1.1-0066B3?style=flat-square)](https://docs.wpilib.org/)
[![Java](https://img.shields.io/badge/Java-17-ED8B00?style=flat-square)](https://adoptium.net/)
[![AdvantageKit](https://img.shields.io/badge/AdvantageKit-26.0.1-6B4FBB?style=flat-square)](https://docs.advantagekit.org/)
[![Phoenix 6](https://img.shields.io/badge/Phoenix%206-26.1.2-C62828?style=flat-square)](https://v6.docs.ctr-electronics.com/)
[![BLine](https://img.shields.io/badge/BLine-v0.8.4-2E7D32?style=flat-square)](https://github.com/edanliahovetsky/BLine-Lib)

Competition robot code for **FRC Team 2638 (Rebel Robotics)** from Great Neck South High School for the **2026 FIRST Robotics Competition: REBUILT**.

<p align="center">
  <img src="docs/images/robot-hero.jpg" alt="Team 2638 2026 REBUILT robot at the FIRST World Championship" width="900" />
  <br />
  <sub>Team 2638's 2026 REBUILT robot at the FIRST World Championship in Houston — turreted flywheel shooter with adjustable hood, polycarbonate spindexer hopper, and four-corner Limelight array.</sub>
</p>

## 2026 Season Results

Team 2638 finished the 2026 official season **24-16-0** (**28-21-0** overall including offseason) and qualified for the FIRST World Championship in Houston ([The Blue Alliance](https://www.thebluealliance.com/team/2638/2026)):

| Event | Location | Rank | Record | Playoffs / Awards |
| :--- | :--- | :---: | :---: | :--- |
| **FIRST Long Island Regional** | Hempstead, NY | #5 | 10-4-0 | Alliance 3 (1st Pick), Double Elim Round 5 · **Excellence in Engineering Award** |
| **Rocket City Regional** | Huntsville, AL | #6 | 10-6-0 | Alliance 3 (1st Pick) · **Regional Finalist** · **Excellence in Engineering Award** |
| **FIRST Championship — Johnson Division** | Houston, TX | #59 | 4-6-0 | World Championship Qualifier |
| **Kenneth R. Vessey Robotics Invitational** *(Offseason)* | Dix Hills, NY | #7 | 4-5-0 | Alliance Captain |

<p align="center">
  <img src="docs/images/robot-match-action.jpg" alt="Team 2638 launching Fuel mid-match on the Johnson Division field" width="840" />
  <br />
  <sub>Launching Fuel mid-match on the Johnson Division field at the 2026 FIRST Championship.</sub>
</p>

## Software Architecture

The codebase is built on **AdvantageKit** (`LoggedRobot`) with an IO-layer abstraction separating hardware, physics simulation, and deterministic log replay across `COMP`, `DEV`, `SIM`, and `REPLAY` modes. Mechanism parameters, PID/FF gains, CAN IDs, camera transforms, and shooter interpolation tables live in mode-specific JSON files under `src/main/deploy/configs/` loaded by `ConfigLoader`.

```mermaid
flowchart TB
    subgraph Control["Coordination & Autonomous"]
        RC["RobotContainer (Bindings & BLine Event Triggers)"]
        AUTO["Autos (BLine FollowPath + JSON Paths)"]
        SUPER["Superstructure (System / Intake / Climb FSMs)"]
    end

    subgraph Estimation["Pose Estimation & Ballistics"]
        STATE["RobotState (SwerveDrivePoseEstimator + Pose Buffer)"]
        SHOT["ShotCalculator & BallisticsPhysics (Drag + Magnus)"]
    end

    subgraph Subsystems["Subsystems (Hardware / Sim / Replay IO)"]
        SWERVE["SwerveDrive (4x TalonFX Modules, Pigeon 2, 150 Hz Odom)"]
        VISION["Vision (4x Limelight MegaTag1/2 + Rotation-Rate Gating)"]
        SHOOTER["Shooter (Turret, Hood, Dual-Motor Flywheel)"]
        HOPPER["Hopper (Spindexer + Stall Auto-Unjam FSM)"]
        INTAKE["Intake (Pivot + Roller + Alternating Agitation)"]
        SIMONLY["Climber & Kicker (IO / Sim Implementations)"]
    end

    subgraph Infra["Config & Logging"]
        CFG["ConfigLoader (deploy/configs/*/comp|dev|sim.json)"]
        AKIT["AdvantageKit Logger (WPILOG / NT4 / Replay) + Phoenix SignalLogger"]
    end

    RC --> SUPER
    AUTO --> SWERVE
    AUTO --> SUPER
    SWERVE -->|"150 Hz OdometryObservation"| STATE
    VISION -->|"Filtered VisionObservation"| STATE
    STATE -->|"Estimated Pose & ChassisSpeeds"| SHOT
    STATE -->|"Pose Feedback"| SWERVE
    SHOT -->|"Yaw, Hood Pitch, Flywheel RPS, TOF"| SUPER
    SUPER --> SHOOTER
    SUPER --> HOPPER
    SUPER --> INTAKE
    SUPER --> SWERVE
    CFG -.-> Subsystems
    Subsystems --> AKIT
    STATE --> AKIT
```

## Key Technical Details

### Turreted Shooter & Shoot-on-the-Move
The shooter (`subsystems/shooter`) runs a 320° turret (`-30°` to `290°`, 20:1 ratio) and adjustable hood (`40°` to `70°`, 45:1 ratio) on TalonFX `PositionVoltage` with FOC enabled, paired with dual opposing TalonFX flywheels on `VelocityVoltage`. The turret follows a software `TrapezoidProfile` with angular-velocity feedforward and an automatic unwind fallback near its soft limits; if one flywheel controller drops off CAN, the other takes over single-motor velocity control.

Aiming while moving is handled in `lib/util/ShotCalculator.java`, which combines linear chassis velocity with the tangential component from robot yaw rate (`ω × r`) and iterates time-of-flight against distance-indexed interpolation tables (`shootingLerpTable` for Hub shots from 1.4 m to 6.5 m, and `passLerpTable` for alliance passes up to 20 m). Lookup tables and simulation trajectories (`VisualizeShot` / `ProjectileVisualizer`) are backed by a 2D/3D numerical integrator in `lib/util/ballistics` that models gravity, quadratic drag, and Magnus lift from wheel spin rate. `Superstructure` gates feeding on hood, robot- and field-relative turret, flywheel, range, and field-zone readiness, and caps teleop chassis velocity and acceleration during shots.

### Swerve Drivetrain & 4-Camera Vision Fusion
`SwerveDrive` runs four TalonFX modules (6.03:1 drive, 26.09:1 steer with `FusedCANcoder`) and a Pigeon 2 IMU on the `drivetrain` CANivore bus. `PhoenixOdometryThread` samples module and gyro signals asynchronously at 150 Hz into `RobotState`'s `SwerveDrivePoseEstimator`.

Four corner-mounted Limelights (`limelight-fl`, `limelight-fr`, `limelight-bl`, `limelight-br`) feed `Vision` and fuse into `RobotState`. `Vision` switches Limelight IMU modes between disabled and enabled, rejects frames above 360 deg/s using a timestamp-interpolated rotation-rate buffer, filters by ambiguity, Z-error, and field bounds, and scales measurement standard deviations by `distance² / tagCount`.

### Spindexer Hopper, Intake & BLine Autonomous
`Hopper` drives the spindexer on TalonFX velocity control and watches torque current and velocity through a rising-edge debouncer while feeding. When a stall is detected, its state machine (`IDLE → UNJAMMING → COOLDOWN`) runs reverse/forward clear bursts automatically. `Intake` controls the pivot arm and roller (`STOWED`, `DEPLOYED`, `INTAKING`, `OUTTAKING`, `ALTERNATING`), oscillating between two pivot angles in `ALTERNATING` mode to agitate Fuel into the spindexer during both teleop and auto.

Autonomous routines (`commands/autos/Autos.java`) preload JSON polyline paths from `src/main/deploy/autos/paths/` at startup and execute them via `BLine-Lib`'s `FollowPath` with automatic alliance flipping, optional path mirroring, and named event triggers (`ready`, `shoot`, `intake`, `deploy`, `alt`, `lob`, `lob_top_corner`, `lob_bottom_corner`, `reverse`). Competition routines include `double_swipe_top`, `double_swipe_bottom`, `double_swipe_top_depo`, `single_swipe_top_depo`, `middle_depo`, `top_lob`, and `overcharge`.

### Configuration, Logging & Testing
Subsystem parameters, CAN IDs, gains, camera transforms, and shot tables live in per-mode JSON files (`comp.json`, `dev.json`, `sim.json`) under `src/main/deploy/configs/`. `Constants.SimOnlySubsystems` allows running individual subsystems in simulation while the rest run on hardware (on the competition robot, `KICKER` and `CLIMBER` are set to sim-only).

AdvantageKit writes `.wpilog` files to USB in `COMP` mode, publishes to NT4 in `DEV`/`SIM`, and supports deterministic log replay in `REPLAY`; CTRE `SignalLogger` auto-logs CAN signals to `/U/logs/ctre`. The JUnit 5 suite under `src/test/java/` tests ballistics integration, shot calculation, turret wrap resolution, shooter IO/model behavior, hopper unjamming, alternating intake, vision filtering, auto path loading, and BLine chassis rate limiting.

## Project Layout

```text
src/main/
├── deploy/
│   ├── autos/                  # BLine config.json and JSON path files
│   ├── configs/<subsystem>/    # Per-mode (comp/dev/sim) JSON robot configs
│   └── vision/                 # 2026 REBUILT AprilTag field layouts (AndyMark & welded)
└── java/frc/robot/
    ├── Robot.java              # LoggedRobot lifecycle, AdvantageKit & Phoenix logging
    ├── RobotContainer.java     # Controller bindings, BLine event triggers, Auto Chooser
    ├── RobotState.java         # SwerveDrivePoseEstimator, pose buffer, yaw tracking
    ├── commands/autos/         # Auto definitions & preloaded BLine paths
    ├── configs/                # Gson config POJOs
    ├── constants/              # Mode flags, field geometry, zones, vision constants
    ├── lib/util/               # ShotCalculator, ballistics physics, ConfigLoader, Elastic
    └── subsystems/
        ├── Superstructure.java # Top-level state machine coordinating mechanisms
        ├── swerve/             # SwerveDrive, 150 Hz PhoenixOdometryThread, ModuleIO, GyroIO
        ├── shooter/            # Turret, hood, dual flywheel (ShooterIO / TalonFX / Sim)
        ├── vision/             # Multi-camera Vision + Limelight / PhotonVision IO
        ├── hopper/             # Spindexer + auto-unjam state machine
        ├── intake/             # Pivot + roller intake
        ├── climber/            # Climber IO / TalonFX / Sim
        └── kicker/             # Kicker IO / TalonFX / Sim
```

## Getting Started

Requires **Java 17** (bundled with [WPILib 2026](https://docs.wpilib.org/)).

### Build & Run Unit Tests
```bash
./gradlew build
./gradlew test
```

### Run Desktop Simulation
Set `Constants.currentMode = Mode.SIM` in `src/main/java/frc/robot/constants/Constants.java`, then launch the WPILib Sim GUI:
```bash
./gradlew simulateJava
```

### Deterministic Log Replay (AdvantageKit)
Set `Constants.currentMode = Mode.REPLAY` in `Constants.java`, open a `.wpilog` in AdvantageScope (or pass the log path), and run:
```bash
./gradlew replayWatch
```

### Deploy to RoboRIO
Ensure `Constants.currentMode = Mode.COMP` (default on `main`), connect to the robot (`10.26.38.2`), and deploy:
```bash
./gradlew deploy
```
