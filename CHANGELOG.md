# Changelog

All notable changes to this project will be documented in this file.

## [Unreleased]

### Added

- Description: Big YAM (URDF, MJCF) (thanks to @nickswalker)
- Description: Microban (MJCF)
- Description: Poppy Humanoid (URDF) (thanks to @nickswalker)
- Description: TRON1 PF, SF and WF, TRON1A and TRON1B (URDF) (thanks to @limxdynamics)
- Description: TRON2 DACH, SF, SFYG, WF and WFYG TRON2A (URDF) (thanks to @limxdynamics)
- Description: YAM Pro (URDF, MJCF) (thanks to @nickswalker)
- Description: YAM Ultra v1 (URDF, MJCF) (thanks to @nickswalker)
- Description: YAM Ultra v2 (URDF, MJCF) (thanks to @nickswalker)

### Changed

- Bump minimum Python version to 3.11
- CI: Test core library on Python 3.11 to 3.15
- Cache paths can have sub-directories, the last of which names the package so that `package://` URIs resolve
- Update TRON2 descriptions to tron2-robot-description d81d2a8
- Update repository commit of Flexiv descriptions
- Update repository commit of Franka descriptions
- Update repository commit of I2RT description to v1.3.6 and URDF path of YAM description
- Update repository commit of OpenArm descriptions (URDF and MJCF)
- Update repository commit of PiPER description
- Update repository commit of Robotiq 2F-85 v4 description
- Update repository commit of xArm descriptions
- Loaders scope the `commit` argument to the current thread or task instead of setting `ROBOT_DESCRIPTION_COMMIT` in the process environment (#31)

### Fixed

- Loaders: Concurrent loads of descriptions at different commits no longer interfere with each other (#31)
- Loaders: Check out the requested commit even if the description module was already imported without one
- Loaders: Keep a `ROBOT_DESCRIPTION_COMMIT` environment variable set by the user when loading with an explicit `commit`

### Security

- Bump GitPython to 3.2.1
- Bump Pillow to 13.0.0 in lock files

## [3.3.0] - 2026-10-12

### Added

- Consider CC-BY-4.0 as an open-source compatible license when generating readme tables
- Description: EPFL-LASA description of the KUKA iiwa7 with correct joint limits (URDF) (thanks to @askuric)
- Description: LimX Dynamics Luna (URDF, SRDF, MJCF) (thanks to @limxdynamics)
- Description: LimX Dynamics Oli (URDF, SRDF, MJCF) (thanks to @limxdynamics)
- Description: LimX Dynamics TRON1 point-foot and wheeled variants (MJCF) (thanks to @limxdynamics)
- Description: LimX Dynamics TRON2 humanoid variants (MJCF) (thanks to @limxdynamics)
- Description: Robonine SO-ARM102 follower (URDF) (thanks to @brnikita)

### Changed

- Dependencies: Require xacrodoc >= 2.0.0 and let it resolve relative asset paths in Xacro-generated URDFs (thanks to @nickswalker)

### Security

- Bump GitPython to 3.1.62
- Bump tornado (transitive dependency) to 6.5.9 in `uv.lock`

## [3.2.0] - 2026-09-12

### Added

- Description: Add SRDFs for existing descriptions that already ship one in the same source repository (Bolt, FingerEdu, Gen2, Gen3, Gen3 Lite, HyQ, Jaco2 j2n6s300, Jaco2 j2s6s300, Jaco2 j2s7s300, NEXTAGE, OMX-F, OMY-3M, OMY-F3M, OpenMANIPULATOR-X, Simple Humanoid, Solo, TALOS, WL P311D, WL P311E, xArm6, xArm7) (thanks to @nickswalker)
- Description: Flexiv Enlight-L (URDF) (thanks to @nickswalker)
- Description: Flexiv MICO-Core (URDF) (thanks to @nickswalker)
- Description: Flexiv Rizon10 (URDF) (thanks to @nickswalker)
- Description: Galaxea R1 Pro (URDF) (thanks to @nickswalker)
- Description: OpenArm v1 (URDF) (thanks to @nickswalker)
- Description: OpenArm v2 (URDF) (thanks to @nickswalker)
- Script: `archive_repositories.py` to clone all repositories to a local `archive/` directory
- Task: `pixi run archive-repositories`
- Task: `pixi run generate-readme-descriptions`

### Fixed

- Update repository for the Eve R3 description after the original one vanished

### Removed

- Remove source-code encoding lines in source file headers

### Security

- Bump GitPython to 3.1.58

## [3.1.0] - 2026-07-11

### Added

- Description: GENE.01 (URDF) (thanks to @traversaro)

### Security

- Bump GitPython to 3.1.52

## [3.0.0] - 2026-07-11

### Added

- Add support for SRDF descriptions (thanks to @nickswalker)
- Description: Add SRDFs for Franka Emika robots: Panda, FER, FR3, FR3v2, FR3v2_1 (thanks to @nickswalker)
- Description: Cookie wheeled biped (URDF)
- Description: OpenArm v2 (MJCF) (thanks to @kou)
- Description: RBY1 Mobile Manipulator (MJCF)
- Description: Stretch 4 (URDF) (thanks to @nickswalker)
- Description: TIAGo official (URDF) (thanks to @nickswalker)
- Description: Toyota HSR-B (URDF) (thanks to @nickswalker)
- Description: Toyota HSR-C (URDF) (thanks to @nickswalker)

### Changed

- CICD: Switch development and CI tooling from tox to pixi
- Description: Kinova Gen3 lite changed to use xacro (thanks to @nickswalker)
- Description: Patch Eve R3 URDF negative effort and velocity limit sentinels for loader compatibility (thanks to @nickswalker)
- Description: TIAGo (URDF) now warns that it is deprecated and will switch to the official model in a later release
- Description: Updated `franka_description` repository for SRDF Xacro updates
- Transfer copyright notices to `NOTICE` file
- Xacro: Support descriptions that resolve resources from multiple ROS packages (thanks to @nickswalker)

### Removed

- **Breaking:** Remove deprecated UR3, UR5, and UR10 modules in favor of their official variants
- Drop the Black formatter in favor of `ruff format`

### Security

- Bump GitPython to 3.1.50
- Bump idna from 3.14 to 3.15
- Bump tornado from 6.5.5 to 6.5.7

## [2.0.0] - 2026-05-05

### Added

- Description: Flexiv Rizon4 (MJCF)
- Description: Flexiv Rizon4 (Xacro)
- Description: Franka descriptions added XACRO_ARGS_NO_HAND property (thanks to @nickswalker)
- Description: Robotiq 2F-85 v4 (URDF) (thanks to @nickswalker)
- Description: SO-ARM101 Parallel Gripper (URDF) (thanks to @brnikita)
- Loaders: Allow overriding `XACRO_ARGS` via `load_robot_description` (thanks to @nickswalker)

### Changed

- **Breaking:** `Description` constructor no longer takes a single `Format` as its first argument; pass `formats` as a set instead
- **Breaking:** `Description` instances are now frozen
- **Breaking:** `Description` now requires a `robot` field
- Description metadata: Add robot name, maker, DOF, repository, and license fields to the registry (thanks to @nickswalker)
- Description: Alphabetize description tables (thanks to @nickswalker)
- Migrate `Description(Format.URDF, tags={...})` to `Description(formats={Format.URDF}, ...)`
- README: Alphabetize description tables (thanks to @nickswalker)
- README: Generate description tables from registry metadata and keep them alphabetized (thanks to @nickswalker)

### Fixed

- README: Correct and backfill license metadata (thanks to @nickswalker)

### Security

- Bump GitPython to 3.1.49

## [1.23.0] - 2026-03-09

### Added

- Add support for xacro-based descriptions (thanks to @nickswalker)
- Description: FER (URDF) (thanks to @nickswalker)
- Description: Franka FR3 (URDF) (thanks to @nickswalker)
- Description: Franka FR3 v2 (URDF) (thanks to @nickswalker)
- Description: Franka FR3 v2.1 (URDF) (thanks to @nickswalker)
- Description: Kinova Jaco2 j2n4s300 (URDF) (thanks to @nickswalker)
- Description: Kinova Jaco2 j2n6s200 (URDF) (thanks to @nickswalker)
- Description: Kinova Jaco2 j2n6s300 (URDF) (thanks to @nickswalker)
- Description: Kinova Jaco2 j2n7s300 (URDF) (thanks to @nickswalker)
- Description: Kinova Jaco2 j2s6s200 (URDF) (thanks to @nickswalker)
- Description: Kinova Jaco2 j2s6s300 (URDF) (thanks to @nickswalker)
- Description: Kinova Jaco2 j2s7s300 (URDF) (thanks to @nickswalker)
- Description: OMX-F (URDF) (thanks to @Woojin-Crive)
- Description: OMX-L (URDF) (thanks to @Woojin-Crive)
- Description: OMY-3M (URDF) (thanks to @Woojin-Crive)
- Description: OMY-F3M (URDF) (thanks to @Woojin-Crive)
- Description: OMY-L100 (URDF) (thanks to @Woojin-Crive)
- Description: OpenArm v1 (MJCF) (thanks to @daipom)
- Description: OpenMANIPULATOR-X (URDF) (thanks to @Woojin-Crive)
- Description: Stretch SE3 (URDF) (thanks to @nickswalker)
- Description: UR10 official (URDF) (thanks to @nickswalker)
- Description: UR10e (URDF) (thanks to @nickswalker)
- Description: UR12e (URDF) (thanks to @nickswalker)
- Description: UR15 (URDF) (thanks to @nickswalker)
- Description: UR16e (URDF) (thanks to @nickswalker)
- Description: UR18 (URDF) (thanks to @nickswalker)
- Description: UR20 (URDF) (thanks to @nickswalker)
- Description: UR3 official (URDF) (thanks to @nickswalker)
- Description: UR30 (URDF) (thanks to @nickswalker)
- Description: UR3e (URDF) (thanks to @nickswalker)
- Description: UR5 official (URDF) (thanks to @nickswalker)
- Description: UR5e (URDF) (thanks to @nickswalker)
- Description: UR7e (URDF) (thanks to @nickswalker)
- Description: UR8 Long (URDF) (thanks to @nickswalker)
- Description: xArm6 (URDF) (thanks to @nickswalker)
- Description: xArm7 (URDF) (thanks to @nickswalker)
- examples: Add uv script dependencies to all examples

### Changed

- Bump minimum Python version to 3.10
- CICD: Update `.gitattributes` for `pixi.lock`
- Description: UR10 (URDF) now warns that it is deprecated and will switch to the official model in v2 (thanks to @nickswalker)
- Description: UR3 (URDF) now warns that it is deprecated and will switch to the official model in v2 (thanks to @nickswalker)
- Description: UR5 (URDF) now warns that it is deprecated and will switch to the official model in v2 (thanks to @nickswalker)
- cache: Optimize pinned-revision cloning by initializing the repository locally, shallow-fetching the requested revision (`depth=1`), and checking it out (thanks to @nickswalker)

### Fixed

- CICD: Update Python version to 3.10 (thanks to @daipom)
- Description: Kinova Gen3 (URDF) now resolves from ros2_kortex xacro, instead of incorrect Jaco2 URDF (thanks to @nickswalker)

## [1.22.0] - 2025-12-05

### Added

- Description: Aero Hand Open (MJCF)
- Description: Aero Hand Open (URDF)
- Description: Franka FR3 v2 (MJCF)
- Description: ToddlerBot 2XC (MJCF)
- Description: ToddlerBot 2XM (MJCF)

### Changed

- Update repository commit of MuJoCo Menagerie

### Fixed

- Update repository of YAM description

## [1.21.0] - 2025-09-03

### Added

- Add "with hands" variant to the G1 MJCF description (thanks to @jonzamora)
- Description: TIAGo++ (MJCF) (thanks to @Danfoa)
- Description: ToddlerBot (URDF)
- Description: Unitree H1\_2 (MJCF) (thanks to @TonyZYT2000)
- Description: Unitree H1\_2 (URDF) (thanks to @TonyZYT2000)

### Changed

- Bump minimum Python version to 3.8
- CICD: Disable fail-fast when testing loaders

### Fixed

- Update commit and URDF path of YAM description

## [1.20.0] - 2025-07-15

### Added

- Description: MuJoCo Humanoid (MJCF) (thanks to @ManifoldFR)
- Description: RBY1 Mobile Manipulatior (URDF) (thanks to @uynitsuj)
- Description: YAM (MJCF) (thanks to @uynitsuj)
- Description: YAM (URDF) (thanks to @uynitsuj)

## [1.19.0] - 2025-07-03

### Added

- CLI: Add `pull` command to `robot_description` and cache it (thanks to @haixuantao)
- Description: BamBot (URDF)
- Description: Booster T1 (MJCF)
- Description: Booster T1 (URDF)
- Description: Fourier GR-1 (URDF)
- Description: SO ARM 101 (MJCF) (thanks to @haixuantao)
- Description: SO ARM 101 (URDF) (thanks to @haixuantao)
- Description: WL P311D (URDF)
- Description: WL P311E (URDF)

### Changed

- Rename `leap_hand_v1` to `leap_hand_v1_description`
- Rename `so_arm100` to `so_arm100_description`

## [1.18.0] - 2025-06-19

### Added

- Description: Dynamixel 2R (MJCF)
- Description: Fourier N1 (MJCF)
- Description: Fourier N1 (URDF)
- Description: RSK omnidirectional robot (MJCF)
- Description: YAM (MJCF) (thanks to @kevinzakka)

### Changed

- Update `piper_mj_description` to load `piper.xml` instead of `scene.xml` (thanks to @jonzamora)
- Allow passing `kwargs` to `yourdfpy.load_robot_description` (thanks to @sea-bass)

## [1.17.0] - 2025-05-08

### Added

- Description: Adam Lite (MJCF)
- Description: ARX L5 (MJCF) (thanks to @jonzamora)
- Description: Kinova Gen3 Lite (URDF)
- Description: Low-cost robot arm (MJCF)

### Changed

- Update `baxter_common` repository with a commit ID rather than a tag
- Update `talos-data` repository with a commit ID rather than a tag

## [1.16.0] - 2025-04-09

### Added

- Add tags attribute to Description class
- Description: Ability Hand (MJCF)
- Description: Ability Hand (URDF)
- Description: Apptronik Apollo (MJCF)
- Description: BXI Elf2 (MJCF)
- Description: BXI Elf2 (URDF)
- Example: Load all humanoid robot descriptions
- Example: Load all quadruped robot descriptions
- Example: Show any robot description in the Candlewick viewer
- Export `DESCRIPTIONS` dictionary from top-level module

### Changed

- CICD: Update checkout actions to v4
- Update MuJoCo Menagerie repository commit
- Update eDO description repository
- Update ergoCub description model to SN002 (thanks to @traversaro)
- Update ergocub-software repository to v0.7.7 (thanks to @traversaro)
- Update simple-humanoid-description repository commit (thanks to @drfenixion)

## [1.15.0] - 2025-03-06

### Added

- Description: AgileX PiPER (MJCF)
- Description: AgileX PiPER (URDF)
- Description: ANYmal D
- Description: Robot Soccer Kit
- Description: Robotiq 2F-85 (MJCF V4) (thanks to @peterdavidfagan)
- CLI: Add `show_in_meshcat` command
- CLI: Add `show_in_mujoco` command
- CLI: Add `show_in_pybullet` command

### Changed

- Enable command-line to run from `python -m robot_descriptions`
- CLI: Rename `show` command to `show_in_yourdfpy`

### Fixed

- minor: Use single backticks for inline command-line instructions

## [1.14.0] - 2025-01-07

### Added

- Description: SO-ARM100 (MJCF) (thanks to @JafarAbdi)
- Description: Berkeley Humanoid

### Fixed

- cache: Only call git checkout when it is not head of the working copy
- Example: simulated loaded robot description in PyBullet

## [1.13.0] - 2024-10-30

### Added

- Description: Left and right LEAP hand (MJCF) (thanks to @kevinzakka)
- Description: PAL Talos (MJCF) (thanks to @kevinzakka)
- Description: SO-ARM100
- Description: Unitree B2

### Changed

- Upkie: Update repository to v3.0.0

## [1.12.0] - 2024-08-08

### Added

- Description: LEAP Hand v1
- Description: Shadow DEX-EE (MJCF) (thanks to @kevinzakka)
- Description: Stretch 3 (MJCF) (thanks to @kevinzakka)
- Pinocchio: load MJCF robot descriptions (thanks to @lvjonok)

### Changed

- Update repository for `gen3_mj_description` to `mujoco_menagerie`

## [1.11.0] - 2024-06-27

### Added

- Description: KUKA iiwa 7 (URDF)
- Description: Unitree G1 (MJCF) (thanks to @kevinzakka)
- Description: Unitree G1 (URDF) (thanks to @lvjonok)
- Description: Boston Dynamics Spot (MJCF) (thanks to @kevinzakka)
- Description: Franka Robotics FR3 (MJCF) (thanks to @kevinzakka)
- Description: WidowX 250 6-DOF (MJCF) (thanks to @kevinzakka)

### Changed

- Bump minimum Python version to 3.9
- CICD: Pin NumPy version to <2 for PyBullet and yourdfpy
- CICD: Update ruff to 0.2.2
- Rename `iiwa_description` to `iiwa14_description`
- Rename `iiwa_mj_description` to `iiwa14_mj_description`
- Update repository for `iiwa14_description` to `drake_models`

## [1.10.0] - 2024-04-24

### Added

- Description: UFACTORY xArm7 (MJCF) (thanks to @kevinzakka)
- Variant keyword in the MuJoCo loader (thanks to @fabinsch)

### Changed

- Split Aliengo into MJCF and URDF descriptions (thanks to @Danfoa)
- Update Aliengo URDF to a more active repository (thanks to @Danfoa)

## [1.9.0] - 2024-03-27

### Added

- Citation file and BibTeX section in the readme
- Description: Allegro Hand V3 (MJCF) (thanks to @kevinzakka)
- Description: ALOHA 2 (MJCF) (thanks to @kevinzakka)
- Description: Bitcraze Crazyflie 2.0 (MJCF) (thanks to @kevinzakka)
- Description: KUKA iiwa 14 (MJCF) (thanks to @kevinzakka)
- Description: Robotics OP3 (MJCF) (thanks to @kevinzakka)
- Description: Saywer (MJCF) (thanks to @kevinzakka)
- Description: Stretch 2 (MJCF) (thanks to @kevinzakka)
- Description: ViperX 300 6DOF (MJCF) (thanks to @kevinzakka)

### Changed

- Go1: Switch repository to MuJoCo Menagerie
- Go2: Switch repository to MuJoCo Menagerie
- H1: Switch repository to MuJoCo Menagerie
- JVRC-1: Update repository to maintained one at jrl-umi3218
- Upkie: Update repository to v1.5.0

### Fixed

- Bug when cloning a non-pinned description after a commit-pinned one
- Package name resolution when pinning a description to a specific commit

## [1.8.1] - 2024-01-29

### Changed

- Update example-robot-data to version 4.0.9 (thanks to @htadashi)

## [1.8.0] - 2024-01-24

### Added

- Description: UNITREE Z1 (thanks to @lvjonok)
- Description: Skydio X2 (thanks to @lvjonok)

### Changed

- Bump yourdfpy minimum version to 0.0.56

### Fixed

- Path to UNITREE H1 (thanks to @lvjonok)
- Unit testing on UNITREE H1

## [1.7.0] - 2023-12-08

### Added

- Description: UNITREE Go2 (MJCF) (thanks to @lvjonok)
- Description: UNITREE Go2 (thanks to @lvjonok)
- Description: UNITREE H1 (MJCF) (thanks to @lvjonok)
- Description: UNITREE H1 (thanks to @lvjonok)
- Description: UR10e (MJCF)

## [1.6.0] - 2023-05-23

### Added

- Description: FANUC M-710iC
- Description: Gen3
- Description: TriFingerEdu

### Changed

- Update Stretch description to v1.0.0

## [1.5.0] - 2023-04-13

### Added

- Description: Rhea
- Description: Stretch
- Frame selector in URDF frame display example
- README: Conda installation instructions

### Changed

- Update Upkie description to v1.2.0

## [1.4.1] - 2023-02-28

### Added

- Description: Draco3 (thanks to @shbang91)
- Description: ergoCub

### Changed

- CI: switch to ruff

## [1.4.0] - 2023-02-08

### Added

- Ability to load a robot description at a specific commit
- Example: display all frames of a URDF description

### Fixed

- Recover from empty or invalid cache git repositories

## [1.3.1] - 2023-01-13

### Added

- Description: B1
- Description: Z1

### Changed

- A1: use original URDF from Unitree
- Updated `unitree_ros` repository

## [1.3.0] - 2022-12-16

### Changed

- iDynTree: loader now supports package directories.
- Update example-robot-data repository to v4.0.3

### Fixed

- CI: check code style

## [1.2.0] - 2022-12-07

### Added

- Loader: iDynTree

## [1.1.0] - 2022-11-29

### Added

- Description: Spryped
- Loader: RoboMeshCat

### Changed

- CI: run loader tests in separate jobs (avoids a memory limit)
- Command-line: only require yourdfpy for show command
- Pinocchio: bump minimum supported version to 2.6.10

### Fixed

- CI: remove exceptions for bugs that have been fixed upstream
- Examples: remove exception on Crazyflie 2.0 description as it has been fixed

## [1.0.0] - 2022-10-31

### Added

- Description: JAXON
- Description: Kinova Gen3
- Description: NEXTAGE
- Description: SigmaBan
- Unit tests for repository cloning

### Changed

- MuJoCo examples: try `mj_description` suffix rather than `description`
- Update Cassie URDF description to an MIT-licensed repository

### Fixed

- Shadow Hand MJCF: upstream fix to joint axes
- Update cached repository after a description was updated

## [0.6.0] - 2022-09-28

### Added

- CI: check that all URDF descriptions load in yourdfpy
- Example: load in yourdfpy
- Loader: yourdfpy

## [0.5.0] - 2022-09-19

### Added

- CI: check that all MJCF descriptions load in MuJoCo
- Description: BarrettHand
- Description: Eve R3
- Description: Robonaut 2
- Description: Valkyrie
- Loader: MuJoCo
- Unit tests to check that MuJoCo loads all MJCF descriptions successfully

### Changed

- Cassie: update to description from MuJoCo Menagerie
- Pinocchio loader: no root joint by default
- Update MuJoCo Menagerie repository to propagate fix

## [0.4.0] - 2022-09-14

### Added

- CI: check that all URDF descriptions load in PyBullet
- Description: Poppy Ergo Jr
- Description: Poppy Torso
- Loader: PyBullet
- Show description formats in `robot_descriptions list`
- Unit tests to check that Pinocchio loads all descriptions successfully
- Unit tests to check that PyBullet loads all descriptions successfully

### Changed

- A1: Split description again into URDF and MJCF again
- Command-line: refer to yourdfpy for animation
- eDO: update cache path to match package name
- Flatten cache directory structure
- Ginger: update cache path to match package name
- Go1: Split description again into URDF and MJCF again
- Match cache path with package name when it helps PyBullet
- Remove `MESHES_PATH` attribute

## [0.3.0] - 2022-09-12

### Added

- CI: check that URDF descriptions load in Pinocchio
- Description: ANYmal B MJCF
- Description: ANYmal C MJCF
- Description: Atlas v4
- Description: Fetch
- Description: Ginger
- Description: Go1
- Description: Laikago MJCF
- Description: Panda MJCF
- Description: Pepper
- Description: Robotiq 2F-85
- Description: Robotiq 2F-85 MJCF
- Description: Shadow Hand MJCF
- Description: UR5e MJCF
- Description: YuMi
- Loader: Pinocchio
- Unit test fixture for loaders

### Changed

- Merge MJCF and URDF descriptions for Aliengo
- Renamed former "Atlas" description to "Atlas DRC"
- Switch to a dual MJCF/URDF descriptions for A1

## [0.2.0] - 2022-09-07

### Added

- Description: Aliengo MJCF
- Description: Cassie MJCF
- Description: JVRC-1 MJCF
- Example: load in MuJoCo
- Example: load in Pinocchio
- Example: load in PyBullet
- Example: show in MeshCat
- Example: show in MuJoCo
- Example: show in PyBullet
- Example: show in yourdfpy
- New `REPOSITORY_PATH` member for each description
- Support MJCF descriptions

### Changed

- `PATH` becomes `PACKAGE_PATH`

### Fixed

- iCub description

## [0.1.1] - 2022-09-06

### Fixed

- Command line usage instructions
- Upload coverage results based on `USING_COVERAGE` setting

## [0.1.0] - 2022-09-05

This initial release includes 33 robot descriptions:

- A1
- Aliengo
- Allegro Hand
- ANYmal B
- ANYmal C
- Atlas
- Baxter
- Bolt
- Cassie
- Crazyflie 2.0
- Double Pendulum
- e.DO
- FingerEdu
- Gen2
- HyQ
- iCub
- iiwa 14
- JVRC-1
- Laikago
- Mini Cheetah
- Minitaur
- Panda
- PR2
- Reachy
- Romeo
- Simple Humanoid
- Solo
- TALOS
- TIAGo
- Upkie
- UR10
- UR3
- UR5

### Added

- Caching of git repositories
- Command line to show or animate robot descriptions
- Contributing instructions
- This changelog

[unreleased]: https://github.com/robot-descriptions/robot_descriptions.py/compare/v3.4.0...HEAD
[3.4.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v3.4.0
[3.3.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v3.3.0
[3.2.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v3.2.0
[3.1.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v3.1.0
[3.0.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v3.0.0
[2.0.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v2.0.0
[1.23.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.23.0
[1.22.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.22.0
[1.21.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.21.0
[1.20.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.20.0
[1.19.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.19.0
[1.18.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.18.0
[1.17.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.17.0
[1.16.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.16.0
[1.15.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.15.0
[1.14.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.14.0
[1.13.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.13.0
[1.12.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.12.0
[1.11.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.11.0
[1.10.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/1.10.0
[1.9.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.9.0
[1.8.1]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.8.1
[1.8.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.8.0
[1.7.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.7.0
[1.6.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.6.0
[1.5.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.5.0
[1.4.1]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.4.1
[1.4.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.4.0
[1.3.1]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.3.1
[1.3.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.3.0
[1.2.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.2.0
[1.1.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.1.0
[1.0.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v1.0.0
[0.6.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v0.6.0
[0.5.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v0.5.0
[0.4.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v0.4.0
[0.3.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v0.3.0
[0.2.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v0.2.0
[0.1.1]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v0.1.1
[0.1.0]: https://github.com/robot-descriptions/robot_descriptions.py/releases/tag/v0.1.0
