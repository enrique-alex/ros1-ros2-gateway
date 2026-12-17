<div align="center">

# ros1-ros2-gateway

**Embedded ROS 1 / ROS 2 Jazzy gateway for Raspberry Pi 4 (ARM64) with a real-time MATLAB R2026b digital twin (`NedTwin`).**

Supervise and command ROS 1 robots (including Niryo Ned / Ned 2 and generic manipulators) from MATLAB on Windows with zero `ros2genmsg`, deterministic Fast DDS Unicast networking, and pre-send safety verification.

[![Build Multi-Arch Bridge Images](https://github.com/enrique-alex/ros1-ros2-gateway/actions/workflows/build-rpi-arm64.yml/badge.svg)](https://github.com/enrique-alex/ros1-ros2-gateway/actions/workflows/build-rpi-arm64.yml)
![ROS 2 Jazzy](docs/img/badges/ros2_jazzy.svg)
![MATLAB R2026b](docs/img/badges/matlab_r2026b.svg)
![Raspberry Pi 4 ARM64](docs/img/badges/rpi4_arm64.svg)
![Status WIP](docs/img/badges/status_wip.svg)
[![License: MIT](docs/img/badges/license_mit.svg)](LICENSE)

</div>

> **Project status (Active Development / Hardware Verified on Raspberry Pi 4 & Niryo Ned 2):** The embedded Docker stack (`arm64` and `amd64`), CI image pipeline, robot-agnostic 4-DOF simulation stack on Raspberry Pi 4 ARM64, and the `NedTwin` MATLAB digital twin (`MOCK`, `LIVE`, and `REPLAY` modes, 27 `matlab.unittest` cases) are implemented. Live hardware commissioning on **Raspberry Pi 4 (8 GB, 16 GB microSD) + Niryo Ned 2** over a dedicated Ethernet switch is verified (`50.04 Hz` `/joint_states`, `2.16 ms` callback jitter, `0.00%` loss, `129.9 MiB` bridge RAM, `8.88 GiB` free SD, live trajectory execution, calibration, learning mode, Ethernet unplug failsafe & auto-recovery, and robot-agnostic 4-DOF bridge verification).

---

## Visual Overview (`NedTwin` Digital Twin)

<div align="center">
  <img src="docs/img/nedtwin_demo.gif" alt="NedTwin real-time digital twin demonstration" width="840" />
</div>

`NedTwin` hot-switches at runtime between three operating modes without restarting MATLAB:

| Mode | Purpose | Screenshot |
| --- | --- | --- |
| **`MOCK` (Local Simulator)** | Full local development without hardware: 44 Hz ROS 2 simulator (`mock_ned_local.m`), 3 superposed STL robots (real opaque, blue command ghost, animated orange preview), cached 3D workspace envelope, and `SafetyGate` validation. | ![NedTwin MOCK mode](docs/img/nedtwin_mode_mock.png) |
| **`LIVE` (RPi 4 Gateway)** | Real-time supervision and control over Fast DDS Unicast (`192.168.10.x/24`), 4-stage gateway synoptic, tracking diagnostics (RMS, peak error, 1 deg settling time, DDS period histogram), and automatic failsafe detection when the link drops. | ![NedTwin LIVE degraded mode](docs/img/nedtwin_mode_live.png) |
| **`REPLAY` (Offline Playback)** | Zero-DDS deterministic replay (`x0.25` to `x4.0`) of sessions recorded on the Windows host (`.mat` and `.csv`), 6 joint-limit gauges, sliding plots, and `.mp4`/`.gif` video export. | ![NedTwin REPLAY mode](docs/img/nedtwin_mode_replay.png) |

---

## Problem Solved and Core Design

Integrating legacy **ROS 1** robotic manipulators with modern **MATLAB R2026b (native ROS 2 Jazzy)** workstations typically hits four recurring bottlenecks: wire-protocol mismatches between ROS 2 distributions, unreliable multicast discovery on multi-NIC Windows hosts with corporate firewalls, brittle C++ custom message compilation (`ros2genmsg`) on Windows, and rapid wear or saturation of 16 GB Raspberry Pi microSD cards.

This repository addresses each constraint explicitly:

- **Strict ROS 2 Jazzy parity:** The gateway container builds ROS 2 Jazzy (`rmw_fastrtps_cpp`, Fast DDS 2.14.x) paired with ROS One (ROS 1 Noetic wire-compatible) on Ubuntu 24.04 ARM64, matching MATLAB R2026b natively.
- **Two-layer decoupled architecture (zero `ros2genmsg`):**
  - **Layer 1 (100% robot-agnostic):** C++ `ros1_bridge` (`parameter_bridge` with YAML whitelist in [`rpi_bridge/config/bridge_topics.yaml`](rpi_bridge/config/bridge_topics.yaml)) bridging standard interfaces (`sensor_msgs/JointState`, `tf2_msgs/TFMessage`, `trajectory_msgs/JointTrajectory`, `std_srvs/*`) plus a network watchdog (`network_watchdog.py`).
  - **Layer 2 (optional Niryo Ned facade, enabled via Docker profile `ned`):** Lightweight Python facade translating proprietary Niryo ROS 1 services and status messages into standard ROS 2 interfaces (`std_srvs/Trigger`, `std_srvs/SetBool`, JSON `std_msgs/String`). No custom ROS 2 message generation or C++ MEX compiler is required on Windows.
- **Deterministic Windows networking:** Fast DDS Unicast XML profiles ([`matlab_client/config/fastdds_windows.xml`](matlab_client/config/fastdds_windows.xml) and [`rpi_bridge/config/fastdds_rpi.xml`](rpi_bridge/config/fastdds_rpi.xml)) using `interfaceWhiteList` and `initialPeersList` to bypass WSL/VirtualBox virtual adapters and multicast drops.
- **16 GB microSD discipline for Raspberry Pi 4:** Headless Ubuntu Server 24.04 ARM64, zero on-device `colcon` builds (multi-stage images built natively on GitHub Actions `ubuntu-24.04-arm`), compressed RAM swap (`zram`, zero SD swapfile), capped Docker (`10m x 3`) and `journald` (`50M`) logs, and all session recordings stored exclusively on the Windows host.
- **Programmatic MATLAB digital twin (`NedTwin`):** 100% versionable `.m` codebase ([`matlab_client/+nedtwin/`](matlab_client/+nedtwin/), zero binary `.mlapp`), callback-driven circular buffer (zero blocking `receive()` in the UI), live-tunable 5-check pre-send **`SafetyGate`** (URDF limits, peak velocity, SRDF-filtered 3D self-collision, table-plane clearance, Yoshikawa manipulability), waypoint teaching via Learning Mode, and multi-robot support (`Niryo Ned 1`, `Niryo Ned 2`, `Universal UR5e`, or external URDFs).

### Three-Node Architecture

```text
+-----------------------------------+       Dedicated Ethernet (192.168.10.x/24)       +-----------------------------------------+        Ethernet / Robot LAN (ROS 1)         +------------------------------------+
|  Windows Workstation              | <==============================================> |  Raspberry Pi 4 (ARM64 Gateway)         | <=========================================> |  ROS 1 Robot (Niryo Ned / Generic) |
|  MATLAB R2026b + ROS Toolbox      |   ROS 2 Jazzy / Fast DDS 2.14.5 (UDPv4 Unicast)  |  Ubuntu Server 24.04 ARM64 (headless)   |   ROS 1 XMLRPC / TCPROS (ROS_MASTER_URI)    |  roscore + ros_control             |
|  NedTwin UI + SafetyGate          |   FASTRTPS_DEFAULT_PROFILES_FILE                 |  Docker (--net=host, /dev/shm)          |   /etc/hosts hostname resolution            |  /joint_states (50 Hz), /tf        |
|  Zero ros2genmsg (std interfaces) |   ROS_DOMAIN_ID=42                               |  - Layer 1: ros1_bridge (generic)       |                                             |  JointTrajectoryController         |
+-----------------------------------+                                                  |  - Layer 2: Niryo facade (optional)     |                                             +------------------------------------+
                                                                                       |  - Network watchdog & failsafe          |
                                                                                       +-----------------------------------------+
```

---

## Quick Start

### 1. Run `NedTwin` Locally (No Robot, No Raspberry Pi, No Docker)

**Prerequisites:** MATLAB R2026b with **ROS Toolbox** and **Robotics System Toolbox**.

```bash
git clone https://github.com/enrique-alex/ros1-ros2-gateway.git
cd ros1-ros2-gateway
```

From MATLAB (with the current working directory set to the cloned repository root):

```matlab
rootDir = pwd;
addpath(fullfile(rootDir, 'matlab_client'));
addpath(fullfile(rootDir, 'matlab_client', 'src'));
addpath(fullfile(rootDir, 'matlab_client', 'config'));

% Launch NedTwin in local MOCK mode (built-in 44 Hz ROS 2 simulator):
app = nedtwin.launch('Mode', 'mock', 'Model', 'ned2');

% Other modes (also switchable live from the top bar):
% app = nedtwin.launch('Mode', 'replay', 'Model', 'ned2');
% app = nedtwin.launch('Mode', 'live',   'Model', 'ned2', 'RpiIP', '192.168.10.2', 'LocalIP', '192.168.10.10');
```

Run the automated test suite (26 tests across 9 `matlab.unittest` suites) and the local performance benchmark:

```matlab
results = runtests(fullfile(pwd, 'matlab_client', 'tests'));
disp(table(results));

% Optional: measure local MOCK budgets (render time, RAM, display latency, UI blocking):
bench = benchmark_nedtwin_budgets('DurationSec', 10.0, 'Visible', true);
```

### 2. Run the Robot-Agnostic Docker Simulation Stack (Optional, No MATLAB Needed)

To test the Layer 1 `ros1_bridge` and watchdog with a simulated generic ROS 1 robot (zero Niryo code) on Linux or Windows Docker Desktop:

```bash
docker compose -f simulation_validation/docker-compose.sim.yml up
```

You can override the simulated robot joint layout without changing any container code (for example, a 4-DOF arm):

```bash
JOINT_NAMES=axis_1,axis_2,axis_3,axis_4 docker compose -f simulation_validation/docker-compose.sim.yml up
```

### 3. Deploy to Raspberry Pi 4 (Hardware Target)

1. Copy [`.env.example`](.env.example) to `.env` (ignored by Git) and fill in your actual Ethernet IPs (`RPI_IP`, `WINDOWS_ETH_IP`, `ROBOT_IP`, `ROBOT_HOSTNAME`, `ROS_MASTER_URI`, `ROS_IP`).
2. Transfer `rpi_bridge/` from Windows via OpenSSH and run the hardware pre-flight audit and provisioning scripts:

```powershell
Copy-Item .env.example .env
.\rpi_bridge\scripts\deploy_from_windows.ps1 -RpiHost 192.168.10.2 -RpiUser ubuntu
ssh ubuntu@192.168.10.2 "bash ~/ros1-ros2-gateway/rpi_bridge/scripts/audit_rpi.sh"
ssh ubuntu@192.168.10.2 "sudo bash ~/ros1-ros2-gateway/rpi_bridge/scripts/setup_rpi.sh"
```

3. Pull the pre-built ARM64 image on the Raspberry Pi 4, start the gateway, and run the health check:

```bash
cd ~/ros1-ros2-gateway
docker compose --env-file .env -f rpi_bridge/docker/docker-compose.yml pull

# Layer 1 generic mode (any standard ROS 1 robot):
docker compose --env-file .env -f rpi_bridge/docker/docker-compose.yml up -d

# Layer 1 + Layer 2 mode (Niryo Ned facade enabled):
docker compose --env-file .env -f rpi_bridge/docker/docker-compose.yml --profile ned up -d

bash rpi_bridge/scripts/healthcheck.sh
```

For full step-by-step commissioning instructions (home microSD flashing over smartphone hotspot, Windows USB-C Ethernet static IP and firewall rule, lab switch wiring, and 5-step validation checklist), see [`docs/08_guide_mise_en_service_tp.md`](docs/08_guide_mise_en_service_tp.md).

---

## Project Status and Roadmap

| Component | Status | Verification Scope |
| --- | --- | --- |
| Multi-stage Docker images (`linux/arm64` + `linux/amd64`) | **Implemented** | Native GitHub Actions CI ([`build-rpi-arm64.yml`](.github/workflows/build-rpi-arm64.yml)) pushing to GHCR |
| Layer 1 generic `ros1_bridge` + YAML whitelist + watchdog | **Verified on RPi 4 ARM64** | 4-DOF non-Niryo sim (`axis_1..axis_4`, `0` Niryo containers) via [`simulation_validation/docker-compose.sim.yml`](simulation_validation/docker-compose.sim.yml) + MATLAB live trajectory (`0.000 deg` error, [`20261217_140653_test08_generic_4dof_rpi4.csv`](benchmarks/20261217_140653_test08_generic_4dof_rpi4.csv)) |
| Layer 2 optional Niryo Ned facade (`std_srvs` / JSON) | **Hardware Tested on Ned 2** | Calibration & learning mode verified on Ned 2 via [`rpi_bridge/facade_nodes/niryo_ned/`](rpi_bridge/facade_nodes/niryo_ned/); `status_json` live subscription gated (`EnableNedStatus=false`) under R2026b |
| Raspberry Pi 4 16 GB provisioning and health scripts | **Verified on Hardware** | [`audit_rpi.sh`](rpi_bridge/scripts/audit_rpi.sh), [`setup_rpi.sh`](rpi_bridge/scripts/setup_rpi.sh), [`healthcheck.sh`](rpi_bridge/scripts/healthcheck.sh) verified live on RPi 4 (`8.88 GiB` free) |
| `NedTwin` MATLAB digital twin (`MOCK`, `LIVE`, `REPLAY`) | **Implemented & Tested Locally** | 27 `matlab.unittest` cases (`26/26` baseline + buffered scene export), `0` `checkcode` warnings across `.m` files |
| `SafetyGate` (live-tunable 5 checks) & Learning Mode UI | **Verified Locally & Hardware Tested** | Verified in `TestSafetyGate`, `TestSafetySettingsAndLearning`, `TestTrajectoryPlanner`, and live Ned 2 trajectories |
| Multi-robot genericity (`Ned 1`, `Ned 2`, `UR5e`, 4-DOF URDF) | **Verified Locally & on RPi 4 ARM64** | Verified in `TestNedTwinP0`, `TestGenericRobotP2`, and live RPi 4 ARM64 4-DOF run (`TEST-08`) |
| Local `MOCK` performance profiling | **Measured Locally** | Recorded in [`benchmarks/nedtwin_budgets_mock.csv`](benchmarks/nedtwin_budgets_mock.csv) and [`docs/07_jumeau_numerique.md`](docs/07_jumeau_numerique.md) |
| Physical Raspberry Pi 4 + Niryo Ned 2 Ethernet commissioning | **Verified on Hardware** | Verified on lab switch (`50.04 Hz`, `2.16 ms` callback jitter, `0.00%` loss, live trajectory & learning mode, `8.88 GiB` free SD) |
| Ethernet unplug failsafe & auto-recovery (`TEST-07`) | **Verified on Hardware** | Robot unplug (`1.512 s` MATLAB / `1.637 s` Watchdog `FAILSAFE`) & PC unplug (`1.529 s` MATLAB / `1.59 s` Watchdog `DEGRADED`) both auto-recovered without restart ([`20261217_141138_test07_robot_link_recovery.csv`](benchmarks/20261217_141138_test07_robot_link_recovery.csv), [`20261217_141317_test07_pc_link_recovery.csv`](benchmarks/20261217_141317_test07_pc_link_recovery.csv)) |
| Real-hardware Ethernet benchmarks (rate, jitter, RPi RAM/CPU) | **Measured on Hardware** | Archived in [`benchmarks/20261217_ethernet_ned2_rpi4_benchmark.csv`](benchmarks/20261217_ethernet_ned2_rpi4_benchmark.csv) and [`benchmarks/20261217_ethernet_ned2_rpi4_hardware_summary.csv`](benchmarks/20261217_ethernet_ned2_rpi4_hardware_summary.csv) (`16.08%` CPU, `129.9 MiB` RAM) |

---

## Repository Structure

| Path | Description |
| --- | --- |
| [`matlab_client/`](matlab_client/) | MATLAB R2026b client: `NedTwin` package (`+nedtwin/`), Fast DDS Unicast config, URDFs (`ned`, `ned2`, `generic_4dof_arm`), local 44 Hz mock simulator, legacy CLI facade, and 9 `matlab.unittest` suites |
| [`rpi_bridge/`](rpi_bridge/) | Raspberry Pi 4 gateway: multi-stage ARM64/AMD64 `Dockerfile`, `docker-compose.yml`, YAML topic whitelist, Fast DDS profile, network watchdog, optional Niryo Ned facade, and provisioning/deployment scripts |
| [`simulation_validation/`](simulation_validation/) | Offline Docker simulation bench (`docker-compose.sim.yml` + `mock_ros1_robot.py`) demonstrating robot-agnostic Layer 1 bridging with zero Niryo dependencies |
| [`benchmarks/`](benchmarks/) | Lightweight CSV benchmark results ([`nedtwin_budgets_mock.csv`](benchmarks/nedtwin_budgets_mock.csv)) and metrology target definitions ([`benchmarks/README.md`](benchmarks/README.md)) |
| [`.github/workflows/`](.github/workflows/) | Native `ubuntu-24.04-arm` and `ubuntu-24.04` GitHub Actions workflow ([`build-rpi-arm64.yml`](.github/workflows/build-rpi-arm64.yml)) |
| [`docs/`](docs/) | Detailed engineering specifications, architecture, commissioning guides, and visual captures |

### Technical Documentation (French)

The detailed engineering documentation in [`docs/`](docs/) is maintained in French:

- **Project objective & comprehension note:** [`docs/09_note_objectif_projet.md`](docs/09_note_objectif_projet.md)
- **Architecture and networking:** [`docs/03_architecture_reseau.md`](docs/03_architecture_reseau.md)
- **Raspberry Pi 4 (16 GB microSD) guide:** [`docs/05_guide_rpi4_16go.md`](docs/05_guide_rpi4_16go.md)
- **End-to-end lab commissioning guide:** [`docs/08_guide_mise_en_service_tp.md`](docs/08_guide_mise_en_service_tp.md)
- **`NedTwin` digital twin audit, design, and measured `MOCK` budgets:** [`docs/07_jumeau_numerique.md`](docs/07_jumeau_numerique.md)
- **Requirements and acceptance plan:** [`docs/02_cahier_des_charges.md`](docs/02_cahier_des_charges.md), [`docs/06_recette_et_soutenance.md`](docs/06_recette_et_soutenance.md)

<details>
<summary>Project management and initial audit records</summary>

- [`docs/00_audit_et_risques.md`](docs/00_audit_et_risques.md): Initial local environment audit and risk register
- [`docs/01_questions_responsable.md`](docs/01_questions_responsable.md): Lab hardware questions checklist
- [`docs/04_gantt_planning.md`](docs/04_gantt_planning.md): Agile milestones and task split

</details>

---

## Contributing, Authors, and License

- **Context:** Developed as a 4th-year robotics engineering project at **Polytech Lille** (`enrique-alex/ros1-ros2-gateway`).
- **Contributing:** Issues and pull requests are welcome, especially feedback on additional ROS 1 manipulators, Fast DDS Unicast profiles, or Raspberry Pi 4 runtime profiling. Please keep `.env` files, SSH keys, and large binary recordings (`.bag`, `.mcap`, `.dae`, `.mat` caches) out of Git.
- **License:** Distributed under the **MIT License**. See [`LICENSE`](LICENSE) for details.
