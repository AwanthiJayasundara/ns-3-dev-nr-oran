# Learning-Enabled O-RAN Automation for UAV Networks

> An ns-3, 5G-LENA, and ns-O-RAN research framework for terrestrial/non-terrestrial network (TN/NTN) handover, UAV-assisted coverage, and learning-enabled Near-RT RIC control.

- **Research area:** service continuity, UAV mobility, backhaul selection, and handover control
- **Network stack:** ns-3, 5G-LENA NR, and ns-O-RAN
- **Control:** Near-Real-Time RAN Intelligent Controller (Near-RT RIC) logic modules
- **License:** GNU General Public License v2.0 (GPL-2.0-only)
- **Author and maintainer:** Kasunika Awanthi Kumari Jayasundara Mudiyanselage (Awanthi Jayasundara), University College Dublin

## Contents

- [Overview](#overview)
- [Repository guide](#repository-guide)
- [Architecture](#architecture)
- [Main extensions](#main-extensions)
- [Learning methods and optimisation](#learning-methods-and-optimisation)
- [Requirements](#requirements)
- [Build](#build)
- [Run](#run)
- [ML workflow](#ml-workflow)
- [Evaluation metrics](#evaluation-metrics)
- [Project status](#project-status)
- [Future external-RIC and testbed integration](#future-external-ric-and-testbed-integration)
- [Citing](#citing)
- [License and third-party software](#license-and-third-party-software)

## Overview

This repository extends ns-3's NR and ns-O-RAN capabilities to study mobility and service continuity in UAV-assisted 5G/6G networks. It provides an end-to-end discrete-event simulation environment in which terrestrial gNBs, non-terrestrial nodes, UAV-mounted gNBs, and mobile user equipment interact with an O-RAN control loop.

The simulated Near-RT RIC collects radio, mobility, traffic, and cell-load measurements. Configurable logic modules use those measurements to select handover targets, coordinate commands, and support reactive or predictive UAV repositioning. The generated traces expose protocol behaviour, telemetry, and performance metrics needed for reproducible comparison with conventional handover strategies.

The framework supports research on:

- NR-to-NR handover using RSRP, hysteresis, timing, and cell-capacity constraints;
- terrestrial and non-terrestrial network integration with satellite backhaul;
- UAV and ground-user mobility;
- O-RAN E2 reporting, SQLite data storage, and conflict mitigation;
- secrecy-aware and sensing-assisted handover decisions;
- ML-based prediction of underserved-user hotspots; and
- sequential UAV control experiments with communication, sensing, and energy feedback.

Each workflow has its own observation inputs, decisions, and evaluation protocol. The supervised heatmap predictors, the UAV sensing reinforcement-learning experiment, and the companion PPO research described below are separate methods.

## Repository guide

| Location | Purpose |
| --- | --- |
| [`contrib/oran/model`](contrib/oran/model) | Simulated Near-RT RIC, E2-style reporting, data repositories, commands, and decision logic. |
| [`contrib/oran/examples`](contrib/oran/examples) | NR handover, UAV mobility, terrestrial/satellite backhaul, and learning examples. |
| [`contrib/oran/examples/run-uav-xhaul-autonomy-scenarios.sh`](contrib/oran/examples/run-uav-xhaul-autonomy-scenarios.sh) | Four-case terrestrial, UAV, and satellite comparison runner. |
| [`train_uav_trajectory_final.py`](train_uav_trajectory_final.py) | Supervised underserved-user heatmap training and ONNX export. |
| [`scratch/uav-isac-drl`](scratch/uav-isac-drl) | Sequential UAV Integrated Sensing and Communication (ISAC) experiment with Double DQN, an ns-3 interface, and evaluation tools. |
| [`src/nr`](src/nr) | Bundled NR/5G-LENA radio-network implementation. |
| [`contrib/oran/README.md`](contrib/oran/README.md) | O-RAN module documentation and optional C++ inference-library setup. |
| `results/` | Experiment outputs. Preserve each run's command, configuration, software revision, and random-run identifier. |

## Architecture

![O-RAN architecture](images/ORAN-Architecture.png)

The implemented closed loop is:

1. NR UEs and gNBs register as E2 nodes.
2. UEs report location, serving-cell information, RSRP/RSRQ, and application statistics.
3. gNBs report location and cell-load indicators derived from MAC scheduling callbacks.
4. The Near-RT RIC stores reports in an SQLite repository and periodically invokes a logic module.
5. The logic module selects a target and emits an NR-to-NR handover command.
6. A Conflict Mitigation Module (CMM) schedules the command for execution at the source gNB.

The E2 terminators and RIC interactions are in-process ns-3 models. This checkout does not expose an external E2AP/SCTP endpoint. The [external-RIC and testbed plan](#future-external-ric-and-testbed-integration) describes that later integration stage.

In the xHaul autonomy scenario, the switching logic also updates the simulated terrestrial/satellite backhaul path and UAV service availability. Handover target selection can then exclude a UAV whose backhaul cannot provide service.

## Main extensions

### NR support for ns-O-RAN

- NR UE cell-information and RSRP/RSRQ reporters;
- NR and LTE cell-load reports;
- NR gNB and UE E2 node terminators;
- NR-to-NR handover commands and trigger reports;
- NR Fractional Frequency Reuse (FFR) algorithm and service access points;
- CMM handover coordination and single-command-per-node control; and
- generic and SQLite-backed O-RAN data repositories.

Most O-RAN extensions are under [`contrib/oran`](contrib/oran). See the [module README](contrib/oran/README.md) for the lower-level model and API documentation.

### Load-aware handover

`OranLmNr2NrRsrpHandoverWithCellLoad` selects targets using:

- an RSRP improvement and configurable hysteresis margin;
- warm-up, command cooldown, and pending-handover timeout gates;
- a minimum acceptable target RSRP;
- an optional maximum number of UEs per cell; and
- next-best-cell fallback when the strongest candidate is full.

Setting `MaxUesPerCell` to `0` disables the capacity constraint. Pending handovers reserve target capacity so that several decisions in one RIC interval cannot overfill a cell.

### Predictive UAV repositioning

[`train_uav_trajectory_final.py`](train_uav_trajectory_final.py) converts UE trajectories and O-RAN events into time-ordered underserved-user heatmaps. It compares persistence, multilayer perceptron (MLP), convolutional neural network (CNN), and gated recurrent unit (GRU) predictors using chronological training, validation, and test partitions. Selected CNN or GRU models can be exported to ONNX and evaluated inside the simulation.

## Learning methods and optimisation

### Methods included in this repository

| Workflow | Method and purpose | Entry point |
| --- | --- | --- |
| Underserved-user heatmap prediction | Persistence baseline, Multilayer Perceptron (MLP), Convolutional Neural Network (CNN), and Gated Recurrent Unit (GRU). The learned models predict the next map from a history of maps. | [`train_uav_trajectory_final.py`](train_uav_trajectory_final.py) |
| Backhaul-mode imitation | Random Forest, gradient boosting, optional XGBoost, and MLP classifiers learn existing terrestrial/satellite/no-backhaul labels. | [`train-uav-switching-xapp-ai.py`](contrib/oran/examples/train-uav-switching-xapp-ai.py) and [ONNX export](contrib/oran/examples/export-uav-switching-xapp-ai-onnx.py) |
| Future handover prediction | Logistic regression, decision tree, and Random Forest form an offline benchmark for future handover labels. This benchmark does not replace the runtime handover controller. | [`train-uav-proactive-handover.py`](contrib/oran/examples/train-uav-proactive-handover.py) |
| Sequential UAV sensing and communication control | Double Deep Q-Network (Double DQN), with online/target MLPs and experience replay. A Gymnasium wrapper exchanges observations and actions with an ns-3 subprocess. | [`scratch/uav-isac-drl/README.md`](scratch/uav-isac-drl/README.md) |

The CNN and GRU heatmap models are supervised forecasters. Their prediction accuracy must be evaluated separately from the network performance obtained when their predictions drive UAV repositioning. The Double-DQN experiment has its own state, actions, reward, and validation protocol.

### Related TNSM PPO controller

**Integration status:** the companion mixed-service controller is developed in a separate Python network simulator. Its full integration into the ns-3/O-RAN scenarios in this checkout is a separate development step. The Double-DQN experiment above is the reinforcement-learning workflow included here.

The companion research objective is:

> Find a decision policy that achieves high average service utility over time.

The control problem considers UAV movement and donor requests alongside backhaul availability, handover interruptions, queueing, service requirements, and energy constraints. Service-demand weights are calculated from traffic activity and configured priorities; the learned policy parameters are the neural-network weights.

The components have different roles:

- **CNN and MLP encoders** learn features from spatial maps and numerical measurements.
- **Actor** proposes movement and donor requests.
- **Critic** estimates future cumulative reward.
- **Proximal Policy Optimisation (PPO)** uses recorded experience and critic estimates to form training losses. Backpropagation and the optimiser update the trainable network parameters.
- **Lyapunov guidance** derives a reward adjustment from a bounded transformation of the before-and-after queue-and-debt score. The Lyapunov formula calculates the score; it does not predict the future.
- **Connection guard** evaluates sampled simulator futures and compares predicted utility against quadratic queue-and-debt growth before accepting connection changes.

The high-average-utility statement is the research objective. The companion PPO implementation trains on a discounted composite reward with additional cost terms and Lyapunov guidance. These are distinct mathematical quantities. Adding the guidance does not by itself prove queue stability, packet-delay guarantees, or exact optimisation of the long-run objective. Integration and comparative evaluation must establish the resulting behaviour.

## Requirements

- Linux and Python 3 for the ns-3 build wrapper.
- CMake 3.20 or later, as declared by the build configuration.
- A compiler with the C++23 support required by this tree. The declared compiler gates are GCC 11, Clang 17, or AppleClang 15.
- SQLite development headers and library. The O-RAN module documentation specifies SQLite 3.7.17 or later.
- ONNX Runtime C++ headers and library for ONNX-enabled examples, including the current xHaul autonomy target.
- Python training dependencies for the chosen learning workflow. Heatmap training imports NumPy, pandas, Matplotlib, and PyTorch; ONNX export also needs the Python `onnx` package. The Double-DQN experiment supplies its own [requirements](scratch/uav-isac-drl/requirements.txt).

The checked-out [`VERSION`](VERSION) is `3-dev`. The [module dependency guide](contrib/oran/README.md#ml-support) documents ONNX Runtime 1.14.1 and LibTorch 2.2.2 setup through `LIBONNXPATH` and `LIBTORCHPATH`. Record the actual versions used for each experiment.

**Current build dependency:** `oran-nr-uav-xhaul-autonomy-example.cc` includes the ONNX Runtime C++ API unconditionally. Consequently, building that target or the complete enabled example set requires ONNX Runtime even when AI switching is disabled at runtime. Setting a runtime flag to zero does not remove the compile-time dependency. Basic non-ONNX targets can be built individually.

## Build

Clone the complete repository and configure it from the repository root:

```bash
git clone https://github.com/AwanthiJayasundara/ns-3-dev-nr-oran.git
cd ns-3-dev-nr-oran

./ns3 configure --build-profile=optimized --enable-logs --enable-examples --enable-tests
```

Start with one NR/O-RAN target:

```bash
./ns3 build oran-nr-tn-rsrp-handover-example
./ns3 run "oran-nr-tn-rsrp-handover-example"
```

After installing the dependencies required by the other examples, build the complete configured tree:

```bash
./ns3 build
```

The bundled O-RAN module already contains this project's extensions. Use its [dependency instructions](contrib/oran/README.md#ml-support) without replacing it with a fresh upstream clone. The Python `onnx` export package and the ONNX Runtime C++ inference library serve different parts of the workflow.

## Run

The main NR examples are grouped below. Run any target from the repository root with `./ns3 run`.

### RSRP and load-aware handover

```bash
./ns3 run "oran-nr-tn-rsrp-handover-example"
./ns3 run "oran-nr-ntn-rsrp-handover-example"
./ns3 run "oran-nr-uav-rsrp-handover-example"
./ns3 run "oran-nr-uav-load-aware-rsrp-handover-example"
```

### UAV and ground-user scenarios

```bash
./ns3 run "oran-nr-uav-ground-traffic-handover-example"
./ns3 run "oran-nr-uav-ground-qos-handover-example"
./ns3 run "oran-nr-uav-ground-fronthaul-handover-example"
./ns3 run "oran-nr-tn-ntn-load-aware-handover-example"
./ns3 run "oran-nr-tn-ntn-xr-handover-example"
./ns3 run "oran-nr-tn-ntn-uav-mobility-handover-example"
```

### xHaul-aware UAV autonomy comparison

The [scenario runner](contrib/oran/examples/run-uav-xhaul-autonomy-scenarios.sh) executes four 120-second cases with four terrestrial gNBs:

| Run label | Deployment mode | UEs | UAV gNBs | Conditions |
| --- | --- | --- | --- | --- |
| `clean` | `tn-only` | 20 monitored + 50 background | 0 | Healthy terrestrial reference. |
| `healthy-xhaul` | `tn-uav` | 50 monitored + 50 background | 3 | Additional aerial access with healthy donor backhaul. |
| `distance-loss-no-sat` | `tn-uav` | 50 monitored + 50 background | 3 | UAV mission movement and distance-dependent donor loss, without satellite fallback. |
| `distance-loss-sat` | `tn-uav-satellite` | 50 monitored + 50 background | 3 | The same distance-loss settings, with satellite fallback and the switching xApp. |

The two distance-loss cases provide the intended matched fallback comparison. The four cases as a whole have different populations and mission settings, so their differences cannot all be attributed to adding UAVs or satellite fallback.

Run the four cases from the repository root after setting up ONNX Runtime:

```bash
bash contrib/oran/examples/run-uav-xhaul-autonomy-scenarios.sh
```

Repeat them with explicit random-run identifiers:

```bash
SEEDS="1 2 3 4" \
  bash contrib/oran/examples/run-uav-xhaul-autonomy-scenarios.sh
```

The script maps `SEEDS` to ns-3's `RngRun`, not `RngSeed`, and appends the identifier to each run label. Preserve the common `RngRun` when comparing the two distance-loss cases.

The committed distance-loss configuration starts UAV movement at 5 seconds, uses 25 m/s movement and a donor path-loss exponent of 5.6, and includes channel variation. It does not use a forced donor-outage window or an imposed RSRP penalty. Its donor-health threshold is **−100 dBm**; the separate initial-attachment, handover, and underserved-user thresholds are **−110 dBm**. These values describe the script in this checkout. Set and record the intended values explicitly for a different study.

Outputs are written below `results/nr/tn-ntn/` unless `--output-parent-dir` changes the parent directory. Important files include:

| Output | Interpretation |
| --- | --- |
| `qos-vs-time.txt` | Time-varying delay, jitter, throughput, and packet delivery ratio when FlowMonitor is enabled. |
| `xhaul-autonomy-trace.csv` | Donor link quality, xHaul health, selected backhaul mode, and UAV autonomy state. |
| `tn-infrastructure-trace.csv` | Terrestrial infrastructure state and transmit power. |
| `handover-trace.tr`, `handover-failure-trace.tr` | Successful and failed handover events. |
| `ml-ho-dataset.csv`, `ns3-oran-lm.log` | Candidate/decision records and O-RAN logic-module logs. |

The TN-only case has no UAV donor links, so its xHaul trace contains only the header. `--quiet-timing=1` changes behaviour by disabling satellite monitoring and switching as well as logging; it is not an equivalent low-logging run. The reserved `--enable-hotspot-rf=1` path is not implemented. AI switching requires the switching xApp and a compatible exported model.

### TN/NTN, security, and satellite-backhaul scenarios

```bash
./ns3 run "oran-nr-tn-ntn-rsrp-handover-example"
./ns3 run "oran-nr-tn-ntn-hybrid-xr-example"
./ns3 run "oran-nr-tn-ntn-baseline-handover-example"
./ns3 run "oran-nr-tn-ntn-secrecy-handover-example"
./ns3 run "oran-nr-tn-ntn-secrecy-onnx-handover-example"
./ns3 run "oran-nr-uav-satellite-backhaul-example"
./ns3 run "oran-nr-tn-ntn-uav-satellite-handover-example"
./ns3 run "oran-nr-tn-uav-satellite-handover-example"
./ns3 run "oran-nr-hybrid-tn-ntn-uav-satellite-handover-example"
```

The predictive UAV example requires a generated ONNX model. Use the complete command in the [ML workflow](#ml-workflow).

### Detailed O-RAN logging

After building with `--enable-logs`, enable the scenario's O-RAN information log to record load snapshots, time-to-trigger waits, handover commands, and low-RSRP rejections:

```bash
./ns3 run "oran-nr-tn-ntn-uav-satellite-handover-example \
  --sim-time=40 --use-oran=1 --enable-oran-info-log=1 \
  --enable-decision-csv=1 --enable-position-trace=1 \
  --enable-handover-trace=1 --enable-handover-failure-trace=1"
```

Common outputs include position and RSRP traces, handover success/failure events, decision CSV files, FlowMonitor KPIs, `ns3-oran-lm.log`, and an SQLite report/command database. Exact output names depend on the selected example and command-line options.

## ML workflow

### Supervised heatmap training and ONNX inference

Generate UE position traces, `ml-ho-dataset.csv`, and `ns3-oran-lm.log` with the selected scenario first. Use a Python environment with the heatmap-training dependencies installed. Set `TRACE_DIR` to the directory of that run, then train and export in one invocation:

```bash
TRACE_DIR="results/nr/tn-ntn/YOUR_RUN_DIRECTORY"
MODEL_DIR="results/nr/tn-ntn/ml_uav_final"

python3 train_uav_trajectory_final.py \
  --ues1 "$TRACE_DIR/ues1-position-trace.tr" \
  --ues2 "$TRACE_DIR/ues2-position-trace.tr" \
  --ml-csv "$TRACE_DIR/ml-ho-dataset.csv" \
  --log "$TRACE_DIR/ns3-oran-lm.log" \
  --outdir "$MODEL_DIR" \
  --train-ratio 0.60 --val-ratio 0.15 \
  --lookback 4 --nx 24 --ny 12 \
  --east-min -3000 --east-max 3000 \
  --north-min -1500 --north-max 1500 \
  --event-time-tolerance 2.5 --rsrp-thresh -120 \
  --export-onnx --export-model cnn
```

Replace `YOUR_RUN_DIRECTORY` before running the command. The script evaluates persistence and trains MLP, CNN, and GRU predictors. `--export-model cnn` chooses which trained model to export; it does not restrict training to CNN. Export is part of the training invocation, so a later invocation with only export flags would train again using its supplied or default inputs.

The generated CNN model is `$MODEL_DIR/best_cnn_predictor.onnx`. A GRU export uses `--export-model gru` and produces `best_gru_predictor.onnx`. This checkout does not contain the previously advertised `docs/models/best_cnn_predictor.onnx` artifact.

Read the normalization and underserved-user threshold from the generated configuration before inference:

```bash
HEAT_NORM=$(python3 -c 'import json, sys; print(json.load(open(sys.argv[1]))["normalization_max_count"])' "$MODEL_DIR/predictor_config.json")
RSRP_THRESHOLD=$(python3 -c 'import json, sys; print(json.load(open(sys.argv[1]))["rsrp_thresh_dbm"])' "$MODEL_DIR/predictor_config.json")

./ns3 run "oran-nr-tn-ntn-uav-satellite-ml-load-handover-example \
  --sim-time=120 --enable-predictive-uav=1 \
  --uav-control-period=1 \
  --uav-predictor-onnx=$MODEL_DIR/best_cnn_predictor.onnx \
  --uav-heat-norm-max=$HEAT_NORM \
  --uav-underserved-rsrp-thresh=$RSRP_THRESHOLD \
  --db-file=oran-cnn-120.db --run-tag=cnn-120"
```

The command assumes training traces sampled once per second and sets `--uav-control-period=1` to match. For a dataset with another map interval, set this flag to that interval; the C++ example otherwise defaults to two seconds.

Keep the inference settings consistent with training: four input maps, a 24 × 12 grid, east coordinates −3000 to 3000 m, north coordinates −1500 to 1500 m, the geographic reference, observation interval, normalization, and RSRP threshold. The C++ example fixes several shape and geometry settings in its implementation rather than exposing every setting as a command-line option. Use distinct database files and run tags when comparing models.

**Model-selection scope:** the best epoch within each architecture is selected by validation loss. However, the script's automatic `selected_runtime_model` and `--export-model selected` rank architectures using test centroid error, with test RMSE as a fallback. The automatic selection therefore uses the test period. For a final evaluation, predeclare the exported architecture or select it with a separate validation procedure, then evaluate on unseen runs. If persistence wins automatic selection, it produces no neural-network ONNX model.

### UAV sensing and communication with Double DQN

The [UAV–ISAC experiment](scratch/uav-isac-drl/README.md) provides a separate sequential reinforcement-learning workflow with an ns-3 environment, a mock environment for software checks, checkpoint selection, and matched-seed evaluation.

Inside an activated Python virtual environment:

```bash
python3 -m pip install -r scratch/uav-isac-drl/requirements.txt
./ns3 build uav-isac-drl -j 4

python3 scratch/uav-isac-drl/random_policy_smoke.py \
  --episodes 1 --seed 1001 --simulation-time 40 \
  --output results/uav-isac-drl/random-smoke-001
```

This command checks interaction with ns-3 using a random policy. Follow the experiment README for actual Double-DQN training, validation-based checkpoint selection, and frozen-policy evaluation. Output episode directories are immutable, so choose a fresh output path for each campaign. Short checks and the preserved small pilot do not establish an improvement over the baseline policies.

## Evaluation metrics

Depending on the scenario, the framework records:

- throughput, end-to-end delay, jitter, packet delivery ratio, and packet loss ratio;
- RSRP/RSRQ, SINR, serving-cell association, and cell load;
- handover attempts, successes, failures, and ping-pong events;
- UE and UAV trajectories;
- satellite-backhaul state; and
- ML training history and predictor-comparison results.

NR simulations can be substantially slower than LTE simulations because the 3GPP channel model, fading, beamforming, bandwidth-part processing, OFDMA scheduling, mobility, and frequent tracing add computational cost. Use an optimized build and disable unneeded traces for large experiments.

## Project status

| Component | Status in this checkout |
| --- | --- |
| NR-compatible O-RAN reporting, repositories, commands, and RSRP/load-aware handover | Implemented in the simulator. |
| UAV mobility, terrestrial/satellite backhaul selection, and secrecy-aware scenarios | Scenario implementations are included; enabled behaviour depends on the selected target and flags. |
| Supervised CNN/MLP/GRU heatmap prediction | Training/export code and an inference example are included. Generate a compatible model before running prediction. |
| Backhaul imitation and proactive handover prediction | Training/benchmark scripts are included; classification accuracy and network KPI improvement are separate evaluation questions. |
| UAV–ISAC Double DQN | ns-3 environment, agent, training and evaluation tools are included. The subdirectory README documents the pilot's limits. |
| Mixed-service PPO with Lyapunov guidance | Companion Python controller work; full integration into these ns-3/O-RAN targets remains a separate step. |
| External Near-RT RIC and UCD NetsLab integration | Planned interface and validation work, described below. |

Report the exact commit, scenario, configuration, training/evaluation split, and matched random-run identifiers with any result. A software smoke check, a prediction benchmark, and a network-performance evaluation provide different kinds of evidence.

## Future external-RIC and testbed integration

The following is the planned integration and validation architecture. It does not describe a completed external-RIC deployment of this checkout.

### Relationship to an srsRAN Near-RT RIC testbed

This repository models the O-RAN control loop entirely inside ns-3. Its E2 terminators, reports, logic modules, commands, and SQLite repository are simulation abstractions; they do **not** currently provide a network-facing E2AP/SCTP endpoint or directly connect to an external Near-RT RIC.

The [srsRAN Near-RT RIC and xApp tutorial](https://docs.srsran.com/projects/project/en/latest/tutorials/source/near-rt-ric/source/index.html) is the reference workflow for a later real-time/testbed validation stage. That workflow uses an srsRAN gNB with an E2 agent, Open5GS, a UE, and either ORAN SC RIC or FlexRIC. It enables the E2SM-KPM service model for measurements and E2SM-RC for control.

Moving an algorithm from this simulator to that testbed therefore requires an adapter or xApp implementation with the following mapping:

| Research input/action | ns-3 implementation | Testbed equivalent or requirement |
|---|---|---|
| E2 node identity | ns-3 node/E2 terminator ID | PLMN, gNB/DU identity, and RAN function ID |
| UE identity | IMSI and RNTI in reports | Stable UE key plus the identifiers exposed by KPM/RC messages |
| Radio measurements | NR RSRP/RSRQ reporters | E2SM-KPM measurement records; confirm that the chosen gNB version exposes real rather than placeholder values |
| QoS measurements | FlowMonitor and application reports | KPM metrics such as downlink/uplink UE throughput, packet success/drop rate, and transmitted RLC SDU volume |
| Cell load | NR MAC scheduling callbacks | Scheduler/KPM metrics, normalized to a documented cell-load definition |
| Mobility | Exact simulated UE/UAV coordinates | Timestamped position source external to KPM, such as GNSS or a testbed telemetry feed |
| Handover decision | O-RAN logic module | xApp subscription, state store, and decision function |
| Handover command | `OranCommandNr2NrHandover` | Supported E2SM-RC control action; verify target-cell and UE-control capabilities in the selected srsRAN release |
| Validation evidence | SQLite, CSV traces, and ns-3 logs | RIC/xApp logs, gNB logs, KPM indications, E2AP packet capture, traffic results, and handover events |

At minimum, a cross-platform evaluation dataset should record a monotonic timestamp, run/scenario ID, E2 node and UE identifiers, serving and candidate cell IDs, RSRP/RSRQ/SINR where available, DL/UL throughput, packet loss/drop indicators, cell load, UE/UAV position, decision reason, command timestamp, handover result, and failure cause. Units, reporting interval, missing-value encoding, and clock source must be documented. This allows the same policy to be evaluated fairly in ns-3 and in a live or emulated RAN.

For the tutorial-style testbed, the external prerequisites are Ubuntu, srsRAN Project, srsUE, ZeroMQ, Open5GS, a supported Near-RT RIC, and Wireshark for E2AP inspection. The gNB must be configured with its DU E2 agent and the required KPM/RC service models enabled, along with RLC and scheduler metric reporting. Start the components in dependency order: 5G Core, Near-RT RIC, gNB, UE, user traffic, and finally the xApp. These packages are **not** dependencies of the ns-3 simulations in this repository.

Interoperability work should pin the exact srsRAN, RIC, service-model, and E2AP versions. The referenced tutorial describes E2AP/E2SM/KPM/RC revision 3 and notes implementation limitations; compatibility must be rechecked against the versions used in each experiment.

### Target UCD NetsLab implementation

The ultimate research target is to transfer the handover policy developed in ns-3 into a UAV handover-optimisation xApp and validate it on the [UCD NetsLab 6G AI-RAN Security Test Network](https://netslab.ucd-cs.ie/testbed/). NetsLab is based on **OpenAirInterface (OAI)** rather than srsRAN, so the OAI E2 agent and its supported service-model versions must be used for the final integration. The srsRAN tutorial above remains a useful operational reference for E2 setup, subscriptions, metrics, packet capture, and component startup order.

#### Target end-to-end architecture

```mermaid
flowchart TB
  subgraph OFF[Offline development and reproducible training]
    NS3[ns-3 + 5G-LENA + ns-O-RAN\nTN/NTN and UAV scenarios]
    DATA[(Simulation traces\nradio + QoS + load + mobility + HO)]
    TRAIN[Policy design and ML training\nbaselines + forecasts + learned control]
    ART[Versioned policy/model artifact\nfeatures + units + thresholds + checksum]
    NS3 --> DATA --> TRAIN --> ART
  end

  subgraph RIC[Near-RT RIC and edge-computing domain]
    E2T[E2 termination]
    XAPP[UAV handover-optimisation xApp\nstate + inference + safety gates]
    STORE[(Time-series experiment store\nKPM + decisions + outcomes)]
    E2T -->|KPM indications| XAPP
    XAPP -->|decision and confidence| STORE
    E2T -->|indications| STORE
    XAPP -->|RC control request| E2T
  end

  subgraph RAN[UCD NetsLab OAI 5G/O-RAN domain]
    CORE[CN5G]
    CU[O-CU / E2 node]
    DU1[Serving O-DU]
    DU2[Target O-DU]
    RU1[Serving O-RU]
    RU2[Target O-RU]
    UE[5G UE / modem\non ground or UAV]
    CORE <-->|N2 / N3| CU
    CU <-->|F1| DU1
    CU <-->|F1| DU2
    DU1 <-->|Open Fronthaul| RU1
    DU2 <-->|Open Fronthaul| RU2
    RU1 <-->|NR radio| UE
    RU2 <-.->|candidate-cell measurements| UE
  end

  subgraph UAV[UAV telemetry and flight-safety domain]
    DRONE[UVify IFO-S UAV\nGNSS + battery + mission state]
    GW[Telemetry gateway\nROS 2 / MAVLink / approved API]
    SAFETY[Flight controller and safety supervisor\ngeofence + battery reserve + manual override]
    DRONE --> GW --> SAFETY --> DRONE
  end

  ART -.->|deploy after validation| XAPP
  CU <-->|E2AP over SCTP\nKPM reports / RC control| E2T
  UE -->|traffic and measurements| CU
  GW -->|timestamped position, velocity, battery| XAPP
  XAPP -.->|optional reposition request| SAFETY
```

The solid E2 control path is for RAN handover decisions. A request to physically reposition a UAV is a different control problem and must pass through an approved flight controller and safety supervisor; it should not be treated as an ordinary E2 handover command.

#### xApp decision loop

For each UE and decision interval, the target xApp should:

1. subscribe to the KPM measurements available from the OAI E2 nodes;
2. join KPM data with UE/UAV telemetry using synchronized timestamps and stable identifiers;
3. maintain a short history window for mobility and trend prediction;
4. filter candidate cells by availability, minimum radio quality, capacity, security policy, and UAV-energy constraints;
5. score the remaining candidates using the selected baseline or learned policy;
6. apply hysteresis, time-to-trigger, confidence, cooldown, and ping-pong protection;
7. issue a supported E2SM-RC handover/control request, or fall back to a documented non-E2 test API if the selected OAI release lacks that action;
8. correlate the request with RRC/E2 outcomes and record success, failure cause, interruption time, and post-handover QoS; and
9. enter a safe fallback mode if measurements are stale, the model fails, identifiers cannot be resolved, or control acknowledgement times out.

The first testbed version should be deterministic and explainable: reproduce the RSRP-plus-hysteresis baseline, then add cell load, and only then deploy the selected learned policy. This staged approach gives each later result a defensible baseline.

#### Resources already described by UCD NetsLab

The public NetLab page identifies the following resources:

| Resource | Intended role in this research |
|---|---|
| OAI CN5G | Registration, sessions, mobility anchoring, and user-plane connectivity |
| O-CU and O-DUs | Multi-cell RAN processing and potential E2-node placement |
| Benetel indoor/outdoor O-RUs | At least two radio cells are required for a handover experiment |
| Dell edge servers, including a Precision 7920 | Near-RT RIC, xApp, data collection, inference, and experiment orchestration |
| Two NI Ettus B200 USRPs and one NI Ettus X410 SDR | Controlled radio experiments, emulation, or additional RF endpoints, subject to the selected topology |
| Two Quectel RM500 5G modems and 5G dongles | Mobile UE endpoints for repeatable handover and traffic tests |
| Two UVify IFO-S drones | UAV mobility and telemetry experiments, subject to flight and payload approval |
| Nvidia Jetson AGX Orin and Raspberry Pi 4 devices | Onboard/edge telemetry gateway or optional distributed inference |
| 3.8–4.2 GHz ComReg test licence | Licensed over-the-air experimentation under the testbed's approved conditions |

These resources are reported by the testbed website; their availability, exact models, firmware, supported bands, and booking conditions must be confirmed before an experiment.

#### Resources and access that still need confirmation

Before claiming an end-to-end xApp-controlled handover demonstration, confirm or provision:

- two simultaneously operational and overlapping NR cells with safe, calibrated RF coverage;
- an OAI release with a working E2 agent and compatible E2AP, E2SM-KPM, and E2SM-RC versions;
- the exact RC control style/action required to identify a UE and target cell;
- a Near-RT RIC distribution compatible with that OAI build, plus xApp SDK and deployment access;
- KPM metric availability and granularity for RSRP/RSRQ/SINR, throughput, packet loss, PRB or cell utilisation, and per-UE measurements;
- access to RRC handover events and failure causes for ground-truth labelling;
- synchronized clocks across RIC, CU/DU, UE traffic generator, telemetry gateway, and data collector (NTP for initial work; PTP where tighter timing is required);
- routable management, E2/SCTP, F1, fronthaul, core, telemetry, and user-plane networks with documented IP addresses and firewall rules;
- UE provisioning, SIM credentials, traffic-generation hosts, and repeatable UE mobility or channel-control procedures;
- UAV payload, power, communications, GNSS, telemetry API, geofence, manual override, battery-reserve policy, and institutional flight approval;
- secure model and xApp deployment, authentication/authorization, secrets management, audit logs, and an emergency stop/rollback procedure; and
- experiment booking, spectrum/licence conditions, privacy review, risk assessment, and data-management approval.

#### Minimum experiment record

Every run should preserve enough information to reproduce both the radio conditions and the xApp decision:

- experiment ID, scenario, software commit/container digest, model checksum, configuration, random seed, and start time;
- synchronized monotonic and wall-clock timestamps;
- E2 node, cell, UE, RNTI, and anonymized subscriber identifiers with an explicit identity-mapping lifetime;
- serving/candidate measurements with metric name, value, unit, source layer, aggregation window, and missing-data flag;
- throughput, latency, jitter, packet loss, cell/PRB load, UE/UAV position and velocity, UAV battery, and mission state;
- complete candidate set, normalized feature vector, constraints, model output, confidence, chosen action, and human-readable decision reason;
- E2 subscription/control transaction identifiers and request, acknowledgement, execution, and timeout timestamps;
- RRC handover start/end, source and target cells, success/failure cause, interruption time, ping-pong label, and post-handover QoS; and
- safety interventions, stale-data events, xApp/RIC restarts, packet captures, and relevant CU/DU/core/UE logs.

Personally identifying subscriber data should not be stored unless it is necessary and approved. Use pseudonymous experiment identifiers and document retention and access controls.

#### Validation sequence

1. **Software-in-the-loop:** validate all policies in ns-3 using fixed seeds and identical scenarios.
2. **RIC integration without radio control:** connect an xApp to emulated or replayed KPM data and verify subscriptions, timing, state, and logs.
3. **Passive testbed observation:** receive live KPM data from OAI without issuing control actions.
4. **Closed-loop static UE test:** enable handover control between two cells under attenuated or otherwise controlled RF conditions.
5. **Ground mobility test:** repeat with a modem moved through a documented path before introducing a drone.
6. **Tethered/contained UAV test:** validate telemetry, timing, payload, radio behaviour, and safety fallback.
7. **Approved free-flight experiment:** evaluate the xApp with geofencing, manual override, staged traffic load, and predefined abort criteria.
8. **Comparative evaluation:** compare conventional handover, RSRP/hysteresis xApp, load-aware xApp, and the final learned xApp using the same scenarios and statistical reporting.

## Citing

If this repository supports your research, please cite it as software:

```bibtex
@software{jayasundara2026oran_uav,
  author  = {Jayasundara Mudiyanselage, Kasunika Awanthi Kumari},
  title   = {Learning-Enabled O-RAN Automation for UAV Networks: an ns-3 NR/ORAN Simulation Framework},
  year    = {2026},
  url     = {https://github.com/AwanthiJayasundara/ns-3-dev-nr-oran},
  note    = {Research software, University College Dublin}
}
```

Please also cite the relevant ns-3, 5G-LENA, ns-O-RAN, and other upstream publications when using their models. Replace or supplement the software citation above with the associated peer-reviewed publication once available.

## License and third-party software

This repository is distributed under the **GNU General Public License v2.0 only (GPL-2.0-only)**. See [`LICENSE`](LICENSE) for the full terms.

The repository incorporates and extends upstream ns-3, 5G-LENA, and ns-O-RAN software. Third-party components retain their own copyright notices and license terms; consult [`LICENSES`](LICENSES) and component-level license files, including the ONNX Runtime license where applicable. The license does not imply endorsement by upstream projects or institutions.

## Author and acknowledgement

The UAV/O-RAN research extensions are developed and maintained by **K. A. K. Jayasundara Mudiyanselage (Awanthi Jayasundara)**, School of Electrical and Electronic Engineering, University College Dublin, under the supervision of **Dr. Pasika Ranaweera** and co-supervision of **Dr. Nima Afraz**.

This work builds on the contributions of the ns-3, 5G-LENA, and ns-O-RAN communities. See [`AUTHORS`](AUTHORS) and the repository history for upstream and individual contributions.

## Contributing

Contributions and reproducible bug reports are welcome. Before submitting a change, build the affected targets, run relevant tests, and avoid committing generated databases, traces, model checkpoints, or result directories. General contribution guidance is available in [`CONTRIBUTING.md`](CONTRIBUTING.md).

