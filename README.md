# AI Anomaly Detection

Last updated: 11/20/2026

Anomaly Detection for a ROS2 system. Integrates with LiteLLM (https://docs.litellm.ai/docs/) or a local Ollama model for determinations.

1. Subscribes to `config.yaml:raw_input_topic` containing `AnomalyMsg` types.
2. Blocks duplicate messages with `config.yaml:duplicate_message_min_period_sec`, and converts `AnomalyMsg` records into a compact string format for the LLM.
3. Periodic/on-demand LLM trigger (`config.yaml:trigger_scripts` via ROS node publishing to `config.yaml:trigger_input_topic`).
4. LLM call using `llm_client.py`; a JSON artifact capturing the cached input data and model response is saved to `config.yaml:api_artifact_output_dir` on each invocation.
5. LLM response standardization into a `Decision` type using `response_handler.py`.
6. Decision evaluation and alert publishing to `config.yaml:alert_topic`.
7. `.mcap` bag recording of run context monitoring `config.yaml:raw_input_topic` via the Bag Recording UI (`bag_recorder_ui_node`) or separate terminal.

Detailed instructions live in the [`docs/`](docs/) folder:

*It is recommended that this system runs in a Docker container that shares a network with (or contains) the source of ROS2 topics publishing system data. See (https://github.com/JACart2/docker_files/blob/main/services/anomaly_detection/Dockerfile)*

* ROS2 Jazzy installed and sourced
* `requirements.txt` installed . See (https://github.com/JACart2/docker_files/blob/main/services/anomaly_detection/requirements.txt)
* `.env` file in `anomaly_detection/anomaly_detection/` or exported environment variables containing API keys for cloud models
* Python (`>= 3.12` recommended, older versions may cause bugs)

Follow these steps below for Ollama configuration on the host machine to support local model integration (assuming Linux OS):

1. `curl -fsSL https://ollama.com/install.sh | sh`
2. `ollama pull my_model`

*Ensure that the downloaded model name matches `llm.model` in `config.yaml`. At startup, the detector checks the configured `llm.ollama_host`, any endpoints in `llm.ollama_hosts`, `OLLAMA_HOST`, and common local ports (`11434`, `21434`) to automatically reuse a reachable instance that already has the configured model installed.*

## Project Structure

### ./anomaly_msg
The declaration of the custom message type that the anomaly detection system expects. Any data source that provides context to the anomaly detection service should send information using this message type to the topic specified in `config.yaml:raw_input_topic`.

### ./tester
Provides utility nodes such as: `fake_camera_data` and `lidar_test_node`. Both publish fake data and may be used to test dataflow in the system without external node access. Run with `ros2 run tester <NODE>`.

### ./system_evaluation/scripts
See the [Annotation User Guide](system_evaluation/ANNOTATION_USER_GUIDE.md) for the complete labeling and annotation export workflow. Standalone utility scripts that operate outside the ROS2 graph (not built/installed as part of any package).

`extract_anomaly_bag.py` reads a recorded `.mcap` bag of `AnomalyMsg` records and writes a self-contained report: `messages.json`, `messages.csv`, `summary.json`, extracted images under `images/`, and a searchable/filterable `index.html`. The HTML report also supports bag metadata, per-message labels, time-range labels, browser autosave, and JSON annotation import/export. It works locally without a server. Run with:
```bash
python3 system_evaluation/scripts/extract_anomaly_bag.py path/to/bag.mcap [-o output_dir]

```

The export button downloads `<bag-stem>.annotations.json`. Keep that sidecar beside the source bag (or in another persistent dataset directory), not in the generated report directory. For example:

```text
system_evaluation/bags/driver_missing_001/
|-- driver_missing_001.mcap
|-- driver_missing_001.annotations.json
`-- report/
    |-- index.html
    |-- messages.json
    |-- messages.csv
    |-- summary.json
    `-- images/

```

The extractor recreates its output directory. As a safety measure, it refuses to do so if it finds an `*.annotations.json` file there. The original MCAP is always read-only. In-progress edits are keyed to the report path and bag name in browser `localStorage`; JSON export remains the canonical dataset artifact.

Annotation files use `schema_version: 1`. Nanosecond timestamps are the primary message identity, with topic and node name disambiguating them and message index retained as useful provenance. The formal format is documented by [`system_evaluation/schemas/anomaly_annotations.schema.json`](system_evaluation/schemas/anomaly_annotations.schema.json).

### ./anomaly_detection

The ROS2 node declaration for the anomaly detection system:

* `anomaly_detection_node.py` contains the manager that drives the system.


* `bag_recorder_ui_node.py` serves a web UI on port `5000` for starting, pausing, resuming, and stopping MCAP bag recordings.


* `aad_dashboard_bridge.py` serves the detector dashboard bridge on port `5001`.


* `config.yaml` contains system configuration such as API call frequency, cache size, LLM specs (`provider`, `model`, `local`, `ollama_host`, `ollama_hosts`, `system_prompt`), trigger script specification & trigger topic, input/output topics, duplicate message blocking, logging frequency, and artifact output path & size.


* `llm_client.py` integrates with cloud LLMs via LiteLLM (using provider profiles or environment variables) or locally hosted models through Ollama.


* `response_handler.py` standardizes API responses into a `Decision` type.



### ./anomaly_detection/anomaly_detection/triggers

Each trigger script runs as its own ROS node and publishes to the `config.yaml:trigger_input_topic` topic. Adding a new trigger script requires:

**Required:**

* `trigger_scripts/<SCRIPT_NAME>/<SCRIPT_NAME>.py` — the ROS node


* `trigger_scripts/<SCRIPT_NAME>/install.sh`


* `config.yaml['trigger_scripts']` entry: `['<SCRIPT1_NAME>', '<SCRIPT2_NAME>']`



**Optional:**

* `trigger_scripts/<SCRIPT_NAME>/requirements.txt`



## Docker Launch Script (`docker_files`)

When running via the `docker_files` repository, use `./dev-run-anomaly-detection.sh` to build/recreate the `anomaly_detection` container, configure cart dashboard registration, open Chrome to the active web interface, attach VS Code, and drop into an interactive container shell:

```bash
./dev-run-anomaly-detection.sh [cart_name] [ros_domain_id]

```

**Execution Modes (`ANOMALY_MODE`):**

* `ANOMALY_MODE=launch` *(default)*: Builds and sources `/root/dev_ws`, runs `ros2 launch anomaly_detection anomaly_detection.launch.py`, and opens the detector dashboard at `http://localhost:5001`.


* `ANOMALY_MODE=bag_ui` *(or `recorder`)*: Builds and sources `/root/dev_ws`, runs `ros2 run anomaly_detection bag_recorder_ui_node`, and opens the Bag Recorder UI at `http://localhost:5000`.


* `ANOMALY_MODE=node`: Builds and sources `/root/dev_ws` and runs `ros2 run anomaly_detection anomaly_detection_node`.



**Common Environment Overrides:**

* `ANOMALY_AUTOSTART=false`: Starts the container without automatically launching a ROS command so you can run nodes manually inside the attached terminal.


* `RECORDER_PORT=5000`: Port opened in the browser when running in `bag_ui` mode.


* `BAG_RECORD_TOPICS="/ai_anomaly_logging"`: Whitespace-separated list of topics (or `--all` / `-a`) passed to `bag_recorder_ui_node`.


* `CART_NAME` / `ROS_DOMAIN_ID` / `SERVER_IP` / `API_PORT` / `DASHBOARD_SCHEME`: Configure cart identity, ROS domain isolation, and dashboard registration.



## Bag Recording UI

After rebuilding and sourcing the workspace (or launching with `ANOMALY_MODE=bag_ui ./dev-run-anomaly-detection.sh`), start the recorder manually with:

```bash
ros2 run anomaly_detection bag_recorder_ui_node

```

Open `http://localhost:5000` to start, pause, resume, or stop recordings. The UI writes MCAP bags under `/root/dev_ws/bags` and records `/ai_anomaly_logging` by default. Set `BAG_RECORD_TOPICS` to a whitespace-separated topic list or `--all` to change the selection. Stop a recording before extracting it for annotation. Set the evaluator's `runner.bags` to the resulting bag directory or its parent.

The separate detector dashboard (`ros2 run anomaly_detection aad_dashboard_bridge`) uses `http://localhost:5001`, so both interfaces can run together.

The Dockerfile downloads a default Ollama model. Check the model, endpoint, and
artifact output directory in
[`config.yaml`](anomaly_detection/anomaly_detection/config.yaml).
See the [usage guide](docs/usage.md#configure-inference) to download and select a
different model or configure a cloud provider.

Use the [Offline Evaluator Instruction Manual](system_evaluation/OFFLINE_EVALUATOR_MANUAL.md) for environment setup, recording annotations, experiment configuration, CLI options, report interpretation, and troubleshooting.

From the ROS workspace root (normally `/root/dev_ws`), validate the configured bags and experiments before running:

```bash
python3 src/anomaly_detection/system_evaluation/scripts/run_offline_evaluation.py \
  --config src/anomaly_detection/system_evaluation/offline_evaluation.yaml \
  --dry-run

```

Remove `--dry-run` to replay the bags and call the configured models. Dry runs still require ROS and MCAP support to read bag metadata. Edit [`offline_evaluation.yaml`](system_evaluation/offline_evaluation.yaml) to select recordings, labeled or unlabeled evaluation, trials, and experiment overrides. Human-labeled mode uses adjacent `<bag-stem>.annotations.json` sidecars exported from the annotation report described above.

Results are written as timestamped Markdown and JSON reports under the configured output directory (by default `system_evaluation/results/`). Check individual run statuses and errors before comparing scores; unlabeled agreement is not ground-truth accuracy.

## Artifact Generation

Each time the LLM is invoked, a JSON artifact is written to `config.yaml:api_artifact_output_dir` capturing a snapshot of the system state.

Each artifact includes:

* **Artifact ID** — unique traceable identifier


* **Cached Data** — the log messages collected before the LLM call


* **API Response** — the structured decision returned by the LLM (anomaly flag, severity, action, summary)



## System Diagrams

### Architecture Diagram
![Architecture Diagram](docs/architecture_diagram.jpeg)
### Dataflow Diagram
![Dataflow Diagram](docs/dataflow_diagram.jpeg)
## Usage

Start the anomaly detection node directly (or use `ANOMALY_MODE=launch ./dev-run-anomaly-detection.sh` from `docker_files` to run the full launchfile and dashboard):

```bash
ros2 run anomaly_detection anomaly_detection_node

```

For local inference, install Ollama and the configured model. For cloud inference, select a provider profile and model in the AAD/evaluation YAML:

```yaml
llm:
  provider: anthropic
  model: claude-sonnet-4-5-20250929
  local: false

```

Offline evaluation reads endpoint and authentication setup from the separate `runner.provider_config` file. `system_evaluation/llm_providers.yaml` contains ready-to-use OpenAI and Anthropic profiles. Profiles reference environment variable names rather than containing secrets:

```yaml
providers:
  anthropic:
    litellm_provider: anthropic
    api_key_env: ANTHROPIC_API_KEY

```

The [usage guide](docs/usage.md#bag-recording-ui) explains the bag recorder UI
and detector dashboard. For replay and labeling, start with the
[evaluation guide](docs/evaluation.md), which links to the detailed evaluator
and annotation manuals.

```bash
export ANTHROPIC_API_KEY='...'
python3 system_evaluation/scripts/run_offline_evaluation.py \
  --config system_evaluation/offline_evaluation.yaml

```

Use `--provider-config PATH` to select a different profile file. Direct node runs may instead set `AAD_LLM_PROVIDERS_PATH` or `llm.provider_config`.

- [Architecture diagram](docs/architecture_diagram.jpeg)
- [Dataflow diagram](docs/dataflow_diagram.jpeg)

## Attributions

Created by John Rosario Cruz (gr8jj28@gmail.com), Allie O'Keeffe, & Christopher Michael Hubbard.

Updated by Jake Dinh
