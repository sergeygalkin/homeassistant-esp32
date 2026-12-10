# AGENTS.md

Guidance for AI coding agents working in this repository.

## Repository purpose

Custom firmware for ESP32-based devices in a Home Assistant ecosystem (Thread/Matter
CO2 sensor, OpenThread border-router boards, Zigbee CO2/TVOC sensors). Personal
project by Sergey Galkin, MIT licensed (see `LICENSE`).

There is no root README, no CI, no test suite, and no package manager at the top
level. Each project directory is self-contained with its own build system.

## Layout

| Path | What it is | Toolchain |
|---|---|---|
| `Threads_CO2_sensor/` | Thread-enabled CO2 sensor firmware (ESP32-C5) | ESP-IDF (CMake + ninja) |
| `OpenThread_Board_Router/` | OpenThread RCP firmware for router boards, WS2812 status LED + reset button (ESP32-C5) | ESP-IDF (CMake + ninja) |
| `Zigbee_CO2_sensor/` | Zigbee CO2 sensor (ESP32-H2); README documents device settings | Arduino (`esp32` core) |
| `Zigbee_CO2_sensor_screen/`, `Zigbee_TVOC_sensor/` | Single-file Arduino sketches | Arduino |
| `.ansible/` | Placeholder for infrastructure automation (currently empty roles/collections) | Ansible |

## Building

### ESP-IDF projects (`Threads_CO2_sensor`, `OpenThread_Board_Router`)

```sh
idf.py -C <project_dir> set-target esp32c5   # once per checkout
idf.py -C <project_dir> build
idf.py -C <project_dir> flash monitor
```

- `Threads_CO2_sensor` pulls Espressif-managed components (esp_diagnostics,
  rmaker_common, esp_encrypted_img, ...) via the component manager; the lock file
  is `dependencies.lock`. Do not hand-edit anything under `managed_components/` —
  it is regenerated and is not tracked by git.
- `OpenThread_Board_Router` uses a custom `partitions.csv`; `Threads_CO2_sensor`
  uses the default partition table. Prefer changing `sdkconfig.defaults`
  (or `menuconfig`) over editing `sdkconfig` directly; only hand-edit `sdkconfig`
  for local overrides.
- `OpenThread_Board_Router/sdkconfig.ci.*` are leftover fragments from the
  upstream ESP-IDF `ot_rcp` example (transport/coex variants: `rcp_uart`,
  `rcp_spi`, `rcp_usb`, `ext_coex`). Nothing in the repo selects them
  automatically; if transport behavior matters, check them rather than assuming
  they are active.
- `Threads_CO2_sensor/.clangd` configures clangd for this project; `.devcontainer/`
  provides a Docker image with ESP-IDF preinstalled if a container is preferred
  over a local IDF install.
- Target chip is esp32c5 for both projects (`CONFIG_IDF_TARGET` in `sdkconfig`);
  run `idf.py set-target` rather than editing target settings by hand.

### Arduino sketches (`Zigbee_*`)

Compile with Arduino CLI, e.g.:

```sh
arduino-cli compile --fqbn esp32:esp32:esp32h2 Zigbee_CO2_sensor
arduino-cli upload  --fqbn esp32:esp32:esp32h2 -p <port> Zigbee_CO2_sensor
```

The FQBN used in the repo is `esp32:esp32:esp32h2` (see
`Zigbee_CO2_sensor/build/esp32.esp32.esp32h2/`). `build/` directories in sketch
folders are local build output and are not tracked by git.

## Repo conventions

- There is a root `.gitignore` covering macOS artifacts (`.DS_Store`, etc.).
  Per-project ones ignore `build/` (`OpenThread_Board_Router/.gitignore` also
  ignores `.ansible`); `Threads_CO2_sensor/` has none, so its `build/` and
  `managed_components/` are untracked but not ignored. Never commit build
  artifacts, vendored components, `sdkconfig.old`, or `.DS_Store`.
- Commit messages are short free-form subjects with no prefixes (for example
  `Update Zigbee_CO2_sensor`, `Improve Zigbee CO2 FW`, `Add README to
  Zigbee_CO2_sensor`). Follow that style; no Conventional Commits.
- `Threads_CO2_sensor/` came from an Espressif template ("Initial commit from
  template"); keep the template's component structure intact when adding features.
- READMEs live inside project directories (`OpenThread_Board_Router/README.md`,
  `Zigbee_CO2_sensor/README.md`); there is no root README. Add device/user
  documentation in the project's own `README.md`.

## What not to do

- Do not restructure projects into a shared top-level build system; each project
  is intentionally standalone.
- Do not edit `managed_components/` or `dependencies.lock` manually.
- Do not add dependencies to `.ansible/` without confirming with the user — the
  automation there is scaffolding only.