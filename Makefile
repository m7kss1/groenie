.DEFAULT_GOAL := help
RUN = uv run --locked python -m groenie
PORT ?= 8765
CYCLES ?= 20
WORKERS ?= 4

.PHONY: motion fit clip help setup firmware sim viewer demo check export mass test
help:
	@echo "make office — Launch Foxglove Studio and the v01 office patrol on port 8768"
	@echo "make explore — Explore autonomously with v04, or use SCENARIO=follow"
	@echo "make nvidia-setup nvidia — Run v11 with Isaac Lab, Cosmos and Nemotron"
	@echo "make isaac-setup rover — Launch v11 with CPU vision, object memory and a local map"
	@echo "make rover-test — Test v11 motion, observations and the virtual sensor link"
	@echo "make isaac-setup neural — Run v06 without the vision and planning servers"
	@echo "make neural-test — Check v06 in MuJoCo using the downloaded Isaac Lab weights"
	@echo "make balance-train — Train a candidate residual policy in simulation"
	@echo "make balance-test — Compare v01 through v03 under disturbances"
	@echo "make office-record — Record an office MCAP and GLB, set SCENARIO=all for all scenarios"
	@echo "make office-test — Test patrol and tracking, then compare two walking profiles"
	@echo "make office-browser — Check the full Studio in Chromium"
	@echo "make office-clip — Render an office MP4 with MuJoCo"
	@echo "make lab — Launch v01 Lab and Foxglove locally, add TAILNET=1 to share"
	@echo "make lab-record — Record all four experiments to build/lab/runs"
	@echo "make lab-test — Check recording, replay and policy handling without downloading weights"
	@echo "make desk-clip — Render a v01 desk companion session in MuJoCo"
	@echo "make navigate — Autonomous ToF stop, gyro turn and resume in v01 MuJoCo"
	@echo "make hardware-kit — Generate and check the v01 fit kit, assembly and digital twin"
	@echo "make hardware-fw — Compile OpenRB and XIAO firmware without flashing"
	@echo "make v01-clip — Render the tethered v01 prototype walking in MuJoCo"
	@echo "make walk     — Test the fitted gait and write a trace in build/walk"
	@echo "make walk-clip — Render the walking trial at real-time speed"
	@echo "make walk-fit — Run the optional CPU gait search"
	@echo "make site     — Build the static 3D demo and assembly downloads in build/pages"
	@echo "make site-check — Exercise the Pages build in Chromium"
	@echo "make head     — Bundle the first C09 head assembly in build/Groenie-C09-Head-NL.zip"
	@echo "make motion   — Compare the legacy PD and XL330 drives in build/motion.csv"
	@echo "make fit      — Check C09 part clearance and mouth travel"
	@echo "make sim      — Run the studio and MCP on 127.0.0.1:$(PORT)"
	@echo "make sim TAILNET=1 — Share just the studio over Tailscale"
	@echo "make viewer   — Open the native MuJoCo viewer"
	@echo "make demo     — Render all views and telemetry in build/demo"
	@echo "make clip     — Save a motion clip to build/Groenie-C09.mp4"
	@echo "make check    — Simulate ten seconds without rendering"
	@echo "make firmware — Build the C++ controller and host adapter"
	@echo "make mass     — Estimate the mass and inertia of the printed links"
	@echo "make export   — Export a standalone positional model to build/groenie.mjb"
	@echo "make test     — Check the controller, physics, vision and MCP"

motion: firmware
	uv run --locked python -m groenie.motion

fit: firmware
	uv run --locked --with manifold3d==4.0.0 python -m model.C09.check_fit

setup: firmware
	uv sync --locked

firmware:
	cmake -S firmware -B build/firmware -DGROENIE_HOST=ON
	cmake --build build/firmware --parallel

sim: firmware
	$(RUN) studio --port $(PORT) $(if $(filter 1,$(TAILNET)),--tailnet)

viewer: firmware
	$(RUN) viewer

demo: firmware
	$(RUN) demo --expression curious --yaw 12 --pitch -2

check: firmware
	$(RUN) check --seconds 10

export:
	$(RUN) export --out build

mass:
	uv run --locked python -m groenie.mass

test: firmware
	ctest --test-dir build/firmware --output-on-failure
	uv run --locked ruff check groenie tests tools model/C06 model/C07 model/C08 model/C09 model/C10 model/v06 model/v11
	uv run --locked ruff format --check groenie tests tools model/C06 model/C07 model/C08 model/C09 model/C10 model/v06 model/v11
	uv run --locked python -m pytest -q

clip: firmware
	uv run --locked --with imageio-ffmpeg==0.6.0 python -m groenie.clip

.PHONY: site site-check head
head:
	python3 model/C09/head_kit.py

site: firmware
	uv run --locked python -m tools.build_site

site-check: site
	uv run --no-project --python 3.12 --with playwright==1.66.1 python tools/check_site.py


.PHONY: walk walk-clip walk-fit
walk: firmware
	uv run --locked python -m tools.walk --cycles $(CYCLES)

walk-clip: firmware
	uv run --locked --with imageio-ffmpeg==0.6.0 python -m tools.walk --cycles $(CYCLES) --record

walk-fit: firmware
	OPENBLAS_NUM_THREADS=1 uv run --locked python -m groenie.fit_walk --workers $(WORKERS)

.PHONY: hardware-model hardware-check hardware-fw hardware-kit c10-clip c10-fit v01-clip v01-fit
V01 = uv run --locked --with manifold3d==4.0.0 python -m model.C10
hardware-model: firmware
	$(V01).build
	$(V01).twin

hardware-check: hardware-model
	uv run --locked python -m pytest -q model/C10/course_checks.py
	$(V01).check
	uv run --locked python -m tools.walk --c10 --out build/C10/walk

hardware-kit: hardware-check
	uv run --locked python -m tools.hardware_kit

hardware-fw:
	bash hardware/build.sh

c10-clip: v01-clip
c10-fit: v01-fit

v01-clip: hardware-model
	uv run --locked --with imageio-ffmpeg==0.6.0 python -m tools.walk --c10 --record --cycles $(CYCLES) --out build/C10/film

v01-fit: hardware-model
	OPENBLAS_NUM_THREADS=1 uv run --locked python -m groenie.fit_walk --c10 --workers $(WORKERS)

.PHONY: navigate navigate-clip
navigate: hardware-model
	uv run --locked python -m groenie.navigation

navigate-clip: hardware-model
	uv run --locked --with imageio-ffmpeg==0.6.0 python -m tools.avoidance

.PHONY: desk-clip
desk-clip: hardware-model
	uv run --locked --with imageio-ffmpeg==0.6.0 python -m tools.desk_clip

.PHONY: lab lab-models lab-record lab-test
LAB = uv run --locked --extra lab python -m groenie.lab
LAB_PORT ?= 8766
FOXGLOVE_PORT ?= 8767
MODE ?= all
SPEED ?= 0.1
DELAY ?= 20

lab-models:
	$(LAB).policy

lab: hardware-model lab-models
	$(LAB) serve --port $(LAB_PORT) --ws-port $(FOXGLOVE_PORT) $(if $(filter 1,$(TAILNET)),--tailnet)

lab-record: hardware-model lab-models
	$(LAB) record --mode $(MODE) --speed $(SPEED) --delay $(DELAY)

lab-test: hardware-model
	MUJOCO_GL=egl uv run --locked --extra lab python -m pytest -q model/C10/lab_checks.py model/C10/autonomy_checks.py model/v06/neural_checks.py model/v11/rover_checks.py --junitxml=build/office/tests.xml

.PHONY: office office-web office-record office-clip office-test office-browser office-benchmark
SCENARIO ?= office
OFFICE_PORT ?= 8768

office-web: build/office/studio/index.html

build/office/studio/index.html: tools/build_studio.sh
	bash tools/build_studio.sh

office: export OPENBLAS_NUM_THREADS = 1
office: office-web hardware-model
	@test -f build/office/benchmark.json || $(LAB).benchmark
	$(LAB).studio --scenario $(SCENARIO) --port $(OFFICE_PORT) --delay $(DELAY) $(if $(filter 1,$(TAILNET)),--tailnet)

office-record: hardware-model
	$(LAB).studio --record --scenario $(SCENARIO) --delay $(DELAY)

office-clip: hardware-model
	uv run --locked --extra lab --with imageio-ffmpeg==0.6.0 python -m tools.office_clip --scenario $(SCENARIO)

office-benchmark: hardware-model
	$(LAB).benchmark

office-test: lab-test office-benchmark

office-browser: office-web hardware-model
	uv run --locked --extra lab --with playwright==1.66.1 python -m playwright install chromium --only-shell
	uv run --locked --extra lab --with playwright==1.66.1 python -m tools.office_browser

.PHONY: explore nvidia-setup nvidia nvidia-test balance-train balance-test
explore: SCENARIO = explore
explore: office

nvidia-setup:
	WORKERS=$(WORKERS) bash tools/nvidia_local.sh setup

.PHONY: isaac-setup neural neural-test neural-train neural-stress
isaac-setup:
	bash tools/nvidia_local.sh isaac-setup

neural: SCENARIO = neural
neural: office

neural-train: hardware-model
	OPENBLAS_NUM_THREADS=1 $(LAB).demonstrations --workers $(WORKERS)
	bash tools/nvidia_local.sh train
	OPENBLAS_NUM_THREADS=1 $(LAB).refine --workers $(WORKERS)

neural-stress: hardware-model
	OPENBLAS_NUM_THREADS=1 uv run --locked --extra lab python -m tools.neural_transitions --workers $(WORKERS)

neural-test: hardware-model
	OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl uv run --locked --extra lab python -m pytest -q model/v06/isaac_checks.py
	OPENBLAS_NUM_THREADS=1 $(LAB).validate --neural --workers $(WORKERS) --output build/office/v06.json

nvidia: SCENARIO = rover
nvidia: export OPENBLAS_NUM_THREADS = 1
nvidia: office-web hardware-model
	@test -f build/office/benchmark.json || $(LAB).benchmark
	bash tools/nvidia_local.sh serve --scenario $(SCENARIO) --port $(OFFICE_PORT) --delay $(DELAY) $(if $(filter 1,$(TAILNET)),--tailnet)

nvidia-test: hardware-model
	MUJOCO_GL=egl uv run --locked --extra lab python -m tools.nvidia_smoke

balance-train: hardware-model
	OPENBLAS_NUM_THREADS=1 $(LAB).learn --workers $(WORKERS)

balance-test: hardware-model
	OPENBLAS_NUM_THREADS=1 $(LAB).validate --workers $(WORKERS)

.PHONY: rover rover-test rover-endurance rover-train masks-train people-setup fixture-test
rover: SCENARIO = rover
rover: office

people-setup:
	uv venv --allow-existing --python 3.12 build/people/env
	uv pip install --python build/people/env/bin/python mediapipe==0.10.32
	build/people/env/bin/python tools/people.py --setup

rover-test: export OPENBLAS_NUM_THREADS = 1
rover-test: hardware-model
	MUJOCO_GL=egl uv run --locked --extra lab python -m pytest -q model/v11/rover_checks.py model/v11/motion_checks.py tests/test_fixture.py
	$(LAB).validate --rover --workers $(WORKERS) --output build/office/v07.json
	uv run --locked --extra lab python -m tools.neural_transitions --rover --workers $(WORKERS)

rover-endurance: hardware-model
	OPENBLAS_NUM_THREADS=1 LP_NUM_THREADS=2 GROENIE_PEOPLE=0 GROENIE_NVIDIA=0 MUJOCO_GL=egl uv run --locked --extra lab python -m tools.endurance --fast-camera --delay $(DELAY) --output build/office/endurance-$(DELAY).jsonl

rover-train: hardware-model
	WORKERS=$(WORKERS) bash tools/train_cpu.sh walking

masks-train: hardware-model
	WORKERS=$(WORKERS) bash tools/train_cpu.sh masks

fixture-test: hardware-model
	OPENBLAS_NUM_THREADS=1 uv run --locked --extra lab python -m tools.fixture --simulate

.PHONY: shadow-setup
shadow-setup:
	uv venv --allow-existing --python 3.12 build/shadow
	uv pip install --python build/shadow/bin/python pyserial==3.5 'numpy>=2,<3' 'mujoco>=3.4,<4'

.PHONY: rover-demo
rover-demo: hardware-model
	OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl uv run --locked --extra lab python -m tools.rover_demo
