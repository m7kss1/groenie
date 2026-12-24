.DEFAULT_GOAL := help
RUN = uv run --locked python -m groenie
PORT ?= 8765
CYCLES ?= 20
WORKERS ?= 4

.PHONY: motion fit clip help setup firmware sim viewer demo check export mass test
help:
	@echo "Groenie · Rover v16"
	@echo "  make rover              Run the office on CPU (optionally with SEED=42)"
	@echo "  make rover TAILNET=1    Share the simulation over Tailscale"
	@echo "  make nvidia-setup nvidia  Add local Cosmos and Nemotron"
	@echo "  make office-web         Install optional Foxglove Studio and MCAP replay"
	@echo "  make rover-record SCENARIO=memory  Record a guided test (memory, return or person)"
	@echo "  make verify             Check control, vision, motion, telemetry and the browser"
	@echo "  make rover-test         Run the Isaac Lab walking benchmarks"
	@echo "  make rover-suite        Run 100 seeded office trials on CPU"
	@echo "  make rover-endurance    Test 30 minutes of autonomous exploration"
	@echo "  make fixture-test       Exercise the virtual sensor fixture"
	@echo "  make hardware-fw        Compile OpenRB and XIAO firmware without flashing"
	@echo "  make lab                Compare walking policies on port 8766"
	@echo "See docs/rover.md and docs/office.md for other experiments."

.PHONY: verify
verify: test office-test console-test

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
	uv run --locked ruff check groenie tests tools model/C06 model/C07 model/C08 model/C09 model/C10 model/v06 model/v11 model/v16
	uv run --locked ruff format --check groenie tests tools model/C06 model/C07 model/C08 model/C09 model/C10 model/v06 model/v11 model/v16
	uv run --locked python -m pytest -q

clip: firmware
	uv run --locked --with imageio-ffmpeg==0.6.0 python -m groenie.clip

.PHONY: site site-check head
head:
	python3 model/C09/head_kit.py

site: hardware-kit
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
	uv run --locked --with lxml==6.0.2 --with networkx==3.5 python -m model.C10.plates
	uv run --locked --with xlsxwriter==3.2.9 python -m tools.hardware_book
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
	MUJOCO_GL=egl uv run --locked --extra lab python -m pytest -q model/C10/lab_checks.py model/C10/autonomy_checks.py model/v06/neural_checks.py model/v11/rover_checks.py model/v16/exploration_checks.py --junitxml=build/office/tests.xml

.PHONY: office office-web office-record office-clip office-test office-browser office-benchmark
SCENARIO ?= office
OFFICE_PORT ?= 8768

.PHONY: console-assets console-test rover-models rover-record
console-assets: build/office/three/.ready

build/office/three/.ready: tools/console_assets.sh
	bash tools/console_assets.sh

office-web: console-assets build/office/studio/index.html

build/office/studio/index.html: tools/build_studio.sh
	bash tools/build_studio.sh

office: export OPENBLAS_NUM_THREADS = 1
office: console-assets hardware-model
	$(LAB).studio --scenario $(SCENARIO) --port $(OFFICE_PORT) --delay $(DELAY) $(if $(SEED),--seed $(SEED)) $(if $(filter 1,$(TAILNET)),--tailnet)

office-record: hardware-model
	$(LAB).studio --record --scenario $(SCENARIO) --delay $(DELAY) $(if $(SEED),--seed $(SEED))

office-clip: hardware-model
	uv run --locked --extra lab --with imageio-ffmpeg==0.6.0 python -m tools.office_clip --scenario $(SCENARIO)

office-benchmark: hardware-model
	$(LAB).benchmark

office-test: lab-test office-benchmark

office-browser: office-web console-test
console-test: console-assets hardware-model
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
nvidia: console-assets hardware-model
	bash tools/nvidia_local.sh serve --scenario $(SCENARIO) --port $(OFFICE_PORT) --delay $(DELAY) $(if $(SEED),--seed $(SEED)) $(if $(filter 1,$(TAILNET)),--tailnet)

nvidia-test: hardware-model
	MUJOCO_GL=egl uv run --locked --extra lab python -m tools.nvidia_smoke

balance-train: hardware-model
	OPENBLAS_NUM_THREADS=1 $(LAB).learn --workers $(WORKERS)

balance-test: hardware-model
	OPENBLAS_NUM_THREADS=1 $(LAB).validate --workers $(WORKERS)

.PHONY: rover rover-test rover-endurance rover-train masks-train people-setup fixture-test
rover-models:
	@test -f build/isaac/velocity.npz && test -f build/isaac/avoid.npz || bash tools/nvidia_local.sh isaac-setup

rover rover-record: SCENARIO = rover
rover: rover-models office
rover-record: rover-models office-record

people-setup:
	uv venv --allow-existing --python 3.12 build/people/env
	uv pip install --python build/people/env/bin/python mediapipe==0.10.32
	build/people/env/bin/python tools/people.py --setup

rover-test: export OPENBLAS_NUM_THREADS = 1
rover-test: rover-models hardware-model
	MUJOCO_GL=egl uv run --locked --extra lab python -m pytest -q model/v11/rover_checks.py model/v16/exploration_checks.py model/v11/motion_checks.py tests/test_fixture.py
	$(LAB).validate --rover --workers $(WORKERS) --output build/office/v07.json
	$(LAB).validate --terrain --workers $(WORKERS) --output build/office/v16.json
	uv run --locked --extra lab python -m tools.neural_transitions --rover --workers $(WORKERS)

.PHONY: rover-suite site-motion terrain-fit terrain-test
COUNT ?= 100
TRIAL_SECONDS ?= 60
rover-suite: rover-models hardware-model
	OPENBLAS_NUM_THREADS=1 LP_NUM_THREADS=2 MUJOCO_GL=egl uv run --locked --extra lab python -m tools.rover_suite --workers $(WORKERS) --count $(COUNT) --seconds $(TRIAL_SECONDS) $(if $(SEED),--first $(SEED)) $(if $(HOME_AT),--home-at $(HOME_AT))

terrain-test: rover-models hardware-model
	OPENBLAS_NUM_THREADS=1 $(LAB).validate --thresholds --workers $(WORKERS) --output build/office/thresholds.json

terrain-fit: rover-models hardware-model
	OPENBLAS_NUM_THREADS=1 uv run --locked --extra lab python -m tools.fit_terrain --workers $(WORKERS)

site-motion: rover-models hardware-model
	OPENBLAS_NUM_THREADS=1 uv run --locked --extra lab python -m tools.site_motion

rover-endurance: rover-models hardware-model
	OPENBLAS_NUM_THREADS=1 LP_NUM_THREADS=2 GROENIE_PEOPLE=0 GROENIE_NVIDIA=0 MUJOCO_GL=egl uv run --locked --extra lab python -m tools.endurance --fast-camera --delay $(DELAY) $(if $(SEED),--seed $(SEED)) --output build/office/endurance-$(DELAY).jsonl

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
