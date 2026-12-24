.DEFAULT_GOAL := help
export OPENBLAS_NUM_THREADS = 1

PY = uv run --locked python -m
LAB = uv run --locked --extra lab python -m
CAD = uv run --locked --with manifold3d==4.0.0 python -m model.v01
FILM = uv run --locked --with imageio-ffmpeg==0.6.0 python -m
BROWSER = uv run --locked --extra lab --with playwright==1.66.1 python -m
WORKERS ?= 4
CYCLES ?= 20
DELAY ?= 20
OFFICE_PORT ?= 8768
SCENARIO ?= office
COUNT ?= 100
TRIAL_SECONDS ?= 60
SHARE = $(if $(filter 1,$(TAILNET)),--tailnet)
RUN = --scenario $(SCENARIO) --delay $(DELAY) $(if $(SEED),--seed $(SEED))
SERVE = $(RUN) --port $(OFFICE_PORT) $(SHARE)
VALIDATE = $(LAB) groenie.lab.validate --workers $(WORKERS)

.PHONY: help setup firmware test verify
help:
	@echo "make rover [SEED=42]            Explore the office on CPU"
	@echo "make rover TAILNET=1           Share the console over Tailscale"
	@echo "make rover-record SCENARIO=memory  Record memory, return or person"
	@echo "make office-web                Install Foxglove Studio for replay"
	@echo "make hardware-kit              Build print files and the parts list"
	@echo "make hardware-fw               Compile the four board sketches"
	@echo "make sil                       Walk through a virtual OpenRB and 15 servos"
	@echo "make stress [PAIRS=1200]       Test matched builds with and without faults"
	@echo "make verify                    Run controller, office and browser tests"
	@echo "See docs/office.md for experiments and docs/autonomy.md for NVIDIA."

setup: firmware
	uv sync --locked --extra lab

firmware:
	cmake -S firmware -B build/firmware -DGROENIE_HOST=ON
	cmake --build build/firmware --parallel

test: twin
	ctest --test-dir build/firmware --output-on-failure
	uv run --locked ruff check groenie tests tools model
	uv run --locked ruff format --check groenie tests tools model
	$(PY) pytest -q

verify: test office-test console-test

# The simulator only needs the twin. Generate the printable parts on demand.
.PHONY: twin hardware-model hardware-check hardware-kit hardware-fw site site-check site-motion
twin: firmware
	$(CAD).twin

hardware-model: twin
	$(CAD).build

hardware-check: hardware-model
	$(CAD).check
	$(PY) tools.walk --out build/v01/walk

hardware-kit: hardware-check
	uv run --locked --with lxml==6.0.2 --with networkx==3.5 python -m model.v01.plates
	uv run --locked --with xlsxwriter==3.2.9 python -m tools.hardware_book
	$(PY) tools.hardware_kit

hardware-fw:
	bash hardware/build.sh

site: hardware-kit
	$(PY) tools.build_site

site-check: site
	uv run --no-project --python 3.12 --with playwright==1.66.1 python tools/check_site.py

site-motion: rover-models twin
	$(LAB) tools.site_motion

# Office, recorded scenarios and optional services.
.PHONY: rover rover-record rover-demo office office-record office-clip office-web office-browser console-assets
.PHONY: rover-models isaac-setup nvidia-setup nvidia nvidia-test people-setup
console-assets: build/office/three/.ready
build/office/three/.ready: tools/console_assets.sh
	bash $<

office-web: console-assets build/office/studio/index.html
build/office/studio/index.html: tools/build_studio.sh
	bash $<

rover-models:
	@test -f build/isaac/velocity.npz && test -f build/isaac/avoid.npz || bash tools/nvidia_local.sh isaac-setup

rover rover-record nvidia: SCENARIO = rover
rover: rover-models office
rover-record: rover-models office-record
rover-demo: rover-models twin
	$(LAB) tools.rover_demo

office: console-assets twin
	$(LAB) groenie.lab.studio $(SERVE)

office-record: twin
	$(LAB) groenie.lab.studio --record $(RUN) $(if $(filter 1,$(SIL)),--sil)

office-clip: twin
	uv run --locked --extra lab --with imageio-ffmpeg==0.6.0 python -m tools.office_clip --scenario $(SCENARIO)

.PHONY: sil stress
PAIRS ?= 1200
TRANSFER = $(LAB) groenie.lab.transfer $(if $(SEED),--seed $(SEED))
sil: rover-models twin
	$(TRANSFER) --delay $(DELAY) $(if $(REPLAY),--replay $(REPLAY))

stress: rover-models twin
	$(TRANSFER) --pairs $(PAIRS) --workers $(WORKERS)

isaac-setup nvidia-setup:
	WORKERS=$(WORKERS) bash tools/nvidia_local.sh $(patsubst nvidia-setup,setup,$@)

nvidia: console-assets twin
	bash tools/nvidia_local.sh serve $(SERVE)

nvidia-test: twin
	MUJOCO_GL=egl $(LAB) tools.nvidia_smoke

people-setup:
	uv venv --allow-existing --python 3.12 build/people/env
	uv pip install --python build/people/env/bin/python mediapipe==0.10.32
	build/people/env/bin/python tools/people.py --setup

# Offline tests use bundled fixtures. Rover benchmarks need the Isaac actors.
.PHONY: office-test office-benchmark lab-test console-test rover-test rover-suite rover-endurance
lab-test: twin
	MUJOCO_GL=egl $(LAB) pytest -q tests/lab --junitxml=build/office/tests.xml

office-benchmark: twin
	$(LAB) groenie.lab.benchmark

office-test: lab-test office-benchmark
office-browser: office-web console-test
console-test: console-assets twin
	$(BROWSER) playwright install chromium --only-shell
	$(BROWSER) tools.office_browser

rover-test: rover-models twin
	MUJOCO_GL=egl $(LAB) pytest -q tests/lab/test_rover.py tests/lab/test_exploration.py tests/isaac/test_motion.py tests/isaac/test_transfer.py tests/test_fixture.py
	@status=0; \
	$(VALIDATE) --rover --output build/office/v07.json || status=1; \
	$(VALIDATE) --terrain --output build/office/v16.json || status=1; \
	$(LAB) tools.neural_transitions --rover --workers $(WORKERS) || status=1; \
	exit $$status

rover-suite: rover-models twin
	LP_NUM_THREADS=2 MUJOCO_GL=egl $(LAB) tools.rover_suite --workers $(WORKERS) --count $(COUNT) --seconds $(TRIAL_SECONDS) $(if $(SEED),--first $(SEED)) $(if $(HOME_AT),--home-at $(HOME_AT))

rover-endurance: rover-models twin
	LP_NUM_THREADS=2 GROENIE_PEOPLE=0 GROENIE_NVIDIA=0 MUJOCO_GL=egl $(LAB) tools.endurance --fast-camera --delay $(DELAY) $(if $(SEED),--seed $(SEED)) --output build/office/endurance-$(DELAY).jsonl

# Bench and reference gait.
.PHONY: sim viewer demo check export motion walk walk-clip walk-fit navigate navigate-clip fixture-test shadow-setup
PORT ?= 8765
sim: twin
	$(PY) groenie studio --port $(PORT) $(SHARE)

viewer demo check export: twin
	$(PY) groenie $@ $(if $(filter demo,$@),--expression curious --yaw 12 --pitch -2) $(if $(filter check,$@),--seconds 10) $(if $(filter export,$@),--out build)

motion: twin
	$(PY) groenie.motion

walk: twin
	$(PY) tools.walk --cycles $(CYCLES)

walk-clip: twin
	$(FILM) tools.walk --record --cycles $(CYCLES)

walk-fit: twin
	$(PY) groenie.fit_walk --workers $(WORKERS)

navigate: twin
	$(PY) groenie.navigation

navigate-clip: twin
	$(FILM) tools.avoidance

fixture-test: rover-models twin
	$(LAB) tools.fixture --simulate

shadow-setup:
	uv venv --allow-existing --python 3.12 build/shadow
	uv pip install --python build/shadow/bin/python pyserial==3.5 'numpy>=2,<3' 'mujoco>=3.4,<4'

# Training and validation.
.PHONY: balance-train balance-test neural-train neural-test neural-stress
.PHONY: terrain-fit terrain-test rover-train masks-train
balance-train: twin
	$(LAB) groenie.lab.learn --workers $(WORKERS)

balance-test: twin
	$(VALIDATE)

neural-train: isaac-setup twin
	$(LAB) groenie.lab.demonstrations --workers $(WORKERS)
	bash tools/nvidia_local.sh train
	$(LAB) groenie.lab.refine --workers $(WORKERS)

neural-test: rover-models twin
	MUJOCO_GL=egl $(LAB) pytest -q tests/isaac/test_actor.py
	$(VALIDATE) --neural --output build/office/v06.json

neural-stress: rover-models twin
	$(LAB) tools.neural_transitions --workers $(WORKERS)

terrain-test: rover-models twin
	$(VALIDATE) --thresholds --output build/office/thresholds.json

terrain-fit: rover-models twin
	$(LAB) tools.fit_terrain --workers $(WORKERS)

rover-train: rover-models twin
	WORKERS=$(WORKERS) bash tools/train_cpu.sh walking

masks-train: twin
	WORKERS=$(WORKERS) bash tools/train_cpu.sh masks
