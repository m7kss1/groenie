import { map, forcePlot } from "./plots.js"
import { element, results } from "./results.js"

const $ = (id) => document.getElementById(id)
const clock = (seconds) =>
  [Math.floor(seconds / 60), Math.floor(seconds % 60)]
    .map((n) => String(n).padStart(2, "0"))
    .join(":")
const cm = (value) => Math.round(value * 100) + " cm"
let config,
  world,
  frame,
  busy = false,
  online = false,
  view = "follow",
  lastPaint = 0
let forces = []

async function query(url, body) {
  const response = await fetch(
    url,
    body
      ? {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify(body),
        }
      : { cache: "no-store" },
  )
  if (!response.ok) {
    const error = await response.json().catch(() => ({}))
    throw Error(error.error || "Request failed (" + response.status + ")")
  }
  return response.json()
}

function scenarios() {
  for (let id = 0; id < 100; id++)
    $("layout").add(new Option("Layout " + String(id).padStart(2, "0"), id))
  const groups = new Map()
  for (const [id, s] of Object.entries(config.scenarios)) {
    const button = element("button", "")
    button.dataset.mode = id
    if (s.group === "Rover") {
      button.textContent = s.title
      $("missions").append(button)
    } else {
      if (!groups.has(s.group)) {
        const list = element("div", "")
        groups.set(s.group, list)
        $("options").append(element("h3", s.group), list)
      }
      const text = element("div", s.title)
      text.append(element("small", s.goal))
      button.append(text, element("span", id === "neural" ? "Live" : s.seconds + " s"))
      groups.get(s.group).append(button)
    }
    button.title = s.available ? s.goal : "Run make isaac-setup and restart the server."
    button.disabled = true
    button.onclick = () => {
      $("experiments").close()
      run("live", id)
    }
  }
  if (!config.scenarios.rover.available) {
    $("notice").textContent =
      "Rover requires the motion models. Run make isaac-setup, then restart."
  }
  $("studio").hidden = !config.studio
}

function controls() {
  if (!frame) return
  const { state: s, recording, paused } = frame
  const locked = !online || busy
  const ended = !!s.result
  for (const b of document.querySelectorAll("[data-mode]")) {
    b.setAttribute("aria-pressed", b.dataset.mode === s.scenario)
    b.disabled = locked || recording || !config.scenarios[b.dataset.mode].available
  }
  $("delay").disabled = $("restart").disabled = locked || recording
  $("delay").value = s.delay_ms
  $("layout").hidden = s.scenario !== "rover"
  $("layout").disabled = locked || recording
  if (s.scenario === "rover" && !busy) {
    if (s.floor_seed >= 100 && !$("layout").querySelector('[value="' + s.floor_seed + '"]')) {
      $("layout").add(new Option("Layout " + s.floor_seed, s.floor_seed))
    }
    $("layout").value = s.floor_seed
  }
  $("pause").disabled = locked || ended
  $("pause").title = paused ? "Resume simulation" : "Pause"
  $("pause").setAttribute("aria-label", $("pause").title)
  $("symbol").setAttribute("d", paused ? "M4 2L18 10L4 18Z" : "M4 3h4v14H4zM12 3h4v14h-4z")
  $("record").disabled = locked || (!recording && !config.recordable)
  $("record").classList.toggle("active", recording)
  $("record").textContent = recording ? "Stop" : "Record"
  $("record").title = recording
    ? "Stop and save this recording"
    : config.recordable
      ? "Restart and record " + config.scenarios[s.scenario].seconds + " seconds"
      : "Free at least 1 GB to record"
  const free = s.scenario === "rover"
  $("interact").hidden = !["rover", "discover", "neural"].includes(s.scenario) || view === "map"
  $("map").hidden = s.mode !== "rover"
  $("home").hidden = !free
  $("home").textContent = s.returning ? "Resume" : "Go home"
  $("sample").textContent = s.presented ? "Hide object" : "Show object"
  $("sample").disabled = $("home").disabled = locked || ended || paused
  $("swatch").disabled = locked || s.presented
  if (s.presented) $("swatch").value = "#" + s.sample_color
  const status = !online
    ? "Reconnecting"
    : ended
      ? "Finished"
      : paused
        ? "Paused"
        : recording
          ? "Recording"
          : "Live"
  $("connection").dataset.state = status.toLowerCase()
  $("connection").textContent = status
}

function display() {
  const { state: s, led } = frame
  const spec = config.scenarios[s.scenario]
  $("version").textContent = spec.group === "Rover" ? "Rover " + s.controller : spec.title
  $("goal").textContent = spec.goal
  $("clock").textContent = clock(s.time_s)
  $("duration").textContent = s.duration_s ? "/ " + clock(s.duration_s) : ""
  $("bar").style.width = (s.duration_s ? (100 * s.time_s) / s.duration_s : 0) + "%"
  $("engine").textContent = [s.planner, s.leg_policy || s.controller, "MuJoCo"]
    .filter(Boolean)
    .join("  /  ")
  $("phase").textContent = s.result || s.phase
  $("mood").textContent = s.mood || ""
  $("mood").style.setProperty(
    "--ring",
    "rgb(" + led.map((v) => Math.round(v * 255)).join(",") + ")",
  )
  $("stageName").textContent = s.stage || ""
  const goal = s.intent ? [s.intent, s.object].filter(Boolean).join(" ") : ""
  $("reason").textContent = s.result
    ? spec.goal
    : s.phase === "Home"
      ? "Holding at the estimated start."
      : s.returning
        ? "Heading back to the starting point."
        : s.reason
          ? (s.planner === "Cosmos + Nemotron" ? "Nemotron · " : "") + s.reason
          : goal || spec.goal
  $("target").textContent = s.person
    ? "Person"
    : s.visible && s.object
      ? s.object
      : s.gesture || (s.person ? "Person" : s.presented ? "Sample in scene" : "No target selected")
  $("range").textContent =
    s.person_range_m > 0
      ? cm(s.person_range_m)
      : s.visible && s.object_range_m > 0
        ? cm(s.object_range_m)
        : s.range_m > 0
          ? cm(s.range_m) + " nearest"
          : ""
  $("memory").hidden = !s.scene
  $("memory").querySelector("summary").textContent = "Memory · " + (s.remembered ?? 0)
  $("memory").querySelector("p").textContent = s.scene || ""
  $("score").textContent =
    s.scenario === "person"
      ? s.follow_s.toFixed(1) + " s following · " + s.lost_stop_s.toFixed(1) + " s stopped on loss"
      : s.scenario === "memory"
        ? "ID " +
          (s.first_id || "—") +
          " → " +
          (s.second_id || "—") +
          " · " +
          s.false_hits +
          " false hits in " +
          s.hidden_frames +
          " hidden frames"
        : s.scenario === "return"
          ? "Farthest " + cm(s.farthest_m) + " · Home " + cm(s.home_error_m)
          : spec.group === "Vision"
            ? s.acquisitions +
              " lock" +
              (s.acquisitions === 1 ? "" : "s") +
              " · " +
              s.coverage_pct +
              "% visible"
            : s.mode === "rover"
              ? s.path_m.toFixed(2) +
                " m walked · " +
                Math.round(s.surveyed_pct) +
                "% surveyed · " +
                Math.round(s.turn_pct) +
                "% turning"
              : ""
  $("score").title =
    s.scenario === "rover"
      ? s.from_start_m.toFixed(2) +
        " m from start. Surveyed area counts reachable grid cells crossed by depth rays."
      : ""
  $("left").textContent = "L " + s.left_N.toFixed(1) + " N"
  $("right").textContent = "R " + s.right_N.toFixed(1) + " N"
  $("tilt").textContent = s.tilt_deg.toFixed(1) + "°"
  $("bus").textContent = s.bus_V.toFixed(2) + " V"
  $("motionStat").textContent = "Peak " + s.peak_deg.toFixed(1) + "°"
  forcePlot($("forces"), forces)
  controls()
}

async function run(action, mode = frame.state.scenario, delay = frame.state.delay_ms) {
  if (busy || !online) return
  busy = true
  controls()
  $("notice").textContent = ""
  try {
    await query("/run", {
      action,
      mode,
      delay,
      seed:
        mode === "rover" && Number($("layout").value) >= 0 ? Number($("layout").value) : undefined,
      sequence: frame.sequence,
      color: action === "show" ? $("swatch").value.slice(1) : undefined,
    })
  } catch (e) {
    $("notice").textContent = e.message
  } finally {
    busy = false
    controls()
  }
}

function select(name) {
  view = name
  for (const button of document.querySelectorAll(".views button"))
    button.setAttribute("aria-pressed", button.id === view)
  $("survey").hidden = view !== "map"
  world?.select(view)
  controls()
  if (view === "map") drawMap()
}

async function drawMap() {
  if (view !== "map" || !online || document.hidden) return
  try {
    map($("floor"), await query("/map"))
  } catch (e) {
    $("notice").textContent = e.message
  }
}

function receive(event) {
  const next = JSON.parse(event.data)
  const fresh = frame?.sequence !== next.sequence
  online = true
  frame = next
  if (fresh) {
    forces = []
    if (view === "map" && frame.state.mode !== "rover") select("follow")
    if (view === "map") drawMap()
  }
  if (next.eye) {
    $("eye").src = "data:image/jpeg;base64," + next.eye
    $("boxes").replaceChildren()
    for (const [x, y, d] of next.boxes || []) {
      const box = document.createElementNS("http://www.w3.org/2000/svg", "rect")
      for (const [k, v] of Object.entries({
        x: x - d / 2,
        y: y - d / 2,
        width: d,
        height: d,
        rx: 5,
      }))
        box.setAttribute(k, v)
      $("boxes").append(box)
    }
  }
  world?.update(next)
  forces.push(next.state)
  while (forces.length > 155) forces.shift()
  if (fresh || next.paused || next.state.result || performance.now() - lastPaint > 120) {
    display()
    lastPaint = performance.now()
  }
}

async function init() {
  config = await query("/config")
  scenarios()
  $("more").disabled = $("review").disabled = false
  const feed = new EventSource("/feed")
  feed.onmessage = receive
  feed.onerror = () => {
    online = false
    controls()
  }
  $("pause").onclick = () => run(frame.paused ? "resume" : "pause")
  $("restart").onclick = () => run("live")
  $("sample").onclick = () => run(frame.state.presented ? "hide" : "show")
  $("home").onclick = () => run("home")
  $("record").onclick = () => run(frame.recording ? "stop" : "record")
  $("layout").onchange = () => run("live")
  $("delay").onchange = (e) => run("live", frame.state.scenario, Number(e.target.value))
  $("more").onclick = () => $("experiments").showModal()
  for (const close of document.querySelectorAll("[data-close]"))
    close.onclick = () => close.closest("dialog").close()
  for (const b of document.querySelectorAll(".views button")) b.onclick = () => select(b.id)
  $("expand").hidden = !document.fullscreenEnabled
  $("expand").onclick = () =>
    document.fullscreenElement ? document.exitFullscreen() : $("workspace").requestFullscreen()
  $("review").onclick = async () => {
    try {
      results(await query("/report.json"), config)
      $("results").showModal()
    } catch (e) {
      $("notice").textContent = e.message
    }
  }
  setInterval(drawMap, 650)
  try {
    if (!config.graphics) throw Error("Run make console-assets and restart the server.")
    const { office } = await import("./world.js")
    world = await office($("world"), config)
    if (frame) world.update(frame)
    world.select(view)
    $("loading").hidden = true
  } catch (e) {
    console.warn(e)
    $("loading").textContent = config.graphics
      ? "3D needs WebGL 2. The head camera is still live."
      : e.message
  }
}

for (const b of document.querySelectorAll("button,select")) {
  if (["pause", "restart", "record", "delay", "more", "review"].includes(b.id)) b.disabled = true
}
init().catch((e) => {
  $("notice").textContent = e.message
})
