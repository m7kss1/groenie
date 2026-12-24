const labels = {
  level: "Level floor",
  push: "Side push",
  soft: "Soft contact",
  voltage: "Voltage",
  friction: "Friction",
  head: "Head mass",
  "3mm": "3 mm strip",
  "5mm": "5 mm strip",
  "random-3mm": "3 mm · random",
  "random-5mm": "5 mm · random",
}

export function element(tag, text) {
  const node = document.createElement(tag)
  node.textContent = text
  return node
}

function table(title, columns, rows, note) {
  const grid = document.createElement("table")
  const head = grid.createTHead().insertRow()
  for (const label of columns) head.append(element("th", label))
  const body = grid.createTBody()
  for (const fields of rows) {
    const row = body.insertRow()
    for (const field of fields) row.insertCell().textContent = field
  }
  document.querySelector("#tables").append(element("h3", title), grid, element("small", note))
}

export function results(data, config) {
  const runs = document.querySelector("#runs")
  runs.replaceChildren()
  if (!data.runs.length) runs.append(element("p", "Record a run to save its telemetry here."))
  for (const run of data.runs) {
    const row = document.createElement("div")
    row.className = "run"
    const name = config.scenarios[run.scenario ?? run.mode]?.title ?? run.mode
    const text = element("div", name + " · " + run.result)
    const stamp = run.id
      .slice(0, 15)
      .replace(/(....)(..)(..)T(..)(..)(..)/, "$1-$2-$3 $4:$5:$6 UTC")
    const score =
      run.scenario === "rover" && run.path_m != null
        ? run.path_m.toFixed(2) + " m · " + Math.round(run.surveyed_pct) + "% surveyed"
        : run.scenario === "person"
          ? run.follow_s + " s following"
          : run.scenario === "return"
            ? Math.round(run.home_error_m * 100) + " cm from home"
            : run.scenario === "memory"
              ? "ID " +
                (run.first_id || "—") +
                " → " +
                (run.second_id || "—") +
                " · " +
                run.false_hits +
                " false hits"
              : run.controller || run.mode === "office"
                ? run.peak_deg + "° peak"
                : run.coverage_pct + "% visible"
    text.append(
      element("small", [stamp, run.delay_ms + " ms", run.time_s + " s", score].join(" · ")),
    )
    const links = document.createElement("div")
    links.className = "links"
    for (const [label, url] of [
      ["Replay ↗", "/replay/" + run.id],
      ["MCAP ↓", "/runs/" + run.id + ".mcap"],
    ]) {
      if (!config.studio && url.startsWith("/replay")) continue
      const link = element("a", label)
      link.href = url
      link.target = "_blank"
      link.rel = "noopener"
      links.append(link)
    }
    row.append(text, links)
    runs.append(row)
  }
  document.querySelector("#tables").replaceChildren()
  const versions = [...new Set(Object.values(data.balance).flatMap(Object.keys))].sort()
  if (versions.length)
    table(
      "Walking trials passed",
      ["Condition", ...versions],
      Object.entries(data.balance).map(([test, scores]) => [
        labels[test] || test,
        ...versions.map((v) => scores[v]?.join(" / ") || "—"),
      ]),
      "Stable stop beyond 80 cm, under 15 cm drift and under 15° heading error.",
    )
  if (data.gait.length)
    table(
      "Gait profiles",
      ["Profile", "Delay", "Lift", "Drift", "Tilt", "Load"],
      data.gait.map((g) => [
        g.profile,
        g.delay_ms + " ms",
        g.lift_mm + " mm",
        g.drift_mm + " mm",
        g.tilt_deg + "°",
        g.load_N + " N",
      ]),
      "20 cycles per profile. Lift is median swing clearance. Tilt and load are peak values.",
    )
}
