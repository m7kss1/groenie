function surface(canvas) {
  const scale = Math.min(2, window.devicePixelRatio)
  const w = canvas.clientWidth,
    h = canvas.clientHeight
  const ctx = canvas.getContext("2d")
  canvas.width = Math.round(w * scale)
  canvas.height = Math.round(h * scale)
  ctx.scale(scale, scale)
  return [ctx, w, h]
}

export function map(canvas, data) {
  if (!data.xy) return
  const [ctx, w, h] = surface(canvas)
  const [x, y] = data.xy.map((n) => n / data.cell_m)
  const bounds = [[0, 0], [x, y], ...data.occupied, ...data.free, ...data.path, ...data.cliffs]
  const xs = bounds.map((p) => p[0]),
    ys = bounds.map((p) => p[1])
  const x0 = Math.min(...xs),
    x1 = Math.max(...xs),
    y0 = Math.min(...ys),
    y1 = Math.max(...ys)
  const size = Math.min(20, (w - 32) / (x1 - x0 + 6), (h - 148) / (y1 - y0 + 6))
  ctx.translate(w / 2 - ((x0 + x1) / 2) * size, h / 2 - ((y0 + y1) / 2) * size)
  ctx.scale(size, size)
  ctx.fillStyle = "#37443f"
  for (const [a, b] of data.free) ctx.fillRect(a - 0.47, b - 0.47, 0.94, 0.94)
  for (const [points, color] of [
    [data.occupied, "#99a5a4"],
    [data.cliffs, "#ff7658"],
    [data.path, "#d1f657"],
  ]) {
    ctx.fillStyle = color
    for (const [a, b] of points) ctx.fillRect(a - 0.5, b - 0.5, 1, 1)
  }
  ctx.fillStyle = "white"
  ctx.fillRect(-0.72, -0.72, 1.44, 1.44)
  ctx.fillStyle = "#ffca62"
  for (const [a, b] of Object.values(data.objects)) {
    ctx.beginPath()
    ctx.arc(a / data.cell_m, b / data.cell_m, 0.75, 0, Math.PI * 2)
    ctx.fill()
  }
  ctx.translate(x, y)
  ctx.rotate(data.heading)
  ctx.fillStyle = "#d1f657"
  ctx.beginPath()
  ctx.moveTo(0, -1.9)
  ctx.lineTo(-1.35, 1.35)
  ctx.lineTo(0, 0.84)
  ctx.lineTo(1.35, 1.35)
  ctx.closePath()
  ctx.strokeStyle = "#151813"
  ctx.lineWidth = 0.32
  ctx.stroke()
  ctx.fill()
}

export function forcePlot(canvas, samples) {
  const [ctx, w, h] = surface(canvas)
  const end = samples.at(-1).time_s
  const scale = Math.max(12, ...samples.map((s) => Math.max(s.left_N, s.right_N)))
  for (const y of [0.02, 0.5, 0.98]) {
    ctx.fillStyle = "#353a36"
    ctx.fillRect(0, h * y, w, 1)
  }
  for (const [name, color] of [
    ["left_N", "#d2fb56"],
    ["right_N", "#70d7f0"],
  ]) {
    ctx.beginPath()
    ctx.lineWidth = 1.6
    ctx.strokeStyle = color
    for (const sample of samples)
      ctx.lineTo(w * (1 - (end - sample.time_s) / 6), h - 2 - ((h - 4) * sample[name]) / scale)
    ctx.stroke()
  }
}
