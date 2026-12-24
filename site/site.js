import {showRobot} from './viewer.js'

const byId = id => document.getElementById(id)
const canvas = byId('robot')
const hint = byId('hint')
const tools = document.querySelector('.tools')
const pause = byId('pause')
const shell = byId('cutaway')
const reduced = matchMedia('(prefers-reduced-motion: reduce)')
let paused = reduced.matches

function fallback() {
  canvas.hidden = tools.hidden = true
  byId('portrait').hidden = false
  hint.textContent = 'Groenie v01 · Blender render'
}

async function start() {
  const [response, poses] = await Promise.all([
    fetch('mesh.bin.gz'), fetch('motion.json').then(r => r.json())
  ])
  if (!response.ok || poses.length < 2) throw Error('Missing recording')
  let mesh = await response.arrayBuffer()
  // Hosts can either serve a literal .gz file or decode it via Content-Encoding.
  if (new Uint8Array(mesh)[0] === 31 && new Uint8Array(mesh)[1] === 139) {
    const bytes = new Blob([mesh]).stream().pipeThrough(new DecompressionStream('gzip'))
    mesh = await new Response(bytes).arrayBuffer()
  }
  let playhead = 0, last, visible = true
  new IntersectionObserver(([entry]) => {
    visible = entry.isIntersecting
    last = undefined
  }).observe(canvas)
  const frame = now => {
    if (!visible) return null
    if (!paused && last != null) playhead += Math.min(120, now - last) / 40
    last = now
    const index = Math.floor(playhead) % poses.length
    return [poses[index], poses[(index+1) % poses.length], playhead % 1]
  }
  const view = await showRobot(canvas, () => {}, fallback, {mesh,frame})
  canvas.onkeydown = e => {
    const preset = {ArrowLeft:'front',ArrowRight:'side',Home:'portrait',End:'rear'}[e.key]
    if (preset) { e.preventDefault(); view(preset) }
  }
  shell.onclick = () => {
    const inside = shell.getAttribute('aria-pressed') !== 'true'
    shell.setAttribute('aria-pressed',String(inside))
    shell.textContent = inside ? 'Close covers' : 'Open covers'
    hint.textContent = inside ? 'Head and chest open' : 'Drag to rotate'
    view(inside ? 'rear' : 'portrait')
  }
  const setPause = state => {
    paused = state
    pause.title = paused ? 'Play motion' : 'Pause motion'
    pause.setAttribute('aria-label', pause.title)
    pause.querySelector('path').setAttribute('d', paused ? 'M4 2l10 6-10 6z' : 'M3 2h3v12H3zm7 0h3v12h-3z')
  }
  pause.onclick = () => setPause(!paused)
  reduced.onchange = event => setPause(event.matches)
  setPause(paused)
  tools.hidden = canvas.hidden = false
  byId('portrait').hidden = true
  hint.textContent = 'Drag to rotate'
}
start().catch(fallback)

const copy = byId('copy')
copy.hidden = false
copy.onclick = async () => {
  const commands = byId('commands')
  try {
    await navigator.clipboard.writeText(commands.textContent)
    copy.textContent = 'Copied'
  } catch {
    const selection = getSelection()
    selection.selectAllChildren(commands)
    copy.textContent = 'Text selected'
  }
  setTimeout(() => { copy.textContent = 'Copy commands' }, 1800)
}

async function route() {
  const csv = await fetch('free-roam.csv')
  if (!csv.ok) return
  const rows = (await csv.text()).trim().split('\n').slice(1).map(row => row.split(',').map(Number))
  const slider = byId('time')
  const cursor = byId('cursor')
  const point = cursor.querySelector('circle')
  const line = cursor.querySelector('line')
  slider.max = rows.length - 1
  slider.value = slider.max
  slider.oninput = () => {
    const [seconds, x, y, path, radius] = rows[slider.valueAsNumber]
    const graphX = 640 + 490 * seconds / rows.at(-1)[0]
    line.setAttribute('x1',graphX)
    line.setAttribute('x2',graphX)
    point.setAttribute('cx',276 + 60 * x)
    point.setAttribute('cy',254 - 60 * y)
    byId('elapsed').value = Math.floor(seconds/60)+':'+String(seconds%60).padStart(2,'0')
    byId('distance').value = path.toFixed(2)+' m walked · '+radius.toFixed(2)+' m from start'
  }
  slider.oninput()
  cursor.removeAttribute('hidden')
  slider.disabled = false
}
route().catch(() => { byId('time').hidden = true })
