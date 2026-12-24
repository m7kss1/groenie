// Display the same link-local glTF meshes and MuJoCo transforms as Foxglove.
import * as T from "three"
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js"
import { OrbitControls } from "three/addons/controls/OrbitControls.js"

const up = new T.Vector3(0, 0, 1)
const load = new GLTFLoader()
async function model(path) {
  const { scene } = await load.loadAsync(path)
  scene.traverse((part) => {
    if (!part.isMesh) return
    part.receiveShadow = true
    part.castShadow = true
  })
  scene.rotation.x = Math.PI / 2
  return scene
}

function stimulus(obj) {
  const [x, y, z] = obj.dimensions
  const mesh = new T.Mesh(
    obj.shape === "box"
      ? new T.BoxGeometry(x, y, z)
      : obj.shape === "sphere"
        ? new T.SphereGeometry(x / 2, 36, 24)
        : new T.CylinderGeometry(x / 2, x / 2, z, 36).rotateX(Math.PI / 2),
    new T.MeshStandardMaterial({ color: "#" + obj.color, roughness: 0.65 }),
  )
  mesh.castShadow = mesh.receiveShadow = true
  mesh.name = obj.name
  return mesh
}

export async function office(canvas, config) {
  const renderer = new T.WebGLRenderer({ canvas, antialias: true, alpha: false })
  renderer.shadowMap.enabled = true
  renderer.shadowMap.type = T.PCFSoftShadowMap
  const scene = new T.Scene()
  scene.background = new T.Color(0xd0e0df)
  scene.fog = new T.FogExp2(0xd0e0df, 0.145)
  const camera = new T.PerspectiveCamera(36, 1, 0.02, 40)
  camera.up.copy(up)
  const controls = new OrbitControls(camera, canvas)
  controls.enablePan = false
  controls.enableDamping = true
  controls.minPolarAngle = 0.03
  controls.maxPolarAngle = 1.68
  controls.zoomSpeed = 0.75
  const sky = new T.HemisphereLight(0xfffcf4, 0xccddde, 2.15)
  sky.position.copy(up)
  const sun = new T.DirectionalLight(0xfff3dd, 2.35)
  sun.position.set(-2, -3, 6)
  sun.castShadow = true
  sun.shadow.mapSize.set(2048, 2048)
  Object.assign(sun.shadow.camera, {
    left: -4.8,
    right: 4.8,
    top: 4.8,
    bottom: -4.8,
    near: 0.1,
    far: 16,
  })
  sun.shadow.normalBias = 0.002
  sun.shadow.bias = -0.00012
  const edge = new T.DirectionalLight(0xe4fdff, 1.35)
  edge.position.set(1, 2, 1.7)
  scene.add(sky, sun, edge)
  let floor, floorSeed
  function disposeFloor(group) {
    if (!group) return
    scene.remove(group)
    group.traverse((part) => {
      if (!part.isMesh) return
      part.geometry.dispose()
      part.material.dispose()
    })
  }
  async function changeFloor(seed) {
    floorSeed = seed
    if (floor) floor.visible = false
    try {
      const room = await model("/office.glb?seed=" + seed)
      if (floorSeed !== seed) return disposeFloor(room)
      disposeFloor(floor)
      floor = room
      scene.add(room)
    } catch (error) {
      if (floorSeed === seed) floorSeed = undefined
      console.warn("Could not load layout", error)
    }
  }
  const ring = new T.MeshBasicMaterial()
  const rig = await Promise.all(
    Object.entries(config.rig).map(async ([name, index]) => {
      const link = new T.Group()
      const part = await model("/link/" + name + ".glb")
      if (name === "signal")
        part.traverse((p) => {
          if (p.isMesh) p.material = ring
        })
      link.add(part)
      scene.add(link)
      return { link, index }
    }),
  )
  // Contact patches keep the sole readable against the light floor at wide angles.
  const pad = document.createElement("canvas")
  pad.width = pad.height = 96
  const ctx = pad.getContext("2d")
  const gradient = ctx.createRadialGradient(48, 48, 0, 48, 48, 48)
  gradient.addColorStop(0, "#11201ba0")
  gradient.addColorStop(1, "#11201b00")
  ctx.fillStyle = gradient
  ctx.fillRect(0, 0, 96, 96)
  const contact = new T.MeshBasicMaterial({
    map: new T.CanvasTexture(pad),
    transparent: true,
    depthWrite: false,
  })
  const shadows = ["left_foot", "right_foot"].map((name) => {
    const mesh = new T.Mesh(new T.PlaneGeometry(0.14, 0.18), contact.clone())
    scene.add(mesh)
    return { link: rig.find((r) => r.index === config.rig[name]).link, mesh }
  })
  const props = new Map()
  const marker = new T.Mesh(
    new T.RingGeometry(0.19, 0.225, 48),
    new T.MeshBasicMaterial({ color: 0x23725b }),
  )
  scene.add(marker)
  let mode,
    objects = [],
    view,
    heading = 0,
    framing = 1,
    reset = true,
    lastTime = 0
  let queue = [],
    sequence,
    epoch,
    displayed = 0
  function select(name) {
    view = name
    reset = true
    const wide = name === "room"
    controls.maxDistance = wide ? 20 : 2.4
    controls.minDistance = wide ? 3 : 0.41
    scene.fog.density = wide ? 0 : 0.145
    marker.visible = wide
    controls.enabled = name !== "map"
  }
  select("follow")

  function update(frame) {
    const seed = frame.state.floor_seed ?? -1
    if (floorSeed !== seed) changeFloor(seed)
    if (mode !== frame.state.visual_mode) {
      mode = frame.state.visual_mode
      for (const mesh of objects) scene.remove(mesh)
      if (!props.has(mode)) props.set(mode, (config.props[mode] || []).map(stimulus))
      objects = props.get(mode)
      for (const mesh of objects) scene.add(mesh)
    }
    const now = performance.now() / 1000
    if (
      sequence !== frame.sequence ||
      frame.t - queue.at(-1)?.t > 0.45 ||
      now - epoch - frame.t > 0.5
    ) {
      reset = true
      sequence = frame.sequence
      queue = []
      epoch = now - frame.t + 0.08
      displayed = frame.t
    }
    epoch += (now - frame.t + 0.08 - epoch) * 0.06
    queue.push(frame)
    if (queue.length > 12) queue.shift()
  }

  const q = new T.Quaternion(),
    center = new T.Vector3(),
    offset = new T.Vector3()
  function draw(now) {
    if (!queue.length || document.hidden || view === "map" || now - lastTime < 1000 / 60 - 1) return
    const width = canvas.clientWidth,
      height = canvas.clientHeight
    const ratio = Math.min(window.devicePixelRatio, 1.6, 1600 / width)
    const w = Math.round(width * ratio),
      h = Math.round(height * ratio)
    if (!w || !h) return
    if (canvas.width !== w || canvas.height !== h) {
      renderer.setSize(w, h, false)
      camera.aspect = w / h
      camera.updateProjectionMatrix()
      reset = true
    }
    displayed = Math.max(displayed, now / 1000 - epoch)
    while (queue.length > 2 && queue[1].t < displayed) queue.shift()
    const a = queue[0],
      b = queue[1] || a
    const blend = T.MathUtils.clamp((displayed - a.t) / (b.t - a.t || 1), 0, 1)
    function place(link, index) {
      const i = index * 7,
        x = a.links,
        y = b.links
      link.position.fromArray(x, i).lerp(offset.fromArray(y, i), blend)
      link.quaternion.set(x[i + 4], x[i + 5], x[i + 6], x[i + 3])
      link.quaternion.slerp(q.set(y[i + 4], y[i + 5], y[i + 6], y[i + 3]), blend)
    }
    for (const { link, index } of rig) place(link, index)
    for (const { link, mesh } of shadows) {
      mesh.position.copy(link.position)
      mesh.position.z = 0.0008
      mesh.rotation.z = link.rotation.z
      mesh.material.opacity = T.MathUtils.clamp(1.3 - link.position.z * 16, 0, 1)
    }
    ring.color.setRGB(...b.led, T.SRGBColorSpace)
    objects.forEach((mesh, i) => {
      place(mesh, config.prop_offset + i)
      mesh.visible = mesh.position.z >= 0
      if (mesh.name === "sample") mesh.material.color.set("#" + b.state.sample_color)
    })
    const dt = Math.min(0.15, (now - lastTime) / 1000)
    lastTime = now
    const trunk = config.rig.trunk * 7
    center.set(b.links[trunk], b.links[trunk + 1], 0.171)
    marker.position.set(center.x, center.y, 0.005)
    if (view === "room") {
      if (reset) {
        controls.target.set(0, 0, 0.1)
        camera.position.set(0, -4, 11.8).multiplyScalar(Math.max(1, 1.34 / camera.aspect))
      }
    } else {
      // Frame the stimulus with the robot. This spectator camera never feeds perception.
      const fixed = ["select", "track", "recover"].includes(mode)
      const sample = objects.find(
        (o) => o.name === "sample" && o.visible && o.position.distanceTo(center) < 0.95,
      )
      const include = fixed || !!sample || mode === "follow"
      let yaw = (b.state.heading_deg * Math.PI) / 180
      if (mode === "person") {
        center.y -= 0.46
        center.z = 0.86
        yaw = 1.15
      } else if (sample) {
        yaw = Math.atan2(sample.position.x - center.x, center.y - sample.position.y) + 0.64
        center.lerp(sample.position, 0.46)
        center.z = 0.18
      } else if (fixed || mode === "follow") {
        center.y -= fixed ? 0.34 : 0.22
        yaw += 0.63
      }
      const targetScale =
        mode === "person"
          ? Math.max(4.5, 3.7 / camera.aspect)
          : include
            ? Math.max(fixed ? 1.65 : 1.32, (fixed ? 2 : 1.5) / camera.aspect)
            : 1

      if (reset) {
        framing = targetScale
        heading = yaw
        controls.target.copy(center)
        camera.position
          .set(0.43, -0.62, 0.18)
          .multiplyScalar(framing * (canvas.clientWidth < 500 ? 1.12 : 1))
          .applyAxisAngle(up, heading)
          .add(center)
      } else {
        const angle =
          Math.atan2(Math.sin(yaw - heading), Math.cos(yaw - heading)) * (1 - Math.exp(-dt * 5))
        heading += angle
        const scale = framing + (targetScale - framing) * (1 - Math.exp(-dt * 7))
        camera.position
          .sub(controls.target)
          .applyAxisAngle(up, angle)
          .multiplyScalar(scale / framing)
        framing = scale
        controls.target.lerp(center, 1 - Math.exp(-dt * 7))
        camera.position.add(controls.target)
      }
      // Clip foreground furniture when the camera passes through a chair.
      camera.near = Math.max(
        0.02,
        camera.position.distanceTo(controls.target) -
          (mode === "person" ? 1.1 : include ? 0.58 : 0.44),
      )
    }
    if (view === "room") camera.near = 0.05
    camera.updateProjectionMatrix()
    controls.update()
    renderer.render(scene, camera)
    reset = false
  }
  renderer.setAnimationLoop(draw)
  return { update, select }
}
