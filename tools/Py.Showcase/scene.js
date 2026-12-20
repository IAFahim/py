import * as T from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js'

const palette = {
  amber: '#ffad3a', teal: '#20c9ad', blue: '#3987f3', coral: '#ff5d40',
  violet: '#a982ff', lime: '#b7ed56', slate: '#6b85a1', ground: '#354755',
  white: '#e9f1f7', dark: '#18232e', glass: '#69cefc'
}
const paint = c => palette[c] || c
const vector = a => new T.Vector3(...a)
const up = new T.Vector3(0, 1, 0)

function form(shape, mesh) {
  const [x, y, z] = shape.size
  const color = shape.color
  const box = (a, b, c, tone = color) => mesh(new RoundedBoxGeometry(a, b, c, 1, Math.min(.085, .09 * Math.min(a, b, c))), tone)
  const cylinder = (r, h, tone = color) => mesh(new T.CylinderGeometry(r, r, h, 28), tone)
  switch (shape.kind) {
    case 'link': cylinder(x / 2, 1); break
    case 'ball': mesh(new T.SphereGeometry(x / 2, 26, 18), color); break
    case 'ring': mesh(new T.TorusGeometry(x / 2, Math.max(.008, y / 2), 8, 64), color).rotation.x = Math.PI / 2; break
    case 'cylinder': cylinder(x / 2, y).scale.z = z / x; break
    case 'character':
    case 'capsule':
      mesh(new T.CapsuleGeometry(x / 2, Math.max(0, y - x), 10, 24), color)
      if (shape.kind === 'character') {
        box(.72 * x, .21 * y, .42 * z, 'dark').position.set(0, .23 * y, .32 * z)
        box(.53 * x, .045 * y, .04 * z, 'white').position.set(0, .24 * y, .54 * z)
        cylinder(x * .515, y * .09, 'white').position.y = -.12 * y
      }
      break
    case 'car':
      box(x, y * .58, z).position.y = -.12 * y
      box(x * .82, y * .39, z * .57, 'dark').position.set(0, y * .28, -.04 * z)
      box(x * .78, y * .08, z * .49).position.set(0, y * .46, -.04 * z)
      for (const side of [-1, 1]) {
        for (const end of [-1, 1]) {
          const wheel = cylinder(y * .28, x * .16, 'dark')
          wheel.rotation.z = Math.PI / 2
          wheel.position.set(side * .488 * x, -.27 * y, end * .32 * z)
          const hub = cylinder(.14 * y, .17 * x, 'slate')
          hub.rotation.z = Math.PI / 2
          hub.position.copy(wheel.position)
          box(.23 * x, .12 * y, .035 * z, end === 1 ? 'white' : 'coral').position.set(side * .29 * x, 0, end * .49 * z)
        }
      }
      break
    default: box(x, y, z)
  }
}

function software(canvas, camera) {
  const ctx = canvas.getContext('2d')
  return (take, frame) => {
    const w = canvas.width, h = canvas.height
    ctx.clearRect(0, 0, w, h)
    camera.updateMatrixWorld()
    const xy = v => {
      v.project(camera)
      return [(v.x + 1) * w / 2, (1 - v.y) * h / 2, v.z]
    }
    const draw = []
    const polygon = (points, fill, alpha, light) => {
      const view = points.map(xy)
      if (view.some(v => Math.abs(v[2]) > 1)) return
      draw.push([view.reduce((n, v) => n + v[2], 0) / view.length, () => {
        ctx.beginPath()
        view.forEach(p => ctx.lineTo(p[0], p[1]))
        ctx.closePath()
        ctx.globalAlpha = alpha
        ctx.fillStyle = new T.Color(fill).multiplyScalar(light).getStyle()
        ctx.fill()
        ctx.strokeStyle = '#1a293455'
        ctx.stroke()
      }])
    }
    take.shapes.forEach((shape, i) => {
      const data = frame[i]
      if (!data.length) return
      const center = vector(data), q = new T.Quaternion().fromArray(data, 3)
      const [x, y, z] = shape.size
      const c = paint(shape.color)
      const at = (a, b, d) => new T.Vector3(a, b, d).applyQuaternion(q).add(center)
      const alpha = shape.color === 'glass' ? .33 : 1
      if (shape.kind === 'box' || shape.kind === 'car') {
        const v = Array.from({length: 8}, (_, n) => at(n & 1 ? x/2 : -x/2, n & 2 ? y/2 : -y/2, n & 4 ? z/2 : -z/2))
        ;[[0,1,5,4],[0,2,3,1],[4,5,7,6],[0,4,6,2],[1,3,7,5],[2,6,7,3]].forEach((face, j) => polygon(face.map(k => v[k].clone()), c, alpha, [.42,.72,.65,.5,.6,1][j]))
      } else {
        const [a,b,d] = xy(center.clone())
        const width = Math.max(1, h * x / (2 * camera.position.distanceTo(center) * Math.tan(camera.fov * Math.PI / 360)))
        const ends = shape.kind === 'link' ? [xy(center), xy(vector(data.slice(3)))] :
          [xy(at(0, Math.max(0,y-x)/2,0)),xy(at(0, -Math.max(0,y-x)/2,0))]
        draw.push([d, () => {
          ctx.globalAlpha = alpha
          ctx.beginPath()
          ctx.fillStyle = ctx.strokeStyle = c
          if (shape.kind === 'ball') {
            ctx.arc(a, b, width / 2, 0, Math.PI * 2)
            ctx.fill()
          } else if (shape.kind === 'ring') {
            ctx.ellipse(a,b,width/2,width*.24,0,0,Math.PI*2)
            ctx.lineWidth = 2
            ctx.stroke()
          } else {
            ctx.lineCap = 'round'
            ctx.lineWidth = width
            ctx.moveTo(...ends[0])
            ctx.lineTo(...ends[1])
            ctx.stroke()
          }
          ctx.lineWidth = 1
        }])
      }
    })
    draw.sort((a,b) => b[0]-a[0]).forEach(e => e[1]())
  }
}

export function viewer(container) {
  const canvas = document.createElement('canvas')
  container.append(canvas)
  const camera = new T.PerspectiveCamera(42, 1, .025, 1400)
  const controls = new OrbitControls(camera, canvas)
  controls.enablePan = false
  controls.maxPolarAngle = Math.PI * .95
  const scene = new T.Scene()
  const context = canvas.getContext('webgl2', {antialias:true, alpha:true})
  const renderer = context && new T.WebGLRenderer({canvas, context, alpha:true, antialias:true})
  const fallback = !renderer && software(canvas, camera)
  const key = new T.DirectionalLight(0xffefd9, 2.35)
  const rim = new T.DirectionalLight(0xc8ddff, 1.4)
  rim.position.set(-3, 5, -7)
  scene.add(new T.HemisphereLight(0xe4f3ff,0x9dabc7,1.65), key, key.target, rim)
  const grid = new T.GridHelper(120, 120, 0x71899b, 0x607988)
  grid.material.transparent = true
  grid.material.opacity = .21
  grid.material.depthWrite = false
  scene.add(grid)
  if (renderer) {
    renderer.shadowMap.enabled = true
    renderer.shadowMap.type = T.PCFShadowMap
    key.castShadow = true
    key.shadow.mapSize.set(1024, 1024)
    key.shadow.bias = -.0004
    key.shadow.normalBias = .013
  }
  let take, actors = [], index = 0, dirty = true
  function reset() {
    if (!take) return
    const focus = vector(take.focus)
    const offset = vector(take.eye).sub(focus)
    controls.target.copy(focus)
    controls.minDistance = offset.length() * .2
    controls.maxDistance = offset.length() * 4
    camera.position.copy(focus).addScaledVector(offset, Math.max(1, 1.3 / camera.aspect))
    controls.update()
    dirty = true
  }
  function resize() {
    const {clientWidth:w, clientHeight:h} = container
    if (!w || !h) return
    camera.aspect = w / h
    camera.updateProjectionMatrix()
    if (renderer) {
      renderer.setPixelRatio(Math.min(devicePixelRatio, 1.75))
      renderer.setSize(w, h)
    } else {
      canvas.width = w
      canvas.height = h
    }
    reset()
  }
  new ResizeObserver(resize).observe(container)
  controls.addEventListener('change', () => dirty = true)
  function load(next) {
    for (const group of actors) {
      scene.remove(group)
      group.children.forEach(m => {
        m.geometry.dispose()
        m.material.dispose()
      })
    }
    take = next
    const center = vector(take.focus)
    const r = Math.max(6, vector(take.eye).distanceTo(center) * .82)
    key.position.copy(center).addScaledVector(new T.Vector3(-.65, 1.75, 1.15), r)
    key.target.position.copy(center)
    Object.assign(key.shadow.camera, {left:-r, right:r, top:r, bottom:-r, near:.1, far:5*r})
    key.shadow.camera.updateProjectionMatrix()
    grid.position.set(Math.round(center.x), .008, Math.round(center.z))
    grid.scale.setScalar(Math.max(1,Math.round(r/36)))
    actors = take.shapes.map(shape => {
      const group = new T.Group()
      if (renderer) form(shape, (geometry, tone) => {
        const glass = tone === 'glass'
        const mesh = new T.Mesh(geometry, new T.MeshStandardMaterial({color:paint(tone), roughness:.6, metalness:.1, transparent:glass, opacity:glass ? .32 : 1, depthWrite:!glass}))
        mesh.castShadow = !glass && tone !== 'ground' && shape.kind !== 'ring'
        mesh.receiveShadow = !glass
        group.add(mesh)
        return mesh
      })
      scene.add(group)
      return group
    })
    index = -1
    resize()
  }
  const axis = new T.Vector3()
  function draw(at) {
    if (!take || (at === index && !dirty)) return
    index = at
    dirty = false
    const frame = take.frames[at]
    if (!renderer) return fallback(take, frame)
    for (let i = 0; i < actors.length; i++) {
      const a = actors[i], pose = frame[i]
      a.visible = !!pose.length
      if (!a.visible) continue
      a.position.fromArray(pose)
      if (pose.length === 6) {
        axis.fromArray(pose, 3).sub(a.position)
        a.scale.y = axis.length()
        a.position.addScaledVector(axis, .5)
        if (a.scale.y > 1e-6) a.quaternion.setFromUnitVectors(up, axis.normalize())
        else a.visible = false
      } else a.quaternion.fromArray(pose, 3)
    }
    renderer.render(scene, camera)
  }
  return {load, draw, reset, gpu:!!renderer}
}
