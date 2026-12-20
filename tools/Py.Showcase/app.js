import { viewer } from './scene.js'

const $ = id => document.getElementById(id)
const text = (id, value) => { $(id).textContent = value }
const show = (id, on) => { $(id).hidden = !on }
const make = (tag, label, parent) => {
  const el = document.createElement(tag)
  el.textContent = label
  if (parent) parent.append(el)
  return el
}
const displayError = e => {
  show('error', true)
  text('error', e.message || String(e))
  console.error(e)
}
let dirtyShot = false
let engine
async function createEngine() {
  const assets = {}
  for (const [name,base64] of Object.entries(data.files)) {
    const bytes = Uint8Array.from(atob(base64), c => c.charCodeAt(0))
    const type = name.endsWith('.js') ? 'text/javascript' : 'application/wasm'
    assets[name] = URL.createObjectURL(new Blob([bytes],{type}))
  }
  const {dotnet} = await import(assets['dotnet.js'])
  const {getConfig,getAssemblyExports} = await dotnet.withResourceLoader((kind,name) => {
    if (!assets[name]) throw Error('Missing embedded resource ' + name)
    return assets[name]
  }).create()
  const exports = await getAssemblyExports(getConfig().mainAssemblyName)
  delete data.files
  return exports.Entry.Run
}
const pad = n => String(n).padStart(2, '0')
const fmt = v => Math.abs(v) < .005 ? '0' : Number(v.toFixed(2)).toLocaleString('en-US')
const clamp = (x, a, b) => Math.max(a, Math.min(x, b))
let data, view, page, scene, take, selected, frame, clock, playing, meters
let prevTime, stageIndex, pending = 0, level = 1, round, hint, knobs, attempts = 0
const completed = new Set()
const clearPrefix = 'py-arcade-clear-v2/'
try {
  for (const k of JSON.parse(localStorage.getItem('py-arcade-v1') || '[]')) {
    if (typeof k === 'string') completed.add(k)
  }
} catch {}

function readClears() {
  try {
    for (const game of data.games) {
      for (let n = 1; n <= data.levels; n++) {
        const key = game.id+'/'+n
        if (localStorage.getItem(clearPrefix+key) === '1') completed.add(key)
      }
    }
  } catch {}
}

async function start() {
  const bytes = Uint8Array.from(atob($('recording').textContent), ch => ch.charCodeAt(0))
  const stream = new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'))
  data = await new Response(stream).json()
  readClears()
  addEventListener('storage',e => {
    if (!e.key?.startsWith(clearPrefix) || e.newValue !== '1') return
    completed.add(e.key.slice(clearPrefix.length))
    if (page === 'arcade') progress()
  })
  const groups = [...new Set(data.stages.map(s => s.group))]
  data.stages.sort((a,b) => groups.indexOf(a.group) - groups.indexOf(b.group))
  $('recording').remove()
  view = viewer($('viewport'))
  $('level').max = data.levels
  text('levelCount',data.levels)
  $('browse').onclick = openMap
  $('closeMap').onclick = () => $('map').close()
  for (const tab of ['lab','arcade','unity']) $(tab).onclick = () => switchPage(tab)
  $('search').oninput = list
  $('play').onclick = toggle
  $('seek').oninput = () => seek(+$('seek').value)
  $('restart').onclick = replay
  $('prev').onclick = () => change(-1)
  $('next').onclick = () => change(1)
  $('reset').onclick = view.reset
  $('full').onclick = () => $('stage').classList.toggle('expanded')
  $('lower').onclick = () => setLevel(level-1)
  $('upper').onclick = () => setLevel(level+1)
  $('level').onchange = () => setLevel(+$('level').value)
  $('run').onclick = () => fire(true)
  $('advance').onclick = () => setLevel(level + 1)
  $('hint').onclick = () => {
    if (!hint) return
    knobs.forEach((k, i) => k.set(i ? hint.y : hint.x))
    text('result','Solution loaded. Play the shot to see how it works.')
  }
  $('retry').onclick = () => {
    stop()
    seek(0)
    round = null
    dirtyShot = true
    show('advance',false)
    text('result','Adjust both controls and play again.')
    text('outcome','Ready')
  }
  addEventListener('keydown', e => {
    if (e.key === 'Escape') $('stage').classList.remove('expanded')
    if (page === 'unity' || ['INPUT','SELECT','BUTTON'].includes(e.target.tagName)) return
    if (e.code === 'Space') { e.preventDefault(); toggle() }
    if (e.key === 'ArrowRight' || e.key === 'ArrowLeft') {
      e.preventDefault()
      seek(frame + (e.key === 'ArrowRight' ? 1 : -1))
    }
  })
  addEventListener('hashchange', navigate)
  navigate()
  requestAnimationFrame(loop)
}

function navigate() {
  const [id,n] = location.hash.slice(1).split('/')
  if ($('map').open) $('map').close()
  switchPage(data.games.some(g => g.id === id) ? 'arcade' : id === 'unity' ? 'unity' : 'lab', id, +n)
}

function entries() {
  return page === 'arcade' ? data.games : data.stages
}

function switchPage(tab, id, n) {
  ++pending
  page = tab
  round = null
  for (const p of ['lab','arcade','unity']) $(p).classList.toggle('chosen', tab === p)
  const lab = tab === 'lab', arcade = tab === 'arcade'
  for (const name of ['stage','pager','help','meters']) show(name, tab !== 'unity')
  show('game', arcade)
  show('variants', lab)
  show('unityContent', tab === 'unity')
  $('search').value = ''
  show('advance',false)
  $('search').placeholder = arcade ? 'Find a game' : 'Find a scene'
  $('search').parentElement.hidden = tab === 'unity'
  text('tipTitle',lab ? 'Designer note' : arcade ? 'How to play' : 'Controls')
  text('outcome',lab ? 'Result' : arcade ? 'Ready' : 'Play Mode')
  text('mode', tab === 'unity' ? 'Unity Playground' : lab ? 'Recorded in Py' : 'Py · WebAssembly')
  if (tab === 'unity') return showUnity()
  setScene(Math.max(0, entries().findIndex(s => s.id === id)), n)
}

function list() {
  const root = $('list')
  root.replaceChildren()
  const filter = $('search').value.trim().toLowerCase()
  const groups = new Map()
  entries().forEach((s, index) => {
    if (![s.group,s.title,s.description,s.mission,...s.api||[]].join(' ').toLowerCase().includes(filter)) return
    const group = s.group || 'Games'
    if (!groups.has(group)) groups.set(group, [])
    groups.get(group).push([index,s])
  })
  let n = 0
  for (const [title, rows] of groups) {
    make('h3',title,root)
    for (const [index, s] of rows) {
      const item = make('button',s.title,root)
      item.prepend(make('span',pad(++n)))
      item.classList.toggle('active', scene === s)
      if (scene === s) item.setAttribute('aria-current','true')
      item.onclick = () => setScene(index)
    }
  }
  if (!n) make('p','No matches',root)
}

function change(direction) {
  const length = entries().length
  setScene((stageIndex + direction + length) % length)
}

function setScene(i, n = 1) {
  ++pending
  stageIndex = i
  scene = entries()[i]
  take = null
  stop()
  if (page === 'lab') history.replaceState(null,'','#'+scene.id)
  list()
  const active = $('list').querySelector('.active')
  if (active) {
    const aside = active.closest('aside')
    if (innerWidth <= 730) aside.scrollLeft = active.offsetLeft - aside.clientWidth / 2 + active.offsetWidth / 2
    else if (active.offsetTop > aside.scrollTop + aside.clientHeight - 55 || active.offsetTop < aside.scrollTop)
      aside.scrollTop = active.offsetTop - aside.clientHeight / 2
  }
  text('title',scene.title)
  text('description',scene.description || scene.mission)
  text('genre',page === 'lab' ? scene.group : 'Arcade · ' + (data.levels + ' levels'))
  text('control',scene.control || 'Set your shot')
  $('parameters').querySelector('.eyebrow').textContent = page === 'lab' ? 'Experiment' : 'Controls'
  text('recipe',scene.recipe || 'Set each slider and press Play shot. If the attempt misses, adjust one setting and try again. Show solution loads a tested pair of inputs.')
  show('code',page === 'lab')
  $('api').replaceChildren()
  for (const entry of scene.api || []) make('code',entry,$('api'))
  if (page === 'arcade') return setLevel(n)
  $('variants').replaceChildren()
  scene.takes.forEach((t,i) => {
    const b = make('button',t.label,$('variants'))
    b.onclick = () => choose(i)
  })
  choose(0)
}

function choose(i) {
  const next = scene.takes[i]
  const at = take && !playing ? Math.min(frame, next.frames.length - 1) : 0
  const animate = !take ? !matchMedia('(prefers-reduced-motion: reduce)').matches : playing
  selected = i
  Array.from($('variants').children).forEach((b,k) => {
    b.classList.toggle('selected', k === selected)
    b.setAttribute('aria-pressed',k === i)
  })
  text('result',next.result)
  load(next, animate, at)
}

function load(t,animate,at = 0) {
  take = t
  view.load(t)
  $('meters').replaceChildren()
  $('seek').max = t.frames.length-1
  meters = t.meters.map((m,i) => {
    const el = make('div','',$('meters'))
    el.className = 'meter'
    make('span',m,el)
    const val = make('strong','',el)
    const samples = t.readings.map(row => row[i])
    const lo = Math.min(...samples), hi = Math.max(...samples)
    const pts = samples.map((v,j) => (j * 100 / (samples.length-1)).toFixed(2) + ',' + (32 - (hi===lo ? 12 : 28*(v-lo)/(hi-lo))).toFixed(2)).join(' ')
    const color = ['#59dcbd','#ffab73','#80adff'][i%3]
    el.insertAdjacentHTML('beforeend',`<svg viewBox="0 0 100 38" preserveAspectRatio="none" aria-hidden="true"><polygon points="0,38 ${pts} 100,38" fill="${color}" opacity=".09"/><polyline points="${pts}" fill="none" stroke="${color}" stroke-width="1.5" vector-effect="non-scaling-stroke"/><path d="M0 0v38" stroke="white" opacity=".8" vector-effect="non-scaling-stroke"/></svg>`)
    return [val,el.querySelector('path')]
  })
  text('info',`${t.frames.length} frames · ${t.fps} fps · ${view.gpu ? '3D' : '2D fallback'}`)
  seek(at)
  if (animate) play()
}

function render(at) {
  if (!take) return
  if (at !== frame) {
    frame = at
    $('seek').value = frame
    text('time', (frame/take.fps).toFixed(2) + ' / ' + ((take.frames.length-1)/take.fps).toFixed(2) + 's')
    text('note',take.notes[frame])
    meters.forEach(([value,marker],i) => {
      value.textContent = fmt(take.readings[frame][i])
      marker.setAttribute('transform','translate('+(100*frame/(take.frames.length-1))+')')
    })
  }
  view.draw(at)
}

function loop(now) {
  const delta = Math.min(.12, (now - (prevTime ?? now)) / 1000)
  prevTime = now
  if (page !== 'unity' && take) {
    if (playing) {
      clock += delta * take.fps * +$('speed').value
      if (clock >= take.frames.length) {
        if (page === 'arcade') {
          stop()
          finish()
          clock = take.frames.length-1
        } else if (clock >= take.frames.length + take.fps*.85) clock = 0
      }
    }
    render(Math.min(take.frames.length - 1,Math.floor(clock)))
  }
  requestAnimationFrame(loop)
}

function stop() {
  playing = false
  text('play','▶')
  $('play').setAttribute('aria-label','Play')
}
function play() {
  playing = true
  text('play','Ⅱ')
  $('play').setAttribute('aria-label','Pause')
}
function seek(to) {
  if (!take) return
  stop()
  frame = -1
  clock = clamp(to,0,take.frames.length - 1)
  render(clock)
  if (clock === take.frames.length-1 && page === 'arcade') finish()
}
function replay() { if (take) { seek(0); play() } }
function toggle() {
  if (page === 'arcade' && dirtyShot) return fire(true)
  if (!take) return
  if (playing) stop()
  else if (frame >= take.frames.length-1) replay()
  else play()
}

function setLevel(n) {
  level = clamp(Math.round(n)||1,1,data.levels)
  history.replaceState(null,'','#'+scene.id+(level > 1 ? '/'+level : ''))
  $('shots').replaceChildren()
  show('history',false)
  $('history').open = false
  hint = null
  $('level').value = level
  $('lower').disabled = level === 1
  $('upper').disabled = level === data.levels
  attempts = 0
  $('knobs').replaceChildren()
  knobs = [scene.x,scene.y].map((name,i) => {
    const label = make('label',name,$('knobs'))
    const output = make('output','',label)
    const field = make('input','',$('knobs'))
    field.id = 'slider'+i
    label.htmlFor = field.id
    field.type = 'range'
    field.min = 0
    field.max = 100
    const get = () => +field.value
    field.oninput = () => {
      output.textContent = get()
      dirtyShot = true
      show('advance',false)
      round = null
      stop()
      text('outcome','Ready')
      text('result','Press Play shot to test the new settings.')
    }
    const set = n => { field.value = n; field.oninput() }
    set(50)
    return {set,get}
  })
  fire(false)
}

async function fire(animate) {
  const id = ++pending
  const [x,y] = knobs.map(k => k.get())
  stop()
  round = null
  dirtyShot = false
  show('advance',false)
  $('run').disabled = $('hint').disabled = true
  try {
    if (!engine) {
      text('outcome','Starting the engine')
      text('result','Loading the offline Py runtime…')
      engine = createEngine()
    }
    const run = await engine
    if (id !== pending) return
    const next = JSON.parse(run(scene.id,level,x,y))
    if (id !== pending) return
    hint = next.hint
    if (animate) attempts++
    round = animate ? {...next.round, x, y, number:attempts} : null
    dirtyShot = !animate
    text('outcome',animate ? 'In motion' : 'Ready')
    text('result',animate ? 'Watch the result or scrub to the end.' : 'Choose your settings and press Play shot.')
    load(next.round.film, animate)
    progress()
  } catch (e) { displayError(e) }
  finally {
    if (id === pending) $('run').disabled = $('hint').disabled = false
  }
}
function progress() {
  const total = [...completed].filter(key => key.startsWith(scene.id+'/')).length
  text('progress',`${total}/${data.levels} cleared`)
  text('control',attempts ? `Attempt ${attempts}` : 'Set your shot')
  if ($('map').open) updateMap()
}
function openMap() {
  text('mapTitle',scene.title)
  const grid = $('grid')
  grid.replaceChildren()
  let current
  for (let n = 1; n <= data.levels; n++) {
    const el = make('button',n,grid)
    if (level === n) {
      el.setAttribute('aria-current','step')
      current = el
    }
    el.onclick = () => {
      $('map').close()
      if (n !== level) setLevel(n)
    }
  }
  updateMap()
  $('map').showModal()
  current.focus()
  current.scrollIntoView({block:'center'})
}
function updateMap() {
  let firstOpen, count = 0
  for (const el of $('grid').children) {
    const n = el.textContent
    const cleared = completed.has(scene.id+'/'+n)
    if (cleared) count++
    else firstOpen ??= el
    el.classList.toggle('cleared',cleared)
    el.setAttribute('aria-label',`Level ${n}, ${cleared ? 'cleared' : 'open'}`)
  }
  text('mapScore',`${count} of ${data.levels} cleared`)
  show('resume',!!firstOpen)
  $('resume').onclick = () => firstOpen?.click()
}
function rememberShot() {
  if (round.recorded) return
  round.recorded = true
  const {number, x, y, won, feedback} = round
  const btn = make('button','')
  make('strong',`#${number} · ${won ? 'Clear' : 'Miss'} · ${x} / ${y}  ↺`,btn)
  btn.append(feedback || round.film.result)
  btn.title = `Restore ${scene.x} ${x}, ${scene.y} ${y}`
  btn.onclick = () => {
    knobs[0].set(x)
    knobs[1].set(y)
    seek(0)
    text('result',`Attempt ${number} restored. Adjust the controls or play again.`)
  }
  $('shots').prepend(btn)
  if ($('shots').children.length > 5) $('shots').lastElementChild.remove()
  show('history',true)
}
function finish() {
  if (!round) return
  rememberShot()
  text('outcome',round.won ? 'Level cleared' : 'Try again')
  text('result',round.feedback || round.film.result)
  if (round.won) {
    show('advance',level < data.levels)
    const key = scene.id+'/'+level
    if (completed.has(key)) return
    completed.add(key)
    try { localStorage.setItem(clearPrefix+key,'1') } catch {}
    progress()
  }
}

function showUnity() {
  stop()
  history.replaceState(null,'','#unity')
  $('list').replaceChildren()
  make('h3','Sample', $('list'))
  make('button','Playground',$('list')).className = 'active'
  text('genre','Unity · ECS')
  text('title','Playground')
  text('description','Build a SubScene, tune the settings assets and test the character and vehicle together.')
  $('parameters').querySelector('.eyebrow').textContent = 'Sample'
  text('control','Universal 3D')
  $('unityContent').replaceChildren()
  if (data.screenshot) {
    const img = make('img','',$('unityContent'))
    img.alt = 'Unity Game camera showing the blue runner, yellow car, crates, balls and ramp in the Py Playground.'
    img.src = data.screenshot
  }
  const ol = make('ol','',$('unityContent'))
  for (const s of [
    'In Package Manager, install Py from unity/com.iafahim.py/package.json. Enable Entities, Entities Graphics and the Input System.',
    'Import Playground from the package Samples tab. Select py Playground → Build Scene.',
    'Under Playground/Settings, change Ball restitution, Player jump or Car suspension. Save and enter Play Mode to test the change.',
    'Stop Play Mode before editing the assets again. Rebuild Scene resets the objects and retains the settings.'
  ]) make('li',s,ol)
  text('result','The main scene owns the camera and lighting. Open the Playground Objects SubScene to move the obstacles.')
  text('recipe','Use WASD and Space for the runner. Drive with the arrow keys and use Right Shift for the handbrake.')
  const details = make('details','',$('unityContent'))
  make('summary','Runtime and renderer licenses',details)
  make('pre',data.licenses.join('\n\n'),details)
  text('info',data.screenshot ? 'Unity Play Mode · Game camera capture' : 'See docs/UNITY.md for setup details.')
  show('code',true)
  $('api').replaceChildren()
  for (const name of ['PyWorldAuthoring','PyBodyAsset','PyCharacterAsset','PyVehicleAsset']) make('code',name,$('api'))
}

start().catch(displayError)
