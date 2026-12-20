import { build } from 'esbuild'
import { gzipSync } from 'node:zlib'
import { readFileSync, readdirSync, mkdirSync, mkdtempSync, writeFileSync, rmSync } from 'node:fs'
import { join, resolve } from 'node:path'
import { execFileSync } from 'node:child_process'

const read = path => readFileSync(path, 'utf8')
const run = (...args) => execFileSync('dotnet', args, { stdio: 'inherit' })
mkdirSync('dist', { recursive: true })
const target = 'dist/Py-Showcase.html'
const temp = mkdtempSync(resolve('dist/publish-'))
try {
  run('publish', '../Py.Browser', '-c', 'Release', '-o', temp)
  const json = join(temp,'takes.json')
  run('run', '-c', 'Release', '--', 'record', json)
  const data = JSON.parse(read(json))
  const screenshot = process.env.PY_PLAYGROUND
  if (screenshot) data.screenshot = 'data:image/png;base64,' + readFileSync(screenshot).toString('base64')
  data.files = {}
  const dir = join(temp, 'wwwroot', '_framework')
  for (const name of readdirSync(dir).sort()) {
    if (!/\.(js|wasm)$/.test(name)) continue
    const path = join(dir, name)
    const bytes = name.endsWith('.js') ? Buffer.from(read(path).replaceAll('import.meta.url','document.baseURI')) : readFileSync(path)
    data.files[name] = bytes.toString('base64')
  }
  const { project } = JSON.parse(read('../Py.Browser/obj/project.assets.json'))
  const pack = project.frameworks['net10.0'].downloadDependencies.find(d => d.name.endsWith('.Mono.browser-wasm'))
  const root = join(project.restore.packagesPath,pack.name.toLowerCase(),pack.version.slice(1).split(',')[0])
  data.licenses = [read('node_modules/three/LICENSE'), read(join(root,'LICENSE.TXT')), read(join(root,'THIRD-PARTY-NOTICES.TXT'))]
  const payload = gzipSync(JSON.stringify(data), {level:9}).toString('base64')
  const js = await build({entryPoints:['app.js'], bundle:true, write:false, minify:true, legalComments:'inline', target:'es2022'})
  const html = read('index.html').replace('/*STYLE*/', () => read('style.css'))
    .replace('/*CODE*/', () => js.outputFiles[0].text.replaceAll('</script', '<\\/script'))
    .replace('DATA_PAYLOAD', payload)
  writeFileSync(target, html)
  console.log(target, Math.ceil(Buffer.byteLength(html) / 1024), 'KiB', data.stages.length, 'experiments', data.games.length, 'games')
} finally {
  rmSync(temp, { recursive:true, force:true })
}
