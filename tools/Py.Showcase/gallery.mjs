import assert from 'node:assert/strict'
import { readFileSync, writeFileSync } from 'node:fs'
import { resolve } from 'node:path'
import { pathToFileURL } from 'node:url'
import { gunzipSync } from 'node:zlib'
import { chromium } from 'playwright-core'

const player = 'dist/Py-Showcase.html'
const gallery = 'dist/Gallery.html'
const payload = readFileSync(player,'utf8').match(/<script id="recording"[^>]*>([^<]+)<\/script>/)[1]
const data = JSON.parse(gunzipSync(Buffer.from(payload,'base64')))
const url = path => pathToFileURL(resolve(path)).href
const moments = {
  impact:.105, rebound:.42, sensor:.37, gates:.58, rewind:.76, sweeper:.4, tumble:.5, masonry:.27,
  buoyancy:.58, 'jump-hold':.48, 'stair-climb':.49, 'rope-release':.42, 'platform-carry':.46,
  braking:.51, 'steering-gates':.65, suspension:.32, 'car-prediction':.48, 'wind-tunnel':.51,
  'safety-net':.5, swing:.46, 'thin-wall':.62, 'sky-hop':.43, 'park-it':.61, 'one-bank':.44,
  'precision-demolition':.74, 'ring-drop':.44, 'double-dash':.51, slalom:.54, crosswind:.52,
  'ice-house':.35, intercept:.82
}
const items = []
const browser = await chromium.launch({
  executablePath: process.env.PY_CHROME,
  channel: process.env.PY_CHROME ? undefined : 'chrome',
  args: ['--enable-unsafe-swiftshader']
})
const problems = []
try {
  const page = await browser.newPage({viewport:{width:1280,height:805}, offline:true, reducedMotion:'reduce'})
  page.on('pageerror', e => problems.push(e.message))
  page.on('request', req => { if (/^https?:/.test(req.url())) problems.push(req.url()) })
  await page.goto(url(player))
  await page.waitForSelector('.meter')
  await page.addStyleTag({content:'#tag,#cam{display:none!important}#viewport{height:422px}'})
  for (const family of ['arcade','lab']) {
    await page.locator('#'+family).click()
    const entries = page.locator('#list button')
    for (let i = 0, n = await entries.count(); i < n; i++) {
      await entries.nth(i).click()
      const id = page.url().split('#')[1]
      const game = family === 'arcade'
      const scene = (game ? data.games : data.stages).find(s => s.id === id)
      if (game) {
        await page.locator('#hint').click()
        await page.locator('#run').click()
        await page.waitForSelector('#hint:enabled')
      } else if (id === 'sweeper' || id === 'wind-tunnel') await page.locator('#variants button').last().click()
      await page.locator('#seek').evaluate((el,t) => {
        el.value = Math.round(t * el.max)
        el.dispatchEvent(new Event('input'))
      }, moments[id] ?? .5)
      const image = await page.locator('#viewport').screenshot({type:'jpeg',quality:87})
      items.push({
        id, family, title:scene.title, info:game ? scene.mission : scene.description,
        group:game ? 'Arcade' : scene.group, label:game ? scene.x+' · '+scene.y : scene.control,
        tags:scene.api || [], image:'data:image/jpeg;base64,'+image.toString('base64')
      })
    }
  }
  assert.equal(new Set(items.map(item => item.id)).size, data.games.length + data.stages.length)
  const source = readFileSync('gallery.html','utf8')
  const bundle = JSON.stringify({items,levels:data.levels}).replaceAll('<','\\u003c')
  writeFileSync(gallery,source.replace('GALLERY_PAYLOAD',() => bundle))
  await page.goto(url(gallery))
  await page.waitForSelector('article a')
  assert.equal(await page.locator('article a').count(),items.length)
  await page.locator('#find').fill('restitution')
  assert.ok(await page.locator('article a[href$="#rebound"]').isVisible())
  await page.locator('#find').fill('')
  await page.setViewportSize({width:390,height:844})
  assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth))
  await page.locator('#lab').click()
  assert.equal(await page.locator('article a').count(),data.stages.length)
  await page.locator('#arcade').click()
  assert.equal(await page.locator('article a').count(),data.games.length)
  await page.locator('article a').first().click()
  await page.waitForSelector('#game #hint:enabled')
  assert.equal(await page.locator('#title').textContent(),data.games[0].title)
  assert.deepEqual(problems,[])
  console.log(gallery,items.length,'playable and recorded scenes')
} finally {
  await browser.close()
}
