import assert from 'node:assert/strict'
import { resolve } from 'node:path'
import { pathToFileURL } from 'node:url'
import { chromium } from 'playwright-core'

const browser = await chromium.launch({
  executablePath: process.env.PY_CHROME,
  channel: process.env.PY_CHROME ? undefined : 'chrome',
  args: ['--enable-unsafe-swiftshader']
})
const problems = []
const page = await browser.newPage({ viewport: { width: 1366, height: 850 }, offline:true })
page.on('pageerror',e => problems.push(e.message))
page.on('request', req => {
  if (/^https?:/.test(req.url())) problems.push(req.url())
})
try {
  const url = pathToFileURL(resolve('dist/Py-Showcase.html')).href
  await page.goto(url)
  await page.waitForSelector('#meters strong')
  const coverage = await page.evaluate(async full => {
    const get = id => document.getElementById(id)
    const tick = () => new Promise(resolve => setTimeout(resolve,0))
    const require = (condition,label) => {
      if (!condition) throw Error(get('title').textContent + ' — ' + label)
    }
    const seek = to => {
      get('seek').value = to
      get('seek').dispatchEvent(new Event('input'))
    }
    let experiments = 0, takes = 0, games = 0, rounds = 0
    const items = () => get('list').querySelectorAll('button')
    const engineReady = async () => {
      for (let tries = 0; tries < 1000 && get('run').disabled; tries++) await tick()
      require(!get('run').disabled && get('error').hidden, get('error').textContent || 'engine timeout')
    }
    for (let i = 0; i < items().length; i++) {
      items()[i].click()
      experiments++
      for (const option of get('variants').children) {
        option.click()
        seek(+get('seek').max / 2)
        require(get('result').textContent && get('meters').children.length >= 2, 'missing measurements')
        takes++
      }
      await tick()
    }
    get('arcade').click()
    await engineReady()
    for (let i = 0; i < items().length; i++) {
      items()[i].click()
      await engineReady()
      games++
      const last = +get('level').max
      for (const level of full ? Array.from({ length:last },(_,j) => j+1) : [1,last]) {
        get('level').value = level
        get('level').dispatchEvent(new Event('change'))
        await engineReady()
        get('hint').click()
        get('run').click()
        await engineReady()
        seek(get('seek').max)
        require(get('outcome').textContent === 'Level cleared','solution failed at level '+level)
        if (rounds === 0) {
          const x = get('slider0').value
          seek(0)
          seek(get('seek').max)
          require(get('shots').children.length === 1,'duplicate shot')
          get('slider0').value = x === '0' ? '100' : '0'
          get('slider0').dispatchEvent(new Event('input'))
          get('shots').firstElementChild.click()
          require(get('slider0').value === x && get('advance').hidden,'restore settings')
          get('browse').click()
          require(get('grid').children.length === last && get('grid').children[0].classList.contains('cleared'),'level map')
          get('resume').click()
          await engineReady()
          require(get('level').value === '2' && get('history').hidden && !get('map').open,'resume level')
        }
        rounds++
      }
    }
    get('unity').click()
    require(!get('unityContent').hidden && get('unityContent').querySelector('li'), 'missing Unity walkthrough')
    return {experiments,takes,games,rounds}
  },process.argv.includes('--all'))
  assert.ok(coverage.experiments >= 21 && coverage.takes >= 47 && coverage.games >= 16)
  await page.setViewportSize({ width:390, height:844 })
  await page.goto(url+'#sky-hop/198')
  await page.waitForFunction(() => document.getElementById('level').value === '198' && !document.getElementById('run').disabled)
  await page.reload()
  await page.waitForSelector('#game #hint:enabled')
  assert.equal(await page.inputValue('#level'),'198')
  await page.click('#browse')
  assert.equal(await page.locator('#grid [aria-current]').textContent(),'198')
  assert.equal(await page.locator('#grid button').first().getAttribute('class'),'cleared')
  assert.ok(await page.evaluate(() => document.getElementById('map').scrollWidth <= innerWidth))
  await page.locator('#grid button').last().click()
  assert.equal(await page.inputValue('#level'),'200')
  assert.equal(await page.isDisabled('#upper'),true)
  await page.click('#lab')
  assert.equal(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth), true)
  const tabs = await browser.newContext({ offline:true, reducedMotion:'reduce' })
  const a = await tabs.newPage()
  const b = await tabs.newPage()
  await Promise.all([a.goto(url+'#sky-hop'),b.goto(url+'#sky-hop/2')])
  for (const tab of [a,b]) {
    await tab.waitForSelector('#game #hint:enabled')
    await tab.click('#hint')
    await tab.click('#run')
    await tab.waitForSelector('#game #run:enabled')
    await tab.evaluate(() => {
      document.getElementById('browse').click()
      const seek = document.getElementById('seek')
      seek.value = seek.max
      seek.dispatchEvent(new Event('input'))
    })
    assert.equal(await tab.locator('#grid [aria-current]').getAttribute('class'),'cleared')
  }
  await a.waitForFunction(() => document.querySelectorAll('#grid .cleared').length === 2)
  await a.click('#resume')
  assert.equal(await a.inputValue('#level'),'3')
  await b.reload()
  await b.waitForSelector('#game #hint:enabled')
  assert.equal(await b.textContent('#progress'),'2/200 cleared')
  await tabs.close()
  assert.deepEqual(problems, [])
  console.log('Offline browser checks passed',coverage)
} finally {
  await browser.close()
}
