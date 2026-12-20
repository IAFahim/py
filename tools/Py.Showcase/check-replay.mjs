import assert from 'node:assert/strict'
import { resolve } from 'node:path'
import { pathToFileURL } from 'node:url'
import { chromium } from 'playwright-core'

const path = process.argv[2] ?? '../Py.Replay/bin/Release/net10.0/Py-Replay.html'
const browser = await chromium.launch({
  executablePath: process.env.PY_CHROME,
  channel: process.env.PY_CHROME ? undefined : 'chrome'
})
try {
  for (const [width, height] of [[1360,920], [760,960], [390,844], [320,700]]) {
    const page = await browser.newPage({ viewport: { width, height }, offline: true })
    const errors = []
    page.on('pageerror', error => errors.push(error.message))
    page.on('request', req => {
      if (/^https?:/.test(req.url())) errors.push(req.url())
    })
    await page.goto(pathToFileURL(resolve(path)).href)
    await page.waitForSelector('#drivers button')
    assert.equal(await page.evaluate(() => document.documentElement.scrollWidth), width)
    assert.ok(await page.locator('#throttle i').evaluate(e => e.clientWidth) > 75)
    assert.match(await page.textContent('#pass'), /10,800/)
    const totals = await page.evaluate(() => JSON.parse(document.querySelector('#traces').textContent)
      .map(r => [r.frames.length, r.frames.at(-1).loss, r.resim]))
    assert.deepEqual(totals.map(v => v[0]), [720, 720, 720])
    assert.equal(totals[0][1], 0)
    assert.ok(totals[2][1] > totals[1][1] && totals[1][1] > 0)
    for (let j = 0; j < 3; j++) {
      await page.locator('#tabs button').nth(j).click()
      assert.equal(await page.textContent('#redo'), totals[j][2].toLocaleString('en-US'))
      await page.locator('[data-t="211"]').click()
      assert.match(await page.textContent('#event'), /left/)
      await page.locator('#next').click()
      assert.equal(await page.inputValue('#seek'), '212')
      await page.locator('#previous').click()
      assert.equal(await page.inputValue('#seek'), '211')
      await page.locator('[data-t="247"]').click()
      assert.match(await page.textContent('#event'), /returned/)
      await page.locator('[data-t="436"]').click()
      assert.match(await page.textContent('#event'), /replaced/)
      assert.equal(await page.textContent('#generation'), '#2')
      await page.locator('#focus').click()
      assert.equal(await page.getAttribute('#focus', 'aria-pressed'), 'true')
      await page.locator('#drivers button').nth(0).click()
      await page.locator('#focus').click()
      await page.locator('[data-t="1"]').click()
      await page.locator('#play').click()
      await page.waitForFunction(() => +document.querySelector('#seek').value > 1)
      await page.locator('#play').click()
      assert.match(await page.textContent('#play'), /Play/)
    }
    assert.deepEqual(errors, [])
    await page.close()
    console.log('Replay checks passed', { width, height })
  }
} finally {
  await browser.close()
}
