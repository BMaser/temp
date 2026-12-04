// Opens the start page of the server on this machine and saves one picture.
import puppeteer from 'puppeteer-core'
const [url, out] = process.argv.slice(2)
const browser = await puppeteer.launch({ executablePath: process.env.CHROME_BIN, headless: true, args: ['--no-sandbox', '--window-size=1440,900'] })
const page = await browser.newPage()
await page.setViewport({ width: 1440, height: 900 })
await page.goto(url, { waitUntil: 'networkidle2', timeout: 90000 })
await new Promise((r) => setTimeout(r, 4000))
console.log('final url:', page.url(), '| title:', await page.title())
console.log('visible text (first 300 chars):', (await page.evaluate(() => document.body.innerText)).replace(/\s+/g, ' ').slice(0, 300))
await page.screenshot({ path: out })
await browser.close()
