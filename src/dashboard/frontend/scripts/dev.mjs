// Vite's normal dev client opens a hot-reload WebSocket. Serve a watched
// local build instead so even the demo development session is socket-free.
import { parseArgs } from 'node:util'
import { build, preview } from 'vite'

const { values } = parseArgs({
  options: {
    host: { type: 'string', default: '127.0.0.1' },
    port: { type: 'string', default: '5173' },
    strictPort: { type: 'boolean', default: false },
  },
})
const outDir = 'node_modules/.cache/datacenter-preview'
const watcher = await build({ build: { outDir, emptyOutDir: true, watch: {} } })
let server
watcher.on('event', async (event) => {
  if (event.code === 'BUNDLE_END') await event.result.close()
  if (event.code === 'END' && !server) {
    server = await preview({
      build: { outDir },
      preview: {
        host: values.host,
        port: Number(values.port),
        strictPort: values.strictPort,
      },
    })
    server.printUrls()
  }
})
