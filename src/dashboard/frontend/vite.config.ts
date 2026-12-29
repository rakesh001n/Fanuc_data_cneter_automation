import { defineConfig } from 'vite'
import react from '@vitejs/plugin-react'
import tailwind from '@tailwindcss/vite'

export default defineConfig({
  plugins: [react(), tailwind()],
  server: { hmr: false },
  preview: { proxy: { '/monitor-api/status': 'http://127.0.0.1:8765' } },
})
