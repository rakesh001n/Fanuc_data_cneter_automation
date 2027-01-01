import { defineConfig, loadEnv } from 'vite'
import react from '@vitejs/plugin-react'
import tailwind from '@tailwindcss/vite'

export default defineConfig(({ mode }) => ({
  plugins: [react(), tailwind()],
  server: { hmr: false },
  preview: {
    proxy: {
      '/monitor-api/': loadEnv(mode, '.', 'MONITOR_API_URL').MONITOR_API_URL || 'http://127.0.0.1:8765',
    },
  },
}))
