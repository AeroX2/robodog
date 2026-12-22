import { defineConfig } from 'vite'
import react from '@vitejs/plugin-react'
import { robotServer } from './server/plugin.mjs'

export default defineConfig({
  plugins: [react(), robotServer()],
})
