import { defineConfig } from "vite";
const target = process.env.ROBOT_BACKEND || "http://127.0.0.1:8000";
// Keep the local Host aligned with the browser Origin checked by the station.
const proxy = { target, changeOrigin: false };
export default defineConfig({
  server: {
    proxy: {
      "/robots": proxy,
      "/api": proxy,
      "/ws": { ...proxy, ws: true },
      "/control": { ...proxy, ws: true },
    },
  },
  build: { rollupOptions: { output: { manualChunks: { three: ["three"] } } } },
});
