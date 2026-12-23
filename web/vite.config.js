import { defineConfig } from "vite";
const target = process.env.ROBOT_BACKEND || "http://127.0.0.1:8000";
// Keep the local Host aligned with the browser Origin checked by the station.
const proxy = { target, changeOrigin: false };
export default defineConfig({
  plugins: [
    {
      name: "designer-entry",
      configureServer(server) {
        server.middlewares.use((req, res, next) => {
          if (req.url?.split("?")[0] === "/designer") req.url = "/designer.html";
          if (req.url?.split("?")[0] === "/effectors") req.url = "/effectors.html";
          next();
        });
      },
    },
  ],
  server: {
    proxy: {
      "/robots": proxy,
      "/api": proxy,
      "/ws": { ...proxy, ws: true },
      "/control": { ...proxy, ws: true },
    },
  },
  build: {
    rollupOptions: {
      input: ["index.html", "designer.html", "effectors.html"],
      output: { manualChunks: { three: ["three"] } },
    },
  },
});
