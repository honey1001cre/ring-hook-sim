import { defineConfig } from 'vite';

// 相対パス './' にすることで GitHub Pages の /<リポジトリ名>/ 配下でも
// ローカル preview でもそのまま動作します。
export default defineConfig({
  base: './',
  build: {
    outDir: 'dist',
    assetsDir: 'assets',
    sourcemap: false,
    emptyOutDir: false
  }
});