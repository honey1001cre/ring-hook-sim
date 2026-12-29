# フック設定（リングフック）3D剛体物理シミュレーター v4.4

爪なしUFOキャッチャー（ボールチェーン＋Oリング＋極小「？」型ヒートンフック）の 3D剛体物理シミュレーターです。
Vite 分割構成・GitHub Pages 自動公開対応版（Three.js r128 バンドル）。

## ディレクトリ構成

```text
ring-hook-sim/
├── .github/workflows/deploy.yml  # GitHub Pages 自動デプロイ設定
├── index.html                    # 画面骨格
├── package.json                  # 依存関係（three 0.128.0 / vite）
├── vite.config.js                # GitHub Pages 用相対ベース設定
├── src/
│   ├── styles.css                # UIレイアウト・レスポンシブCSS
│   ├── constants.js              # 実機寸法・HOOK_PTS・乱数/幾何ユーティリティ
│   ├── physics.js                # 固定480Hz 6-DOF XPBD物理コア（DOM/Three非依存）
│   ├── render.js                 # Three.js描画・Scissor PiP・カメラ
│   ├── ui.js                     # HUD更新・ボタン/キーボード/タッチ配線
│   └── main.js                   # メインループ・エラー診断パネル結合
└── tests/
    └── physics.test.mjs          # Node標準テスト（物理コア自動検算）
```

## ローカル実行手順（PC）

Node.js 18 以上（推奨 Node 20 LTS）が必要です。

```bash
npm install
npm test
npm run dev
```

表示されたローカルURL（例: `http://localhost:5173`）をブラウザで開くと動作します。

## GitHub Pages 公開手順（無料・Publicリポジトリ）

1. GitHub で新しい **Public リポジトリ** を作成する（例: `ring-hook-sim`）。
2. このフォルダ一式を `main` ブランチへ push する。
3. GitHub リポジトリ画面の **Settings → Pages → Build and deployment → Source** を **GitHub Actions** に変更する。
4. `Actions` タブで `Deploy to GitHub Pages` が緑チェックになれば、表示された URL（`https://<ユーザー名>.github.io/<リポジトリ名>/`）をスマホや知り合いに共有してそのまま遊べます。

## v4.3 からの主な修正点（v4.4）

- **固定480Hzアキュムレータ化**：30fps / 60fps / 120fps / 0.3xスロー再生でも物理挙動・接触減衰・確率ノイズ（`sqrt(h)` スケール）が一致するよう修正。
- **入力ジッター（`nJitter`）実装**：②解除時の実効ラグ揺らぎおよび①停止時のブレーキ時定数ムラとして反映。
- **摩擦計算の物理修正**：クーロン上限の逆質量二重除算を解消し、接触点の回転速度 `ω×r` とプレート上昇速度を考慮。
- **ねじり復元バネ（`yaw`）の安全化**：横倒し特異点での急反転暴発と、チェーンたるみ中の不自然な回転を防止。
- **入力競合・タッチ改善**：スライダー操作中の矢印キー誤爆、`keyup` によるデモ中断、`blur` 時の押しっぱなし張り付き、キャンバス `setPointerCapture` 漏れ、ボタン `pointerId` 管理漏れを修正。
- **安定性・リーク修正**：全状態（`plateVel` 含む）の `NaN` 回復ガード、`rebuildHookMesh()` のマテリアル再利用、Fog 距離拡張（190〜380cm）、ガントリー高さ拡張（62cm）、`webglcontextlost`・未捕捉例外監視を追加。
