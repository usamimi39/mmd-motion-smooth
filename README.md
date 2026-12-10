# mmd-motion-smooth

手打ちの MMD ダンスモーション（VMD）の「かくかく感」をなくす、Blender ＋ mmd_tools 用のスクリプトです。

キーを毎フレームに展開してから、ゼロ位相の Butterworth ローパス（標準は回転 6Hz、位置 4Hz）をかけます。振付のタイミングはずらさずに、キーの角だけを丸めます。オプションで、床合わせと足の固定もかけられます。

## 必要なもの

- Blender 4.2 以降（5.x で確認済み）
- [mmd_tools](https://extensions.blender.org/add-ons/mmd-tools/) アドオン
- mmd_tools で MMD モデルを取り込んだ .blend

追加の Python パッケージはいりません（numpy は Blender に入っています）。

## 使い方

```powershell
blender -b model.blend --python scripts/smooth_motion.py -- --vmd dance.vmd --out-vmd dance_smooth.vmd
```

| オプション | 既定値 | 内容 |
|---|---|---|
| `--vmd PATH` | なし | この VMD を取り込んでから補正する（なければ今のモーションを補正する） |
| `--smooth ROT,LOC` | `6,4` | 回転と位置のカットオフ（Hz）。下げるほどなめらかになる |
| `--ground` | オフ | 床合わせと足の固定（足の沈み、浮き、滑りを直す） |
| `--start N` / `--end N` | 1 / 最後のキー | 補正する範囲。範囲外のキーは削除される |
| `--skip A,B,...` | なし | 補正しないボーン |
| `--out-vmd PATH` | なし | VMD で書き出す |
| `--save PATH` | なし | .blend で保存する |

詳しい説明（カットオフの目安、実績の数値、注意点）は [SKILL.md](SKILL.md) にあります。
SKILL.md は [Claude Code](https://claude.com/claude-code) の skill としても使えます。このフォルダを `~/.claude/skills/mmd-motion-smooth/` に置いてください。

## ファイル

- `scripts/smooth_motion.py`: コマンドラインのランナー
- `scripts/motion_lab.py`: 補正の本体（展開、filtfilt、床合わせ、足の固定、評価指標）
- `SKILL.md`: 詳しい説明と skill 定義

## ライセンス

[MIT](LICENSE)
