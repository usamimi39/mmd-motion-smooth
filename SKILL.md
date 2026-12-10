---
name: mmd-motion-smooth
description: Remove the stiff, "kaku-kaku" look of hand-keyed MMD dance motions (VMD) in Blender + mmd_tools by resampling keys per frame and applying a zero-phase Butterworth low-pass (production setting rot 6 Hz / loc 4 Hz), optionally with ground fit + foot lock. Use when a VMD looks jerky/robotic, when key corners are visible, when hair/skirt physics overreacts to sharp keys, or when the user asks for 手打ちモーションのなめらか補正 / かくかく感をなくす / --smooth 6,4.
---

# MMD 手打ちモーションのなめらか補正

手打ち VMD のキーとキーの「角」（補間カーブの折れ目）を丸めて、かくかく感をなくすための手順です。
2026-10 の制作（エイリアンエイリアン、39、どりーみんチュチュ、快晴、クリスタルスノウ、カンケーガール）で本番に採用した設定そのままです。

## 仕組み

1. **毎フレームに展開**（`motion_lab.densify_action`）
   - まばらな手打ちキーを、Blender で評価した値で 1 フレーム 1 キー（LINEAR）に置き換えます
   - クォータニオンの符号を連続化します（q と −q は同じ回転ですが、符号が飛んだままローパスをかけると回転がゼロを通って崩れるため）
   - 一度も値が変わらないボーンはそのまま残します
2. **ゼロ位相ローパス**（`motion_lab.butter_smooth_action`）
   - 2 次 Butterworth を前向きと後ろ向きにかけます（filtfilt）。位相が遅れないので、**振付のタイミングはずれません**
   - 回転と位置で別々のカットオフを使います。クォータニオンはフィルタのあとで正規化します
3. **（任意）床合わせ ＋ 足の固定**（`--ground`）
   - `floor_heights`: レストポーズから、そのモデルの足首とつま先の床からの高さを測ります
   - `ground_fit`: センターと足ＩＫを上下にずらして、低いほうの足首を床に合わせます（ずらし量は 1.5Hz でなめらかにするので、ジャンプはジャンプのまま残ります）
   - `foot_lock2`: かかとが接地している間は足ＩＫの XY を固定し、つま先だけ接地している間はつま先ＩＫを固定します

## 実績（数値）

| 曲 | 設定 | 効果 |
|---|---|---|
| エイリアンエイリアン | `--smooth 6,4` | 髪の最大加速度 452 → 169mm |
| エイリアン（このスクリプトで再検証、1〜880f） | `--smooth 6,4` | 手首.R の最大加速度 93 → 47、頭 70 → 28 mm/f²。位置のずれは平均 2〜4mm、**タイミングのずれ 0f** |
| 快晴 | `--smooth 6,4 --ground` | 髪 249 → 132、スカート 181 → 51mm、床抜け 0 |
| クリスタルスノウ | `--smooth 6,4 --ground` | 接地合わせで最大 16cm 下げ・10cm 上げ（浮きと沈みを解消） |

## 使い方

```
blender -b SCENE.blend --python scripts/smooth_motion.py -- [オプション]
```

`SCENE.blend` は、mmd_tools で取り込んだ MMD モデル（ルート ＋ アーマチュア）が入ったシーンです。
`--out-vmd` か `--save` を付けたときだけ書き出します。

### オプションと結果

| オプション | 既定値 | 何が起きるか |
|---|---|---|
| `--vmd PATH` | なし（今のモーションを使う） | 指定した VMD を取り込んでから補正します。アーマチュアの今のモーションは置き換わります。VMD の 0 フレーム目が Blender の 1 フレーム目になります（取り込み余白 0） |
| `--smooth ROT,LOC` | `6,4` | 回転と位置のカットオフ周波数（Hz）です。**下げるほどなめらかになりますが、振付のキレもなくなります**（下の目安を参照） |
| `--ground` | オフ | 床合わせと足の固定もかけます。足の沈みと浮きが直り、接地中の足の滑りが止まります。床の高さはモデルごとに自動で測ります。**足IK親が動くモーションでは自動でスキップ**して警告を出します |
| `--start N` / `--end N` | 1 / 最後のキー | 補正する範囲です。⚠ **範囲外のキーは削除されます**（展開でキーを作り直すため）。試し用にだけ縮めて、本番は全尺でかけてください |
| `--fs HZ` | `30` | カットオフの基準になるサンプルレートです。VMD は 30fps なので普通は変えません |
| `--skip A,B,...` | なし | 補正しないボーンです。例: 指を `--skip 右人指１,右人指２,...` で外すと、ハンドサインのキレが残ります |
| `--out-vmd PATH` | なし | 結果を VMD で書き出します（ルートがあれば、ボーンとモーフの両方）。毎フレームにキーが入るので、ファイルは元の数倍の大きさになります |
| `--scale S` | `12.5` | VMD を書き出すときのスケールです（mmd_tools の取り込みスケール 0.08 の逆数）。取り込みスケールを変えたモデルのときだけ合わせます |
| `--save PATH` | なし | 補正後のシーンを .blend で保存します |

### カットオフの目安

本番で使って確認したのは `6,4` だけです。ほかの行は、フィルタの性質から考えた目安です。

| 設定 | 見た目 | 向いている場面 |
|---|---|---|
| `8,6` | 角が少し取れる程度 | キレのある振付、ヒップホップ系 |
| **`6,4`（標準）** | **キーの角が消えて、なめらかになる** | **アイドル系の手打ちダンス全般。迷ったらこれ** |
| `4,3` | ふわっとする。止めやアクセントが甘くなる | 物理（髪・スカート）がどうしても暴れるとき |
| 2Hz 以下 | 振付が崩れて、ぬるぬるになる | 使わない |

位置（LOC）を回転より低くしているのは、センターや足ＩＫの移動のカクつきが、髪やスカートの暴れに直接効くためです。

## 例

```powershell
# 手打ち VMD をなめらかにして VMD で書き出す（いちばんよく使う形）
blender -b model.blend --python scripts\smooth_motion.py -- --vmd dance.vmd --out-vmd dance_smooth.vmd

# 足の沈み・浮き・滑りも直す
blender -b model.blend --python scripts\smooth_motion.py -- --vmd dance.vmd --ground --out-vmd dance_smoothG.vmd

# 最初の 900 フレームだけで試す（範囲外のキーは消えるので試し専用）
blender -b model.blend --python scripts\smooth_motion.py -- --vmd dance.vmd --end 900 --save test.blend
```

ログは `[smooth]` で始まります。`densified groups`（展開したボーンの数）、`low-pass ... groups`、`ground fit (max lift, max drop)`（m 単位、+ が持ち上げ）、`foot lock contacts`（接地区間の数）を見てください。

## 罠・注意点

- **モーキャプ（最初から毎フレームにキーがある）には効果が小さい**です。Primary Star は補正しても大差なしでした。モーキャプのブレ取りなら、`--smooth 6,4 --ground` でも同じ処理になります
- **`--ground` は足IK親で足を動かすモーションには使えません**（エイリアン、39 がこれ）。`ground_fit` と `foot_lock2` は足IK親が動かない前提です。スクリプトがこれを検出してスキップします
- 足が床に沈むのを直すとき、**モデル全体を持ち上げるのは禁止**です（等身大と接地がずれるため）。`--ground` は足ごとに直します
- Blender 5.x では、action を差し替えたあとに `animation_data.action_slot` を設定しないと再生されません（スクリプト内で処理済み）
- mmd_tools の `import_vmd` は、現在フレームが 0 か 1 のとき、既定で 5 フレームの余白を足します。スクリプトは `margin=0` で取り込んでいます。自分で取り込むときは注意してください
- 重心補正（`motion_lab.balance_fix`）は効果が小さかったので、採用していません（重心がずれているフレームが 80% → 63〜73% になる程度で、強くかけると IK が届かなくなります）
- 補正したあとは、物理（髪・スカート・ネクタイ）を焼き直してから確認してください。なめらかにすると物理の暴れも減ります

## ファイル

- `scripts/smooth_motion.py`: 単体ランナー（このページのオプション）
- `scripts/motion_lab.py`: 本体ライブラリ。ほかに評価指標（`metrics`、`stutter`）、`lateral_squeeze`（横移動の圧縮）、`balance_fix` も入っています