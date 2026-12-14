# godot-secondary-motion

Godot 4.7 の髪・スカート・外套・装飾の揺れを、骨の鎖の XPBD で解く C++ の GDExtension。

日本語 ・ [English](README.en.md)

![license MIT](https://img.shields.io/badge/license-MIT-1f5fd6?style=flat-square)
![Godot 4.7](https://img.shields.io/badge/Godot-4.7-478cbf?style=flat-square)
![C++17 GDExtension](https://img.shields.io/badge/C%2B%2B17-GDExtension-8a8f98?style=flat-square)

**Status: work in progress — phase 1**（骨の鎖の版。計測と図は作業中）

---

## 何が解けるのか

Godot 標準の `SpringBoneSimulator3D` で揺れ骨を組んだときに残る問題を、ソルバーの側で解きます。

| 問題 | 標準 | このアドオン |
| --- | --- | --- |
| 鎖どうしのつながり | 無い。脚が鎖の間に入り、裾が三角に割れる | 隣の鎖の同じ段（横）と 1 段ずれた段（斜め）に距離の範囲の拘束 |
| 鎖の間の当たり | 節（点）だけが当たる | 鎖の辺と横のつながりの辺もカプセルに当てる |
| コマの速さ | 更新ごとに減衰を掛けるので 30 / 60 fps で揺れが変わる | 固定の内部刻み（既定 1/240 秒）。入力は刻みごとに補間 |
| 瞬間移動とリセット | `reset()` が 1 コマ遅れて効く | 呼んだコマ（瞬間移動を見つけたコマ）のうちに姿勢へ戻す |
| 慣性 | 中心を選ぶだけ | 根の移動・回転を「付いて動く分」と「世界に残る分」に分け、残る分の速さに上限 |
| 形の保持 | 硬さで休止姿勢へ戻す | 今のアニメの姿勢へ戻す（親の今の向きに対して）。角度の上限、tether、裏打ち（backstop） |

## インストール

Godot 4.7 以上。`addons/secondary_motion/` を自分のプロジェクトの `addons/` に写します。ビルド済みのライブラリは CI の成果物（Windows / Linux の x86_64）にあります。自分でビルドする場合:

```bash
git clone --recursive https://github.com/khrtz/godot-secondary-motion
cd godot-secondary-motion
pip install scons
scons target=template_debug      # エディターと debug 実行
scons target=template_release    # 書き出したゲーム
```

## 最小の使用例

```gdscript
var sm := SecondaryMotion.new()          # SkeletonModifier3D
var skirt := SMGroup.new()
skirt.group_name = "skirt"
skirt.root_pattern = r"^skirt_c\d+_1$"   # 鎖の根元
skirt.member_pattern = r"^skirt_c\d+_\d+$"
skirt.profile = SMProfile.new()          # 硬さ・抵抗・半径などと、根元から先端への曲線
sm.groups = [skirt]

var thigh := SMCollider.new()
thigh.bone = "LeftUpLeg"
thigh.shape = SMCollider.SHAPE_CAPSULE
thigh.radius = 0.07
thigh.height = 0.5
thigh.offset = Transform3D(Basis(), Vector3(0, 0.22, 0))
sm.colliders = [thigh]

$Skeleton3D.add_child(sm)
```

## 仕組み（要約）

1 刻み（既定 1/240 秒）の手順:

1. 根の動きを「付いて動く分」と「世界に残る分」に分け、付いて動く分だけ粒子を運ぶ（残る分は速さの上限つき）
2. 予測: 重力・風・外力で速度を足し、位置を進める
3. 拘束: 伸び → 形（アニメの姿勢へ戻る、角度の上限） → 隣の鎖（横・斜め） → tether と裏打ち
4. 当たり判定: 粒子と辺を、球・カプセル（先細り可）・箱・平面へ。速い当たりは前の刻みの側から判定
5. 速度: 抵抗、当たり面の摩擦、粒子の速さの上限

描画のコマでは、最後の刻みの状態を根と一緒に今のコマの時刻まで運び、骨の回転（向きの swing と、輪・面の群では布の面に合わせたねじれ）に直して書き戻します。

## 今後

- 第 2 段: メッシュの布（粗い代理メッシュでスカートがめくれる表現、体の SDF との当たり）
- 第 3 段: アニメーション層（慣性化でのつなぎ、手続きの遅れ、手足の IK）

## ライセンス

MIT（[LICENSE](LICENSE)）。

| 使うもの | 用途 | ライセンス |
| --- | --- | --- |
| Godot Engine 4.7 | 実行・テスト | MIT |
| godot-cpp 10.0.0 | C++ バインディング（submodule） | MIT |
| doctest 2.4.12 | core の単体テスト | MIT |
