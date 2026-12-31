# 進捗管理・開発ルール

## 進捗管理

進捗は [Issues](https://github.com/ratarara/seisakuron2026_tukamukai/issues) と [Projects](https://github.com/ratarara/seisakuron2026_tukamukai/projects) で管理します。
Milestone は3回の発表に対応しています。

| Milestone | 内容 | 日程 | リンク |
|-----------|------|------|--------|
| プラン発表 | 作るものの計画 | 2026年10月12日（月）第3週 | [発表資料](https://1drv.ms/p/c/defd3ac60481f035/IQDv-8OQs5LNSY_jyDj-PakUAZ9MSdc8Zf3vTxB-pTJmBM8?e=rSWqOR) |
| 中間発表 | デモ付き（4×4） | 2026年11月9日（月） | |
| 最終発表 | デモ付き（8×8） | 2026年12月21日（月） | |

## 開発ルール

- `main` には直接pushせず、作業ごとにブランチを切って Pull Request でマージする
  - GitHub のブラウザでファイルを編集・追加するときも同じです。「Commit changes」で **「Create a new branch for this commit and start a pull request」** を選んでください（「Commit directly to the main branch」は選ばない）
- ブランチ名は `feature/<内容>`（例：`feature/block-detection`）
