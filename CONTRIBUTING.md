# 参与贡献 AI-Virtual-Robot-Assistant

基于 PyBullet 与 ONNX 视觉的四足机器人仿真助手（v0.1.0）。欢迎提 Issue 或 Pull Request，帮它更稳定、更好用。

## 开发环境

```bash
pip install -r requirements.txt（Python 3.10+，NumPy 2.x）
python -m unittest discover -s tests -v（21 项，使用标准库与轻量桩，无需启动 GUI）
```

CI：Windows + Python 3.10 / 3.11 / 3.12 / 3.13，compileall + unittest，设置 PYTHONUTF8=1。提交前请在本地跑通测试，并为新增行为补充用例。

## 适合贡献的方向

步态控制算法、键盘/手柄控制、视觉识别（YOLO/ONNX）、仿真场景与文档

## 注意事项

- 输出中文提示时请兼容非 UTF-8 控制台（config.py 已提供 _configure_stdio()）
- 涉及依赖版本变更请同步更新 requirements.txt 与中英文 README 的环境要求
- 提交信息建议使用 `feat:` / `fix:` / `docs:` / `test:` / `chore:` 前缀
- 新建分支提 PR，不要直接推送到 `main`

## 报告问题

使用 Issue 模板提供复现步骤、期望行为与运行环境；如涉及日志或诊断信息，请先隐去个人隐私数据。
