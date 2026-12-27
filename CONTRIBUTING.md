# 贡献指南

## 提交 Pull Request

1. 从 `main` 创建分支，每个 PR 聚焦一个改动。说明要解决的问题、改动前后的行为和验证结果。
2. 每个 PR 必须附离线单元测试。在 `tests/test_*.py` 中新增或更新用例，用模拟设备和测试数据覆盖改动。修复缺陷时，请提供能复现原问题的回归用例。
3. 在仓库根目录运行以下命令，并将结果附在 PR 中。测试只需 Python 标准库，无需联网、安装硬件依赖或连接真机。

```bash
python -B -m unittest discover -s tests -p "test_*.py"
```

CI 使用 Python 3.10、3.11 和 3.12 运行测试，并检查 JavaScript 与 Bash 语法。Studio 前端资源须随仓库提供，禁止在 `index.html`、`styles.css`、`app.js` 和 `scene3d.js` 中引入 HTTP(S) 地址或外部 CDN。

## 硬件安全与隐私

- 所有可触发底盘或机械臂运动的入口默认仅预览，不发送运动指令。实机执行须显式授权，保留解锁、急停和只读保护。
- 在下发指令前执行速度、加速度和关节范围等适用的安全限幅。涉及运动的 PR 应测试默认预览、未授权请求和越界输入。
- 仅在设备绑定确有需要时保留真实硬件序列号。示例和日志优先使用占位符。严禁在代码、提交历史、日志或截图中包含密码、令牌、私钥等私密凭证。

## English summary

Branch from `main`. Include offline unit tests and their results in every PR.
Keep Studio assets local. All motion controls must default to preview, require
explicit authorization for live operation, and enforce safety limits before
sending commands. Keep hardware serial numbers only where required for device
binding. Never commit secrets or expose them in logs or screenshots.
