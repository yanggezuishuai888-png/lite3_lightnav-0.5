# 共享 LightNav 客户端

[项目首页](../README.md) · [录制数据测试](../lightnav-full/README.md) · [实时节点](../lite3-live/README.md)

实机与回放共同使用 [client.py](client.py) 中的 `LightNavAPI`。本项目调用 `LightNav-0.5` 的 `vln` 任务，使用单路 `pinhole` 输入。修改会话头、响应校验或图片编码时从这里开始。

| 文件 | 负责的工作 |
| --- | --- |
| [client.py](client.py) | 请求、响应计时、显式会话、JPEG 校验和 Base64、航点检查 |
| [lightnav_test.py](../lightnav-full/lightnav_test.py) | 短片导出、串行回放和 CSV |
| [lightnav_full.py](../lightnav-full/lightnav_full.py) | 全包时间采样、分段和续跑 |
| [cloud_stream.py](../lite3-live/lite3_lightnav/cloud_stream.py) | 实时压缩、在途请求、历史图像及截止时间 |
| [cloud_client.py](../lite3-live/lite3_lightnav/cloud_client.py) | 为实时模块保留原来的导入入口 |

## 一轮预测

1. 请求 `GET /v1/navigation/config`。检查 `session_modes.vln` 中的 `explicit`，读取采样频率与图像限制。配置成功只代表能查询服务。
2. 首帧向 `POST /v1/inference` 提交 JPEG 和指令，编号 `[0]`，会话头使用 `NEW_SESSION`。成功后保存响应头中的 `X-Session-ID`。首帧缺少有效 ID 时结束，避免重复创建。
3. 后续帧沿用该 ID、原指令和相机设置。每步使用新的 `X-Logical-Request-ID`。只有明确缺帧且没有其他错误时，才用相同逻辑请求 ID 补发一次。
4. 读取 `waypoints`、`fps`、`horizon` 和 `is_stop`。举例来说，10 个航点、10 Hz 对应未来 1 秒的预测。响应没有直接给出 Lite3 的 `/cmd_vel`。
5. 结束时尝试 `DELETE /v1/navigation/sessions/{id}`。中断后不要复用过期会话。详见[亮源连续帧示例](https://platform-docs.lightorigins.cn/zh-cn/models/navigation/example/)和[接口参考](https://platform-docs.lightorigins.cn/zh-cn/api-reference/)。

<a id="errors"></a>

## 常见问题

| 现象 | 排查 |
| --- | --- |
| HTTP 400 / `missing_session_id` | 确认使用当前三个入口与同一份共享模块，避免误用旧备份 |
| HTTP 401、402、403 | 分别检查密钥、可用额度、账号权限 |
| 404 / `session_not_found` | 核对密钥与任务，重新从第 0 帧开始 |
| HTTP 409 | 区分缺帧与指令冲突。后者需要重开任务，不能用补帧解决 |
| HTTP 422、429 | 检查图像与参数，或降低请求频率 |
| 请求慢 | 比较首帧和后续帧，查看请求大小与等待响应头时间。保留请求 ID，避免公开密钥和会话 ID |

`replay` 和实时推理需要联网，可能使用额度。历史 JPEG 的回放也会将图像上传到亮源。本地[复算已保存的轨迹](../lightnav-full/README.md#offline)无需连接云端。
