# SocratesModem 后续升级待办（TODO / Roadmap）

当前已达成：**Windows 11 现代蜂窝框架 MBBCx 1.0 + NetAdapterCx 2.4 + KMDF 1.33 + MBIMEx 2.0 (`SocratesNet.sys` v3.0.0.0)** 已实机跑通：
- `netsh mbn show capability` 原生识别 `5G`；
- 驻留 5G NR SA `n78` (`rat=12`) 时 `netsh mbn show connection` 与 Windows 11 任务栏/快速设置原生显示 **`5G`**，室内切回 LTE (`rat=8`) 时自动无缝切换为 **`LTE`**；
- 由 `MbbCx.sys` 通过 `MBIM_CID_IP_CONFIGURATION` 原生下发 IPv4 / 网关 / DNS / MTU（无需 `netio.sys` 手动注 IP）；
- 实测 5G NR SA `ping` 0% 丢包（33–58 ms）、20 MB 下载（BFSU 6.88 MB/s = 55 Mbps / Cloudflare 20 MB HTTP 200）、5 MB 上传（HTTP 200），全程 0 丢包 0 崩盘。
- 备份：原 NDIS 6.30 可用版本完整保留于 `backup\SocratesNet_ndis630_working_20261216\`。

---

## ~~P1 — 升级到微软现代蜂窝框架 MBBCx (`NetAdapterCx` + `MbbCx.sys` + MBIMEx 2.0)~~ ✅ 已完成（2026-12-16）

- [x] 构建链路：`build_resident.py` 集成 KMDF 1.33 + NetAdapterCx 2.4 + MbbCx 1.0 ARM64 编译链接，生成 `SocratesNet.sys`（41,984 B）+ 双哈希 `SocratesNet.cat` + WDF INF（`3.0.0.0`）。
- [x] MBIM 1.0 + MBIMEx 2.0 协议层：`socrates_mbim.h` + `SocratesNetDrv.c` 实现 `MBIM_OPEN/CLOSE`、`MBIM_CID_MS_VERSION (0x0200)`、`DEVICE_CAPS`、`SUBSCRIBER_READY_STATUS`、`RADIO_STATE`、`HOME_PROVIDER`、`REGISTER_STATE (V2)`、`PACKET_SERVICE (V2, WWAN_DATA_CLASS_5G=0x40 + FR1)`、`SIGNAL_STATE (V2)`、`CONNECT`、`IP_CONFIGURATION`、`PROVISIONED_CONTEXTS` 及 2.5s 主动状态/信号推送。
- [x] 数据面：`NetAdapterCx 2.4` `NET_RING` TX/RX 队列直通 `\Callback\SocratesModemNet` → `SocratesModem.sys` IPA v5.5 零拷贝通道。

---

## P2 — 性能与功能增强

1. **MBIMEx 3.0 细化（可选）**：升级至 `MBIMEx 3.0 (0x0300)` + `MBIM_PACKET_SERVICE_INFO_V3`（区分 `WWAN_DATA_SUBCLASS_5G_NR` SA vs `5G_ENDC` NSA）及双卡槽 UI（`MBIM_CID_MS_SYS_CAPS` / `SLOT_MAPPINGS`）。
2. **IPA GSI 中断驱动 RX**：接入 IPA GSI 中断通知替代忙轮询，进一步拉升峰值吞吐并降低待机唤醒。
3. **IPv6 双栈支持**：在 `SocratesModemDrv.c` 增加第二路 WDS IPv6（`IP_FAMILY = 6`）拨号并通过 `MBIM_CID_IP_CONFIGURATION` 原生透传 IPv6 前缀/网关/DNS。
4. **GNSS / GPS（QMI LOC `0x10`）**：`SocratesModem.sys` 已发现并就绪 `LOC (16)` 服务，后续可独立挂载 Windows 位置传感器驱动。

---

## P3 — 原生短信 SMS（a15 修复验证中）

- [x] `SocratesModem.sys`：QMI WMS（service `0x05`）客户端，支持 RAW_SEND / RAW_READ / DELETE / LIST_MESSAGES / MT 通知；WMS 绑定 primary 订阅并等待 UIM 主网关会话就绪。
- [x] 双卡 MSISDN：QMI DMS `Get MSISDN`（始终绑定 primary 订阅）与 UIM `EF_MSISDN` 兜底读取（`GET_FILE_ATTRIBUTES` + `READ_RECORD`）；`SUBSCRIBER_READY_STATUS` 上报真实号码，日志不打印号码。
- [x] `SocratesNet.sys`：MBIM `UUID_SMS` 与 SMS CID 1..5、ReadyStatus 变化通知与切槽后补发。
- [x] 卡1 真机验证：接收、发送（`MBIM SMS_SEND` → QMI `WMS RAW_SEND`）和真实 SIM MSISDN 读取。
- [x] 离线验证：真实 libmbim 解析器（MSISDN/slots）、EF_MSISDN BCD 解码、UIM 请求字节与号码规范化测试全部通过。
- [x] 卡2 真机复测（a7）：DMS `sub=1 slot=2` 返回 `qe=16`（NotProvisioned）；UIM 兜底读到 `EF_MSISDN`（线性固定、2 条×28 B）但两条记录均为空，确认 SIM2 未写入号码。
- [x] 按卡槽手动 MSISDN 覆盖：注册表 `FallbackMsisdn1`/`FallbackMsisdn2`（REG_SZ，默认关闭，真实 DMS/UIM 号码优先，不内置占位号）已实现并打入 a8。
- [x] a8 真机（2027-01-02）：`FallbackMsisdn2` 生效（卡2电话号码位数 1，Chat 可写并两次发起 `SMS_SEND`）；但卡2发送两次均 `[SMS] send failed qr=1 qe=52`，切回卡1一次 `qe=53`，日志中没有 `send retry`。还发现 WMS 在 `[UIM] PROVISION_GW slot=2` 之前以 `sub=1` 初始化，以及一次 `SMS_READ result=22`（当时 storage=UIM，并非 NV 回退）。
- [x] 根因修复（a9）：WMS 始终绑定 primary(0) 并等待 `uim_app_state==7` + `uim_gw_pri` 指向活动槽位；UIM 网关/槽位/UIM 状态变化时清除 `sms_inited` 缓存；修正发送重试条件（`modem_qmi_xfer_sync` 对 QMI 失败返回 0，原 `!xfer_ok` 判断导致 0 次重试），对 `qr=1 qe=52/53` 最多 8 次×800ms。
- [x] WMS 在 UIM 过渡窗口回退 NV 后不恢复的恢复逻辑（a8）；a8 测试未触发该分支（storage 一直为 UIM）。
- [x] a9 真机（2027-01-02）：**WMS 绑定/门控与重试修复生效**——`PROVISION_GW` 后 `WMS ready storage=UIM sub=0`，`send retry n=1..7` 出现，`qe=52` 消失；但卡1、卡2发送仍全部 `qe=53`（NetworkNotReady），8 次重试后失败。两张卡均已注册（reg=1）、数据已连接、`SMS_CONFIGURATION` 返回 SMSC；用户确认两卡在 Android 可正常发短信且无欠费。a3 成功时未做 UIM `PROVISION_GW`，a9 所有失败均发生在 `PROVISION_GW` 之后。
- [x] a10 真机（2027-01-02 04:39）：WMS 初始化各步骤均成功（bind/pri/routes=ok），每次重试都 `send reinit ok=1`，但 RAW_SEND 仍全部 `qe=53`；`treg=0`（卡1）/查询失败（卡2），而 NAS 已注册在 5G NR（`nas=1/2/1 rat=12`，PS 附着、CS 未附着）。a10 的“WMS 半初始化”假设被排除，问题在 WMS 传输网络未就绪。
- [x] a11 修复/诊断：`RAW_SEND` 显式加入 TLV 0x13 `SMS on IMS = 0`，强制走 3GPP GW/NAS（LM940 QMI 参考：省略该 TLV 时 WMS 优先使用 IMS）；增加 `Get Primary Client (0x0057)`、`Get Subscription Binding (0x0058)`、`Get Service Ready Status (0x005C)` 的诊断日志（pcli/wbind/sready）。
- [x] a11 真机（2027-01-02）：`pcli=1`、`wbind=0`、`sready=1` 均正常，`treg=0`、RAW_SEND 仍 `qe=53`（5G NR，rat=12）；**卡1 在 4G（LTE）下收发短信成功**（日志 `[SMS] raw send ok len=15 ref=12`，用户确认 4G 收发正常）。结论：驱动/WMS 链路在 LTE 下正常，问题限定为 5G NR 下短信传输未注册。
- [x] a12 诊断/临时 LTE 路径：新增注册表 DWORD `SmsForceLte`（默认关闭）——WMS 初始化时发送 NAS Set System Selection Preference (0x0033)，Mode Preference TLV 0x11=GSM|UMTS|LTE (0x001C)，Change Duration TLV 0x17=0（until next power cycle，不写 NV）；另查询 NAS Get System Info (0x004D) TLV 0x38/0x3B/0x3D，在 send diag 中记录 `smsdom_lte/gsm/wcdma`。
- [x] a12 未真机验证：下一轮日志头仍为 v2.0/v3.1.9.0（a11），`SmsForceLte` 未生效；该轮新现象是卡2 切槽后发送 `qr=65535 qe=65535`（RAW_SEND QMI 超时，无响应），且成功日志只有 3 秒轮询缓存 `rat=12`，无法确认成功时是 5G SA 还是 LTE/EN-DC。
- [x] a13 诊断/健壮性：每次发送前及失败诊断/成功日志前同步查询 NAS Get Serving System (0x0024)，日志新增 `nrat=`/`ratifs=`（如 `12`=5G SA、`8,12`=LTE/EN-DC、`8`=LTE）；RAW_SEND QMI 超时（`qr/qe=65535`）重建 WMS 后重试一次，52/53 仍最多 8 次。
- [ ] a13 未真机验证（用户转向 IMS 线索；其 RAT/超时修复已并入 a14）。
- [x] a14 IMSDCM/IMSA 实现（2027-01-02）：注册表 `ImsEnable`（默认 0）；QRTR 公告 0x0302 实例1；处理 PDP_ACTIVATE/DEACTIVATE，按 SM8550 流程用独立 QRTR 客户端建立 embedded WDS IMS 承载（mux 5/6、profile、call type=1、订阅 1/2），回 IP；IMSA 查询（Bind/GetReg/GetSrv）后按“已注册+SMS FULL+服务 RAT 含 NR5G”设置 WMS TLV 0x13=TRUE，否则保持 NAS/FALSE；发送日志加 imsreg/imssms/imsrat/ims。版本 v2.3 / v3.2.2.0；主机仿真测试通过（PDP 激活 + WDS 8 步 + IPv4/IPv6 + 重复/非法 + 去激活 + 超时）。
- [x] a14 真机（2027-01-03）：v2.3/v3.2.2.0、ImsEnable=1、SmsForceLte=1。IMSDCM 已被 Modem 使用：LINK_ADDR/SERVICE_ENABLE_STATUS/REGISTER_APP_STATE 后发出 PDP_ACTIVATE（apn=ims, fam=1, seq=100, profile=0xFFFF0004/0xFFFF0002, sub=1/slot=2/inst=2 与 sub=0/slot=1/inst=1，另有一次 sub=0/slot=2/inst=1）。驱动把打包 profile 当完整 32 位数、>254 拒绝，回 error 94，Modem 随即 PDP_DEACTIVATE/SUB_DESTROY，IMS 未建立；同时 Modem 在 IPA/DPM/NAS 就绪前发请求、并同时为两 SIM 激活；本次发送时 SmsForceLte=1、rat=8（实为 LTE），卡2 LTE 发送仍超时、smsdom_lte=0、treg=?。
- [x] a15 修复（2027-01-03）：profile 拆为 index 低 16 位/type 高 16 位（type 0 或 0xFFFF）、放宽 sim_slot/sub 映射；接受激活后等待 IPA GSI+DPM+NAS 注册（<=30s）再建 WDS；每个 IMS 会话用独立 QRTR WDS 端口 8/9（双卡同时激活）；SMS-on-IMS 条件改为 (NR5G 或 LTE SMS 域 != 3GPP) && reg=2 && sms=2，LTE 3GPP 仍走 NAS；新增 IMSA GetReg/GetSrv qr/qe/TLV 与 WMS treg 失败诊断；发送前同步查 SMS 域。版本 v2.4 / v3.2.3.0，主机仿真测试全部通过。
- [ ] a15 真机验证：安装 a15 确认 v2.4/v3.2.3.0；先删除 `SmsForceLte` 并**完整重启手机**（Modem 侧 until-power-cycle，否则仍在 LTE，无法测 5G），保留 `ImsEnable=1`；确认启动日志无 `[NAS] SmsForceLte`、有 `[IMS] ImsEnable=1` 与 `announced...`；观察 PDP_ACTIVATE 是否被接受、是否出现 `waiting for IPA/DPM/NAS`、两个 session 的 WDS 序列与 `activation ok ip=...`；在 5G 下测试卡1、卡2，检查 `[IMS] SMS transport ...`、`[SMS] raw send ok ... ims=1` 与 IMSA/treg 诊断；若卡2仍失败，按 IMSA/treg 的新日志继续定位。
- [ ] a15 真机 LTE 对照（仅当 5G 仍失败时）：设 `SmsForceLte=1`，确认 `[NAS] SmsForceLte test ... ok=1`、Windows 4G（`ratifs=8`），两张卡切槽后各等 20–30 秒发送/接收；恢复时删除值并完整重启手机。
- [ ] 依据 a15 结果决定下一步：若 IMS 注册成功且 `sms_on_ims=1` 可用，则 5G/卡2 的 IMS 路径成立；若卡2仍失败，查 IMSA/treg 的 qr/qe、WMS 订阅绑定与 SMS 域；若 IMS 注册仍失败，评估 IMSS（0x12）Set/Get IMS Service Enable Config（0x8F/0x90）或主机 IMS/SIP（范围较大）；若仍不可行，回退到 LTE/SmsForceLte 或评估 Modem `sms_domain_pref` NV（需单独评估/用户同意）。
- [ ] 若 a15 的 Modem 内置 IMS 路径仍不通，评估主机 IMS/SIP 路径（范围较大；当前目标不含语音 IMS）。
  后续线索：LM940 QMI 文档确认 RAW_SEND 省略 TLV 0x13 时 "WMS uses IMS whenever possible"；
  Qualcomm NV 项 `/nv/item_files/modem/mmode/sms_domain_pref`（00=不允许 IMS，01=IMS 优先）
  控制短信域偏好，但写 NV 与项目“零 UFS NV 写入”原则冲突，需单独评估；部分 5G SA 网络只支持
  SMS over NAS，常见做法是回落到 LTE 或屏蔽 5G SA 频段。可逆 LTE 对照方案：NAS Set System
  Selection Preference (0x0033) TLV 0x11 Mode Preference（u16，LTE=0x10）+ TLV 0x17
  Change Duration 0（until next power cycle）；NAS Get System Info (0x004D) TLV 0x38 LTE
  SMS Domain（0=NoSMS、1=IMS、2=1X、3=3GPP）可用于确认 Modem 当前短信域。
- [ ] a14 线索：Modem 内置 IMS 需要 AP 发布 QMI_IMSDCM 0x0302 并响应 PDP_ACTIVATE（UniXNU QcomSdx70Baseband 的 `XiguaImsDcmBearer.inc`/`QcomModemWdsSession.h`；Windows 侧见 frost-1256/spacewar-modem 的 `epiimsd`）。iOS 侧 SMS/IMS 还依赖闭源 CommCenter，无法直接移植。
- [ ] 若仍需内置占位号或新版 SMS App 等替代方案，待明确确认后再加。
- [ ] IMS/VoLTE 语音（不在当前目标内）。
