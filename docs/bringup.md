# OMD-C 卡 bring-up 清單

從「有 Vivado、還沒有板子」一路到「接上 HKEX 的 feed」，每一步做什麼、看什麼、出問題時先查什麼。指令都在 repo 根目錄執行；
主機端的程式用 `cmake -B build -S . && cmake --build build -j` 建好。

## 0. 卡到之前已經驗證過的

| 項目 | 怎麼驗證的 | 在哪 |
|---|---|---|
| 解碼、A/B 仲裁、恢復、簿引擎、快照輸出 | RTL 與 C++ 模型逐筆比對（序列與兩埠線速、掉包、refresh、慢主機） | `ctest`、`tb_omdc_system` |
| 設定順序（驅動程式寫暫存器的順序） | 系統 testbench、pcap 重播、主機程式模擬版都用同一個 `configure()` | `omdc_config.hpp` |
| 主機程式的讀環迴圈 | `omdc_host_sim`：同一份程式碼接 Verilator 核心，記錄與重播工具逐筆相同 | ctest `omdc_host_sim_vs_replay` |
| 不接網路的板上驗證路徑 | frame 注入器：系統 testbench（MAC 同時送同樣的 frame 必須被丟掉）、`omdc_host_sim --inject` 與 serial 重播逐筆相同 | ctest `omdc_host_sim_inject_vs_serial` |
| 封包 FIFO（緩衝、指標、補位） | 有界形式驗證（DEPTH 8、10 拍、仲裁器與解析器的所有允許輸入）＋各 testbench 的斷言 | ctest `pkt_fifo_formal` |
| 接收時脈跨越 | 兩個獨立時鐘、±200 ppm、過載、隨機 reset；指標不變量的有界形式驗證（任何時鐘關係） | `tb_rx_cdc`、ctest `rx_cdc_formal` |
| 接收 MAC（PCS/PMA only 時，`xgmii_rx`） | 逐拍比對：FCS、`/T/` 各 lane、`/E/`、被新 `/S/` 截斷、SFD 錯、en 空拍；植入錯誤 15 種；核心吃它的輸出形式（`tb_omdc_frontend` 再跑一次） | `tb_xgmii_rx` |
| 64-bit XGMII 進核心時鐘（`xgmii_gear`） | 兩個獨立時鐘（2 倍三種相位、322.27 MHz、慢 0.05% 溢位），逐 frame 比對；植入錯誤 7 種；指標不變量的有界形式驗證 | `tb_xgmii64_rx`、ctest `xgmii_gear_formal` |
| 時序 | **只有 Yosys 估計**（非 signoff）：整機與前端都沒有終點超過 2.8 ns 預算（最差 2.80 ns／6 級，封包 FIFO 內部） | README「合成估計」 |

還沒驗證、要靠下面幾步的：Vivado 的時序與資源、IP（MAC、PCIe、HBM／DDR）的整合、實際的 PCIe 寫入與位址轉換、
真實 feed 的 A/B 時間差與流量峰值。

## 1. Vivado，不需要板子

```bash
vivado -mode batch -source hw/syn/vivado_ooc.tcl -tclargs -top omdc_system -impl        # 單一時鐘，整個核心
vivado -mode batch -source hw/syn/vivado_ooc.tcl -tclargs -top omdc_card_core -impl     # 加兩個接收時脈跨越（三個時鐘）
```

報告在 `build-vivado/<top>/`。要看：

- [ ] `timing_impl.rpt` 的 WNS。Yosys 估計已沒有超過預算的終點，但它只看 LUT 級數、不看繞線；最接近預算、Vivado
  最可能先違例的地方（README「合成估計」）：
  - 前端的消耗迴路：FIFO 暫存器 → 仲裁器算彈出數 → 兩埠 FIFO 的暫存緩衝推移（2.80 ns／6 級，最差路徑都在這裡）；
  - 仲裁器的 slot 最小序號歸約樹，以及 word 走訪／略過控制（`wi`、`wl`、`skip_n`）；
  - 跨模組的握手：恢復級 → 簿引擎、事件佇列；SLOT_W 8 的簿快取（Yosys 放進 LUTRAM，Vivado 應該放 BRAM）。

  先看 Vivado 的 retiming 與 `phys_opt_design` 之後還剩多少，再決定要不要照 README 的方向加暫存級（每一級都會改變延遲，
  testbench 的延遲檢查要跟著改）。
- [ ] `ram_synth.rpt`：封包 FIFO（`pkt_fifo`）是 LUTRAM；委託表與證券簿是 URAM／BRAM；`rx_cdc` 的 16 拍是 LUTRAM。
  SLOT_W 8 的簿快取在 Yosys 裡被放進 LUTRAM，在 Vivado 應該是 BRAM；每本簿的 stale 旗標是 64 深的 LUTRAM（8 本簿一個 word）。
- [ ] `util_impl.rpt`：Yosys 估計約 7.3 萬 LUT、4.9 萬 FF、46 URAM（SLOT_W 5）。
- [ ] `omdc_card_core` 的 `cdc_synth.rpt`：跨時鐘的路徑只能是 `u_cdc_a`／`u_cdc_b` 裡的 Gray 指標（進 `wg_s1`／`rg_s1`，
  ASYNC_REG 的兩級同步器）和 LUTRAM 的讀出（到 `r_*`）。其他任何 unsafe crossing 都是錯。

## 2. 板級外殼（板卡：Alveo U55C）

頂層放 `omdc_card_core`（`hw/rtl/omdc_card_core.sv`），約束從 `hw/syn/omdc_card_ooc.xdc` 的時鐘間部分開始。
用 block design（IP integrator）的話，加 `hw/shell/omdc_card_core_bd.v`（純 Verilog 包裝：module reference 的頂層不能是
SystemVerilog），`create_bd_cell -type module -reference omdc_card_core_bd`：介面是 `rx_a`／`rx_b`（AXI4-Stream，沒有 TREADY，
TUSER＝frame 錯誤）、`s_axi`（AXI4-Lite）、`m_axi`（AXI4 只寫、512-bit）、`m_axi_lad`（AXI4、64-bit），時鐘 `clk`、`rx_a_clk`、
`rx_b_clk`，重置 `arst`（高有效）。這裡只做過 lint（ctest `omdc_card_core_bd_lint`），介面屬性還沒在 Vivado 裡驗證。

**U55C 的草稿**（`hw/shell/u55c/create_shell.tcl`＋`omdc_u55c_timing.tcl`（非受管的 Tcl 約束，只用在 implementation：XDC 不接受
`if`／`foreach`），**從沒跑過**：這裡沒有 Vivado）：block design 依上面各項接好
——QSFP28 0 的 lane 0／1（4×10G 分接線）兩個 10GBASE-R（預設 PCS/PMA only，見下面「MAC 授權」）、XDMA AXI bridge
（Gen3 x16）、價位梯接 HBM 的一個 pseudo channel、SmartConnect 做時鐘跨越、`arst`＝PCIe 重置或任一埠沒 block lock、
`*_ovf` 接 ILA；腳位全靠板卡檔（board interface），沒有手寫 LOC。IP 的 CONFIG 名稱與板卡介面名稱是照慣例寫的、沒有驗證，
每個 IP 都經 `cfg` 設定：Vivado 拒收時會列出該 IP 真正的 CONFIG 名稱再停下，第一次跑就知道要改哪裡；找不到的腳位（`pin`／`ipin`）
同樣會列出該 cell 真正的腳位。沒有 AXI4-Lite 時 MAC 靠 `ctl_*` 輸入設定，空著會讀成 0、**接收器根本不會開**，所以 `tie` 把
`ctl_rx_enable` 等全部接常數；IP 版本沒有的名稱會印 WARNING 後略過，第一次跑要逐條看。另有板上系統時鐘產生的 100 MHz
（Ethernet 的 `dclk`、HBM 的 APB、上電重置），HBM 的 AXI 埠直接跑核心時鐘（`AXI_00_ACLK` 是 HBM 的輸入，不是輸出）。標 `[verify]` 的地方
（板卡檔版本、HBM 時鐘、Ethernet RX 埠名、SmartConnect 重置、XDMA 的 BAR 與位址轉換）要在 Vivado 裡確認。
先跑唯讀的預檢（不產生任何之後會用到的東西）：Vivado 版本、零件、U55C 板卡檔、各 IP 找不找得到與授權狀態，並把外殼用到的每個 IP
照外殼的設定建一份、列出真正的 CONFIG 名稱與腳位（`build-vivado/preflight/`；`summary.txt` 會直接列出外殼用到、但 IP 沒有的名稱，
以及 PCS-only 的 `rx_mii_d` 寬度）。照它把 `create_shell.tcl` 裡標 `[verify]` 的名稱一次改好，再跑外殼。
```bash
vivado -mode batch -source hw/shell/u55c/preflight.tcl
vivado -mode batch -source hw/shell/u55c/create_shell.tcl -tclargs -impl               # PCS/PMA only + xgmii_rx（預設）
vivado -mode batch -source hw/shell/u55c/create_shell.tcl -tclargs -impl -xilinx_mac   # 有 MAC 授權時
```

- [ ] **MAC 授權**：10G/25G Ethernet Subsystem 的 MAC 是另外收費的授權（EF-DI-25GEMAC），BASE-R PCS/PMA only 隨 Vivado 附送。
  U55C 草稿預設用 PCS/PMA only ＋ 本 repo 的接收 MAC（README「接收 MAC」）；有 MAC 授權才用 `-xilinx_mac`。沒授權卻用了 MAC 的話，
  Vivado 不是不給產生 bitstream 就是只給有時間限制的評估版——跑 `report_ip_status` 確認。
  - PG210 記載的 PCS-only 接收介面是 **64-bit XGMII**：`rx_mii_d[63:0]`／`rx_mii_c[7:0]`，時鐘 `rx_mii_clk` 是 subsystem 的**輸入**
    （10G 為 156.25 MHz ±100 ppm；接收端的時脈補償 FIFO 在 PCS 裡），每拍一個 word、沒有 valid。腳本從產生的腳位讀寬度：
    64-bit 用 `xgmii64_rx_bd`（`xgmii_gear`：非同步 FIFO 進核心時鐘、一個 word 拆成兩個 32-bit 半 word，再進 `xgmii_rx`）；
    32-bit 用 `xgmii_rx_bd`。`rx_mii_clk` 接 TX MII 時鐘（不會停）；64-bit 時核心時鐘＝MMCM 產生的 2 × TX MII 時鐘（312.5 MHz：
    `xgmii_gear` 每兩拍讀一個 word，同源才剛好跟上），核心的 `RX_SYNC`＝1（接收串流已在核心時鐘，不再經過 `rx_cdc`）。
    TX MII 送 idle。這些腳位名稱（`tx_mii_clk`、`rx_mii_clk`、`tx_mii_d`…）都標了 `[verify]`。
  - 核心時鐘 312.5 MHz 比估計用的 322.27 MHz 慢 3%：時序更寬鬆，延遲的拍數不變、每拍長 3%。主機設定檔要改成 `clock_mhz 312.5`
    （ns 時鐘的每拍增量由它算出；設錯的話 `--probe` 會顯示約 −30,000 ppm 並說時鐘差超過 500 ppm）。
- [ ] **MAC**：兩個 10G/25G Ethernet Subsystem，10GBASE-R，32-bit low-latency 介面。接收時去不去 FCS 都可以（`eth_udp_rx`
  依 UDP 長度取 payload，之後的位元組——padding 或留著的 FCS——略過；系統 testbench 的注入場景有一半 frame 帶 FCS），
  不過濾目的 MAC（卡也不看目的 MAC，只看群組位址與 port）。RX：tdata／tkeep／tlast → `a_*`／`b_*`、
  tuser（FCS 錯）→ `a_err`／`b_err`、各自的 RX 時鐘 → `a_clk`／`b_clk`。TX 不用，但 TX 時鐘拿來當核心時鐘。
- [ ] **核心時鐘** `clk`：不會停的 322.265625 MHz（收發器的 TX user clock，或同一參考時鐘產生的）。**不要用某一埠恢復的
  RX 時鐘**：那條線斷了核心就停了。
- [ ] **重置** `arst`：PCIe 的使用者重置 OR「任一 MAC 還沒 locked」（非同步，`omdc_card_core` 裡面同步到三個時鐘域）。
- [ ] **PCIe**：XDMA 或 QDMA，用 AXI Bridge 模式。
  - BAR0 → AXI4-Lite master →（clock converter）→ `s_*`，4 KiB，暫存器從 offset 0 開始。
  - `m_*`（記錄，AXI4 寫，512-bit）→（clock converter）→ bridge 的 AXI slave → 主機記憶體。位址轉換設成「AXI 位址＝主機實體位址」
    （主機程式寫進 RING_BASE 的是實體位址，`dma vfio` 時是 IOVA——兩者都直接當 PCIe 位址用，見步驟 3 的 IOMMU）。
- [ ] **價位梯**：`m_lad_*`（AXI4 64-bit 讀寫）→ HBM 的一個 pseudo channel 或 DDR 控制器。設定檔的 `ladder_base` 是這塊在
  該 AXI 位址空間裡的位址，大小見 `omdc_host --check` 的輸出。
- [ ] **除錯**：`a_ovf`／`b_ovf`（各自的 RX 時鐘域，每丟一拍跳一次）接 ILA 或計數器；正常時永遠是 0。
- [ ] 外殼建好後先跑 implementation，確認時序（尤其 PCIe 與 MAC 的 IP 時鐘之間的 clock converter）與 CDC 報告。

## 3. 第一次上電（主機）

```bash
lspci -d 10ee: -vv                                # Xilinx 的 vendor ID；確認 BAR0 大小、Link 速度與寬度
sudo setpci -s 0000:01:00.0 COMMAND=0x02:0x02     # 必要時打開 memory space（BDF 換成實際的）
sudo ./build/omdc_host feed.cfg --probe           # 只讀寫暫存器：不開環、不寫設定
```

`--probe` 要看到（範例是模擬核心的輸出）：

```
core: version 1.1, CH_W 4, SLOT_W 8 (256 slots), DMAX 10, 4 recovery pairs, 8 spread tables, TB 15, 72 counters
SCRATCH: 36 patterns, ok
clock: 322.265625 MHz configured; card ... ns in ... host ns: +x.x ppm
STATUS 0x00000f0f: idle 1, book engine idle 1, record output idle 1, AXI idle 1, ...
frame injector: test mode 0x0 (in effect 0x0), busy 0, 0 frames injected
```

- [ ] 讀不到 `OMDC`（ID 錯）：BAR 路徑錯、memory space 沒開、bitstream 不對，或 AXI-Lite 位址轉換不是從 0 開始。
- [ ] build 參數與預期相同（之後的 `--check` 要用這些值）。
- [ ] SCRATCH 失敗：AXI-Lite 路徑（clock converter、位址寬度）有問題。
- [ ] 時鐘偏差在 ±200 ppm 內（卡的晶振與主機的時鐘各約 ±100 ppm）。差很多（例如 −3%）：`clock_mhz` 設錯，或核心接到錯的時鐘。
- [ ] 計數器全是 0（沒有流量）；frame 注入器的測試模式是 0（MAC 接著核心）。

然後準備環的記憶體並檢查設定檔：

```bash
echo 4 | sudo tee /sys/kernel/mm/hugepages/hugepages-2048kB/nr_hugepages   # dma hugepage 用
dmesg | grep -i -e iommu -e dmar                  # dma hugepage／udmabuf：卡寫的是實體位址，IOMMU 要關或 passthrough（iommu=pt）
./build/omdc_host feed.cfg --check --slot-w 8     # 參數用 --probe 讀到的（--tick-bits、--dmax 同理）
sudo ./build/omdc_host feed.cfg --for 10          # 沒有流量：開環、10 秒、記錄 0 筆、AXI 錯誤 0
```

IOMMU 開著又不想改 kernel 參數時，改用 `dma vfio`（只編譯過、沒在硬體上測過）：

```bash
BDF=0000:01:00.0
sudo modprobe vfio-pci
echo vfio-pci | sudo tee /sys/bus/pci/devices/$BDF/driver_override
echo $BDF | sudo tee /sys/bus/pci/devices/$BDF/driver/unbind 2>/dev/null   # 已經綁了別的驅動時
echo $BDF | sudo tee /sys/bus/pci/drivers_probe
ls -l /sys/bus/pci/devices/$BDF/iommu_group        # 同一個 group 的裝置都要綁 vfio-pci（否則 not viable）
ulimit -l unlimited                                # 環的記憶體要釘住（或用 root）
```

設定檔的 `bar` 照舊寫 sysfs 路徑（用來找裝置與 BAR 編號），`--probe` 也走 VFIO。失敗時的訊息會指出是哪一步（group 不 viable、
`VFIO_IOMMU_MAP_DMA` 的 memlock 限制等）。

## 3.5 不接網路線：frame 注入（`--inject`）

卡上的 frame 注入器（`frame_inject.sv`，暫存器 `INJ_*`）把主機寫進來的 frame 當成 MAC 收到的送進核心，所以**接網路線、
設定交換器之前**就能驗證整條資料路徑（解析 → 仲裁 → 簿 → DMA 寫到主機記憶體 → 主機讀環）：

```bash
./build/omdc_rtl_replay --selftest                 # 寫出擷取、設定檔與參考記錄（.serial.csv：一次一個 frame 的模擬結果）
sudo ./build/omdc_host omdc_replay_selftest.pcap.cfg --inject omdc_replay_selftest.pcap --csv inj.csv
tools/omdc_csv_compare.py --ordered inj.csv omdc_replay_selftest.pcap.serial.csv
```

- [ ] `--probe` 的 VERSION 次版號 ≥ 1（沒有注入器時 `--inject` 直接報錯）。
- [ ] `inject: 14470 frames injected`、`stopped: 3465 records, 0 undecodable, 0 after a loss, card dropped 0`。
- [ ] 比對 `identical`（逐筆，時間戳與 ring 位置不比）。注入時 ns 時鐘停住、每個 frame 前載入它的擷取時間、等核心 idle 才送
  下一個，所以與 serial 模式逐筆相同，與 tcpreplay 的節奏無關；`omdc_host_sim --inject` 在模擬核心上跑的就是這個（ctest）。
- [ ] 不同時：先看計數器的 `frame_errors`（frame 組錯）、`accepted_a/b`（頻道表）、`lad_errors`（價位梯記憶體），再看
  AXI 錯誤（DMA 路徑）。這一步過了，第 4 步出問題時就只剩 MAC／交換器／組播設定。
- 注入期間兩個埠都在測試模式（MAC 進來的拍被丟掉），結束時切回 MAC；速度受 BAR 寫入限制（每個 frame 約 ¼ KiB 的 posted write
  加幾次讀），不是線速測試——峰值與過載用第 4、5 步。

## 4. 用已知流量驗證（還不接交易所）

用另一台主機（或同一台的另一張網卡）以 `tcpreplay` 把 pcap 打進卡的埠。**線別由頻道表決定、不由埠決定**（兩個埠共用同一張
`(群組, port) → (頻道, 線)` 表），所以 A、B 線的封包可以走同一條 link；要測兩個埠時把兩條 link 都接上，各送一半也可以。

1. 自測擷取：`./build/omdc_rtl_replay --selftest` 寫出 `omdc_replay_selftest.pcap`、`.cfg`（含證券）、`.spreads`，
   以及模擬的記錄 `omdc_replay_selftest.pcap.rate.csv`（線速）與 `.serial.csv`（一次一個 frame，第 3.5 步用）。設定檔加上 `bar`、`dma` 兩行就能給卡用。
2. 卡端開始收，再送：

   ```bash
   sudo ./build/omdc_host omdc_replay_selftest.pcap.cfg --csv card.csv --for 60     # 卡的主機
   sudo tcpreplay -i <送端網卡> omdc_replay_selftest.pcap                              # 送端：照擷取的時間間隔
   tools/omdc_csv_compare.py card.csv omdc_replay_selftest.pcap.rate.csv            # 逐證券比對（時間戳、ring 位置不比）
   ```

   - [ ] `identical`。tcpreplay 的實際節奏與模擬不會完全一樣，不同頻道的記錄交錯可能不同，但每檔證券的記錄序列必須相同。
     （這份自測流量兩線都掉的訊息要靠 refresh 頻道補；若某檔不同，先看 `rec_*` 計數器與 `lost_before`。）
   - [ ] `omdc_host` 結束時 `undecodable 0`、`after a loss 0`、`card dropped 0`；每秒的計數器裡 `frame_errors`、`fifo_overflows`
     （前端拒收）為 0。`--mbps N`／`--topspeed` 加壓時 `fifo_overflows` 可能大於 0：那是過載，與第 5 步的峰值比較。
   - [ ] `a_ovf`／`b_ovf` 一直是 0。
3. 有真實擷取（HKEX 測試環境或之前錄的）時：`./build/omdc_rtl_replay capture.pcap feed.cfg --mode rate --csv sim.csv` 先在模擬
   核心上跑一次（同時與 C++ 模型比對），再照上面打進卡、比對 `card.csv` 與 `sim.csv`。

## 5. 接 HKEX 的 feed 前後要量的

- [ ] **A/B 時間差**：在接收端同時擷取兩條線（同一台主機、同一個時鐘），

  ```bash
  tools/omdc_ab_skew.py capture.pcap feed.cfg
  ```

  每個頻道印出兩線的封包數、配對到的數量、B − A 的分佈與建議的 `hold_ns`。`hold_ns` 太小：另一條線的複本還沒到就宣告 gap、
  多走恢復；太大：真的兩線都掉時要等更久才恢復。另外 B 落後越多，仲裁器同時暫存的封包越多（README 的「5 µs 時有 3 個 frame
  被拒收」）；量到的差距若在數 µs 以上，用 `omdc_rtl_replay --mode rate` 在模擬核心上重播該擷取，看 `fifo_overflows`。
- [ ] **流量峰值**：開盤、收盤競價前後的封包率。用擷取跑 `omdc_rtl_replay --mode rate`（必要時 `--compress K` 加壓），看前端
  拒收與 `ev_fifo_high`、記錄 FIFO 高水位（`REC_*`、`SNAP_DROPPED`）。
- [ ] **主機端吞吐**：`omdc_host` 每秒的記錄數、`card dropped`；環的大小（`ring_log2`）要撐住主機偶爾的停頓。忙等（預設）
  最穩；`--sleep-us` 省 CPU 但增加延遲與丟記錄的風險。
- [ ] **時間戳與卡內延遲**：記錄的 `rx_ts` 是 frame 第一拍離開 MAC 時卡的 ns 時鐘（啟動時載入主機的 wall clock，之後只靠
  卡的晶振），`tx_ts` 是同一個時鐘在該筆記錄開始 DMA 寫出時的值，所以 `tx_ts − rx_ts` 就是卡內的時間（解析、仲裁——含等另一條線
  補洞——、event FIFO、簿、快照、記錄 FIFO；不含 MAC、PCIe 與主機輪詢）：

  ```bash
  tools/omdc_latency.py card.csv --clock-mhz 322.265625      # 依 op 分組的 p50／p90／p99／p99.9／max（--by ch 依頻道）
  ```

  模擬核心上（ctest `omdc_latency`）中位數約 340 ns（約 110 拍）；長尾是等另一條線補洞的封包（最多 `hold_ns`）與 refresh 批次
  後面排隊的事件。恢復記錄（op recovery）帶的是開始重建的 refresh 封包的時間，另列、不算進總計。`rx_ts` 與交易所的 SendTime
  （訊息裡的時間）相比在沒有 PTP 校正前只能看相對變化，不能當絕對延遲。`--inject` 時時鐘停住，這個數字沒有意義。

## 6. 症狀 → 先查

| 症狀 | 先查 |
|---|---|
| `omdc_host` 印出 `card not answering` 並停止 | 執行中 ID 讀回不是 `OMDC`（通常是 0xFFFFFFFF）：PCIe link 掉了、卡被重置（bitstream 重載、外殼的 reset）、熱插拔；`dmesg` 看 AER 錯誤 |
| `--probe` 讀到 0xFFFFFFFF | BAR 沒對到、memory space 沒開、PCIe link 掉了（`lspci -vv` 的 LnkSta） |
| 時鐘偏差很大 | `clock_mhz`；核心是否接到 322.266 MHz 的 TX 時鐘 |
| 開環後沒有記錄、AXI 寫入數 0 | `CTRL` 的快照輸出啟用；`STATUS` 的 AXI idle；bridge 的 AXI slave 位址轉換 |
| 記錄都是 undecodable | 環的位址錯（IOMMU 開著卻用 dma hugepage／udmabuf——改 `iommu=pt` 或 `dma vfio`；或 bridge 位址轉換加了偏移）；512-bit 寫入被 bridge 拆開或重排 |
| `AXI_ERRORS` 增加 | bridge 拒絕寫入：位址超出 BAR 窗口或沒有對應的主機記憶體 |
| `frames_a`／`frames_b` 是 0 | MAC 沒 link、RX 沒接上、reset 沒放開、埠在注入器的測試模式（`--probe` 的 frame injector 行） |
| 有 frame 但 `accepted_*` 是 0 | 頻道表：群組位址、port 與設定檔不同；VLAN（支援 802.1Q 一層）；IPv4 選項或分段（不支援） |
| `gaps`、`rec_gaps` 一直增加 | `hold_ns`（第 5 步）；某條線斷了；恢復配對（`refresh`）設錯 |
| `fifo_overflows` 增加 | 流量超過前端吞吐（亂序暫存的封包要走兩次）；兩線差距太大 |
| `a_ovf`／`b_ovf` 跳動 | 核心時鐘比線路慢很多（錯的時鐘），或 `arst` 卡住 |
| `card dropped` 增加 | 主機讀太慢：加大 `ring_log2`、不要 `--sleep-us`、把程式綁在獨立的 CPU 核心 |
