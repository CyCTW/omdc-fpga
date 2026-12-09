# omdc-fpga

港交所 OMD-C Securities FullTick（SF）行情的硬體解碼與訂單簿：C++ 參考模型、位元精確的硬體模型（hwmodel）、
SystemVerilog RTL，以及用 Verilator 把 RTL 與 C++ 模型逐筆比對的 testbench。從 full-orderbook-lab 抽出。
整體規劃見 [`docs/omdc_sf_fpga_plan.md`](docs/omdc_sf_fpga_plan.md)。

```
MAC A/B ─► omdc_frontend（Eth/VLAN/IPv4/UDP、A/B 仲裁、切割、解碼）─► event FIFO
        ─► omdc_recovery（gap／盤中加入從 refresh 頻道恢復）─► book_engine（前 N 檔價位快照）
        ─► snap_dma（快照記錄 → 主機記憶體的環形緩衝）
omdc_system = 上面全部 + AXI4-Lite 暫存器 + ns 時鐘 + AXI4 寫出 + 測試用 frame 注入器（板級外殼看到的核心）
```

**現況**：RTL 與 C++ 模型逐筆相同（序列、兩埠線速、掉包、refresh 恢復、慢主機）；主機程式（BAR、DMA 環、設定、讀取）已對
Verilator 版核心跑過，含不接網路的 frame 注入路徑。還沒有的：Vivado 的時序與資源（Yosys 估計已沒有終點超過 2.8 ns 預算，最差 2.80 ns；這不是 signoff）、
板級外殼（MAC、PCIe、HBM／DDR 的 IP）、實機。上卡的步驟與檢查見 [`docs/bringup.md`](docs/bringup.md)。

## 目錄

| 路徑 | 內容 |
|---|---|
| `include/obl/omdc/` | OMD-C decoder（訊息、A/B 仲裁、refresh 恢復、spread table、book adapter） |
| `include/obl/hwmodel/` | 硬體的位元精確模型：簿引擎、恢復級、OMD-C → 事件、快照記錄格式；暫存器表與主機驅動 |
| `hw/rtl/` | RTL：前端、簿引擎、恢復級、整合（`omdc_top.sv`）、快照輸出（`snap_dma.sv`）、控制面與系統（`omdc_regs.sv`、`axi_line_writer.sv`、`omdc_system.sv`、測試用 frame 注入器 `frame_inject.sv`）、MAC 接收時脈跨越與板級外殼的頂層（`rx_cdc.sv`、`omdc_card_core.sv`）、接收 MAC（`xgmii_rx.sv`、64-bit XGMII 的時脈跨越 `xgmii_gear.sv`：只用 PCS/PMA 時代替授權 MAC） |
| `hw/tb/` | Verilator testbench（RTL vs C++ 模型）與植入錯誤檢查 `mutation_check.py` |
| `tests/` | `test_omdc`（decoder）、`test_hwmodel`（hwmodel vs 軟體 L3 簿、恢復的無損等價） |
| `hw/shell/` | 板級外殼用：`omdc_card_core`、`xgmii_rx`、`xgmii64_rx` 的純 Verilog 包裝（Vivado block design 的 module reference，AXI 介面命名）；`u55c/`：Alveo U55C 外殼的 block design 腳本與約束（草稿，未在 Vivado 跑過） |
| `hw/formal/` | 有界形式驗證（Yosys 內建 SAT）：`rx_cdc` 與 `xgmii_gear` 的指標不變量、`pkt_fifo` 的緩衝與指標不變量 |
| `hw/syn/` | 開源合成估計：`estimate.sh`（Yosys，UltraScale+）、`depth.py`（暫存器到暫存器的路徑估計）；Vivado out-of-context 腳本 |
| `tools/omdc_host.cpp` | 卡的主機程式（Linux）：mmap BAR、DMA 環（hugepage 或 u-dma-buf）、依設定檔做 bring-up、讀記錄、每秒印計數器；設定檔格式與 bring-up 順序在 `include/obl/hwmodel/omdc_config.hpp` |
| `tools/omdc_csv_compare.py`、`tools/omdc_ab_skew.py`、`tools/omdc_latency.py` | 比對兩份記錄 CSV（逐證券或逐筆）；從擷取量 A/B 兩線的時間差（決定 `hold_ns`）；記錄的卡內時間分佈 |
| `docs/bringup.md` | bring-up 清單：Vivado、板級外殼、第一次上電、用已知流量驗證、接 feed 前後要量的、症狀對照 |
| `tools/omdc_rtl_replay.cpp` | pcap 重播：擷取的 OMD-C 封包送進整個 RTL 核心（經驅動程式設定、從 DMA 環讀回），與 C++ 全鏈逐筆比對 |
| `tools/omdc_synth.hpp` | 合成 OMD-C 資料（由 XDP order flow 產生器轉譯；A/B 線、掉包、refresh 頻道） |
| `tools/gen_key_hash.py` | 產生 `hw/rtl/key_hash_tab.svh`（委託表 key hash 的查表，與 `key_hash.hpp` 同一組亂數；`--check` 檢查是否一致） |
| `include/obl/book/`、`include/obl/xdp/`、`include/obl/sim/` | 測試用的支援程式：軟體 L3 參考簿、XDP 格式、合成 order flow 產生器 |

## 建置與測試

```bash
cmake -B build -S . && cmake --build build -j
ctest --test-dir build          # test_omdc、test_hwmodel、key_hash_tables，以及（有 Verilator 時）14 個 RTL testbench 的 --quick 版、`omdc_card_core` 的 lint、pcap 重播的自測、主機程式（設定檔檢查、`--probe`、接模擬核心跑完一段擷取——經 MAC 與經 frame 注入器——並與重播的記錄比對）、A/B 時間差工具、卡內延遲工具
./build/tb_omdc_top             # 完整版（其他 tb_* 同理）
python3 hw/tb/mutation_check.py build [frontend|book|table|rec|top|dma|sys|lad|cdc]   # 植入錯誤檢查
hw/syn/estimate.sh book_engine -G SLOT_W=2 -G TB=12 -G BB_MAX=8      # 開源合成估計（見「合成估計」一節）
```

需要 C++20 編譯器與 CMake 3.20+；RTL testbench 需要 Verilator（5.020 測過），找不到時自動略過（`-DOBL_WITH_RTL=OFF` 可關掉）。

## HKEX OMD-C decoder（`include/obl/omdc/`）

依 HKEX 公開的 OMD-C Binary Interface Specifications v1.47 與 Developer's Guide v1.15 實作，
同時是之後 FPGA 版本（[`docs/omdc_sf_fpga_plan.md`](docs/omdc_sf_fpga_plan.md)）的參考模型。

| 檔案 | 內容 |
|---|---|
| `messages.hpp` | 封包標頭與訊息 layout：30/31/32/33/34、50/51、11/20/21、100/105/203、RTS 的 101/102/201/202；encoder 與 decoder 共用同一組 offset |
| `decoder.hpp` | 封包結構檢查、**訊息層級 A/B 仲裁**、heartbeat gap 偵測、Sequence Reset |
| `book_adapter.hpp` | → 任何 book 變體（`L3Book`、aggregate 簿）；證券參考資料；feed 不變量檢查 |
| `event_recorder.hpp` | → `book::Event`（事件流） |
| `recovery.hpp` | Refresh 頻道恢復（`SnapshotSync`）：盤中加入、gap、DR Signal 2 之後用快照重建頻道 |
| `spread_table.hpp` | 價格 ↔ tick 索引（依 SpreadTableCode 分段；表格可由檔案載入） |

仲裁語意（與 XDP 版本的差異）：

- A/B 兩線的訊息與序號相同，但**封包切法可以不同**，所以以訊息為單位仲裁：部分重疊的封包從第一則新訊息開始處理。
- 序號超前的封包**先暫存、不套用**，等另一條線補洞；超過 `--hold-us`（預設 1000 µs）才宣告 gap、回報給 visitor，
  再處理暫存的封包。缺口之後的訊息不會先套用（Modify/Delete 可能指向缺口裡的 Add）。
- Heartbeat 的 SeqNum 是上一則訊息的序號，安靜期間也能發現漏掉的尾巴。
- Sequence Reset：清該頻道的證券。規格說 reset 之後預期 `NewSeqNo`（= 1），但 reset 本身也帶序號 1，
  所以下一則是 1 還是 2 兩種都接受，並在統計中記錄實際看到的是哪一種（`data numbered NewSeqNo+1 after reset`）。

Book 對應：board lot 簿的 key 是 SecurityCode，零股簿是 SecurityCode + 100000；Modify 只帶新數量，價格取自掛單；
**數量增加視為失去排隊優先權**（`OrderBookPosition` 對證券一律為 0，feed 無法確認，需用真實資料驗證）；
Trade 不改簿；Sequence Reset 清該頻道、DR Signal 1 清全部。

Refresh 恢復（`SnapshotSync`，規格 §4.4）：refresh 頻道和即時頻道走同一個仲裁器（各自的序號），`SnapshotSync`
夾在仲裁器與 book adapter 之間。即時頻道在三種情況進入恢復：盤中才加入（第一則不是 Sequence Reset）、宣告 gap
（RTS 補洞尚未實作，所以 gap 直接走 refresh）、DR Signal 2。恢復期間即時訊息只緩衝不套用；refresh 頻道丟棄到第一個
Refresh Complete，收集到下一個 Refresh Complete，其 `LastSeqNum` 就是快照對齊的即時序號。快照**只有在不留洞時才套用**：
`LastSeqNum` 不早於任何已發生 gap 的結尾，且緩衝的第一則 ≤ `LastSeqNum + 1`；否則略過、等下一份。套用＝清掉該頻道的簿
（`on_channel_clear`）→ 快照的 Add Order 等 → 緩衝中序號 > `LastSeqNum` 的訊息依序套用 → 回到 LIVE。快照收集中
refresh 頻道出現 gap（refresh 不能重傳）則整份作廢。visitor 從 `MsgContext::source` 分得出即時／快照／緩衝來源，
`on_channel_state` 回報頻道 stale／live。

命令列工具（`obl_gen --format omdc` 產生合成錄檔、`obl_dump --format omdc` 檢查錄檔與恢復統計、`obl_bench --format omdc`）
與多種 book 變體的效能比較留在原本的 full-orderbook-lab，這個 repo 只放 decoder、硬體模型與 RTL。

拿到真實錄檔時要看的指標（都應該是 0，否則代表 layout、語意或錄檔有問題）：unknown-order refs（錄檔若從盤中開始則例外）、
side mismatches、off-grid prices（需載入現行 spread table）、`OrderBookPosition != 0`、crossed books、short msgs、bad side。
`modify qty increases` 與 reset 後的序號慣例則是要用真實資料確認的規格疑點。

測試（`tests/test_omdc.cpp`）：依規格 offset 手寫的 bytes、封包檢查、規格 4.2 的兩線不同切法範例、暫存補洞、逾時 gap、
heartbeat gap、reset 兩種序號慣例、暫存上限；**隨機性質測試**（兩線隨機切法、各自掉包、同時掉包、時間差：每則最多處理一次、
依序、處理過的加上回報的 gap 正好涵蓋整個序列，hold 無上限時回報的缺漏正好等於兩線都沒送到的訊息）；
adapter 與直接操作 L3 book 的結果（含排隊順序）一致；XDP 原始 order flow 與轉譯成 OMD-C、經兩線掉包後重建的 book 完全相同。
Refresh 恢復：手寫情境逐步核對事件順序（盤中加入、快照太舊、緩衝 ≤ `LastSeqNum` 丟棄 / > 的依序重放、refresh gap
作廢快照、只靠 heartbeat 發現的尾端 gap、恢復中再 gap、DR Signal 2、到結尾仍未恢復）；端對端：盤中 40% 才加入、
即時頻道兩線同時掉包、再加上 refresh 頻道掉包，三種情況最後的簿都和無損版本 checksum 相同（adapter 與 event 兩條路徑）。
植入錯誤（部分重疊沒跳過、不暫存直接報 gap、忽略 heartbeat、補洞後計時器重設、reset 忽略 NewSeqNo、
零股混進整股簿、漏 side 檢查、暫存沒換成較長的封包、Delete 沒派送）都會被測試抓到；「單則 gap 不回報」會讓仲裁器卡住（測試逾時）。
恢復層的植入錯誤（允許緩衝與快照之間留一則洞、`seq == LastSeqNum` 的緩衝訊息重放、套用前不清頻道、不檢查 gap 結尾、
恢復中再 gap 不提高門檻、忽略 refresh gap、不偵測盤中加入、gap 恢復不記 gap 結尾）也都會被抓到。

## OMD-C 前端 RTL（`hw/`）

規劃文件的第 2 階段：兩個 MAC 埠（A/B 線）→ Eth/VLAN/IPv4/UDP 解析與頻道對應 → 每埠封包 FIFO →
訊息層級 A/B 仲裁（含 hold slot）→ 訊息切割 → 正規化事件。SystemVerilog，32-bit datapath、單一時脈
（目標 322 MHz，即 10GbE 線速）。

| 檔案 | 內容 |
|---|---|
| `omdc_pkg.sv` | op 碼、MsgType、各類型最小長度（與 C++ 相同）、side 位移、little-endian 欄位擷取 |
| `eth_udp_rx.sv` | 可選 VLAN、IPv4（IHL 5、不分段、UDP）、`(group, port) → (channel, line)` 表；payload 重新對齊成 32-bit word；最後一個 word 等 frame 結束才送，MAC 錯誤與截斷隨 last 一起標記 |
| `pkt_fifo.sv` | 每埠 FIFO：整個 frame 放得下才收（溢位只丟整包，仲裁器不會等不到 word）；一次看 4 個 word、可一次彈出 4 個（從 8 個 word 的暫存緩衝出來）；記錄每個 frame 的結尾，重複封包讀完標頭後一拍丟掉其餘部分 |
| `omdc_arbiter.sv` | `omdc::Arbiter` 的 RTL：heartbeat placeholder、Sequence Reset（兩種序號慣例、另一線複本去重）、late join、重複／部分重疊／hold、暫存複本升級、超過 MAXH 宣告 overflow gap、drain、hold 逾時掃描、`flush`（= `finish()`）；兩埠以 rx 時間戳較早者優先 |
| `omdc_split.sv` | 依 MsgSize 切割，每則訊息前 32 bytes 對齊到 byte 0，最後一個 byte 一到就送出（cut-through）；跳過部分重疊中已送過的訊息 |
| `omdc_decode.sv` | 正規化事件：ADD / MODIFY / DELETE / ADD_ODD / DELETE_ODD / TRADE / TRADE_CXL / SEQ_RESET / DR / REFRESH_END / OTHER / GAP / MALFORMED |
| `omdc_frontend.sv` | 頂層（含所有計數器） |

驗證（`hw/tb/tb_omdc_frontend.cpp`，Verilator C++ testbench；`ctest` 跑 `--quick`）：同一串 datagram 同時餵給
C++ `omdc::Arbiter`（reference model）與 RTL。

- **序列模式**（一次一個 frame，等 RTL 閒置）：**逐筆事件與 18 個統計計數器完全相同**。涵蓋定向情境（reset 兩種序號慣例與去重、
  heartbeat gap 與時間推進、hold／補洞／暫存複本升級、overflow、late join 與全部訊息類型、奇數長度訊息與 PktSize 之後的多餘 bytes、
  最小 frame 補齊、兩頻道交錯、end of input、malformed 標頭與解析器要丟棄的 frame）、合成 session（單線、A 掉包、B 掉包、
  兩線都掉、加 refresh 頻道）與 16 輪隨機兩線切法。
- **並行模式**（兩埠同時、線速）：frame 依擷取時間上線，受線速限制往後排；rx 時間戳＝payload 實際進 FIFO 的時間，
  model 用同一組時間戳、同一順序。兩線切法相同（真實 feed）、時間差 0 ns／300 ns／1 µs／20 µs、各自掉包：送出的訊息與 model
  完全相同，**沒有任何 frame 被拒收**；B 線隨機重切（多數 B 封包部分重疊，必須逐 word 走過）也相同。過載（大量 hold、8 倍密度）
  時 FIFO 拒收整個 frame（完整版 343 個；時序修正前 272 個，差在仲裁器的 slot 搜尋多了幾拍延遲），檢查不卡住、不重複、不亂序、每個序號不是送出就是回報為 gap，且送出的每則訊息都等於
  model 的同序號訊息。
- **延遲**（閒置、依序）：frame 最後一拍 → 最後一個事件 10 拍（≈ 31 ns @ 322 MHz），與封包大小無關；前面的訊息在 frame
  還在進來時就已送出。（時序修正前是 7 拍：切割器的 MALFORMED 改從暫存器送出、仲裁器多一個決策級、解碼器分成兩級；
  封包 FIFO 的暫存輸出緩衝再多 1 拍。）
- **吞吐**：依序送達的封包花「word 數＋約 4 拍」，重複封包在 frame 收完後約 5 拍；暫存（亂序）的封包要寫入再重放，word 花兩次。
  每埠 FIFO 2,048 words（8 KiB）。
- **封包 FIFO 的有界形式驗證**（`hw/formal/pkt_fifo.sh`，ctest `pkt_fifo_formal`，約 100 秒；Yosys 內建 SAT，slang 前端讀
  SystemVerilog、原生 yosys 解）：DEPTH 8、從 reset 起 10 拍內解析器與仲裁器所有允許的輸入（解析器送格式正確的 frame，可有空拍、
  太大的會被拒收；仲裁器只彈出有的 word、不越過 last、只在完整 frame 尾且沒有彈出、沒有待算的 frame 尾時丟 frame——這些是假設），
  證明：8 個 word 的暫存緩衝永遠等於記憶體從讀指標起的內容（補位的 bank 輪替與移位正確）、`rpm = rp + rq + oc`、`avail` 等於
  緩衝數量、bank 讀位址正確、還沒讀的 word 不會被覆寫、記憶體的位址會繞回。資料位元只留 2 個（其餘假設為 0：每個位元走同樣的路）。
  植入「補位取錯 bank」「丟 frame 後保留待加的彈出數」「bank 位址早一個 word 前進」「空間多算 1 個 word」都會被抓到。
  不是無界證明（k-induction 還需要 frame 尾順序等不變量）。
- **植入錯誤**（`hw/tb/mutation_check.py`，一次植入一個、重建、跑 `--quick`）：部分重疊少跳一則、暫存複本升級條件錯、
  heartbeat placeholder 被當資料重放、heartbeat gap 原因沒回報、依序封包後不 drain、hold 逾時晚 1 µs、slot 搜尋結果早一拍用、
  逾時旗標過期還用、slot 搜尋算錯暫存數、drain 在 gap 改過期望序號前就比較、兩埠固定優先（不看時間戳）、
  丟 frame 時多丟下一個 frame 的一個 word、切割器在 skip 1／skip 2+ 後丟掉第一則、剛好結束在 PktSize 的訊息被當 malformed、
  跨 word 的 MsgSize 不看高位元組就結束、跨 word 的 5-byte 訊息早一個 byte 結束、word 開頭的 4-byte 訊息沒送、新訊息剩餘 byte 數取錯起點、FIFO 的 bank 列晚一個 word 前進、
  FIFO 新 word 蓋掉緩衝裡的、補進超過緩衝空位、丟 frame 時留下緩衝裡的 word、
  Add Order 價格位移錯一個 byte、短訊息沒過濾、2-byte 結尾當成完整 word、短結尾早一拍、頻道表不比 UDP port、
  VLAN 沒有位移 payload——**29 種全部抓到**。（原本的「跨 word 的 MsgSize < 4 被接受」在切割器改寫後只影響 MALFORMED 送出的時間——
  這種訊息不可能在下一個 word 結束，封包到結尾時一樣判為 malformed——換成上面兩種，並補了 MsgSize 4／5／260／261 跨 word 的測試。）

RTL 與 C++ 的刻意差異：訊息結構錯誤（MsgSize < 4、超出 PktSize、訊息數不足）時 C++ 整包丟棄，RTL 是 cut-through、
已送出的訊息收不回，所以送到出錯處為止，再對沒送出的序號送一個 `MALFORMED [first, last]` 事件（testbench 直接檢查期望事件）；
結構正確的封包兩者完全相同。FIFO 拒收的 frame 計入 `cnt_fifo_overflows`。

資源（預設 4 頻道、MAXH 7）：slot 記憶體 NCH×(MAXH+1)+1 = 33 個 2 KiB slot（約 15 個 BRAM36；Yosys 放成 3 個 URAM），
FIFO 每埠 8 KiB（4 個 bank 非同步讀出，Yosys 目前放成 LUTRAM，見「合成估計」），前面 8 個 word 在暫存緩衝裡。
時序：開源合成估計（下面「合成估計」一節）找出的深路徑已切開——仲裁器的 slot 搜尋改成暫存的歸約樹（97 → 7 級 LUT），
葉節點的比對位元、hold key、搜尋結果與期望序號的比較都先進暫存器（搜尋延遲 5 拍），64-bit rx 時間戳的最小值每一級都暫存；
切割器改成一個 word 的 4 個 byte 平行處理，下一則訊息在 4 個起點的長度與檢查也平行算好再選（36 → 6 級）；
整機估計裡切割器的輸出暫存器（約 700 個終點，3.0–3.15 ns）都等在「MsgSize 跨 word 時與封包剩餘長度的 17-bit 比較」後面：
跨 word 的訊息若在下一個 word 結束，MsgSize 只能是 4 或 5（高位元組 0），而且一定放得進封包（此時剩餘長度＝下一個 word 的
剩餘長度＋1），所以結束與下一則訊息的開始不再等那個比較，比較只用來設錯誤旗標；
解碼器分兩級（先算 one-hot 類型、短訊息旗標、Side，再取欄位）；UDP 解析用遞減的剩餘 word 計數與暫存旗標取代 17-bit 比較，
頻道表分兩拍查（第 8 拍比群組位址、第 9 拍比 port）；封包 FIFO 改成 4 個交錯 bank（原本 4 個非同步讀口會複製成約 35,000 個 LUT）；
整機估計找到的跨模組迴路（FIFO 讀指標 → 記憶體 → 仲裁器 → 彈出數 → 讀指標，4.90 ns／10 級）用 8 個 word 的暫存輸出緩衝切開：
記憶體讀取、bank 旋轉、新 word 的放置只看暫存器，仲裁器的彈出數只推移緩衝（寫入到看得見多 1 拍；重複封包丟掉時緩衝清空、
從 frame 結尾重讀，後面的 word 還在記憶體裡）。
尚未做：頻道 kind（refresh / DR / 零股）。MAC/PCS 用 Xilinx 的 IP；MAC 接收時脈到核心時脈的跨越見「控制面與系統整合」的
`rx_cdc.sv`。簿引擎與整合見下一節。

```bash
# 需要 Verilator（5.020 測過）；找不到時 CMake 自動略過（-DOBL_WITH_RTL=OFF 可關掉）
./build/tb_omdc_frontend           # 完整版；--quick 是 ctest 用的較小版本
python3 hw/tb/mutation_check.py build frontend   # 前端的植入錯誤檢查（約 2 分鐘）
```

## OMD-C 簿引擎（`include/obl/hwmodel/`、`hw/rtl/book_engine.sv`、`hw/rtl/omdc_recovery.sv`、`hw/rtl/omdc_top.sv`）

規劃文件的第 3 階段：正規化事件 → 每檔證券（整股簿＋零股簿）的前 N 檔價位快照。
**硬體不維護價位內的排隊順序**：每個價位只記「總量＋筆數」，用逐筆委託（L3）訊息組出價量書。
OMD-C 的 Modify/Delete 只帶 OrderId、不帶價格，所以一定要有委託表（OrderId → 方向、價位、剩餘量）；能省的是佇列。
（軟體端同樣取捨的效能比較在 full-orderbook-lab 的 README「結果 10」。）

**規格：`hwmodel::BookEngine`**（`include/obl/hwmodel/book_engine.hpp`）是位元精確的 C++ 模型，RTL 逐筆照它做：

| 部分 | 內容 |
|---|---|
| 證券表 | SecurityCode（17 bit）→ slot；slot → {SecurityCode、spread table、頻道} |
| 價格 ↔ tick | 每張 spread table 最多 16 段；除法用倒數乘法 `(x·⌈2³²/step⌉) >> 32`，不在格點上、超出表、tick ≥ 2^tick_bits 都是 bad price |
| 委託表 | 兩張 2^B bucket × 4 way 的 cuckoo 表＋16 格 stash；hash 用 tabulation hash（key 的 10 個 byte——OrderId 8 個、簿號 slot·2＋零股 2 個——各查一張 256 × 64-bit 亂數表後 XOR，低 32 bit 給第一張表、高 32 bit 給第二張，`key_hash.hpp`；硬體是查表加 XOR，不用乘法器）；插入選較空的 bucket，兩邊都滿時做最多 16 次 kick（被踢的 way 由一個不歸零的計數器決定，完全可重現），還沒地方就進 stash；刪除時 stash 裡屬於該 bucket 的最低一筆搬回來（stash 會自己排空）。key＝(slot, 零股, OrderId)：委託只記 slot、不記 SecurityCode（證券表一對一對應），4,096 個 slot 時每筆 139 bits，放得進 2 個 72-bit URAM 寬度；所以 slot 只能在它的簿清掉之後（換日、或清該頻道）才換給別的證券 |
| 世代編號 | 每個 slot 一個 12 bit 世代；每筆委託記下寫入時的世代，`valid` 且世代相同才算存在。清簿＝世代 +1（O(1)，不掃表），舊委託變成空位、之後被覆寫。同一 slot 清 4,096 次才會繞回（每天開盤前重設即可） |
| 價位 | 每邊每 tick 一格 {總量 mod 2^44、筆數 mod 2^20}；價格 0 是市價單：存進委託表、不上價位 |
| 事件 | Add/Add Odd、Modify（只有整股）、Delete/Delete Odd、Sequence Reset（清該頻道所有簿）、DR（1 清全部、2 全部 stale）、gap / malformed（該頻道 stale）；重複單、未知單、bad price、表滿都把該簿標 stale |
| RECOVERY（恢復級送來） | begin：該頻道的簿標 stale（照常發佈），然後該頻道進入 quiet（不發佈）；clear：清該頻道的簿；live：解除 quiet，該頻道每本簿無條件發佈一次 |
| 發佈 | 每個事件之後，前 N 檔或 stale 旗標有變的簿各發一筆快照（slot 由小到大、整股先於零股），沒變不發；quiet 頻道不發 |

`tests/test_hwmodel.cpp`：Part A 價位表全部價格的 tick 換算、定向規則、委託表容量（負載 80% 長時間 churn 沒有拒收、stash 最高 2；
90% 開始拒收）；正式規模（2 × 2^17 bucket × 4 way＝1,048,576 格、4,096 個 slot、OrderId 全市場遞增或隨機）：
負載 0.8（83.9 萬筆存活委託）churn 30 萬次沒有拒收、stash 最高 1–2 格，**負載 0.85 就拒收 2.4%**（stash 一滿，需要 kick 的插入直接失敗；
表越大，同時難插入的委託越多，16 格 stash 撐不住）——設計點是負載 0.8，以及對軟體 L3 簿（`MapStdBook` + `BookAdapter`）的差分測試：合成 OMD-C session（單線、A+B 且 A 掉 3%）、深度 5／10，
**71,782 與 84,058 筆快照完全相同**。世代編號：清簿後同一 OrderId 不算重複、舊委託刪不到、stash 裡的舊世代委託不佔位。

**恢復級：`hwmodel::Recovery`**（`include/obl/hwmodel/recovery.hpp`）在前端事件與簿引擎之間，規則與軟體 `SnapshotSync` 相同
（快照可用條件、作廢、門檻），差別在結構：快照**不收集**，一邊收一邊直接套用到 quiet 中的簿，不能用就用 clear 丟掉——
所以只需要緩衝即時頻道的委託事件，不必緩衝快照。最多 4 組 refresh → 即時頻道：

| 情況 | 動作 |
|---|---|
| 即時頻道 gap / malformed（live）、盤中加入（第一則非 gap 的訊息不是 Sequence Reset）、DR 2 | 送 begin；之後即時委託事件進緩衝 |
| refresh 頻道的 Refresh Complete | 收集中且可用：重放緩衝裡 seq > `LastSeqNum` 的事件，送 live（seq = 最後套用的即時序號）；否則送 clear，從這裡開始收下一份 |
| refresh 頻道的委託事件（收集中） | 改成即時頻道的事件送進簿引擎 |
| refresh gap、DR 1 | 收集中的快照作廢 |
| 恢復中再 gap | 清空緩衝、門檻提高到 gap 結尾；緩衝滿：清空、門檻提高到該則序號 |
| 恢復中 Sequence Reset | 照送（清簿），送 live |

測試的性質是**無損等價**：同一份 session 有掉包＋refresh 時，每一筆非 stale 的快照都必須等於無損版本在同一個即時序號後的簿，
最後每本簿都和無損版本相同、頻道回到 live。五個情境（無損＋refresh、真 gap、盤中加入 30%、gap＋refresh 掉包、緩衝只有 2,500）
全部成立，例如真 gap 情境恢復 16 次（15 份快照太舊被略過）、refresh 掉包情境 9 份快照作廢。

**RTL：`book_engine.sv`**。一次處理一個事件（不需要 forwarding），每一級都是為了 322 MHz 切的：

```
IDLE（OrderId 8 個 byte 查 hash 表）→ SEC（加上簿號的 2 個 byte → 兩個 bucket）→ TRD（讀 bucket，TBL_LAT 拍）
  → LOOK（bucket 進暫存器）→ LOOK2（key 比對；讀各 way 所屬 slot 的世代）→ LOOK3（存在與否、空 way、stash 空位）→ LOOK4（選出命中、排空候選）
  → DEC（決定、委託表寫回、stash 排空；同時發出價位讀取）→ [INS / KICK KH KRD KG KG2 KCHK KACT]
  → LVL2（價位的舊值：在快取裡找）→ LVL3（加減）→ LVL4（送更新給外部價位梯；同時和快取比較）→ CA1（每格的來源）→ CA2（搬移；沒有補位就直接發佈）
  → [RFS RFQ RFA RFL3 補位：向價位梯查詢、等回答 → PUB]
價格 → tick 從 TRD 開始平行算（段比較、段號、取欄位、x·倒數 與 q·step 各兩級、格點檢查），Add 的 DEC 等它；
tick → 價格（6 級）在 tick 知道時開始，只有插入新價位時 CA2 才要等。
```

- 委託表（`order_table.sv`）：每張 2^`BB_MAX` 個 bucket（預設 17：兩張共 1,048,576 格）、一讀一寫，讀出延遲 `TBL_LAT` 拍
  （預設 4：2^17 深的 URAM 要串 32 個，需要 pipeline）。讀和寫走同一條輸入 pipeline，所以依序生效：讀一定看得到先前送出的寫，
  同一拍的寫讀到舊值。簿引擎在讀 bucket（TRD）與每次 kick（KRD）等 `TBL_LAT` 拍。
- 每邊價位：完整的價位梯在**外部記憶體**（`price_ladder.sv`，見下方），簿引擎只留每本簿的前 N 快取
  （{tick, 價格, 量, 筆數}，就是上次發佈的內容）。價位的舊值從快取來：在快取裡就是那一格；不在快取、但快取沒滿或 tick 比快取最差檔好
  ——就是空的；比滿快取的最差檔還差——在前 N 之外，值不影響輸出。前兩種情況簿引擎知道新值，送**絕對值**更新（價位梯不必先讀），
  第三種送增量。新價位直接插入；快取滿時某檔被清空，就向價位梯查「比快取最差檔差的最好一檔」補上（事件等回答）。
  因為快取必須恰好是前 N 檔，**改深度要先清簿**。
- 清簿：逐簿走一遍（略過的簿 1 拍、清的簿 3 拍、標 stale 的簿 2 拍）發快照，委託表只把 slot 的世代 +1，不掃表。
  slot 是否在這次清單裡提前一拍算好（同一 slot 的兩本簿共用），所以略過的簿仍是 1 拍。
- 大表都是有暫存讀口的 RAM：證券表（2^17 深，讀出多一級暫存；事件在輸入口等過至少一拍就不用多等）、slot 屬性、
  slot 世代（每個 way 一個讀口）、每本簿的 stale 旗標、快取；沒有任何 4,096 選 1 的暫存器陣列。
- 每個事件的拍數（`TBL_LAT`＝4）：Modify/Delete 約 15 拍、插入新價位的 Add 約 17 拍（補位另加一次價位梯查詢＝一到三次記憶體來回、
  每次 kick 6＋`TBL_LAT` 拍），未訂閱的 2 拍。價位梯在晶片內時合成 session 平均 10.2 拍／事件；移到外部記憶體（平均延遲 25 拍、
  10% 拍子不 ready）之後是 **15–23 拍／事件**（深度 10 最快：補位少；深度 1 最慢），322 MHz 下每秒約 1,400–2,200 萬筆。
  瓶頸是價位梯一次只處理一個命令、一次只有一個讀取在外（命中 cache 的更新約 8 拍）；要更快可以讓命令重疊或多個讀取在外。

驗證（`hw/tb/tb_book_engine.cpp`）：同一組設定與事件同時餵給 RTL 與 `hwmodel`，**快照序列（每個欄位、順序）與 15 個計數器完全相同**：

- 定向：上述每一條規則（含價格表上下界、段邊界、tick 2^15、SecurityCode ≥ 2^17 的別名、忽略的 op）；
- 隨機：Part A 多段價位表與寬幅一分錢表、價格跨段且分散（bitmap 跨 word 搜尋）、極小委託表（2×8／2×16 bucket：大量 kick、stash 滿、表滿）、
  未知／重複單、方向不符、清簿與 stale；
- 合成 OMD-C session（經 `omdc::Arbiter`、單線與兩線有 gap），深度 1／3／5／10。
- 反壓：隨機測試中 30% 的拍子拉 `snap_hold`，結果必須不變，且 `snap_hold` 持續為高時最多再出一筆快照（手上的事件）。
- 正式規模委託表：2^17 bucket，完整版填到約 83.8 萬筆存活委託（97 萬筆新增、5.1 萬次 kick、stash 最高 1、沒有拒收），quick 版 6 萬筆。
- 讀出延遲不影響結果：`TBL_LAT`＝4（預設）與 1（`tb_book_engine_lat1`，也在 ctest）都與 hwmodel 逐筆相同，手動驗過 7。
- `order_table.sv` 單獨的 testbench（`hw/tb/tb_order_table.cpp`）：每拍隨機讀寫，檢查依序生效、同拍讀到舊值、延遲剛好 `TBL_LAT` 拍
  （在簿引擎裡位址在等待期間不變、同一 bucket 的寫與下一次讀相隔好幾拍，這些時序細節觀察不到，所以單獨測）。
- RECOVERY：定向（begin 之後 quiet、clear 之後同一 OrderId 重新新增、clear 掉的委託刪不到、連續 clear、live 重複、未知 aux），
  隨機串流裡也混入三種 RECOVERY。
- 植入錯誤：插入平手的選邊、最低空 way、kick 計數、kick 上限、hash 的 OrderId byte 查錯表、hash 漏掉零股位元、stash 排空與其順序、
  價格段上界、tick 範圍、價格 → tick／tick → 價格的結果早一拍用、SecurityCode 高位、Modify/Delete 用事件的方向、Modify 扣筆數、
  市價單上價位、補位條件、清簿／標 stale 的發佈條件、
  清簿沒有加世代、舊世代算存在、清掉的 slot 的 stash 項還算存在、begin 沒進 quiet、live 沒解除 quiet、quiet 頻道照發、
  同量更新也發佈、live 只發非 stale 的簿、比對 key 忽略 slot、證券表讀出早一拍用、逐簿走訪時零股簿看錯 slot、TRD／KRD 少等一拍
  ——32 種，加上外部價位梯之後的 6 種（舊值不從快取拿、LVL4 不等價位梯、補位查詢從最好一檔開始、清簿不等價位梯、
  前 N 之外的價位也送絕對值、idle 不管價位梯還有寫入在外）——**38 種全部抓到**（「同量更新也發佈」原本沒抓到，補了一個定向的同量 Modify）；
  `order_table.sv` 的寫入少走一級 pipeline、讀出少一級——2 種，由 `tb_order_table` 抓到。

**RTL：`omdc_recovery.sv`**，與 `hwmodel::Recovery` 逐筆相同。一次處理一個輸入事件，把它引起的事件依序經一格輸出暫存器
送出後才收下一個（每個事件至少 3 拍：收下、查頻道對應的組與快照可用性、處理）；重放（每筆約 3 拍＋簿引擎的時間，
緩衝讀出多一級暫存＝URAM 的輸出暫存器）期間所有頻道都等在 event FIFO 裡。這樣簿引擎看到的事件順序和模型完全一樣，
委託表佈局（kick 計數、bucket）也就一樣。每組一塊 2^`REC_AW` 筆的緩衝（預設 4,096）。

驗證（`hw/tb/tb_omdc_recovery.cpp`）：隨機事件流（即時頻道 0–3、refresh 頻道 4–6、未管理頻道 7；委託事件、gap、malformed、
Sequence Reset、DR、`LastSeqNum` 落在即時序號附近的 Refresh Complete，包括 `LastSeqNum + 1` 溢位）、緩衝只有 16 筆、
簿引擎端隨機 backpressure，**輸出事件序列、13 個計數器、各組 live 旗標完全相同**；四組設定各 30,000 筆（完整版 300,000）。
植入錯誤：可用條件的 +1、門檻差一、重放保留 `LastSeqNum` 那一筆、live 的 seq、緩衝早一格滿、恢復中 gap 沒清緩衝、
DR 1 沒作廢、DR 2 只處理第一組、Sequence Reset 也算盤中加入、快照委託沒改頻道、live 時套用 refresh、
恢復中 Sequence Reset 沒送 live——**12 種全部抓到**。

**整合：`omdc_top.sv`** = 前端 → event FIFO（4,096 筆，只收簿引擎與恢復級用得到的事件）→ 恢復級 → 簿引擎。
FIFO 滿時丟事件；從第一次丟棄起，到出現「有空位且沒有新事件」的一拍之前都繼續丟，然後排入一個等同 DR status 2 的標記
（全部簿 stale、每組 refresh 開始恢復），放在保留的頻道 2^CH_W − 1，與前後事件保持順序，所以掉過訊息之後不會有簿看起來是正確的；
有 refresh 頻道時簿會自己恢復。`cfg_pause` 讓簿引擎與恢復級暫停（軟體改表時用），事件在 FIFO 排隊。

驗證（`hw/tb/tb_omdc_top.cpp`）：MAC frame 進、快照出，對照 C++ 全鏈 `omdc::Arbiter → OmdcEventSink → hwmodel::Recovery → hwmodel::BookEngine`：

| 情境 | 結果 |
|---|---|
| 序列（一次一個 frame）：單線；A+B 各掉 3%＋0.2% 兩線同時掉（真 gap） | 快照完全相同（含時間戳） |
| 兩埠線速、B 線同切法、各掉 4%，深度 5／10 | 快照完全相同（時間戳除外）；沒有 frame 被拒、沒有事件被丟；FIFO 最高 499／4,096；簿引擎忙碌 40% |
| 線速中暫停簿引擎約 195 萬拍（同一份 session 的無損版，標記時簿都還是有效的） | FIFO 滿、丟 5,072 筆、1 個標記；標記之前與模型相同，標記時每本簿保持原內容並轉 stale，之後沒有非 stale 的快照 |
| 序列，加 refresh 頻道：真 gap；盤中加入 30%＋refresh 掉包 | 快照與恢復計數器完全相同（含時間戳）；各恢復 3／2 次 |
| 兩埠線速，加 refresh 頻道、真 gap | 快照完全相同（時間戳除外）；完整版裡 refresh 批次緊跟即時封包的 burst 讓前端拒收 13 個 frame，都不影響結果（模型看得到這些 frame，快照仍相同）；event FIFO 最高 1,175 筆 |
| 線速中暫停簿引擎，加 refresh 頻道（無其他掉包） | 標記觸發恢復；28,969 筆非 stale 快照**全部等於無損的簿**，最後每本簿都回到正確且非 stale |

植入錯誤：FIFO 過濾掉 gap、過濾掉 Refresh Complete、丟棄後沒記住（沒有標記）、標記誤用 DR status 1——4 種全部抓到。
結論：在合成資料上，簿引擎平均忙碌 20–50%，但 refresh 批次緊跟即時 burst 時會短暫跟不上：簿引擎為了 322 MHz 切成每事件約 10 拍
（原本 7 拍）之後，1,024 筆的 event FIFO 在「兩埠線速、refresh、真 gap」情境會滿（最高需要 1,175 筆），所以加大到 4,096 筆（約 5 個 URAM）。

尚未做：負載 0.8 以上的委託表（加大 stash 或背景搬移）、RTS 補洞（快照輸出見下一節）。恢復級的重放會擋住所有頻道：量產時 event FIFO 要放大（或放外部記憶體），或改成不阻塞的重放
（那時委託表佈局會和模型不同，驗證要改成比較簿的內容而非事件順序）。

```bash
./build/tb_book_engine      # 簿引擎 vs hwmodel；--quick 是 ctest 用的較小版本
./build/tb_order_table      # 委託表記憶體的時序（依序、同拍舊值、延遲）
./build/tb_omdc_recovery    # 恢復級 vs hwmodel::Recovery
./build/tb_omdc_top         # frame → 快照，整條路徑
python3 hw/tb/mutation_check.py build book   # 只跑簿引擎的植入錯誤（frontend / book / table / rec / top，省略 = 全部）
```

## 外部價位梯（`hw/rtl/price_ladder.sv`）

規劃文件 §4.8。每本簿每邊每 tick 一格 {量, 筆數} 放在 HBM／DDR（AXI4 master，64-bit、單拍傳輸、一個 ID），簿數不再受晶片內 RAM 限制
（4,096 slot × 2 世代 × 2 邊 × 2^15 tick × 8 byte ≈ 4 GiB＋1/64 的 bitmap）。簿引擎依序送三種命令，價位梯依序執行：

- **UPDATE**（簿邊、tick、增量或絕對值）：每次價位變動，送出就不管；
- **QUERY**（簿邊、起點 tick）：比起點差的最好一檔（或整邊最好一檔），回答 {找到, tick, 量, 筆數}——補位用；
- **CLEAR**（簿）：兩邊清空。

```
L1   晶片內，每簿邊一列：哪些 L0 word 非零（2^(TB-6) bit）
L0   外部，每 64 tick 一個 word：哪些價位非空
價位 外部，每 tick 一個 word：{qty[63:20], count[19:0]}
```

上層 bit 為 0 時下層一律視為空，所以 CLEAR 只清兩列 L1（lazy clear）、記憶體不用初始化、更新空的價位或 word 時不必先讀。
NC 格的全相聯 word cache，write-through（每次改動立刻寫出，最多 MAXW 個寫入在外）；有寫入在外的格子不換出，所以從記憶體讀到的
word 一定不比最後一次寫入舊，也只有不在 cache 的 word 才去讀。一次一個讀取在外：命中的更新約 8 拍，每次 miss 一個記憶體來回
（增量更新最多兩次：L0 word、價位；絕對值更新最多一次）。

驗證（`hw/tb/tb_price_ladder.cpp`，兩組參數：32 簿邊 × 2^13 tick、8 格 cache；8 簿邊 × 2^8 tick、4 格 cache、最多 2 個寫入在外）：
參考模型是每簿邊一個 `std::map`，記憶體是 AXI slave 模型（ready 隨機、讀與寫回應延遲隨機、約 1.6% 錯誤回應、記憶體初值是垃圾、
寫入要等回應送出才看得到）。隨機的增量與絕對值更新（含清空、量回繞）、遠處 tick、清簿、查詢，**每個查詢的回答都要相同**，最後逐檔
走完每個簿邊；另外檢查傳輸格式、位址範圍、不讀有寫入在外的 word、寫入在外數不超過上限且有達到、計數器。quick 3 萬個命令、完整 40 萬。
命令一百萬拍沒被收下就當成卡死，立刻失敗（最慢的記憶體階段也只要幾千拍），植入錯誤造成的卡死不必等到逾時。
簿引擎、`omdc_top`、`omdc_system` 的 testbench 都接上同一種記憶體模型（`hw/tb/axi_mem64.hpp`），結果仍與模型逐筆相同，並檢查
記憶體傳輸格式、讀寫次數與計數器一致、結束時沒有未完成的傳輸。

植入錯誤（`python3 hw/tb/mutation_check.py build lad`）：L0 word 清空時 L1 沒清、查詢含起點 tick、查詢含起點 word、清簿漏清
ask 的 L1、有寫入在外的格子被換出、更新途中握著的 L0 格被換出、寫入佇列溢位、L1 寫入與下一個命令的讀撞在一起、W 送錯資料、
cache 沒跟著寫入更新、絕對值又加上舊值——11 種。

```bash
./build/tb_price_ladder          # tb_price_ladder_small 同理；--quick 是 ctest 版
python3 hw/tb/mutation_check.py build lad
```

## 快照輸出（`hw/rtl/snap_dma.sv`、`include/obl/hwmodel/snapshot_record.hpp`）

規劃文件 §4.9：簿引擎的每筆快照變成一筆固定長度的**記錄**，寫進主機記憶體的環形緩衝。格式（小端序，64-byte cache line）：

| line | 內容 |
|---|---|
| 0（header） | `u16 slot`、`u8 flags`（bit 0 stale、bit 1 零股簿、bit 2 之前有記錄被丟）、`u8 op`、`u32 SecurityCode`、`u32 seq`、`u8 channel`、`u8` 買／賣檔數、`u8 depth`、`u64 rx_ts`、`u64 tx_ts`、`u32` 累計丟棄數 |
| 1 … L−1 | 2 × depth 個 12-byte 價位（先買 0…depth−1，再賣）：`i32 price`、`u64` = 數量（44 bit）\| 委託數 << 44；超過檔數的為 0 |
| 每一行的 byte 60–63 | 記錄序號 |

L = 1 + ⌈2·depth／5⌉（depth 10 是 5 行 = 320 bytes、depth 5 是 3 行）。記錄 i 寫到 `base + (i mod 2^ring_log2) · L · 64`；
主機把已取走的記錄數寫進 `host_consumed`，FPGA 只在 `i − host_consumed < 2^ring_log2` 時才寫記錄 i，所以不會蓋掉主機還沒讀的記錄。
主機輪詢下一筆記錄**最後一行**的序號，等於預期值就表示整筆寫完（各行依序送出）；每行都帶序號，所以撕裂的記錄（新舊兩圈混在一起）
`unpack_record` 會拒絕。

RTL：簿引擎的快照先進 2^SQ_AW 筆（預設 16）的記錄 FIFO。FIFO 剩兩格以下時 `almost_full`（暫存）接到簿引擎的 `snap_hold`：
簿引擎不再收事件、走簿（DR／gap／清簿逐本發快照）停在下一筆快照之前，手上的事件仍會發它那一筆，所以接上之後**一筆都不會丟**，
事件改在 event FIFO 裡等（event FIFO 滿則照原本的規則丟事件＋全簿 stale 標記，簿仍然一致）。沒接 `snap_hold` 時，FIFO 滿就丟掉該筆、
計數，下一筆進得去的記錄帶「之前有丟」旗標與累計丟棄數。（原本只有丟棄這條路；系統 testbench 發現 DR／gap 走簿時快照每 2 拍一筆，
16 筆的 FIFO 必定滿，丟掉的若是「轉 stale」那筆，主機就不知道那本簿已經失效，所以改成反壓。）寫出端在環形緩衝有空位時取一筆，
依序在 64-byte 寫入通道（`wl_valid／wl_ready／wl_addr／wl_data`，接 PCIe DMA 引擎或 AXI master）送出 L 行，記錄之間不留空拍；
`tx_ts` 是取出記錄那一拍的 `now_ns`。`cfg_enable` = 0 時（等寫到一半的記錄送完）FIFO、環形位置與計數器歸零，
之後可以換 `cfg_base`／`cfg_ring_log2`，主機的 `host_consumed` 也要從 0 開始。

驗證：
- `tests/test_hwmodel.cpp`：header 與價位的固定 byte offset、depth 1–10 各 200 筆隨機快照的來回轉換、撕裂與格式錯誤的記錄被拒。
- `hw/tb/tb_snap_dma.cpp`：隨機快照（超過檔數的價位填垃圾，記錄裡必須是 0）餵給 RTL，主機模型照驅動程式的方式接收寫入、輪詢、
  解碼、推進 `host_consumed`，每筆記錄與 `pack_record()` **逐位元相同**。檢查：記錄是輸入的子序列、只在 FIFO 滿時有缺口、旗標與累計
  丟棄數正好對應缺口、每行位址正確且不寫進主機沒讀的記錄、`tx_ts` 不早於快照、不倒退、不晚於最後一行；結束時記錄＋丟棄 = 輸入、
  FIFO 最高 = 容量。階段：未啟用（不收）、主機快且通道一直 ready（不丟）、主機慢但輸入端照簿引擎的方式遵守 `almost_full`
  （提前一拍決定、至少隔 2 拍，不丟）、主機慢＋寫入隨機停頓＋burst（會丟）、
  流量中關閉再以另一個 base 與 4 筆的環重新啟用。depth 10（16 筆 FIFO）與 depth 3（3 行、最後一行只用一半；4 筆 FIFO）各一個 build。
- 植入錯誤 15 種全部抓到：旗標不設、累計數差一、FIFO 早一筆滿、多寫一筆沒讀的、環不回繞、行距錯、最後一行停頓時就換記錄、
  超過檔數不清零、多一檔、stale／零股旗標對調、`tx_ts` 用快照時間、完成計數每行都加、關閉時切斷寫到一半的記錄、關閉後不重設環位置、
  `almost_full` 只在全滿時才拉。
- 合成估計（depth 10）：2,413 LUT、150 個 RAM32M16（記錄 FIFO）、3,071 FF，最慢 2.20 ns／4 級，沒有超過 2.8 ns 的終點。

```bash
./build/tb_snap_dma          # depth 10；tb_snap_dma_d3 是 depth 3
python3 hw/tb/mutation_check.py build dma
hw/syn/estimate.sh snap_dma
```

接到核心、AXI4 寫出與 `host_consumed` 暫存器見下一節。

## 控制面與系統整合（`hw/rtl/omdc_system.sv`、`omdc_regs.sv`、`axi_line_writer.sv`、`include/obl/hwmodel/omdc_driver.hpp`）

規劃文件 §4.10。`omdc_system` 是板級外殼看到的核心：兩個 MAC 接收串流進、AXI4-Lite 控制、AXI4 寫出（快照記錄寫到主機記憶體）、
第二個 AXI4 master（64-bit，外部價位梯，接 HBM／DDR）。

```
MAC A/B ─► frame_inject ─► omdc_top ─► snap_dma ─► axi_line_writer ─► AXI4（PCIe bridge → 主機記憶體的環）
                             ▲  ▲ snap_hold ┘
AXI4-Lite ─► omdc_regs ──────┴──────────────── ns 時鐘（now_ns）
```

- **ns 時鐘**：每拍加 `TIME_INC`（8.24 定點 ns，322.265625 MHz 是 3.1030…），軟體可載入（之後可由 PTP 校正）。frame 的收包時間
  = 它第一拍離開 MAC 時的 `now_ns`（MAC 本身的固定延遲不算；`eth_udp_rx` 在第一拍取樣，所以直接接 `now_ns`）。
  載入時鐘會一併清掉仲裁器記住的「看過的最大時間」（`time_load`），所以往回載入之後 hole 的計時照常；但載入當下已經開著的 hole
  用舊的時間戳算年齡，往回載入會讓它們立刻被判定遺失——時鐘應在開始收之前（或之後只做小幅校正）載入。
- **暫存器**（`omdc_regs.sv`，4 KiB、32-bit，只支援 32-bit 存取；完整的表在 RTL 檔頭與 `include/obl/hwmodel/omdc_regs.hpp`）：

| 位址 | 名稱 | 內容 |
|---|---|---|
| 0x000–0x00C | ID、VERSION、PARAMS0/1 | `"OMDC"`、版本、建置參數（CH_W、SLOT_W、DMAX、NREC、NTAB、EVQ_AW、TB、計數器數） |
| 0x014／0x018 | CTRL／STATUS | flush、pause（簿引擎）、late join、快照輸出啟用／idle、簿引擎 idle、輸出 idle、AXI idle、恢復組 live |
| 0x01C–0x02C | BOOK_CFG、HOLD_NS、DEDUP_NS | 深度與委託表 bucket 位元數；仲裁 hold 時間與 reset 去重時間（64-bit） |
| 0x030–0x044 | TIME_* | 讀時間（讀低半部時鎖住高半部）、每拍增量、載入 |
| 0x100–0x150 | TAB／SEC／SLOT／BAND／REC | 頻道表、證券表、slot、價位表各段、恢復組：先寫暫存欄位，寫 `*_COMMIT` 時該表寫入一拍 |
| 0x200–0x224 | RING_*、REC_*、AXI_* | 環的 base／大小／主機已取筆數；已開始／已寫完／丟棄的記錄、FIFO 高水位、AXI 寫入與錯誤回應數 |
| 0x228／0x22C | LAD_BASE_LO／HI | 外部價位梯的記憶體位址（暫停時、第一個事件之前設定；大小見 `OmdcDriver::ladder_bytes()`） |
| 0x300–0x310 | INJ_* | frame 注入器：測試模式（每埠，該埠的 MAC 被忽略）、長度、GO（埠、MAC 錯誤旗標）、狀態（busy、生效中的選擇）、已注入數 |
| 0x400 + 4i | 計數器 i | 65 個：前端 27、event FIFO 4、簿引擎 16、恢復級 13、B 線送出的事件數、價位梯 4（讀、寫、錯誤回應、命令等待拍數）（名稱與順序見 `kCounterNames`） |
| 0x800–0xFFF | INJ_BUF | frame 注入器的緩衝（2 KiB，只能寫；word i = frame 的第 4i–4i+3 byte，第 4i byte 在 [7:0]） |

- **frame 注入器**（`frame_inject.sv`，VERSION 次版號 1）：主機把一個完整的 Ethernet frame（不含前導與 FCS）寫進卡上的緩衝、
  設長度、寫 GO，注入器就照 MAC 的樣子一拍一個 word 送進指定埠（最後一拍的 keep 依長度、可帶 MAC 錯誤旗標）。埠在測試模式時
  串流改接注入器、MAC 的拍丟掉；選擇只在兩邊都不在 frame 中間時切換，所以不會切斷 frame（`INJ_STATUS` 顯示生效中的選擇）。
  用途：**不接網路線就能在板上驗證整條資料路徑**（解析 → 仲裁 → 簿 → DMA → 主機），見主機程式的 `--inject`。
  資源：一個 BRAM18（512×32）加幾十個 LUT／FF；接在 MAC 輸入的只有一級 2 選 1。

- **AXI4 寫出**（`axi_line_writer.sv`）：每行一個 INCR burst（512-bit 一拍、256 兩拍、128 四拍），同一個 ID，所以依序完成、PCIe
  posted write 也依序到達——記錄的最後一行一定在前面幾行之後落地。4 格的行 FIFO 讓 `wl_ready` 只看暫存器（不串 AXI 的 ready），
  AW 先送、W 等該行的 AW 握手後才送，最多 `MAX_OUT` 個 burst 等回應，錯誤回應計數不重送。
- **主機驅動**（`omdc_driver.hpp`）：`OmdcDriver<Bus>` 對一個有 `read32／write32／wait` 的 Bus 操作——板上是 PCIe BAR（mmap
  sysfs 的 resource 檔），模擬時是驅動 RTL 的 AXI4-Lite master，**同一份程式碼在有板子之前就對 RTL 測過**。啟動順序：
  `probe()`（ID、版本、參數）→ `wait_ready()`（簿引擎清記憶體約 2^17 拍）→ 時鐘、hold、頻道表、恢復組 → `pause()`（等簿引擎 idle）→
  深度、價位表、證券 → `resume()` → `start_ring()` → 開始收。`RingReader` 依序輪詢環（最後一行的序號、acquire fence、解碼），
  呼叫端每隔幾筆用 `ack()` 回報已取筆數。

驗證：
- `hw/tb/tb_omdc_system.cpp`：**所有設定都經 AXI4-Lite 由驅動程式寫入**，快照從「主機記憶體」（AXI4 slave 模型，ready 隨機、
  回應延遲隨機）的環用 `RingReader` 讀回，與 C++ 全鏈比對，場景與 `tb_omdc_top` 相同；設定刻意混用：兩張價位表（第二張是
細 tick 的低價段，倒數用到第 33 位）、部分證券在第 2 個頻道，B 線送出的事件數必須大於 0：

| 場景 | 結果 |
|---|---|
| 序列（ns 時鐘停住，每個 frame 前載入它的擷取時間）：單線；A+B 真 gap＋refresh 頻道恢復 | 記錄與模型的快照**完全相同（含收包時間戳）**；經暫存器讀回的 32 個計數器與模型相同 |
| 經 frame 注入器（測試模式，同時 MAC 送進同樣的 frame 必須被丟掉；一半的 frame 留著 4 byte FCS）：A+B、A 掉 2% | 記錄與模型**完全相同（含收包時間戳）**；在 MAC frame 中間要求測試模式時等該 frame 結束才切換（frame 沒被切）；長度 0 或超過 2 KiB 的 GO 不理；MAC 錯誤旗標被計數並丟掉；回到 MAC 之後注入的 frame 不進核心 |
| 兩埠線速，時鐘照跑，B 線落後 2 µs（A 的 hole 要等 B 補）：主機快；主機慢（每 2,000 拍才讀、每 8 筆才回報、環只有 16 筆、主機記憶體 60% ready、回應延遲最多 200 拍） | 記錄與模型相同（時間戳除外），**一筆都沒丟**（慢主機時記錄 FIFO 最高 15、`snap_hold` 擋住簿引擎）；每筆的收包時間都是某個 frame 第一拍的時鐘值 |

  另外檢查：ID／參數、SCRATCH、時鐘停住時載入後讀回、跑 10 萬拍的時鐘增量（誤差 ≤ 2 ns）、AXI 寫入的 burst 欄位與位址範圍。
- `hw/tb/tb_axi_line_writer.cpp`（512 與 128 bit 各一個 build）：AXI slave ready 隨機、回應延遲隨機且 2% 是錯誤回應：burst
  依序、位址與欄位、資料重組、WLAST、W 不早於 AW 握手、未完成 burst 數不超過上限且有達到、錯誤計數、`wl_ready` 不隨 AXI ready 變動。
- 植入錯誤：AXI 寫出 5 種（W 早於 AW、不限未完成數、行 FIFO 溢位、每拍 WLAST、不計錯誤）、暫存器與系統 10 種（頻道表 line 位元、
  計數器讀錯組、TIME_HI 鎖錯半、價位表倒數第 33 位、恢復組通道欄位、slot 通道欄位、時鐘小數進位、時鐘載入沒傳到仲裁器、沒接
  `snap_hold`、完成計數每行都加）、frame 注入器 9 種（MAC frame 中間切換、測試模式沒丟 MAC 的拍、frame 送到兩埠、最後不滿
  4 byte 的 word 沒送、MAC 錯誤旗標遺失、長度 0／超過 2 KiB 的 GO 被接受、緩衝位址錯位、狀態顯示模式而非生效的選擇），
  簿引擎反壓 3 種（走簿不理 `snap_hold`、`in_ready` 不理、停住時 cache 讀位址沒保持）全部抓到。

第一次跑時沒抓到的 5 種（頻道表 line 位元、倒數第 33 位、slot 通道欄位、簿引擎走簿時 `snap_hold`、每拍打時間戳）與沒建成的 1 種（`snap_hold` 沒接，比對字串改寫）
都補了測試：B 線事件計數、第二張價位表、第 2 個頻道、`tb_book_engine` 的 `snap_hold` 改成成段拉高；「每拍打時間戳」證明是等價的
（`eth_udp_rx` 本來就只在第一拍取樣），於是拿掉多餘的暫存器與這個植入錯誤。

系統 testbench 抓到的三個問題（都已修正）：
1. DR／gap 走簿時快照每 2 拍一筆，記錄 FIFO 必定滿而丟記錄（見上一節，改成反壓）。
2. 仲裁器的 idle 要求「上次掃描之後時間沒動」，時鐘一直在跑時永遠不成立（`STATUS.idle` 在實機上會一直是 0）。改成沒有任何頻道持有封包時
   時間前進不影響（`any_hole`）。
3. 仲裁器的時間是「看過的最大時間戳與 `now_ns` 取大」，單調不退。軟體把時鐘往回載入（testbench 先測時鐘、再從 0 開始收）之後它
   停在舊的大值，之後開的每個 hole 一開就超過 hold 時間，線速場景多出上百個 gap。改成載入時鐘時清掉（`time_load` 接到仲裁器）。
   對應的植入錯誤一開始在 `--quick` 沒被抓到：B 線只落後 300 ns，hole 幾乎在下一個封包之前就補上；改成落後 2 µs 後抓到。
   （落後 5 µs 時這份合成流量會有 3 個 frame 被前端拒收——封包 FIFO 滿。這是設計上的上限：仲裁器處理依序的封包只花它的 word 數
   加約 4 拍，但亂序被暫存的封包要寫進 slot 記憶體、補上後再讀出重放，word 要走兩次；B 落後越多，同時被暫存的 A 封包越多，
   在線速 burst 裡就超過一條線的頻寬。實際兩線差距多大要接上網卡後量；要撐更大的差距可以加大封包 FIFO 或讓重放與收包重疊。）

```bash
./build/tb_omdc_system                  # --quick 是 ctest 版
./build/tb_axi_line_writer_512          # tb_axi_line_writer_128 同理
python3 hw/tb/mutation_check.py build sys
```

**Vivado**（`hw/syn/vivado_ooc.tcl`、`omdc_ooc.xdc`）：有 Vivado 之後第一件事是 out-of-context 跑 `omdc_system`（不需要 IP 與板子），
322.266 MHz、輸入輸出各給半拍，產生合成（加 `-impl` 則含 place & route）的 timing／utilization／RAM 報告，取代 Yosys 估計：

```bash
vivado -mode batch -source hw/syn/vivado_ooc.tcl -tclargs -top omdc_system -part xcu55c-fsvh2892-2L-e -impl
vivado -mode batch -source hw/syn/vivado_ooc.tcl -tclargs -top book_engine -G SLOT_W=8 -G TB=10
vivado -mode batch -source hw/syn/vivado_ooc.tcl -tclargs -top omdc_card_core -impl   # 含接收時脈跨越，三個時鐘（omdc_card_ooc.xdc），另出 report_cdc
```

**接收時脈跨越**（`rx_cdc.sv`、`omdc_card_core.sv`）：兩個埠的 RX 時鐘是各自從線路恢復的時鐘，核心只有一個時鐘。
`omdc_card_core` 是板級外殼要放的頂層：`arst` 同步到三個時鐘域（`rst_sync`），每埠一個 `rx_cdc`（16 拍的非同步 FIFO，Gray 碼指標過
兩級同步器，distributed RAM），後面接 `omdc_system`；其餘埠以名稱接上（`.*`，ctest 以 lint 檢查兩者的埠一致）。
- 核心時鐘要用不會停的 322.266 MHz（收發器的 TX user clock 或同一參考時鐘產生），不能用某一埠恢復的時鐘——該線斷了核心就沒有時鐘。
- 三個時鐘都在 ±100 ppm 內時不會滿：讀端有資料就每拍讀一個，而 MAC 的串流本來就不是每拍都有效（64b/66b 與 IFG，frame 內約 3%，
  每個 frame 之間 5 拍以上），讀端時鐘慢 200 ppm 也跟得上。延遲 3–4 個核心時鐘拍（測得 ≤ 4）；收包時間戳改在 frame 第一拍離開
  跨越時取，所以多了這幾拍，以及兩個時鐘相位差造成的最多 1 拍抖動。
- 萬一滿了（核心時鐘錯、reset 卡住），MAC 不能等，只能丟，但**核心永遠不會看到被默默截短的 frame**：第一拍就被丟的 frame 整個丟掉；
  寫了一部分才被截的 frame，有空間時立刻補一個結尾拍（last＝1、err＝1），前端當成 MAC 錯誤丟掉並計數；其餘的拍丟到該 frame 的 last 為止。
  每丟一拍 `a_ovf`／`b_ovf`（在各自的 MAC 時鐘域）跳一次，整個丟掉的 frame 核心裡沒有計數，外殼要接 ILA 或計數器。
  reset 放開時可能在 frame 中間，所以寫端先丟到第一個 last（開機丟一個 frame，不計入 `*_ovf`）。
- 約束（`hw/syn/omdc_card_ooc.xdc`）：三個時鐘互不相關；時鐘之間只有這兩個跨越，以 `set_max_delay -datapath_only` 一個週期限制
  （不是 false path：Gray 指標的各位元不能差一拍以上，RAM 的資料要在指標過去之前穩定），另加 Gray 指標的 `set_bus_skew`。
- 驗證（`hw/tb/tb_rx_cdc.cpp`，兩個獨立時鐘）：每個 frame 的第一個 word 是它的編號，每個被丟的拍由 `w_ovf` 歸到它的 frame，逐 frame
  檢查：沒丟拍的 frame 完整、依序出來且不會消失；有丟拍的 frame 不是整個不見（`w_ovf` 數＝長度）就是完整的前 k 拍＋一個結尾拍
  （`w_ovf` 數＝長度 − k）；reset 後的第一個 frame 不出來、不計數。
- 有界形式驗證（`hw/formal/rx_cdc.ys`，ctest `rx_cdc_formal`，約 30 秒；只用 Yosys 內建的 SAT，不需要外部求解器）：兩個時鐘、
  輸入與 reset 都是自由訊號（`clk2fflogic`），涵蓋任何相位與頻率關係。證明寫端不會蓋掉還沒讀的拍、讀端不會讀到寫端前面
  （`wbin - rbin` 在 0…N 之間），以及兩個指標都是 Gray 碼；4 拍的 FIFO、40 步（每個時鐘約 20 個邊緣，3-bit 指標會繞回），
  也跑過 47 步。不是無界證明：k-induction 收斂不了（reset 可以任意久，還要更多不變量）。植入「滿的判斷差一位元」或「寫端
  reset 不清指標」都會被抓到。它也確認了 reset 規則是必要的：若每個 reset 只保持自己時鐘的 2 個邊緣，慢的寫端在第一個
  reset 邊緣之前，讀端就可能已放開並取到寫端舊的指標、讀出沒寫過的拍。所以兩個 reset 要一起拉起、各保持慢的那個時鐘至少 3 拍
  （`omdc_card_core` 由同一個 `arst` 經 `rst_sync` 產生，外殼的 `arst` 要夠長，PCIe 的 reset 是毫秒級）。

| 場景（完整版，每個約 1.4 萬個 frame） | 結果 |
|---|---|
| 讀端慢 200 ppm、快 200 ppm、同頻且邊緣重合，10G 線速 | 一拍都沒丟，延遲 ≤ 4／3／2 個讀端時鐘拍 |
| 讀端 60%；背對背 frame（每拍有效、沒有間隔）讀端 99% | 大量丟拍（約 1.3 萬／2,400 個 frame 被截），全部符合上面的規則 |
| 兩端 reset 在流量中隨機同時拉起、各自隨機放開（兩種順序都有），讀端 90% | reset 當下在途的 frame 可能不見或被截，其餘全部符合規則 |

  植入錯誤 8 種全部抓到：滿的判斷把 Gray 指標當二進位比、寫指標沒轉 Gray 碼、被截的 frame 沒補結尾拍、結尾拍沒有 err、截斷後在同一個
  frame 中間恢復寫入、reset 後沒丟到第一個 last、結尾拍那一拍的輸入沒計數、reset 後的丟棄被計數。

**接收 MAC**（`xgmii_rx.sv`，外殼用 `hw/shell/xgmii_rx_bd.v`）：10G/25G Ethernet Subsystem 的 **MAC 是另外收費的授權**
（EF-DI-25GEMAC），只用 BASE-R PCS/PMA 則隨 Vivado 附送。外殼預設把 subsystem 設成 PCS/PMA only（32-bit），PCS 輸出的
XGMII 式 word（資料、每 lane 的控制旗標、word 有效）經 `xgmii_rx` 變成核心的 MAC 串流；`create_shell.tcl -xilinx_mac` 才用
Xilinx 的 MAC。PG210 記載的 PCS-only 接收介面是 64-bit XGMII（`rx_mii_d[63:0]`／`rx_mii_c[7:0]`，10G 為 156.25 MHz，每拍一個
word、沒有 valid，`/S/` 在 lane 0 或 4），所以前面再接 `xgmii_gear`（`hw/rtl/xgmii_gear.sv`；外殼用 `hw/shell/xgmii64_rx_bd.v`）：
8 個 word 的非同步 FIFO（Gray 指標、分散式 RAM）進核心時鐘，每個 word 拆成 lane 0–3、lane 4–7 兩個半 word（en＝1），lane 4 的
`/S/` 因此在半 word 的開頭。讀端每兩拍取一個 word，核心時鐘至少要是 MII 時鐘的兩倍（同源的 2 倍剛好，322.27 MHz 有 3% 餘裕）；
FIFO 若滿了就丟進來的 word、`w_ovf` 跳一下，那個 frame 會在 FCS 或控制字元檢查失敗。輸出已在核心時鐘，`omdc_card_core` 的
`RX_SYNC`＝1 時不經 `rx_cdc`（只過一級暫存器）。
- 卡內接收延遲（PCS 輸出之後，核心時鐘拍）：`tb_xgmii64_rx` 量得從寫入 frame 第一個位元組那個 word 的 MII 時鐘邊緣，到它那一拍離開
  `xgmii_rx`，4–6 拍（含兩個時鐘的相位差；第一個位元組在 lane 4 時多 1 拍），加 `RX_SYNC` 暫存 1 拍，共 5–7 拍（312.5 MHz 下 16–22 ns），與 Xilinx MAC 路徑的 `rx_cdc` 3–4 拍加上 MAC 本身的延遲相比，省掉的是 MAC 內部的管線。收包時間戳
  仍在 frame 第一拍進核心時取，所以包含這幾拍；兩條線的路徑相同，A/B 比較不受影響（兩個 FIFO 的相位差各有最多 1 拍抖動）。
- 格式：lane 0 的 `/S/`（FB）＋ 55 55 55、SFD word（55 55 55 D5）、frame 的位元組、`/T/`（FD）所在 lane 之前是最後的位元組。
  32-bit 介面上 `/S/` 一定在 lane 0。
- 輸出直通：每個整 word 進來的下一拍就出去（keep 1111、不是 last）；`/T/` 在 lane k > 0 時那 k 個位元組也下一拍出去；每個 frame
  在 `/T/` 之後兩拍補一個結尾拍（data 0、keep 0、last、err＝FCS 錯）。核心接受這種形式（解析器依 UDP 長度取 payload、`rx_cdc`
  自己的截斷結尾拍也是這樣），換來不必為了把 last 放在最後一個資料 word 上而讓每個 word 都晚一拍。FCS 照傳（解析器當 padding 略過）。`tb_omdc_frontend` 把
  所有手寫情境、一個兩線掉包的 serial session 與一個線速的 concurrent session 以這種形式（帶 FCS、結尾拍）再跑一次，與模型逐筆相同。
- 錯誤：frame 中間出現 `/T/` 以外的控制字元（`/E/`、新的 `/S/`、link fault）就在那裡結束 frame（那個 word 的位元組丟掉，結尾拍
  err＝1；新的 `/S/` 同時開始下一個 frame）；`/S/` 的 lane 或 SFD 不對的 frame、或錯誤出現在第一個資料 word，一拍都不送（計入
  `drop_cnt`）。所以核心看到的 frame 要嘛完全沒有，要嘛有完整的拍直到 last。`err_cnt` 數 err＝1 結束的 frame。
- 時序：CRC 是 GF(2) 上的線性函數，每個輸出 bit 寫成 `{d, crc}` 與常數矩陣列（elaboration 時由逐 bit 定義算出）的遮罩 XOR，合成看到
  扁平的 XOR 樹（≤ 64 輸入，3 級）；`crc` 只對整 word 更新（重設與保持走 flip-flop 的 set／enable），`/T/` 那 word 的部分 CRC
  另存 `crc_t`，只由控制旗標選，FCS 在結尾拍那一拍比對。
- 驗證（`hw/tb/tb_xgmii_rx.cpp`，逐拍）：產生器建 XGMII word 串流時，同時依每個 word 的角色（不是再寫一份狀態機）記下應該在哪一拍
  出什麼。0–1600 byte 的 frame（大多 FCS 正確）、`/T/` 在任一 lane、`/T/` 後 0–3 個 idle word（0＝下一個 `/S/` 緊接著，比合法間隔短，
  仍要處理）、FCS 錯（翻一個 byte）、任一 word 任一 lane 的 `/E/`、資料 word 被新的 `/S/` 取代、SFD 錯、`/S/` 的前導 byte 錯；
  被截的 frame 有一半在截斷點前剛好是有效的 FCS（只有控制錯誤能標出它）；4% 的拍 en＝0 且 d／c 是亂數。每拍比對
  valid／data／keep／last／err，最後比對兩個計數器。20 個種子 × 2 萬個 frame 全對。植入錯誤 15 種全部抓到（`mutation_check.py xgmii`）：
  FCS 餘數、CRC 多項式、最後位元組的 keep 多一個 lane、`/T/` 那 word 的 CRC 算滿 4 byte、`/T/` 在 lane 0 卻比部分 CRC、空 frame 補結尾拍、
  控制錯誤沒標 err、不檢查 SFD、不檢查 `/S/` 的前導 lane、frame 中的新 `/S/` 不開始下一個 frame、把最後一個控制 lane 當第一個、
  第一個 word 的錯誤算成 frame 錯誤、忽略 en、`open` 沿用上一個 frame、每個結尾拍都計數。
- `xgmii_gear`＋`xgmii_rx` 的驗證（`hw/tb/tb_xgmii64_rx.cpp`，兩個獨立時鐘）：64-bit XGMII 串流（`/S/` 在 lane 0 或 4、`/T/` 在任一
  lane、FCS 錯、任一位置的 `/E/`），逐 frame 比對輸出（位元組、err）與計數器。核心時鐘剛好 2 倍（三種相位，含邊緣重合）與 322.27 MHz：
  每個 frame 完全一樣、一個 word 都沒丟，延遲 4–6 拍（上一段）；比 2 倍慢 0.05%：FIFO 溢位（`w_ovf`），沒有 err 的 frame 一定是送出的正確 frame、順序不變，
  每個 frame 都有 last。植入錯誤 7 種全部抓到：每拍都取 word（丟半個）、資料或控制旗標的兩半對調、滿的判斷把 Gray 當二進位、寫指標沒轉
  Gray、丟棄沒回報、同一個 word 送兩次。
- `xgmii_gear` 的有界形式驗證（`hw/formal/xgmii_gear.ys`，ctest `xgmii_gear_formal`，約 15 秒；與 `rx_cdc` 同一種 harness：兩個自由時鐘、
  任意相位與頻率、reset 同時拉起各自放開）：40 步內寫端不會蓋掉還沒讀的 word、讀端不會讀過寫端（佔用 0..N），指標以 Gray 碼跨越。
  滿的判斷改成把 Gray 當二進位比，證明就失敗。

**板級外殼（板卡：Alveo U55C；腳本 `hw/shell/u55c/`，尚未在 Vivado 跑過）**：
- MAC：兩個 10GBASE-R（10G/25G Ethernet Subsystem）。預設 PCS/PMA only ＋ `xgmii_gear`／`xgmii_rx`（上一段，64-bit XGMII 時核心
  時鐘＝2 × TX MII 時鐘＝312.5 MHz）；
  用 Xilinx MAC（`-xilinx_mac`，需授權）時 RX AXI4-Stream 的 tdata／tkeep／tlast → `omdc_card_core` 的 `a_*`／`b_*`（加各自的
  RX 時鐘 `a_clk`／`b_clk`），tuser（FCS 錯）→ `a_err`／`b_err`，去不去 FCS 都可以。
- PCIe：DMA/Bridge Subsystem（XDMA）或 QDMA 的 AXI Bridge 模式。BAR → AXI4-Lite master →（clock converter）→ `s_*`；
  `m_*` →（clock converter、寬度相同）→ bridge 的 AXI slave → 主機記憶體（位址轉換到環的 IOVA）。
- 主機：`tools/omdc_host.cpp`（下一節）。目前環的位址是實體位址（hugepage 或 u-dma-buf），IOMMU 要關或 passthrough；
  開著 IOMMU 時要改用 VFIO 取得 IOVA。
- 重置：外殼把 PCIe 的使用者重置與「MAC 尚未 locked」OR 起來接 `omdc_card_core` 的 `arst`（非同步，裡面同步到三個時鐘域）。

## 主機程式（`tools/omdc_host.cpp`、`include/obl/hwmodel/omdc_config.hpp`）

卡插上之後在主機上跑的程式（Linux）：

```bash
sudo ./build/omdc_host feed.cfg                     # bring-up、開始收；每秒在 stderr 印記錄數與有變化的計數器；Ctrl-C 停
sudo ./build/omdc_host feed.cfg --csv books.csv     # 記錄寫成 CSV（- = stdout）；--for SEC 跑一段時間就停；--sleep-us N 沒記錄時睡（預設忙等）
./build/omdc_host feed.cfg --check --slot-w 8       # 不碰硬體：依給定的 build 參數檢查設定檔（ctest 會跑範例）
sudo ./build/omdc_host feed.cfg --probe             # 只讀寫暫存器（不開環、不寫設定）：ID、build 參數、SCRATCH、卡的 ns 時鐘對主機
                                                    # 時鐘的偏差（ppm）、STATUS、所有計數器——卡一列舉出來先跑這個
sudo ./build/omdc_host feed.cfg --inject capture.pcap --csv inj.csv
                                                    # 不用網路：擷取裡設定頻道的 datagram 重建成 frame，由卡上的 frame 注入器
                                                    # 一個一個送進 MAC 輸入（ns 時鐘停住、每個 frame 前載入它的擷取時間；
                                                    # 兩埠在測試模式），記錄應與 omdc_rtl_replay 的 serial 模式相同
./build/omdc_host_sim feed.cfg --sim capture.pcap   # 同一個程式，卡換成 Verilator 版的 omdc_system（256 slot）：擷取的封包依設定的
                                                    # 群組／port 以線速送進兩個 MAC 埠（--compress K），跑完、讀完所有記錄就停
```

`omdc_host_sim` 與 `omdc_host` 是同一份程式碼（`serve()`：bring-up、讀環、回報、統計），只換掉 BAR（AXI4-Lite 模擬）、環的記憶體
（模擬的主機記憶體）和閒置時的動作（推進模擬）。ctest 用 pcap 重播自測寫出的擷取與設定檔跑它：3,155 筆記錄，沒有無法解碼、
沒有遺失，與 `omdc_rtl_replay --mode rate` 的記錄逐筆相同（時間戳除外；ctest `omdc_host_sim_vs_replay` 用
`tools/omdc_csv_compare.py --ordered` 檢查）。`omdc_host_sim --inject` 經模擬核心的注入器跑同一段擷取（14,470 個 frame、
3,465 筆記錄），與 `omdc_rtl_replay` serial 模式的記錄（自測另寫出 `.serial.csv`）逐筆相同（ctest `omdc_host_sim_inject_vs_serial`）。卡上的記錄與模擬的比對、A/B 時間差的量法見 [`docs/bringup.md`](docs/bringup.md)。

```bash
tools/omdc_csv_compare.py card.csv sim.csv          # 逐證券比對記錄序列（不比時間戳與 ring 位置；--ordered 逐筆）
tools/omdc_ab_skew.py capture.pcap feed.cfg         # 每個頻道 B − A 的分佈（依第一則訊息的序號配對）與建議的 hold_ns
tools/omdc_latency.py card.csv --clock-mhz 322.265625   # 卡內時間 tx_ts − rx_ts 的分佈（依 op 或頻道；模擬核心中位數約 340 ns）
```

- **BAR**：設定檔的 `bar`（sysfs 的 `resourceN`）mmap 4 KiB，就是 `OmdcDriver` 的 `Bus`。
- **環**：`dma hugepage`＝一個 2 MiB（環更大時 1 GiB）hugepage，實體位址從 `/proc/self/pagemap` 查（要 root），
  單一 hugepage 保證實體連續；`dma udmabuf <name>`＝u-dma-buf 驅動的 buffer（實體位址在 sysfs）。這兩種都要 IOMMU 關或
  passthrough（`iommu=pt`），卡寫的是實體位址。`dma vfio`＝IOMMU 開著時用：卡（`bar` 那個裝置）綁到 vfio-pci，BAR 經 VFIO
  的 region 映射、打開 bus master，環是一般記憶體以 VFIO 映射到 IOVA 4 GiB（不需要 hugepage，也不需要 root，只要能開
  `/dev/vfio/<group>` 且 `ulimit -l` 夠大）——**這條路徑沒有硬體測過**，只編譯過。環先填 0xFF，避免舊資料剛好對上期望的記錄序號。
- **bring-up**：probe（檢查 ID、版本、讀 build 參數）→ 等簿引擎清完記憶體 → 時鐘速率、**時鐘載入 wall clock 的 ns**（記錄的
  時間戳因此是 UTC ns）→ `configure()`：先檢查設定和 build 參數相容（頻道、恢復配對、深度、價位表的 tick 數不超過 2^TB、
  slot 數、SecurityCode 17 bit、價位梯位址對齊），再寫仲裁參數、頻道表、恢復配對，暫停簿引擎後寫價位梯區域、簿設定、
  價位表、訂閱，恢復 → 開環。**`tb_omdc_system` 與 `omdc_rtl_replay` 用的是同一個 `configure()`**，所以卡拿到的設定順序
  已經對 RTL 跑過。
- **讀取**：`RingReader` 逐筆取完整的記錄，每 64 筆（或閒下來時）回報給卡；統計含無法解碼的記錄、前面有遺失的記錄
  （`lost_before`）、卡端丟掉的數量。每次統計先讀 ID：讀回不是 `OMDC`（link 掉了、卡被重置）就印出 `card not answering` 並以 1 結束。

設定檔格式（範例 `tools/omdc_host.example.cfg`；群組位址、port、頻道號碼要照 HKEX 的連線規格填）：

```
bar /sys/bus/pci/devices/0000:01:00.0/resource0   # 主機程式用
dma hugepage                                # 或 dma udmabuf udmabuf0、dma vfio（IOMMU 開著時）
ring_log2 12                                # 環 2^12 筆
ladder_base 0x0                             # 價位梯在卡上 HBM／DDR 的位址
channel 0 239.1.1.1:51000 239.1.2.1:51000   # 頻道：A 線群組:port、B 線群組:port（可省略）
refresh 1 0                                 # 恢復配對：refresh 頻道 → 即時頻道
spread_file spreads.txt                     # 價位表（parse_spread_tables 格式，相對路徑從設定檔的目錄算）；沒給時只有 Part A 2025 前的內建表（代碼 1）
spread 0 1                                  # 硬體價位表 ← 價位表代碼
security 700 0 0                            # 訂閱：SecurityCode、頻道、硬體價位表（slot 依序）
depth 10                                    # 另有 bucket_bits、late_join、hold_ns、dedup_ns、clock_mhz
```

## pcap 重播（`tools/omdc_rtl_replay.cpp`）

拿到真實擷取（或 HKEX 的測試 feed）而卡還沒到時用：pcap（`.pcap.gz` 在有 zlib 時直接讀；不支援 pcapng）裡的 OMD-C datagram 依群組位址與 port
對到頻道與 A/B 線，同時送進 **Verilator 版的整個 `omdc_system`**（256 個證券 slot；設定全經驅動程式、記錄從 DMA 環讀回，
與 `tb_omdc_system` 共用 `hw/tb/omdc_system_sim.hpp`）和 C++ 全鏈，逐筆比對：

```bash
./build/omdc_rtl_replay capture.pcap feed.cfg                       # serial：每個 frame 前停住並載入時鐘＝擷取時間，連收包時間戳一起比
./build/omdc_rtl_replay capture.pcap feed.cfg --mode rate           # 兩埠線速、照擷取的時間間隔（--compress K 把間隔除以 K）；時間戳不比
./build/omdc_rtl_replay capture.pcap feed.cfg --max 100000 --csv out.csv   # 只取前 N 個 datagram；RTL 的記錄寫成 CSV
./build/omdc_rtl_replay --selftest                                  # 合成 session 寫成 pcap＋設定檔再重播兩種模式（ctest 會跑）
```

設定檔與主機程式相同（上一節）；用到 channel、refresh、spread_file、spread、security、depth、bucket_bits、late_join。重播的
差別：security 沒給價位表時依 Security Definition 的代碼對應；沒有 security 行時可用 `auto_securities N`（在設定的頻道上最先出現
定義的 N 檔，最多 256）；頻道 0–3（RTL 用模擬的標準頻道表，frame 依頻道與線重建）。

沒設定的群組／port 的 datagram 略過（印出略過的數量）。仲裁的 hold 時間與重置去重視窗用 testbench 的值（50 µs、1 s）。
前端拒收 frame 或丟事件時印出警告（核心跟不上這個速度；模型看得到每個 frame，所以只有另一條線或恢復補上時記錄才會相同）。自測：2 萬則訊息、A/B 線各掉 3%、
兩線同掉 0.2%、B 落後 2 µs、refresh 頻道，serial 與線速的記錄都與模型完全相同（線速時 refresh 批次緊跟 burst，前端拒收
146 個 frame，都由另一條線補上）。

## 合成估計（`hw/syn/`）

還沒有 Vivado，所以用開源工具先找出跑不到 322 MHz 的路徑與不合理的記憶體對應：

```bash
pip install yowasp-yosys          # Yosys 0.71（內建 slang SystemVerilog 前端）
sudo apt install yosys            # 原生 Yosys（0.33 測過），負責 ABC9 LUT mapping
hw/syn/estimate.sh omdc_decode                                   # 結果在 build-syn/omdc_decode.{stat,depth,mem}.txt
hw/syn/estimate.sh book_engine -G SLOT_W=2 -G TB=12 -G BB_MAX=8  # 參數用 -G
python3 hw/syn/depth.py build-syn/omdc_arbiter.json --by-src      # 超過預算的終點依暫存器分組
python3 hw/syn/depth.py build-syn/omdc_arbiter.json --path state  # 進到某個暫存器最慢的一條路徑（--src：每個 cell 的原始碼行；ABC 對應後的 LUT 沒有）
python3 hw/syn/depth.py build-syn/omdc_system.json --list         # 每個超過預算的終點與它最慢路徑的起點（沒有名字的暫存器也看得到）
```

`estimate.sh` 用 `synth_xilinx -family xcup`（UltraScale+）合成單一模組；`depth.py` 在合成後的 netlist 上沿組合邏輯
（LUT、MUXF7–9、CARRY、LUTRAM 讀出）走暫存器到暫存器的路徑，延遲用典型值加平均繞線：LUT 0.40 ns、MUXF 0.15、
CARRY4 0.05（Yosys 只用 CARRY4，Vivado 會併成 CARRY8）、LUTRAM 讀 0.55；clock-to-Q：FF 0.1、BRAM 0.9、URAM 1.2。
322 MHz 一拍 3.1 ns，扣掉時脈不確定度與 skew，**預算抓 2.8 ns**（約 5–6 級 LUT）。這不是 timing signoff：Yosys 不會把
大的狀態機重新編碼、URAM 不會串接（深的記憶體會多出輸出多工器）、中型記憶體會放進 LUTRAM，這些都比 Vivado 悲觀；
目的是在接上 Vivado 之前先把明顯太深的路徑切開。

| 模組（參數） | LUT | LUTRAM | FF | BRAM36／18 | URAM | DSP | 最慢路徑 | LUT 級數 | 超過 2.8 ns 的終點 |
|---|---:|---:|---:|---:|---:|---:|---|---:|---|
| `eth_udp_rx` | 587 | 0 | 793 | 0 | 0 | 0 | 2.10 ns | 3 | 0（修正前 77，3.95 ns／9 級） |
| `pkt_fifo`（1,024 words） | 2,047 | 80 個 RAM64M8＋8 個 RAM32M16 | 446 | 0 | 0 | 0 | 2.80 ns | 6 | 0 |
| `pkt_fifo`（2,048 words，前端用的） | 1,905 | 160 個 RAM64M8＋8 個 RAM32M16 | 457 | 0 | 0 | 0 | 2.80 ns | 6 | 0（暫存輸出緩衝之前 11 個，3.10 ns） |
| `omdc_arbiter` | 14,897 | 11 | 12,981 | 0 | 3 | 0 | 2.75 ns | 5 | 0（狀態暫存器與時鐘比較修正之前 2 個，2.95 ns；歸約樹改成每個暫存級做四選一之前 479 個；修正前 2,945，4.70 ns／10 級） |
| `omdc_split` | 1,089 | 0 | 1,031 | 0 | 0 | 0 | 2.70 ns | 5 | 0（修正前 558，3.30 ns） |
| `omdc_decode` | 709 | 0 | 959 | 0 | 0 | 0 | 2.55 ns | 5 | 0（修正前 406，3.60 ns） |
| `omdc_recovery` | 1,477 | 0 | 1,812 | 0 | 5 | 0 | 2.65 ns | 4 | 0（修正前 779，3.90 ns） |
| `snap_dma`（depth 10） | 2,413 | 150 個 RAM32M16 | 3,071 | 0 | 0 | 0 | 2.20 ns | 4 | 0 |
| `book_engine`（SLOT_W 2、TB 15、BB_MAX 8；含外部價位梯的 `price_ladder`） | 44,864 | 2,790 | 22,798 | 12／30 | 0 | 11 | 2.70 ns | 5 | 0（價位梯 L1 bit 分組暫存之前 3 個，2.95 ns；價位梯在晶片內時 116 URAM、65 個；最早 12,456，10.3 ns／20 級） |
| `book_engine`（SLOT_W 8、TB 10、BB_MAX 10；同上） | 43,553 | 2,591＋72 個 RAM64M8 | 18,390 | 30／60 | 4 | 11 | 2.70 ns | 6 | 0（stale 旗標分組之前 1 個，3.35 ns；價位梯在晶片內時 236 URAM、66 個） |
| `price_ladder`（BS_W 7、TB 15、NC 16、MAXW 8） | 7,781 | 15 | 4,568 | 0／15 | 0 | 0 | 2.65 ns | 4 | 0（L1 bit 分組暫存之前 1 個，2.95 ns；修正前 800，4.30 ns：L1 列的 bit 選擇、victim 選擇、命中資料多工器） |
| `omdc_regs` | 1,682 | 0 | 1,314 | 0 | 0 | 0 | 2.20 ns | 4 | 0 |
| `omdc_frontend`（整個前端，兩埠） | 20,174 | 324 個 RAM64M8＋23 個 RAM32M16 | 17,025 | 0 | 3 | 0 | 2.80 ns | 6 | 0（FIFO 讀指標晚一拍、仲裁器時鐘暫存之前 25 個，2.95 ns；消耗迴路修正之前 315 個、3.60 ns／7 級；仲裁器歸約樹之前 794 個；切割器修正之前 1,354 個；FIFO 暫存輸出緩衝之前 2,322 個，4.90 ns／10 級） |
| `omdc_system`（整個核心：前端、恢復級、簿引擎 SLOT_W 5、快照輸出、暫存器、frame 注入器） | 73,092 | 2,817 個 RAM32M16＋643 個 RAM64M8 | 48,597 | 0／16 | 46 | 11 | 2.80 ns | 6 | 0（FIFO 讀指標、價位梯、仲裁器時鐘、恢復級握手修正之前 21 個，2.95 ns；消耗迴路與其餘零星路徑修正之前 324 個、3.60 ns／7 級；仲裁器歸約樹之前 809 個；切割器與仲裁器 `ch_next` 之前 1,900 個，恢復級與 STATUS 之前 2,649 個；FIFO 暫存輸出緩衝之前 3,028 個，4.90 ns／10 級） |
| `rx_cdc`（16 拍） | 61 | 3 個 RAM32M16 | 82 | 0 | 0 | 0 | 1.45 ns | 3 | 0 |
| `xgmii64_rx`（`xgmii_gear`＋`xgmii_rx`，8 個 word 的 FIFO） | 703 | 6 個 RAM32M16 | 316 | 0 | 0 | 0 | 2.10 ns | 3 | 0 |
| `xgmii_rx`（接收 MAC，含 FCS 檢查與兩個 32-bit 計數器） | 647 | 0 | 174 | 0 | 0 | 0 | 2.00 ns | 3 | 0（CRC 逐 byte 寫法時 21 個，3.25 ns：改成常數矩陣的扁平 XOR、只對整 word 更新、`/T/` 那 word 的部分 CRC 另存） |
| `frame_inject`（2 KiB 緩衝） | 111 | 0 | 106 | 0／1 | 0 | 0 | 1.10 ns | 2 | 0 |
| `axi_line_writer`（512-bit） | 27 | 42 個 RAM32M16 | 662 | 0 | 0 | 0 | — | — | 0 |

還沒解決的：

- **仲裁器**（已修）：33 個 slot 的最小序號歸約樹原本兩級 32-bit 比較之間才有暫存器（2.85 ns，464 個終點）；改成偶數級
  直接從前兩級的暫存結果做四選一（6 個兩兩比較並行，再用比較結果選；奇數級維持二選一），每個暫存級都只有一層比較，
  搜尋延遲不變，多約 200 LUT。走訪／略過的控制：略過時 `wl` 的新值先算好 `wl - k`（k = 0…4），晚到的 `skip_n` 只做選擇；
  暫存複本比較 `key_cnt >= MsgCount` 先進暫存器；`wi >= fw`（15-bit）改成暫存旗標 `wi_ge_fw`（離開 M_DROP 的分支設定、
  走訪每步遞增時更新，Verilator 版有斷言比對原本的比較）。單獨估計已沒有超過預算的終點（最差 2.75 ns；時鐘比較見「整機」）。
- **前端的消耗迴路**（已修）：FIFO 的 `heads` 從暫存器出來（暫存輸出緩衝，原本 FIFO 讀指標 → 記憶體 → 仲裁器 → 彈出數 →
  讀指標在同一拍，4.90 ns／10 級）；剩下的迴路是「FIFO 暫存器 → 仲裁器算彈出數 → FIFO 推移緩衝、更新數量與指標」，原本最差
  3.60 ns／7 級、約 300 個終點。修法是讓迴路上每一段都只剩必要的判斷，其餘先從暫存器算好：
  - FIFO 的可用數 `avail` 改成溫度計碼（`avail[k]` = 緩衝裡多於 k 個 word），仲裁器的「第 k 個 word 可取」直接是一個位元，
    不再比較 3-bit 數值（緩衝暫存器的終點 304 → 24 個）。
  - `avail` 的新值：`oc + fill` 與它的 8 個比較先從暫存器算好，彈出數只選「`oc + fill > k + 彈出數`」；彈出的 word 裡
    有沒有 last 先算好前綴，由彈出數選（原本彈出數之後還有加法器）。
  - 讀指標 `rp` 與 frame 尾指標 `frp` 晚一拍加上彈出：彈出數（與「彈出了 frame 尾」）先進暫存器 `rq`／`fq`，下一拍才加進
    指標。`rp` 只用來算剩餘空間（`wp - rp`），所以空間最多少算 4 個 word（保守）；記憶體讀取用的是另一個指標 `rpm`。
    `frp` 晚一拍沒有影響：從封包最後一個 word 到下一次丟 frame，仲裁器至少要走過 POST、IDLE、HDR、PRE、DECIDE。
    Verilator 版有斷言檢查 `rp + rq + oc == rpm`，以及丟 frame 不會落在 frame 尾還沒算進 `frp` 的那一拍。
  - 仲裁器：剩餘 word 數是否小於 8（`wl_small`，12-bit 的零判斷）改成跟 `wl` 一起更新的暫存旗標（略過時每種略過數的旗標先算好）；
    `wi >= fw` 也是暫存旗標；「標頭讀完」「略過到封包尾」在逐 word 的迴圈裡直接判斷，不在算出彈出數之後再比較。
  - FIFO 的 `frame_end`（`fwp != frp`）改成上一拍的值：仲裁器只在略過一個還沒彈出最後一個 word 的 frame 時用它，
    上一拍彈出或丟掉 frame 尾就會結束這次略過，所以只是剛寫完的 frame 尾晚一拍看到（丟 frame 晚一拍）；FIFO 自己丟 frame 時仍用當下的比較，
    Verilator 版有斷言檢查丟的 frame 確實完整。
  前端估計 315 → 0 個終點（最差 2.80 ns／6 級）；線速場景的拒收數與延遲和原本相同。每個改成暫存或先算好的值，
  Verilator 版都有斷言跟原本的算法比對。bank 標了 `ram_style = "distributed"`：讓 Yosys 把暫存的讀位址併進 BRAM 會多出讀寫碰撞的旁路邏輯。
- **簿引擎的大設定**：價位梯移到外部記憶體之後 TB 15 不再需要 URAM 串接；SLOT_W 8 原本剩的一個終點是每本簿的 stale
  旗標（512 × 1 bit 的 LUTRAM，讀位址之後是 9 級的多工樹，3.35 ns；它不像快取資料會進 BRAM）：改成 8 本簿一個 word
  （64 深），讀出整個 word 暫存、用暫存的低 3 位元選 bit，延遲不變。價位梯原本剩的一個終點（`acc_x`，2.95 ns）：
  命令的 L1 bit 是從 64-bit 的 L1 列選出來的，改成先暫存它所在的 16-bit 一組（`l1_grp`），下一拍才從 16 個裡選
  （L1 的搜尋仍用 64-bit 的分組）。
- **整機**（`hw/syn/estimate.sh omdc_system`，約 6 分鐘）：沒有終點超過預算（最差 2.80 ns／6 級，封包 FIFO 內部）。
  ABC 每次的結果會因為無關的小改動而不同，同一份 RTL 之外的改動曾讓別處冒出 3.0–3.05 ns 的路徑，下面的修正有幾個就是這樣找到的。
  整機才看得到、已修的：
  解碼器的過短判斷（型別的 16-bit 解碼與大小比較在同一拍，3.05 ns）——大小比較與型別的規格大小類別分開暫存，下一級才 AND；
  事件佇列的數量、滿、空（減法與比較在 push／pop → 指標前面，2.85 ns）——改成暫存器，晚到的 push／pop 只做選擇；
  價位梯更新時 L0 word 是否改變、是否非零（64-bit 比較，3.05 ns）——跟新值同一拍暫存旗標（是否改變就是該位元與新狀態相不相同）；
  切割器的輸出暫存器（約 700 個，見前端一節）；仲裁器每個頻道的 `ch_next`（512 個，2.90 ns）——S_DECIDE 直接比 MsgCount
  是否為 0，改成 S_PRE 先暫存旗標；恢復級的事件暫存器 `e` 被併進事件佇列 URAM 的輸出暫存器，之後直接解碼 op 做狀態機的
  決定（3.85 ns）——op 的類別改在 S_MATCH 解碼成暫存旗標；恢復級從 `e` 比對頻道找配對（2.85–3.25 ns，18 個）——改在事件進佇列時查
  （設定只在核心閒置時寫，佇列是空的），配對編號隨事件一起存進佇列，不多一拍；簿引擎的 `in_ready` 是 30 個狀態的解碼，經恢復級的
  輸出握手接到它的暫存器（2.90 ns）——`state == S_IDLE` 改成自己的暫存器 `st_idle`；仲裁器挑下一個封包時，長度檢查與 word 數
  兩埠各算一份、64-bit 時間戳比較只做選擇（3.05 ns）；`STATUS` 的 idle 是跨整個核心的 AND（事件佇列計數、各級狀態，3.55 ns）——
  在 `omdc_regs` 裡先進一個暫存器（軟體讀到的狀態晚 1 拍）；仲裁器的 `scan_clean` 與掃描是否有結論（64-bit 的 `now_ns > now`
  經 carry chain 進狀態多工器，2.85–3.05 ns；ABC 把 carry chain 的輸出當成 0 時間到達，所以 RTL 改成最後才選也沒用）——
  仲裁器的時鐘輸入 `now_ns`、`time_load` 先進暫存器（晚一拍），`now` 每拍都追上它，所以 `ns > now` 只可能發生在時鐘動了
  （暫存旗標 `ns_mv`）或剛載入時鐘的那一拍：時鐘動了就讓乾淨的掃描失效，掃描只在時鐘沒動時才算有結論（保守，最多多掃一次；
  Verilator 版有斷言檢查兩者）；仲裁器 S_DECIDE 的 `nw - nhdr`（減法再判斷是否小於 8，3.05 ns）——在 S_PRE 先暫存；
  恢復級的 `ofree = !out_valid || out_ready`（簿引擎的 `in_ready` 來自快照輸出的 `snap_hold`，經握手閘住恢復級所有的狀態更新，
  3.05 ns）——只看 `!out_valid`：簿引擎收下事件後要忙好幾拍，整機線速場景的週期數不變（恢復級單獨的 testbench 下游每拍都收，
  多 7.7% 週期）；FIFO 的讀指標選擇（上一點）。也試過讓封包 FIFO 先算好每種彈出數的 `oc`／`avail`、彈出數只做選擇：
  前端最差 4.00 → 3.85 ns，但 FIFO 內部多出 3.80 ns 的路徑，沒有採用；把仲裁器的彈出數改寫成「min（可用數、只看暫存器的上限、
  到第一個 last 為止）」也更差（ABC 把上限裡的 15-bit 比較 `wi >= fw` 與 `frame_end` 串進來：3.85–4.50 ns），也沒有採用。
  消耗迴路（上一點）在修好之前另外實作、量過、沒有採用的（前端估計，當時 315–317 個終點、最差 3.60 ns）：
  - 彈出數兩埠各算一份（省掉埠多工器）：三種寫法 412–634 個，仲裁器的狀態判斷串進每一個 word 的比較裡。
  - 彈出數晚一拍生效（仲裁器暫存彈出數，FIFO 露出整個 8 word 緩衝與數量、補位空間把在途的彈出數算進去，吞吐不變：
    線速場景的拒收數與延遲和原本相同）：10,147 個、最差 5.00 ns。在途 word 的位移改放在仲裁器的彈出邏輯前面，迴路一樣長，
    還多了埠多工器後的減法。
  - 每拍最多彈出 2 個 word（彈出邏輯與 FIFO 位移都變短）：679 個、最差 3.80 ns，8 倍過載場景的拒收從 120 增加到 134。
  - FIFO 的 `frame_end`（`fwp != frp`）改成暫存（兩種結果先比好、由這拍的 frp 前進選）：最差 4.00–4.15 ns，
    它自己變成迴路上的終點（`popped_last` 由彈出數決定）。
  - 仲裁器 replay 讀取的 `r_issue < r_fw` 改成旗標、`pick` 的長度檢查兩埠各算一份：沒有改善。
  - 估計流程改用 abc9（依實際元件延遲、目標 2,800 ps）：10,555 個、最差 4.20 ns（比預設的 LUT 深度導向更差）。
  ABC 的 LUT 對應先把最深的路徑壓到最淺、再在這個深度內省面積，其他路徑會被放寬到同樣深度：最差路徑一變差，
  終點數就跟著暴增（上面 1 萬個的兩次，連沒改過的仲裁器歸約樹都多出 3,392 個），所以比較時要看最差路徑。
  資源約 7.3 萬 LUT、4.9 萬 FF、46 個 URAM，
  U55C（130 萬 LUT）的 6%。
