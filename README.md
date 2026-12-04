# beta_main

beta_main 基板（Nucleo F303K8）のファームウェア。
上位 PC からの UART 指令を受け、CAN 1 系統で首と車輪のモータを、PWM で射出 ESC と装填モータを制御する。

## システム構成

```
[ 上位 PC ]
  │ UART（USB-シリアル変換経由）
  ▼
[ beta_main（Nucleo F303K8） ]
  ├── CAN → MHF5005（首 Yaw）、MF4015（首 Pitch）
  ├── CAN → DM2325 × 4（オムニ 4 輪）
  ├── PWM × 2 → ESC → 射出ローラー × 2
  ├── PWM → 装填モータ
  └── PWM → 小型モータ
```

![ネットワーク構成](network.png)

図の元ファイルは `network.drawio`。

## I/O

| 対象 | ペリフェラル | 内容 |
|---|---|---|
| 上位 PC | USART2、DMA 受信 | rabcl の旧形式（固定長パケット） |
| 首 Yaw | CAN | MHF5005（LK）、位置制御 |
| 首 Pitch | CAN | MF4015（LK）、位置制御 |
| 車輪 × 4 | CAN | DM2325（DAMIAO）、速度制御 |
| 射出 ESC 右 / 左 | TIM1 CH1（PA8）/ CH2（PA9）、50 Hz | 待機と射出の 2 段のパルス幅 |
| 装填モータ | TIM3 CH2、1 kHz | 正転 / 逆転 / 停止 |
| 小型モータ | PWM + GPIO | 市販のモータドライバ経由 |
| IMU | I2C1 | BNO055。無効にしている |

### CAN ID 一覧

| 定数名 | TX ID | RX ID | 内容 |
|---|---|---|---|
| `YAW_TX` / `YAW_RX` | `0x141` | `0x141` | 首 Yaw（MHF5005） |
| `PITCH_TX` / `PITCH_RX` | `0x142` | `0x142` | 首 Pitch（MF4015） |
| `CHASSIS_FRONT_RIGHT_TX` / `RX` | `0x243` | `0x53` | 前右輪 |
| `CHASSIS_FRONT_LEFT_TX` / `RX` | `0x244` | `0x54` | 前左輪 |
| `CHASSIS_BACK_RIGHT_TX` / `RX` | `0x245` | `0x55` | 後右輪 |
| `CHASSIS_BACK_LEFT_TX` / `RX` | `0x246` | `0x56` | 後左輪 |

## 共通仕様

| 項目 | 値 |
|---|---|
| システムクロック | 36 MHz（HSI、PLL × 9） |
| CAN ビットレート | 1 Mbps |
| 制御周期 | 100 Hz。CAN の送信は 1500 Hz のラウンドロビン（モータあたり約 500 Hz） |

## 依存ライブラリ

| ライブラリ | バージョン | 参照方法 |
|---|---|---|
| [rabcl](https://github.com/rabbits-robotics/rabcl) | - | git submodule |

```bash
git submodule update --init
```

## 開発環境

PlatformIO + stm32pio。STM32CubeMX でペリフェラルの設定（`beta_main.ioc`）からコードを生成し、stm32pio で PlatformIO のプロジェクトに変換する。

`stm32pio.ini` の `cubemx_cmd` は、自分の環境の STM32CubeMX のパスに書き換える。

## ビルド・書き込み

Nucleo の USB を PC につなぐ。

```bash
pio run                    # ビルド
pio run --target upload    # 書き込み
```

## 運用上の注意

- 起動時に、ESC のキャリブレーション（高いパルス → 低いパルス、各 3 秒）を出す。ESC に電源が入ったままマイコンだけをリセットすると、高いパルスでローラーが回るおそれがある
- DM2325 には、メーカーのツールで次の値を設定しておく

  | パラメータ | 値 |
  |---|---|
  | ControlMode | 3（速度） |
  | GR（減速比） | 25 |
  | TMAX | 3 Nm |
  | PMAX | 78.5 rad（= π × 25） |
  | SlaveID / MasterID | `0x43`〜`0x46` / `0x53`〜`0x56`（前右、前左、後右、後左の順） |

- DM2325 の速度モードの指令は `0x200 + SlaveID` で送り、フィードバックは MasterID で返る。フィードバックの位置と速度はモータ軸の値なので、出力軸の値は減速比で割る

## 設計方針

- Nucleo 1 枚で、全部のモータを直接制御する
- CAN の送信は、タイマ割り込みでモータを 1 台ずつ順に回す（ラウンドロビン）。送る値は制御周期で更新する
- 首 Yaw の PID ゲインは、起動時に CAN でモータに書き込む。値はコードに置く

## ライセンス

MIT。[LICENSE](./LICENSE) を参照。
