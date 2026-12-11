# SwitchBot.Meter.Esp32Relay

ESP32（ESP32-WROOM-32）で SwitchBot 温湿度計の BLE アドバタイズを受信し、10分ごとの集計レコードを本体に貯めて、Wi-Fi（HTTP）または USB シリアルで取り出せるようにするファームウェアです。

Uzuki Lab の個人プロジェクトです。SwitchBot 社の公式製品ではありません。

## ビルドと書き込み

- Arduino（arduino-cli）: esp32 core 2.0.17、NimBLE-Arduino 1.4.3、パーティションは Minimal SPIFFS（`PartitionScheme=min_spiffs`）で確認しています。
- フォルダ名は `SwitchBot.Meter.Esp32Relay`（`.ino` と同じ名前）にしてください。
- PlatformIO: `platformio.ini` を同梱していますが、ビルドは未確認です。

## 書き込みと初期設定の手順

人が手で行っても、AI エージェント（Claude Code、Codex など）に任せても、同じ手順です。AI 向けの注意は [AGENTS.md](AGENTS.md) にあります。

### 人がすること

1. ESP32 を USB ケーブルで PC につなぐ。データ通信のできるケーブルを使う。
2. 書き込みが始まらないときは、ESP32 の BOOT ボタンを押したままにする。
3. 初期設定で、スマホか PC を ESP32 の Wi-Fi（`sbmeter-setup`）につなぎ、自宅の Wi-Fi を選んでパスワードを入力する。

それ以外（ポートの特定、ビルド、書き込み、シリアルでの確認）は、AI に任せることもできます。

#### 1. 準備

```sh
arduino-cli config add board_manager.additional_urls https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
arduino-cli core update-index
arduino-cli core install esp32:esp32@2.0.17
arduino-cli lib install "NimBLE-Arduino@1.4.3"
```

#### 2. 対象のメーターを決める（任意）

`src/user_config.example.h` を `src/user_config.h` にコピーし、記録したい SwitchBot 温湿度計の MAC アドレスを書く。分からなければ空のままでよい（手順 6 で後から登録できる）。`user_config.h` はコミットしない（`.gitignore` 済み）。

#### 3. ポートを探す

USB でつないでから、

```sh
arduino-cli board list
```

で ESP32 のポート（Windows は `COMn`、Linux は `/dev/ttyUSBn` など）を特定する。複数あるときは、ESP32 を抜き差しして見分ける。

#### 4. ビルドと書き込み

```sh
FQBN=esp32:esp32:esp32:PartitionScheme=min_spiffs
arduino-cli compile --fqbn $FQBN .
arduino-cli upload  --fqbn $FQBN -p <ポート> .
```

- `arduino-cli upload` はブートローダー・パーティション表・アプリを別々に書くので、ESP32 内部の設定（Wi-Fi、OTA トークン、登録したメーター）は残る。
- **0x0 に結合イメージを書く方法は使わない。** 設定領域（NVS）まで消える。

#### 5. 動作確認（シリアル）

115200 bps でシリアルを開く。ESP32 は 1 行 1 JSON で応答する。

| 送るコマンド | 確認すること |
|---|---|
| `status` | 応答が返る（ファームウェアのバージョンを含む） |
| `wifi` | `has_creds` が false なら未設定。true なら設定済み |

#### 6. Wi-Fi の初期設定と、メーターの登録

1. `wifi` で未設定なら、ESP32 は設定用の Wi-Fi `sbmeter-setup` を出している（`wifi setup` で再度開ける）。
2. スマホか PC を `sbmeter-setup` に接続し、http://192.168.4.1/ を開いて自宅の Wi-Fi を設定する。設定用 Wi-Fi のパスワードは `src/config.h` の `SBM_AP_PASS`。
3. `wifi` を送り、接続できたら IP アドレスが表示される。
4. メーターの登録: `devices` で見えているメーターを確認し、`devices allow <MAC>` で登録する。登録が 1 台もないと、近くにあるすべての SwitchBot 温湿度計（他人の機器も含む）を記録するので、必ず登録する。

## 設定

1. 記録するメーターを決めます。`src/user_config.example.h` を `src/user_config.h` にコピーして MAC アドレスを書くか、起動後にシリアルで `devices allow <MAC>` を実行します（`user_config.h` は Git に入りません）。**1 台も登録しないと、近くにあるすべての SwitchBot 温湿度計（他人の機器も含む）を記録します。**
2. Wi-Fi の SSID とパスワードはソースに書きません。初回起動時に ESP32 が出す設定用の Wi-Fi（`sbmeter-setup`）に接続し、http://192.168.4.1/ で入力すると、ESP32 の内部（NVS）に保存されます。設定用 Wi-Fi のパスワードは `src/config.h` の `SBM_AP_PASS` です。必要に応じて変更してください。
3. NVS は暗号化していません。ESP32 本体を手に入れた人は、保存した Wi-Fi のパスワードを読み出せる可能性があります。

詳しい説明は今後追加します。

## ライセンス

MIT License
