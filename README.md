# SwitchBot.Meter.Esp32Relay

ESP32（ESP32-WROOM-32）で SwitchBot 温湿度計の BLE アドバタイズを受信し、10分ごとの集計レコードを本体に貯めて、Wi-Fi（HTTP）または USB シリアルで取り出せるようにするファームウェアです。

Uzuki Lab の個人プロジェクトです。SwitchBot 社の公式製品ではありません。

## ビルド

- Arduino（arduino-cli）: esp32 core 2.0.17、NimBLE-Arduino 1.4.3 で確認しています。
- PlatformIO: `platformio.ini` を同梱していますが、ビルドは未確認です。

## 設定

1. `src/user_config.example.h` を `src/user_config.h` にコピーし、使う温湿度計の MAC アドレスを書きます（`user_config.h` は Git に入りません）。書かない場合は、起動後にシリアルで `devices allow <mac>` を実行して追加します。
2. Wi-Fi の SSID とパスワードはソースに書きません。初回起動時に ESP32 が立てる設定用アクセスポイント（`sbmeter-setup`）に接続して入力すると、ESP32 内部（NVS）に保存されます。設定用アクセスポイントのパスワードは `src/config.h` の `SBM_AP_PASS` です。必要に応じて変更してください。

詳しい説明は今後追加します。

## ライセンス

MIT License
