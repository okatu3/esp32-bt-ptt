# テスト用ビルド

| ファイル | 内容 |
|---|---|
| [bt_ptt_wroom.zip](https://github.com/okatu3/esp32-bt-ptt/raw/test-builds/bt_ptt_wroom.zip) | ESP32-WROOM 版。PR #1(送信中はヘッドセットへの無線機の音を止める)、コミット c21a014 |

zip を展開して `flash.bat COM番号` で書き込みます。NVS は消さないので、登録済みのヘッドセットと設定は残ります。
