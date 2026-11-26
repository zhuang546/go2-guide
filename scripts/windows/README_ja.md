# Windows 11 + WSL2 から Go2 に有線LANで接続する

USB-LANアダプタでGo2とWindowsノートPCをつなぎ、WSL2のUbuntuからROS 2でGo2のTopicを受信できる状態にします。
スクリプトはGo2へ駆動指令を送りません。

> **注意:** 2026-11-26時点で実機未検証です。Microsoft Learnの公式資料と、Mac(Parallels)で実機確認した手順
> (`../go2_connect_parallels.sh`、`navigation/MANUAL.md`)を基に作成しました。初回実行の結果を見て修正してください。

## 前提

- Windows 11 22H2(ビルド22621)以降。WSL 2.0.9以降(古い場合はスクリプトが`wsl --update`を提案します)。
- WSLにUbuntu 22.04とROS 2 Humbleがインストール済み。
- Windowsの管理者権限があること(途中でUACの確認画面に「はい」と答えます)。
- Go2の電源が入り、起動が完了していること。Go2のLANポートとUSB-LANアダプタをLANケーブルで接続済み。

## 実行順序

| 順番 | ファイル | 実行する場所 | 頻度 | 役割 |
|---|---|---|---|---|
| 1 | `step1_install_unitree_ros2_in_wsl.sh` | WSLのターミナル | 最初に一度だけ | Go2通信用の`unitree_ros2`をインストール・ビルドし、`setup.sh`をHumble用にする |
| 2 | `step2_connect_go2_from_windows.bat` | Windowsのエクスプローラーでダブルクリック | 接続するたび | Windowsの設定とWSL内の受信確認をまとめて行う |
| - | `helper_windows_network_for_go2.ps1` | 直接実行しない | - | 手順2から呼ばれ、Windows側の設定を行う |
| - | `helper_check_go2_in_wsl.sh` | 直接実行しない | - | 手順2から呼ばれ、WSL内でNICを特定して受信を確認する |

### 手順1: WSLで一度だけ実行

```bash
cd <go2-guideのパス>
bash scripts/windows/step1_install_unitree_ros2_in_wsl.sh
```

途中でWSLのsudoパスワードを聞かれます。Pythonの仮想環境は無効にしてから実行してください。

### 手順2: Windowsでダブルクリック

エクスプローラーで`scripts\windows\step2_connect_go2_from_windows.bat`をダブルクリックします。
リポジトリはWSL内(`\\wsl.localhost\...`)とWindows側(`C:\...`)のどちらにあっても動作します。

画面の案内に従って次の項目を選びます。

1. 実行する内容: `1) Go2に接続する` / `2) 接続設定を元に戻す`
2. WSLのディストリビューション(複数ある場合だけ。リポジトリがWSL内にあれば自動で選択)
3. mirroredモードの設定とWSLの再起動(未設定の場合だけ。開いているWSLの作業は終了します)
4. Go2に接続した有線LANアダプタ(一覧の「おすすめ」を確認してEnter)
5. 固定IPとファイアウォール規則の設定の確認
6. UACの確認画面で「はい」

最後に「Windows側の設定とWSL内の確認がすべて完了しました。」と表示されれば接続完了です。
その後、WSLの新しいターミナルでは先に`source ~/unitree_ros2/setup.sh`を実行してからROS 2を使います。
`navigation/scripts/test_go2_field.sh`などの実機用スクリプトは、これを自動で読み込みます。

## スクリプトが変更する内容

| 対象 | 変更内容 | 元に戻す方法 |
|---|---|---|
| `%USERPROFILE%\.wslconfig` | `[wsl2]`に`networkingMode=mirrored`を設定。変更前の内容は`.wslconfig.bak.<日時>`に保存 | バックアップから戻す |
| 選んだ有線LANアダプタ | IPv4を`192.168.123.222/24`の固定IPにし、DHCPを無効化。ゲートウェイは設定しない | 手順2で`2) 接続設定を元に戻す` |
| Hyper-Vファイアウォール | 規則`Go2-WSL-Inbound`を追加し、`192.168.123.0/24`からWSLへの受信を許可 | 手順2で`2) 接続設定を元に戻す` |
| `~/unitree_ros2/setup.sh` | ROSのパスをHumbleに、CycloneDDSのNICをWSL内のGo2用NICに変更。変更前は`setup.sh.bak.<日時>` | バックアップから戻す |

ゲートウェイを設定しないため、インターネット接続は今までどおりWi-Fiなどで使えます。
Windowsの固定IP設定は保存されるため、2回目以降は確認だけで終わります。

## Macとの違い

- Macでは、ParallelsでUSB-LANアダプタをUbuntuに直接渡し、Ubuntu側でIPを付けました。NIC名は`enx`+MACアドレスでした。
- WSL2では、アダプタはWindowsが管理します。mirroredモードでWindowsのネットワークがWSLに反映され、IPはWindows側で設定します。
- WSL内のNIC名は`eth1`のように順番で決まり、アダプタを抜き差しすると変わることがあります。そのため`helper_check_go2_in_wsl.sh`はIP`192.168.123.222`でNICを探し、毎回`setup.sh`に反映します。
- 標準のNATモードではGo2からWSLへ直接通信できないため、mirroredモードが必要です。

## うまくいかないとき

| 表示・症状 | 確認すること |
|---|---|
| 「WSL内に192.168.123.222を持つNICがありません」 | WSLがmirroredモードで起動していない可能性があります。PowerShellで`wsl --shutdown`を実行し、8秒ほど待ってから再実行してください。 |
| 「Go2(192.168.123.161)が応答しません」 | Go2の電源・起動完了(約1分)・LANケーブル・選んだアダプタを確認してください。 |
| pingは通るがTopicを受信できない | Hyper-Vファイアウォールの規則を確認します(管理者PowerShellで`Get-NetFirewallHyperVRule -Name Go2-WSL-Inbound`)。改善しない場合は、公式資料にある`Set-NetFirewallHyperVVMSetting -Name '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -DefaultInboundAction Allow`を試してください。WSLへの受信がすべて許可されるため、用途が終わったら元の設定に戻してください。 |
| `$'\r': command not found` | `.sh`の改行がCRLFになっています。このフォルダーの`.gitattributes`がLFを指定しているので、`git add --renormalize .`を実行するか、リポジトリをcloneし直してください。 |
| 「このPCは保護されました」(SmartScreen) | zipでダウンロードした場合に表示されることがあります。`git clone`で取得するか、PowerShellで`Unblock-File`を実行してください。 |

`helper_windows_network_for_go2.ps1`を編集するときは、日本語表示のためUTF-8(BOM付き)で保存してください。

## 参考資料

- [Microsoft Learn: Mirrored mode networking](https://learn.microsoft.com/en-us/windows/wsl/networking#mirrored-mode-networking)
- [Microsoft Learn: New-NetFirewallHyperVRule](https://learn.microsoft.com/en-us/powershell/module/netsecurity/new-netfirewallhypervrule)
- [unitree_ros2 README](https://github.com/unitreerobotics/unitree_ros2#connect-to-unitree-robot)
