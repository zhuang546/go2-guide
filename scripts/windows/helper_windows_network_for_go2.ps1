# Windows 11 + WSL2からGo2へ有線LANで接続する設定を行う。step2_connect_go2_from_windows.batから呼ばれる。
# 管理者権限が必要な処理(固定IP・Hyper-Vファイアウォール)だけを昇格して実行する。Go2へ駆動指令は送らない。
# 日本語を表示するため、このファイルはUTF-8(BOM付き)で保存すること。
param(
    [string]$AdminAction = '',
    [int]$IfIndex = 0,
    [string]$ResultFile = ''
)

[Console]::OutputEncoding = [Text.Encoding]::UTF8
$env:WSL_UTF8 = '1'

$PcIp = '192.168.123.222'
$Go2Ip = '192.168.123.161'
$Go2Subnet = '192.168.123.0/24'
$RuleName = 'Go2-WSL-Inbound'
# Microsoft Learn「Mirrored mode networking」に記載されたWSL VMの識別子
$WslVmCreatorId = '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}'
$WslConfig = Join-Path $env:USERPROFILE '.wslconfig'

if ($AdminAction) {
    $ErrorActionPreference = 'Stop'
    try {
        if ($AdminAction -eq 'Connect') {
            $current = @(Get-NetIPAddress -InterfaceIndex $IfIndex -AddressFamily IPv4 -ErrorAction SilentlyContinue | ForEach-Object { $_.IPAddress })
            if ($current -notcontains $PcIp) {
                Set-NetIPInterface -InterfaceIndex $IfIndex -AddressFamily IPv4 -Dhcp Disabled
                New-NetIPAddress -InterfaceIndex $IfIndex -IPAddress $PcIp -PrefixLength 24 | Out-Null
            }
            if ((Get-Command New-NetFirewallHyperVRule -ErrorAction SilentlyContinue) -and
                -not (Get-NetFirewallHyperVRule -Name $RuleName -ErrorAction SilentlyContinue)) {
                New-NetFirewallHyperVRule -Name $RuleName -DisplayName "Go2 ($Go2Subnet) to WSL" -Direction Inbound `
                    -VMCreatorId $WslVmCreatorId -RemoteAddresses $Go2Subnet -Action Allow | Out-Null
            }
        } elseif ($AdminAction -eq 'Undo') {
            Get-NetIPAddress -InterfaceIndex $IfIndex -IPAddress $PcIp -ErrorAction SilentlyContinue | Remove-NetIPAddress -Confirm:$false
            Set-NetIPInterface -InterfaceIndex $IfIndex -AddressFamily IPv4 -Dhcp Enabled
            if (Get-Command Remove-NetFirewallHyperVRule -ErrorAction SilentlyContinue) {
                Remove-NetFirewallHyperVRule -Name $RuleName -ErrorAction SilentlyContinue
            }
        }
        Set-Content -LiteralPath $ResultFile -Value 'OK' -Encoding UTF8
    } catch {
        Set-Content -LiteralPath $ResultFile -Value $_.Exception.Message -Encoding UTF8
    }
    exit
}

function Stop-WithMessage([string]$Message) {
    Write-Host $Message -ForegroundColor Red
    exit 1
}

function Read-Choice([string]$Prompt, [int]$Count, [int]$Default) {
    while ($true) {
        $answer = Read-Host "$Prompt [1-$Count、Enterで$Default]"
        if (-not $answer) { return $Default }
        $number = 0
        if ([int]::TryParse($answer, [ref]$number) -and $number -ge 1 -and $number -le $Count) { return $number }
        Write-Host '一覧の番号を入力してください。' -ForegroundColor Yellow
    }
}

function Read-YesNo([string]$Prompt) {
    return (Read-Host "$Prompt [y/N]") -match '^[yY]'
}

function Get-WslVersion {
    $text = ((wsl.exe --version 2>$null) -join "`n") -replace "`0", ''
    if ($LASTEXITCODE -eq 0 -and $text -match '(\d+)\.(\d+)\.(\d+)') {
        return [version]"$($Matches[1]).$($Matches[2]).$($Matches[3])"
    }
    return $null
}

function Select-Go2Adapter {
    $adapters = @(Get-NetAdapter -Physical | Where-Object { $_.MediaType -eq '802.3' } | Sort-Object Name)
    if ($adapters.Count -eq 0) {
        Stop-WithMessage '有線LANアダプタが見つかりません。USB-LANアダプタを差し直してから再実行してください。'
    }
    $best = 0
    $bestScore = -100
    Write-Host ''
    Write-Host '有線LANアダプタ一覧:'
    for ($i = 0; $i -lt $adapters.Count; $i++) {
        $adapter = $adapters[$i]
        $config = Get-NetIPConfiguration -InterfaceIndex $adapter.ifIndex -ErrorAction SilentlyContinue
        $ips = @($config.IPv4Address | ForEach-Object { $_.IPAddress })
        $score = 0
        $note = ''
        if ($adapter.Status -eq 'Up') { $score += 2 }
        if ($adapter.InterfaceDescription -match 'USB') { $score += 1 }
        if ($ips -contains $PcIp) { $score += 4; $note = '(Go2用に設定済み)' }
        if ($config.IPv4DefaultGateway) { $score -= 10; $note = '(インターネット接続中・選択注意)' }
        if ($score -gt $bestScore) { $best = $i; $bestScore = $score }
        $ipText = if ($ips.Count) { $ips -join ',' } else { '-' }
        Write-Host ('  {0}) {1} | {2} | {3} | MAC {4} | IPv4 {5} {6}' -f ($i + 1), $adapter.Name,
            $adapter.InterfaceDescription, $adapter.Status, $adapter.MacAddress, $ipText, $note)
    }
    Write-Host "  おすすめ: $($best + 1)"
    $number = Read-Choice 'Go2に接続したアダプタの番号' $adapters.Count ($best + 1)
    return $adapters[$number - 1]
}

function Invoke-AdminAction([string]$Action, [int]$Index) {
    # 昇格したプロセスから\\wsl.localhost上のファイルが見えない場合があるため、一時フォルダーへ複製して実行する
    $tempScript = Join-Path $env:TEMP 'go2_windows_network_admin.ps1'
    $resultPath = Join-Path $env:TEMP 'go2_windows_network_admin_result.txt'
    Copy-Item -LiteralPath $PSCommandPath -Destination $tempScript -Force
    Remove-Item -LiteralPath $resultPath -ErrorAction SilentlyContinue
    Write-Host '管理者権限の確認画面(UAC)が表示されたら「はい」を選んでください。'
    try {
        Start-Process powershell.exe -Verb RunAs -Wait -ErrorAction Stop -ArgumentList @(
            '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', "`"$tempScript`"",
            '-AdminAction', $Action, '-IfIndex', $Index, '-ResultFile', "`"$resultPath`"")
    } catch {
        Stop-WithMessage '管理者権限が許可されませんでした。もう一度実行し、UACで「はい」を選んでください。'
    }
    $result = ''
    if (Test-Path -LiteralPath $resultPath) { $result = (Get-Content -LiteralPath $resultPath -Raw -Encoding UTF8).Trim() }
    if ($result -ne 'OK') { Stop-WithMessage "管理者権限での設定に失敗しました: $result" }
}

Write-Host '=== Go2 有線LAN接続 (Windows 11 + WSL2) ===' -ForegroundColor Cyan
$os = Get-CimInstance Win32_OperatingSystem
Write-Host "Windows: $($os.Caption) / ビルド $($os.BuildNumber)"
if ([int]$os.BuildNumber -lt 22621) {
    Stop-WithMessage 'WSLのmirroredモードにはWindows 11 22H2(ビルド22621)以降が必要です。Windows Updateを実行してください。'
}

Write-Host ''
Write-Host '  1) Go2に接続する'
Write-Host '  2) 接続設定を元に戻す(固定IPをDHCPに戻し、ファイアウォール規則を削除)'
$mode = Read-Choice '実行する内容' 2 1

if ($mode -eq 2) {
    $adapter = Select-Go2Adapter
    if (-not (Read-YesNo "「$($adapter.Name)」の設定を元に戻しますか？")) { Stop-WithMessage '中止しました。' }
    Invoke-AdminAction 'Undo' $adapter.ifIndex
    Write-Host "元に戻しました。.wslconfigのmirrored設定は残しています($WslConfig)。" -ForegroundColor Green
    exit 0
}

$wslVersion = Get-WslVersion
if (-not $wslVersion -or $wslVersion -lt [version]'2.0.9') {
    Write-Host "WSLが古いか見つかりません(現在: $wslVersion)。mirroredモードとHyper-Vファイアウォールには2.0.9以降が必要です。"
    if (-not (Read-YesNo 'wsl --update を実行しますか？')) { Stop-WithMessage '中止しました。' }
    wsl.exe --update
    $wslVersion = Get-WslVersion
    if (-not $wslVersion -or $wslVersion -lt [version]'2.0.9') {
        Stop-WithMessage 'WSLを更新できませんでした。Microsoft StoreでWSLを更新してから再実行してください。'
    }
}
Write-Host "WSL: $wslVersion"

$distros = @(wsl.exe -l -q | ForEach-Object { ($_ -replace "`0", '').Trim() } | Where-Object { $_ -and $_ -notmatch '^docker-desktop' })
if ($distros.Count -eq 0) {
    Stop-WithMessage 'WSLにUbuntuがありません。「wsl --install -d Ubuntu-22.04」でインストールしてください。'
}
$repoInWsl = [regex]::Match($PSScriptRoot, '^\\\\wsl(?:\.localhost|\$)\\([^\\]+)\\(.*)$')
if ($repoInWsl.Success -and $distros -contains $repoInWsl.Groups[1].Value) {
    $distro = $repoInWsl.Groups[1].Value
} elseif ($distros.Count -eq 1) {
    $distro = $distros[0]
} else {
    Write-Host ''
    Write-Host 'WSLディストリビューション一覧:'
    for ($i = 0; $i -lt $distros.Count; $i++) { Write-Host "  $($i + 1)) $($distros[$i])" }
    $distro = $distros[(Read-Choice 'Go2に使うディストリビューションの番号' $distros.Count 1) - 1]
}
Write-Host "WSLディストリビューション: $distro"
if ($repoInWsl.Success -and $distro -eq $repoInWsl.Groups[1].Value) {
    $helper = '/' + ($repoInWsl.Groups[2].Value -replace '\\', '/') + '/helper_check_go2_in_wsl.sh'
} else {
    $helper = ((wsl.exe -d $distro --exec wslpath -a (Join-Path $PSScriptRoot 'helper_check_go2_in_wsl.sh')) -join '').Trim()
}

$configText = ''
if (Test-Path -LiteralPath $WslConfig) { $configText = [IO.File]::ReadAllText($WslConfig) }
if ($configText -notmatch '(?im)^[ \t]*networkingMode[ \t]*=[ \t]*mirrored[ \t]*\r?$') {
    Write-Host ''
    Write-Host "WSLのネットワークをmirroredモードに設定します($WslConfig)。"
    if (-not (Read-YesNo 'WSLを再起動するため、開いているWSLの作業は終了します。続けますか？')) { Stop-WithMessage '中止しました。' }
    if ($configText) { Copy-Item -LiteralPath $WslConfig -Destination "$WslConfig.bak.$(Get-Date -Format yyyyMMddHHmmss)" }
    if ($configText -match '(?im)^[ \t]*networkingMode[ \t]*=') {
        $configText = ([regex]'(?im)^[ \t]*networkingMode[ \t]*=[^\r\n]*').Replace($configText, 'networkingMode=mirrored')
    } elseif ($configText -match '(?im)^[ \t]*\[wsl2\][ \t]*(?=\r?$)') {
        $configText = ([regex]'(?im)^[ \t]*\[wsl2\][ \t]*(?=\r?$)').Replace($configText, "[wsl2]`r`nnetworkingMode=mirrored", 1)
    } elseif ($configText) {
        $configText = $configText.TrimEnd() + "`r`n`r`n[wsl2]`r`nnetworkingMode=mirrored`r`n"
    } else {
        $configText = "[wsl2]`r`nnetworkingMode=mirrored`r`n"
    }
    [IO.File]::WriteAllText($WslConfig, $configText, (New-Object Text.UTF8Encoding $false))
    wsl.exe --shutdown
    Start-Sleep -Seconds 8
    Write-Host 'mirroredモードを設定し、WSLを再起動しました。'
}

$adapter = Select-Go2Adapter
if ($adapter.Status -ne 'Up') {
    Write-Host '注意: このアダプタはリンクが切れています。Go2の電源とLANケーブルを確認してください。' -ForegroundColor Yellow
}
if (-not (Read-YesNo "「$($adapter.Name)」に $PcIp/24(ゲートウェイなし)を設定し、Go2からWSLへの受信を許可します。よろしいですか？")) {
    Stop-WithMessage '中止しました。'
}
Invoke-AdminAction 'Connect' $adapter.ifIndex

Write-Host "Go2($Go2Ip)へのpingを確認しています..."
$reachable = $false
for ($i = 0; $i -lt 10 -and -not $reachable; $i++) {
    $reachable = Test-Connection -ComputerName $Go2Ip -Count 1 -Quiet
    if (-not $reachable) { Start-Sleep -Seconds 1 }
}
if (-not $reachable) {
    Stop-WithMessage "Go2($Go2Ip)が応答しません。Go2の電源・起動完了・LANケーブル・選んだアダプタを確認してください。"
}
Write-Host 'Windowsからのpingに成功しました。WSL内の確認に進みます。'

& wsl.exe -d $distro --exec bash $helper
if ($LASTEXITCODE -ne 0) { Stop-WithMessage 'WSL内の確認で失敗しました。上のメッセージを確認してください。' }
Write-Host ''
Write-Host 'Windows側の設定とWSL内の確認がすべて完了しました。' -ForegroundColor Green
