param(
  [ValidateRange(0, 3600)][int]$AutoExitSeconds = 0,
  [switch]$NoBrowser
)

$ErrorActionPreference = 'Stop'
$Root = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
$WebRoot = Join-Path $Root 'apps/web'
$Artifacts = Join-Path $Root 'artifacts'
$NodePath = (Get-Command node).Source
$ServerRelative = 'apps/server/dist/index.js'
$ViteRelative = 'apps/web/node_modules/vite/bin/vite.js'
$ServerScript = Join-Path $Root $ServerRelative
$ViteScript = Join-Path $Root $ViteRelative
$ServerLog = Join-Path $Artifacts 'demo-server.log'
$ServerErrorLog = Join-Path $Artifacts 'demo-server.err.log'
$WebLog = Join-Path $Artifacts 'demo-web.log'
$WebErrorLog = Join-Path $Artifacts 'demo-web.err.log'
$Children = [Collections.Generic.List[Diagnostics.Process]]::new()
$CleanupFailed = $false
$ConsoleAvailable = $false
$OldTreatControlC = $false
try {
  $OldTreatControlC = [Console]::TreatControlCAsInput
  $ConsoleAvailable = $true
} catch {
  $ConsoleAvailable = $false
}

function Get-PortOwner([string]$Protocol, [int]$Port) {
  if ($Protocol -eq 'UDP') {
    $endpoints = @(Get-NetUDPEndpoint -LocalPort $Port -ErrorAction SilentlyContinue)
    return @($endpoints | Select-Object -ExpandProperty OwningProcess -Unique)
  }
  $connections = @(Get-NetTCPConnection -LocalPort $Port -State Listen -ErrorAction SilentlyContinue)
  return @($connections | Select-Object -ExpandProperty OwningProcess -Unique)
}

function Test-ProjectNodeCommand([int]$ProcessId, [string]$Suffix) {
  $process = Get-CimInstance Win32_Process -Filter "ProcessId=$ProcessId" -ErrorAction SilentlyContinue
  if ($null -eq $process -or $process.Name -notin @('node', 'node.exe')) { return $false }
  $command = $process.CommandLine
  if ([string]::IsNullOrWhiteSpace($command)) { return $false }
  $suffixPattern = switch ($Suffix) {
    $ServerRelative { 'apps[\\/]server[\\/]dist[\\/]index\.js' }
    $ViteRelative { 'node_modules[\\/]vite[\\/]bin[\\/]vite\.js' }
  }
  $pattern = '(?i)"(?<quoted>[^"]+' + $suffixPattern + ')"|(?<plain>(?:[a-z]:)?[^\s"]*' + $suffixPattern + ')'
  $match = [regex]::Match($command, $pattern)
  if (-not $match.Success) { return $false }
  $scriptArgument = if ($match.Groups['quoted'].Success) { $match.Groups['quoted'].Value } else { $match.Groups['plain'].Value }
  $scriptPath = [IO.Path]::GetFullPath((Join-Path $Root $scriptArgument))
  $expectedPath = [IO.Path]::GetFullPath((Join-Path $Root $Suffix))
  return $scriptPath -eq $expectedPath
}

function Clear-ProjectPort([string]$Protocol, [int]$Port, [string]$Suffix) {
  $owners = @(Get-PortOwner $Protocol $Port)
  foreach ($owner in $owners) {
    if (Test-ProjectNodeCommand $owner $Suffix) {
      Write-Host "回收本项目 $Protocol $Port 进程 PID=$owner"
      Stop-Process -Id $owner -Force -ErrorAction Stop
    }
  }
  Start-Sleep -Milliseconds 200
  $remaining = @(Get-PortOwner $Protocol $Port)
  if ($remaining.Count -gt 0) {
    $details = $remaining | ForEach-Object {
      $process = Get-CimInstance Win32_Process -Filter "ProcessId=$_" -ErrorAction SilentlyContinue
      "PID=$_ $($process.Name) $($process.CommandLine)"
    }
    throw "$Protocol 端口 $Port 被非本项目进程占用，未终止：$($details -join '; ')"
  }
}

function Wait-PortFree([string]$Protocol, [int]$Port, [int]$TimeoutSeconds = 10) {
  $deadline = [DateTime]::UtcNow.AddSeconds($TimeoutSeconds)
  do {
    if (@(Get-PortOwner $Protocol $Port).Count -eq 0) { return $true }
    Start-Sleep -Milliseconds 200
  } while ([DateTime]::UtcNow -lt $deadline)
  return $false
}

function Start-DemoProcess([string]$WorkingDirectory, [string[]]$Arguments, [string]$OutLog, [string]$ErrLog) {
  $quotedArguments = @($Arguments | ForEach-Object { if ($_ -match '\s') { "`"$_`"" } else { $_ } })
  $process = Start-Process -FilePath $NodePath -ArgumentList $quotedArguments -WorkingDirectory $WorkingDirectory `
    -WindowStyle Hidden -RedirectStandardOutput $OutLog -RedirectStandardError $ErrLog -PassThru
  $Children.Add($process)
  return $process
}

function Wait-ServerReady([Diagnostics.Process]$Server) {
  $deadline = [DateTime]::UtcNow.AddSeconds(20)
  do {
    if ($Server.HasExited) { throw "桥接服务提前退出，请查看 $ServerErrorLog" }
    $owners = @(Get-PortOwner 'UDP' 14550)
    $log = if (Test-Path $ServerLog) { Get-Content $ServerLog -Raw -Encoding UTF8 -ErrorAction SilentlyContinue } else { '' }
    if ($Server.Id -in $owners -and $log -match 'urban-wind' -and $log -match '0\.0\.0\.0:14550') { return }
    Start-Sleep -Milliseconds 200
  } while ([DateTime]::UtcNow -lt $deadline)
  throw "桥接服务 20s 内未就绪，请查看 $ServerLog 和 $ServerErrorLog"
}

function Wait-WebReady([Diagnostics.Process]$Web) {
  $deadline = [DateTime]::UtcNow.AddSeconds(20)
  do {
    if ($Web.HasExited) { throw "Vite preview 提前退出，请查看 $WebErrorLog" }
    try {
      $response = Invoke-WebRequest 'http://127.0.0.1:4173/' -UseBasicParsing -TimeoutSec 1
      if ($response.StatusCode -eq 200) { return }
    } catch {
      Start-Sleep -Milliseconds 200
    }
  } while ([DateTime]::UtcNow -lt $deadline)
  throw "Vite preview 20s 内未就绪，请查看 $WebLog 和 $WebErrorLog"
}

function Wait-ForExit([int]$AutoExitSeconds) {
  if ($ConsoleAvailable) { [Console]::TreatControlCAsInput = $true }
  if (-not $ConsoleAvailable -and $AutoExitSeconds -eq 0) {
    throw '当前没有交互控制台；自动化运行请指定 -AutoExitSeconds。'
  }
  $started = [DateTime]::UtcNow
  while ($true) {
    foreach ($child in $Children) {
      if ($child.HasExited) { throw "演示子进程 PID=$($child.Id) 提前退出。" }
    }
    $shouldExit = $false
    if ($ConsoleAvailable -and [Console]::KeyAvailable) {
      $key = [Console]::ReadKey($true)
      $shouldExit = $key.Key -eq [ConsoleKey]::Enter -or
        ($key.Key -eq [ConsoleKey]::C -and ($key.Modifiers -band [ConsoleModifiers]::Control) -ne 0)
    }
    if ($AutoExitSeconds -gt 0 -and ([DateTime]::UtcNow - $started).TotalSeconds -ge $AutoExitSeconds) {
      $shouldExit = $true
    }
    if ($shouldExit) { return }
    Start-Sleep -Milliseconds 200
  }
}

function Stop-DemoChildren {
  for ($index = $Children.Count - 1; $index -ge 0; $index--) {
    $child = $Children[$index]
    if (-not $child.HasExited) {
      Stop-Process -Id $child.Id -Force -ErrorAction SilentlyContinue
      try { Wait-Process -Id $child.Id -Timeout 5 -ErrorAction Stop } catch { }
    }
  }
}

Push-Location $Root
try {
  New-Item -ItemType Directory -Force -Path $Artifacts | Out-Null
  Write-Host '[1/5] 构建 TypeScript 与 Web 生产包'
  & pnpm build
  if ($LASTEXITCODE -ne 0) { throw 'TypeScript 构建失败。' }
  & pnpm build:web
  if ($LASTEXITCODE -ne 0) { throw 'Web 生产构建失败。' }

  Write-Host '[2/5] 检查端口，仅回收本项目进程'
  Clear-ProjectPort 'UDP' 14550 $ServerRelative
  Clear-ProjectPort 'TCP' 4173 $ViteRelative

  Write-Host '[3/5] 启动 Mode B 桥接（urban-wind）与 Vite preview'
  $server = Start-DemoProcess $Root @($ServerScript, '--mode', 'b', '--port', '14550', '--level', 'mission/levels/urban-wind.json') $ServerLog $ServerErrorLog
  $web = Start-DemoProcess $WebRoot @($ViteScript, 'preview', '--host', '127.0.0.1', '--port', '4173', '--strictPort') $WebLog $WebErrorLog

  Write-Host '[4/5] 等待服务就绪'
  Wait-ServerReady $server
  Wait-WebReady $web
  $url = 'http://127.0.0.1:4173/'
  Write-Host "演示 URL：$url"
  Write-Host "桥接：UDP 14550，Mode B，关卡 urban-wind，PID=$($server.Id)"
  Write-Host "Web PID=$($web.Id)；服务日志：$ServerLog"
  Write-Host "服务错误日志：$ServerErrorLog"
  if (-not $NoBrowser) { Start-Process $url | Out-Null }
  Write-Host '按 Enter 或 Ctrl+C 退出；脚本会自动清理全部子进程。'

  Write-Host '[5/5] 演示运行中'
  Wait-ForExit $AutoExitSeconds
} finally {
  if ($ConsoleAvailable) { [Console]::TreatControlCAsInput = $OldTreatControlC }
  Stop-DemoChildren
  if (-not (Wait-PortFree 'UDP' 14550)) {
    Write-Warning '清理后 UDP 14550 仍被占用；未终止未知进程。'
    $CleanupFailed = $true
  }
  $udpLines = @(netstat -ano -p UDP | Where-Object {
    $_ -match '^\s*UDP\s' -and ($_ -split '\s+')[1] -match ':14550$'
  })
  if ($udpLines.Count -eq 0) { Write-Host 'NETSTAT_14550_RELEASED' }
  else { Write-Warning ($udpLines -join "`n"); $CleanupFailed = $true }
  Pop-Location
}
if ($CleanupFailed) { exit 1 }
