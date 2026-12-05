<#
.SYNOPSIS
Runs a program in the logged-in desktop session so its windows appear on screen, even when invoked from SSH.

.DESCRIPTION
Windows starts SSH commands in session 0, whose desktop is never displayed. This script registers a one-off
interactive scheduled task for the current user, which Windows starts in that user's desktop session, then
streams the program's stdout and stderr back and exits with the program's exit code. The desktop user must be
the same account and must be logged on (a locked screen is fine).

Usage: run_on_desktop.ps1 [options] <program> [program arguments...]

Options must precede the program; every token after it is passed to the program unchanged.
  -TimeoutSeconds N     Kill the program tree after N seconds (default: wait until it exits).
  -WorkingDirectory D   Start the program in D (default: the program's directory).
  -LogPath P            Keep stdout at P and stderr at P.stderr (default: temporary files, deleted afterwards).
  -NoWait               Return once the program has started and leave it running on the desktop.

.EXAMPLE
powershell -File scripts\run_on_desktop.ps1 -TimeoutSeconds 60 windows_build\applications\robot_simulator\Release\Editor.exe

.EXAMPLE
powershell -File scripts\run_on_desktop.ps1 windows_build\Vernon\render\tests\Release\RenderUnitTests.exe --gtest_filter=CubeMap*
#>

$ErrorActionPreference = 'Stop'

# Options are parsed by hand: a param() block would bind program flags such as `-n` to script options by prefix.
$WorkingDirectory = $null
$LogPath = $null
$TimeoutSeconds = 0
$NoWait = $false
$index = 0
while ($index -lt $args.Count -and "$($args[$index])".StartsWith('-')) {
    $option = "$($args[$index])"
    $needsValue = $option -in '-TimeoutSeconds', '-WorkingDirectory', '-LogPath'
    if ($needsValue -and $index + 1 -ge $args.Count) { throw "$option requires a value." }
    switch ($option) {
        '-TimeoutSeconds' { $TimeoutSeconds = [int]$args[$index + 1] }
        '-WorkingDirectory' { $WorkingDirectory = "$($args[$index + 1])" }
        '-LogPath' { $LogPath = "$($args[$index + 1])" }
        '-NoWait' { $NoWait = $true }
        default { throw "Unknown option $option; options must precede the program path." }
    }
    $index += if ($needsValue) { 2 } else { 1 }
}
if ($index -ge $args.Count) {
    throw 'Usage: run_on_desktop.ps1 [-TimeoutSeconds N] [-WorkingDirectory D] [-LogPath P] [-NoWait] <program> [args...]'
}
$FilePath = "$($args[$index])"
$ArgumentList = @($args | Select-Object -Skip ($index + 1) | ForEach-Object { "$_" })

if (Test-Path -LiteralPath $FilePath -PathType Leaf) {
    $FilePath = (Resolve-Path -LiteralPath $FilePath).Path
} else {
    $command = Get-Command -Name $FilePath -CommandType Application -ErrorAction SilentlyContinue | Select-Object -First 1
    if (-not $command) { throw "Program not found: $FilePath" }
    $FilePath = $command.Source
}
if (-not $WorkingDirectory) {
    $WorkingDirectory = Split-Path -Parent $FilePath
}
$WorkingDirectory = (Resolve-Path -LiteralPath $WorkingDirectory).Path
if (-not (Get-Process -Name explorer -ErrorAction SilentlyContinue | Where-Object SessionId -ne 0)) {
    throw 'No interactive desktop session is logged on; log on at the console first.'
}

$runId = [guid]::NewGuid().ToString('N')
$runDirectory = Join-Path $env:TEMP "vernon-desktop-$runId"
New-Item -ItemType Directory -Path $runDirectory | Out-Null
$stdout = if ($LogPath) { [IO.Path]::GetFullPath($LogPath) } else { Join-Path $runDirectory 'stdout.log' }
$stderr = "$stdout.stderr"
$spec = [ordered]@{
    file             = $FilePath
    arguments        = @($ArgumentList)
    workingDirectory = $WorkingDirectory
    stdout           = $stdout
    stderr           = $stderr
    pidFile          = Join-Path $runDirectory 'pid'
    exitFile         = Join-Path $runDirectory 'exit'
    # Written by the caller only once it stops polling under -NoWait; the wrapper then owns the run directory.
    detachedFile     = Join-Path $runDirectory 'detached'
    runDirectory     = $runDirectory
}
$specPath = Join-Path $runDirectory 'spec.json'
$spec | ConvertTo-Json | Set-Content -LiteralPath $specPath -Encoding UTF8

# The wrapper runs inside the desktop session. The exit file is written only after the program exits, and the
# handle is read before waiting because Process.ExitCode is otherwise lost for processes started by Start-Process.
$wrapper = Join-Path $runDirectory 'wrapper.ps1'
@'
param([string]$SpecPath)
$spec = Get-Content -Raw -LiteralPath $SpecPath | ConvertFrom-Json
# The caller polls for these files, so each appears by rename only once its contents are complete.
function Publish([string]$path, $value) {
    Set-Content -LiteralPath "$path.tmp" -Value $value
    Move-Item -LiteralPath "$path.tmp" -Destination $path -Force
}
function Quote([string]$value) {
    if ($value -and $value -notmatch '[\s"]') { return $value }
    $escaped = [regex]::Replace($value, '(\\*)"', '$1$1\"')
    return '"' + [regex]::Replace($escaped, '(\\+)$', '$1$1') + '"'
}
$start = @{
    FilePath               = $spec.file
    WorkingDirectory       = $spec.workingDirectory
    RedirectStandardOutput = $spec.stdout
    RedirectStandardError  = $spec.stderr
    PassThru               = $true
}
$arguments = @($spec.arguments | ForEach-Object { Quote $_ })
if ($arguments.Count) { $start.ArgumentList = $arguments -join ' ' }
try {
    $process = Start-Process @start
} catch {
    Set-Content -LiteralPath $spec.stderr -Value $_.Exception.Message
    Publish $spec.exitFile -1
    exit 1
}
$null = $process.Handle
Publish $spec.pidFile $process.Id
$process.WaitForExit()
Publish $spec.exitFile $process.ExitCode
if (Test-Path -LiteralPath $spec.detachedFile) {
    Remove-Item -LiteralPath $spec.runDirectory -Recurse -Force -ErrorAction SilentlyContinue
}
'@ | Set-Content -LiteralPath $wrapper -Encoding UTF8

function Read-Appended([string]$path, [ref]$offset) {
    if (-not (Test-Path -LiteralPath $path)) { return '' }
    $stream = [IO.File]::Open($path, 'Open', 'Read', 'ReadWrite')
    try {
        if ($stream.Length -le $offset.Value) { return '' }
        $null = $stream.Seek($offset.Value, 'Begin')
        $buffer = New-Object byte[] ($stream.Length - $offset.Value)
        $read = $stream.Read($buffer, 0, $buffer.Length)
        $offset.Value += $read
        return [Text.Encoding]::UTF8.GetString($buffer, 0, $read)
    } finally {
        $stream.Dispose()
    }
}

$taskPath = '\Vernon\'
$taskName = "RunOnDesktop-$runId"
$user = [Security.Principal.WindowsIdentity]::GetCurrent().Name
$action = New-ScheduledTaskAction -Execute 'powershell.exe' `
    -Argument "-NoProfile -NonInteractive -ExecutionPolicy Bypass -WindowStyle Hidden -File `"$wrapper`" `"$specPath`""
$principal = New-ScheduledTaskPrincipal -UserId $user -LogonType Interactive -RunLevel Limited
$settings = New-ScheduledTaskSettingsSet -AllowStartIfOnBatteries -DontStopIfGoingOnBatteries `
    -ExecutionTimeLimit ([TimeSpan]::Zero) -MultipleInstances Parallel

$processId = $null
$exitCode = $null
$stdoutOffset = 0L
$stderrOffset = 0L
try {
    Register-ScheduledTask -TaskPath $taskPath -TaskName $taskName -Action $action -Principal $principal `
        -Settings $settings | Out-Null
    Start-ScheduledTask -TaskPath $taskPath -TaskName $taskName

    $startDeadline = (Get-Date).AddSeconds(30)
    while (-not $processId -and -not (Test-Path -LiteralPath $spec.exitFile)) {
        if ((Get-Date) -gt $startDeadline) {
            $result = (Get-ScheduledTaskInfo -TaskPath $taskPath -TaskName $taskName).LastTaskResult
            throw "The desktop task did not start the program within 30 seconds (task result $result)."
        }
        Start-Sleep -Milliseconds 200
        if (Test-Path -LiteralPath $spec.pidFile) {
            $processId = [int](Get-Content -LiteralPath $spec.pidFile -Raw)
        }
    }
    if ($processId) {
        Write-Host "Started $FilePath on the desktop as process $processId."
    }
    if ($NoWait -and $processId) {
        Set-Content -LiteralPath $spec.detachedFile -Value ''
        return
    }

    $deadline = if ($TimeoutSeconds -gt 0) { (Get-Date).AddSeconds($TimeoutSeconds) } else { [datetime]::MaxValue }
    while ($null -eq $exitCode) {
        $text = Read-Appended $stdout ([ref]$stdoutOffset)
        if ($text) { [Console]::Out.Write($text) }
        $text = Read-Appended $stderr ([ref]$stderrOffset)
        if ($text) { [Console]::Error.Write($text) }
        if (Test-Path -LiteralPath $spec.exitFile) {
            $exitCode = [int](Get-Content -LiteralPath $spec.exitFile -Raw)
            break
        }
        if ((Get-Date) -gt $deadline) {
            Write-Warning "Timed out after $TimeoutSeconds seconds; killing process $processId."
            $exitCode = 124
            break
        }
        Start-Sleep -Milliseconds 200
    }
    $text = Read-Appended $stdout ([ref]$stdoutOffset)
    if ($text) { [Console]::Out.Write($text) }
    $text = Read-Appended $stderr ([ref]$stderrOffset)
    if ($text) { [Console]::Error.Write($text) }
} finally {
    # Runs on timeout and on Ctrl+C as well: the program tree must not outlive this script unless -NoWait asked.
    $keepRunning = $NoWait -and $processId -and $null -eq $exitCode
    if (-not $keepRunning) {
        if ($processId -and -not (Test-Path -LiteralPath $spec.exitFile)) {
            & taskkill.exe /T /F /PID $processId 2>&1 | Out-Null
        }
        # Unregistering leaves a running task's wrapper alive, which could still start the program.
        Stop-ScheduledTask -TaskPath $taskPath -TaskName $taskName -ErrorAction SilentlyContinue
    }
    Unregister-ScheduledTask -TaskPath $taskPath -TaskName $taskName -Confirm:$false -ErrorAction SilentlyContinue
    if (-not $keepRunning) {
        Remove-Item -LiteralPath $runDirectory -Recurse -Force -ErrorAction SilentlyContinue
    }
}
if ($null -ne $exitCode) {
    exit $exitCode
}
