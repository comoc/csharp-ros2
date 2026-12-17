# Port of swift-ros2-rosidl Scripts/fetch-idl.sh.
# Downloads the upstream IDL pinned in idl.lock into .idl/<name>-<distribution>/.
# Each idl.lock line is "<name> <url> <distribution> <commit>"; '#' starts a comment.
# Every commit is fetched by its SHA (shallow) and verified, so the cache holds exactly the
# pinned trees. A directory already at its pinned commit is kept, so reruns are cheap.
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$lock = if ($env:IDL_LOCK) { $env:IDL_LOCK } else { Join-Path $root 'idl.lock' }
$cache = if ($env:IDL_CACHE) { $env:IDL_CACHE } else { Join-Path $root '.idl' }
New-Item -ItemType Directory -Force $cache | Out-Null

function Invoke-Git {
    & git @args
    if ($LASTEXITCODE -ne 0) { throw "git $($args -join ' ') failed ($LASTEXITCODE)" }
}

foreach ($line in Get-Content $lock) {
    $trimmed = $line.Trim()
    if ($trimmed -eq '' -or $trimmed.StartsWith('#')) { continue }
    $name, $url, $distro, $commit = $trimmed -split '\s+'
    if ($commit -notmatch '^[0-9a-f]{40}$') { throw "fetch-idl: $name ${distro}: '$commit' is not a full commit SHA" }
    $dir = Join-Path $cache "$name-$distro"
    $stamp = Join-Path $dir '.commit'
    if ((Test-Path $stamp) -and ((Get-Content $stamp -Raw).Trim() -eq $commit)) { continue }
    $tmp = "$dir.tmp"
    foreach ($d in @($dir, $tmp)) { if (Test-Path $d) { Remove-Item -Recurse -Force $d } }
    Invoke-Git init -q $tmp
    Invoke-Git -C $tmp fetch -q --depth 1 $url $commit
    $got = (& git -C $tmp rev-parse FETCH_HEAD).Trim()
    if ($got -ne $commit) { throw "fetch-idl: $name ${distro}: fetched $got, expected $commit" }
    # Keep LF line endings as upstream has them.
    Invoke-Git -C $tmp -c core.autocrlf=false checkout -q FETCH_HEAD
    Remove-Item -Recurse -Force (Join-Path $tmp '.git')
    Set-Content -NoNewline -Path (Join-Path $tmp '.commit') -Value "$commit`n"
    Move-Item $tmp $dir
    Write-Host "fetch-idl: $name $distro $commit"
}
