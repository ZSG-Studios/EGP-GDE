#Requires -Version 7.2
[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$UpstreamPath,
    [Parameter(Mandatory)][string]$OutputDirectory,
    [string]$PackageCache = (Join-Path $env:USERPROFILE '.nuget/packages')
)

$ErrorActionPreference = 'Stop'
$pin = '81d047aaa7c379983564cec9d07d435b54fb282b'
$sdk = '11.0.100'
$referencePack = '11.0.0'
$patch = Join-Path $PSScriptRoot 'liteentity-reset.patch'

function Assert-Hash([string]$Path, [string]$Expected) {
    if ((Get-FileHash -LiteralPath $Path -Algorithm SHA256).Hash -ne $Expected) {
        throw "Unexpected SHA-256 for $Path"
    }
}

function Invoke-Checked([string]$Command, [string[]]$Arguments) {
    & $Command @Arguments | Out-Host
    if ($LASTEXITCODE -ne 0) { throw "$Command exited $LASTEXITCODE" }
}

Assert-Hash $patch '9789D8635AAAC535A7441F6B74C6D9705128BD9616828A7935D2FC0AE113DE8A'
$vendor = (Resolve-Path -LiteralPath $UpstreamPath).Path
$safeVendor = $vendor.Replace('\', '/')
$head = & git -c "safe.directory=$safeVendor" -C $vendor rev-parse HEAD
if ($LASTEXITCODE -ne 0 -or $head -ne $pin) { throw "Expected LiteEntitySystem source at $pin" }

$out = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutputDirectory)
if (Test-Path -LiteralPath $out) { throw "Choose a fresh output directory at $out" }
for ($parent = [IO.DirectoryInfo]::new($out).Parent; $parent; $parent = $parent.Parent) {
    if ($parent.Exists -and ($parent.Attributes -band [IO.FileAttributes]::ReparsePoint)) {
        throw "Output cannot pass through a linked directory at $parent"
    }
}
New-Item -ItemType Directory -Path $out | Out-Null

$archive = Join-Path $out 'source.zip'
$source = Join-Path $out 'source'
Invoke-Checked git @('-c', "safe.directory=$safeVendor", '-C', $vendor,
    'archive', '--format=zip', "--output=$archive", $pin, 'LiteEntitySystem')
Expand-Archive -LiteralPath $archive -DestinationPath $source
$projectRoot = Join-Path $source 'LiteEntitySystem'
$client = Join-Path $projectRoot 'ClientEntityManager.cs'
$server = Join-Path $projectRoot 'ServerEntityManager.cs'
Assert-Hash $client '8946EDF17F36421D454166F3DE1BBB7B01EA4A7742DD1E701CFB93BA21586A27'
Assert-Hash $server 'F2FC5FEED13063A91153853A83FD4314066ED19666BB50A03DEE44649137B211'
Assert-Hash (Join-Path $projectRoot 'ILPart/RefMagic.dll') 'DE14443A1F40C35BE1B738658818C985970F9C1C0E749FC82FEADE2458AF971F'
Invoke-Checked git @('-C', $source, '-c', 'core.autocrlf=false', 'apply', '--check', $patch)
Invoke-Checked git @('-C', $source, '-c', 'core.autocrlf=false', 'apply', $patch)
Assert-Hash $client '89D1F06DD3E2ADB5BDC951864FC66B2400BA5C09379A26B7DA2F7EACDB406719'
Assert-Hash $server 'C2EBB51AE77C81D1BE01578BE3F2E84058774DD4F842E15D19CC6AC802B23F92'

$feed = (New-Item -ItemType Directory -Path "$out/feed").FullName
$inputs = [ordered]@{
    'k4os.compression.lz4/1.3.8/k4os.compression.lz4.1.3.8.nupkg' = '3A64F72703B8AA99190CBED7AA216A642CB1C928FAE2CF6DFA65DC3754FE2320'
    'litenetlib/2.0.1/litenetlib.2.0.1.nupkg' = '62E4EDCE362A6F1A7D37AB5F55C9DB4FD627868EF34FACE831E207280246A8B5'
}
foreach ($name in $inputs.Keys) {
    $archivePath = Join-Path $PackageCache $name
    Assert-Hash $archivePath $inputs[$name]
    Copy-Item -LiteralPath $archivePath -Destination $feed
}

$config = Join-Path $out 'NuGet.Config'
'<configuration><packageSources><clear/><add key="offline" value="feed"/></packageSources></configuration>' |
    Set-Content -LiteralPath $config -Encoding utf8
@{ sdk = @{ version = $sdk; rollForward = 'disable' } } | ConvertTo-Json -Compress |
    Set-Content -LiteralPath "$out/global.json" -Encoding utf8
$project = Join-Path $projectRoot 'LiteEntitySystem.csproj'
$properties = @('-p:TargetFrameworks=net11.0', "-p:RuntimeFrameworkVersion=$referencePack",
    '-p:TargetLatestRuntimePatch=true', '-p:GeneratePackageOnBuild=false', '-p:NuGetAudit=false',
    '-p:ImportDirectoryBuildProps=false', '-p:ImportDirectoryBuildTargets=false',
    '-p:ImportDirectoryPackagesProps=false', '-p:Deterministic=true', "-p:PathMap=$source=/_/LiteEntitySystem")

Push-Location -LiteralPath $out
try {
    $actualSdk = & dotnet --version
    if ($LASTEXITCODE -ne 0 -or $actualSdk -cne $sdk) { throw "Expected the qualified .NET SDK $sdk." }
    $dotnetRoot = Split-Path -Parent (Get-Command dotnet -CommandType Application | Select-Object -First 1).Source
    $referenceAssembly = Join-Path $dotnetRoot "packs/Microsoft.NETCore.App.Ref/$referencePack/ref/net11.0/System.Runtime.dll"
    if (!(Test-Path -LiteralPath $referenceAssembly -PathType Leaf)) { throw "Missing SDK11 reference pack $referencePack." }
    $env:DOTNET_CLI_TELEMETRY_OPTOUT = '1'
    $env:DOTNET_CLI_WORKLOAD_UPDATE_NOTIFY_DISABLE = 'true'
    Invoke-Checked dotnet (@('restore', $project, '--configfile', $config,
        '--packages', "$out/packages", '--disable-build-servers') + $properties)
    Invoke-Checked dotnet (@('build', $project, '--configuration', 'Release',
        '--no-restore', '--disable-build-servers') + $properties)
} finally {
    Pop-Location
}

$dll = Join-Path $projectRoot 'bin/Release/net11.0/LiteEntitySystem.dll'
$identity = [Reflection.AssemblyName]::GetAssemblyName($dll).FullName
if ($identity -ne 'LiteEntitySystem, Version=1.3.0.0, Culture=neutral, PublicKeyToken=null') {
    throw "Unexpected assembly identity $identity"
}
$overlay = (New-Item -ItemType Directory -Path "$out/overlay/addons/gde_litenet/managed").FullName
$replacement = Join-Path $overlay 'LiteEntitySystem.dll'
Copy-Item -LiteralPath $dll -Destination $replacement
[ordered]@{
    pin = $pin
    sdk = $sdk
    framework = 'net11.0'
    referenceAssemblySha256 = (Get-FileHash -LiteralPath $referenceAssembly -Algorithm SHA256).Hash
    assembly = $identity
    sha256 = (Get-FileHash -LiteralPath $replacement).Hash
    overlay = 'addons/gde_litenet/managed/LiteEntitySystem.dll'
} | ConvertTo-Json | Set-Content -LiteralPath "$out/receipt.json" -Encoding utf8
Write-Output $replacement
