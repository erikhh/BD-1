# Download only the upstream policy pinned by BarnabyRuntime/policy.py.
[CmdletBinding()]
param()
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$rev = 'b23317a485b3cec7d8417f352478778b3475173c'
$name = 'BEST_WALK_ONNX_2.onnx'
$sha = '3c606f9381a1710cc8fecdb7442787dcbfce3ee9bc02a6f1224774ab2b3a1067'
$target = Join-Path $root "simulation/$name"
if (Test-Path -LiteralPath $target) {
    if ((Get-FileHash -LiteralPath $target -Algorithm SHA256).Hash -ne $sha) {
        throw "Unexpected policy at $target. Preserving the existing file."
    }
} else {
    $url = "https://raw.githubusercontent.com/apirrone/Open_Duck_Mini/$rev/$name"
    Add-Type -AssemblyName System.Net.Http
    $client = [System.Net.Http.HttpClient]::new()
    $hasher = [System.Security.Cryptography.SHA256]::Create()
    try {
        $bytes = $client.GetByteArrayAsync($url).GetAwaiter().GetResult()
        $digest = [BitConverter]::ToString($hasher.ComputeHash($bytes)).Replace('-', '')
        if ($digest -ne $sha) { throw 'Unexpected policy hash. No file written.' }
        $stream = [IO.File]::Open($target, [IO.FileMode]::CreateNew)
        try { $stream.Write($bytes, 0, $bytes.Length) } finally { $stream.Dispose() }
    } finally {
        $hasher.Dispose()
        $client.Dispose()
    }
}
Write-Output "Verified $target (SHA-256 $sha)"
