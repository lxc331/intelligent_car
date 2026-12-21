[CmdletBinding()]
param(
    [string]$JavaHome = $env:JAVA_HOME,
    [switch]$SkipTests
)

$ErrorActionPreference = 'Stop'
$projectRoot = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path

if ([string]::IsNullOrWhiteSpace($JavaHome)) {
    $candidate = 'C:\Users\AAA\AndroidToolchain\jdk-17.0.21.1+2'
    if (Test-Path -LiteralPath (Join-Path $candidate 'bin\java.exe')) { $JavaHome = $candidate }
}
if ([string]::IsNullOrWhiteSpace($JavaHome) -or -not (Test-Path -LiteralPath (Join-Path $JavaHome 'bin\java.exe'))) {
    throw 'JDK 17 not found. Set JAVA_HOME or pass -JavaHome with the JDK 17 directory.'
}

$oldJavaHome = $env:JAVA_HOME
$oldPath = $env:Path
$oldJavaOptions = $env:JAVA_TOOL_OPTIONS
$mappedDrive = $null

try {
    $env:JAVA_HOME = $JavaHome
    $env:Path = "$JavaHome\bin;$oldPath"
    $env:JAVA_TOOL_OPTIONS = '-Dfile.encoding=UTF-8'
    $gradleRoot = $projectRoot

    # Gradle's Windows test worker can garble non-ASCII classpath entries in its argfile.
    # A temporary ASCII drive mapping keeps source, APK and test outputs at their real paths.
    if ($projectRoot -match '[^\x00-\x7F]') {
        $letter = @('R','S','T','U','V','W','X','Y','Z') |
            Where-Object { -not (Test-Path -LiteralPath "${_}:\") } |
            Select-Object -First 1
        if (-not $letter) { throw 'No free drive letter is available for the ASCII build mapping.' }
        & subst.exe "${letter}:" "$projectRoot"
        if ($LASTEXITCODE -ne 0) { throw 'Could not create a temporary ASCII drive mapping.' }
        $mappedDrive = "${letter}:"
        $gradleRoot = "${letter}:\"
        Write-Host "Non-ASCII project path detected; using temporary mapping $mappedDrive -> $projectRoot"
    }

    Push-Location -LiteralPath $gradleRoot
    try {
        $tasks = @(':app:testDebugUnitTest', ':app:assembleDebug')
        if ($SkipTests) { $tasks = @(':app:assembleDebug') }
        & "$gradleRoot\gradlew.bat" -p $gradleRoot --no-daemon --no-configuration-cache --console=plain @tasks
        if ($LASTEXITCODE -ne 0) { throw "Gradle build failed with exit code $LASTEXITCODE." }
    } finally {
        Pop-Location
    }

    $apk = Join-Path $projectRoot 'app\build\outputs\apk\debug\app-debug.apk'
    if (-not (Test-Path -LiteralPath $apk)) { throw 'Gradle reported success but app-debug.apk is missing.' }
    $hash = (Get-FileHash -LiteralPath $apk -Algorithm SHA256).Hash.ToLowerInvariant()
    Write-Host ''
    Write-Host "APK: $apk"
    Write-Host "SHA-256: $hash"
} finally {
    $env:JAVA_HOME = $oldJavaHome
    $env:Path = $oldPath
    $env:JAVA_TOOL_OPTIONS = $oldJavaOptions
    if ($mappedDrive) { & subst.exe $mappedDrive /D | Out-Null }
}
