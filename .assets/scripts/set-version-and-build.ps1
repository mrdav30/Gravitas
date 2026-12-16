# Build the four release ZIPs without touching the caller's development outputs.
param([string]$OutputDirectory = 'artifacts/releases')

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

function Assert-ReleaseOutput {
    param($Directory, $Framework, $Version, [xml]$Project, [bool]$Lean)

    $dll = Get-Item -LiteralPath (Join-Path $Directory 'Gravitas.dll')
    $assembly = [Reflection.AssemblyName]::GetAssemblyName($dll.FullName)
    if ($assembly.Name -ne 'Gravitas' -or $assembly.Version.ToString() -ne $Version.AssemblySemVer -or
        $dll.VersionInfo.FileVersion -ne $Version.AssemblySemFileVer -or
        !(Test-Path -LiteralPath (Join-Path $Directory 'Gravitas.xml') -PathType Leaf)) {
        throw "Unexpected assembly metadata or missing XML documentation in $Directory."
    }

    $deps = Get-Content -LiteralPath (Join-Path $Directory 'Gravitas.deps.json') -Raw | ConvertFrom-Json
    $target = if ($Framework -eq 'netstandard2.1') { '.NETStandard,Version=v2.1' } else { '.NETCoreApp,Version=v10.0' }
    if ($deps.runtimeTarget.name.TrimEnd('/') -ne $target) {
        throw "Expected $Framework output in $Directory."
    }
    $libraries = $deps.libraries.PSObject.Properties.Name
    if ($libraries -notcontains "Gravitas/$($Version.MajorMinorPatch)" -or $libraries -match 'local-lsf') {
        throw "Expected Gravitas $($Version.MajorMinorPatch) and published dependencies in $Directory."
    }

    # Ignore the compile/runtime-excluded references used only with sibling sources.
    $suffix = if ($Lean) { '.Lean' } else { '' }
    foreach ($name in 'FixedMathSharp', 'FixedMathSharp.Chronicler', 'SwiftCollections', 'SwiftCollections.FixedMathSharp', 'GridForge', 'Chronicler.Core') {
        $id = "$name$suffix"
        $pin = $Project.SelectSingleNode("//PackageReference[@Include='$id' and not(@ExcludeAssets)]").GetAttribute('Version')
        if ($libraries -notcontains "$id/$pin" -or $deps.libraries."$id/$pin".type -ne 'package') {
            throw "Expected published $id $pin in $Directory."
        }
    }

    if ([bool]($libraries -like 'Chronicler.MemoryPackShim/*') -ne $Lean -or
        [bool]($libraries -like 'MemoryPack.Core/*') -eq $Lean) {
        throw "Unexpected MemoryPack dependencies in $Directory."
    }
}

# The SDK respects inherited output paths even with --artifacts-path.
$pathProperties = 'OutDir', 'OutputPath', 'BaseOutputPath', 'IntermediateOutputPath',
    'BaseIntermediateOutputPath', 'MSBuildProjectExtensionsPath', 'DocumentationFile'
$inheritedPaths = @(Get-ChildItem Env: | Where-Object { $_.Name -in $pathProperties })
Push-Location -LiteralPath (Join-Path $PSScriptRoot '../..')
try {
    foreach ($item in $inheritedPaths) {
        [Environment]::SetEnvironmentVariable($item.Name, $null, 'Process')
    }
    $json = dotnet-gitversion -output json -nofetch
    if ($LASTEXITCODE -ne 0) { throw 'GitVersion failed.' }
    $version = $json | ConvertFrom-Json
    if ($version.MajorMinorPatch -notmatch '^\d+\.\d+\.\d+$' -or !$version.AssemblySemVer -or
        !$version.AssemblySemFileVer -or !$version.InformationalVersion) {
        throw 'GitVersion returned incomplete release metadata.'
    }

    [xml]$project = Get-Content -LiteralPath 'src/Gravitas/Gravitas.csproj' -Raw
    $buildArgs = @(
        '-p:UseLocalLsfStack=false'
        '-p:DisableTransitiveProjectReferences=false'
        # ZIP builds must not write NuGet packages to an inherited PackageOutputPath.
        '-p:GeneratePackageOnBuild=false'
        '-m:1'
        '-p:BuildInParallel=false'
        "-p:GitVersion_FullSemVer=$($version.MajorMinorPatch)"
        "-p:GitVersion_AssemblySemVer=$($version.AssemblySemVer)"
        "-p:GitVersion_AssemblySemFileVer=$($version.AssemblySemFileVer)"
        "-p:GitVersion_InformationalVersion=$($version.InformationalVersion)"
    )

    $artifacts = New-Item -ItemType Directory -Path 'artifacts' -Force
    $stage = New-Item -ItemType Directory -Path (Join-Path $artifacts.FullName ".release-$([guid]::NewGuid())")
    try {
        foreach ($config in 'Release', 'ReleaseLean') {
            $lean = $config -eq 'ReleaseLean'
            $build = Join-Path $stage.FullName $config
            dotnet build Gravitas.slnx -c $config --artifacts-path $build "-p:DisableMemoryPack=$lean" @buildArgs
            if ($LASTEXITCODE -ne 0) { throw "$config build failed." }

            $label = $config.ToLowerInvariant()
            foreach ($framework in 'netstandard2.1', 'net10.0') {
                $directory = Join-Path $build "bin/Gravitas/${label}_$framework"
                Assert-ReleaseOutput $directory $framework $version $project $lean
                $name = "Gravitas-v$($version.MajorMinorPatch)-$framework-$label.zip"
                [IO.Compression.ZipFile]::CreateFromDirectory($directory, (Join-Path $stage.FullName $name))
            }
        }

        # Preserve previous archives if either build, validation or compression fails.
        $archives = @(Get-ChildItem -LiteralPath $stage.FullName -File -Filter '*.zip')
        if ($archives.Count -ne 4) { throw "Expected four archives, found $($archives.Count)." }
        $output = New-Item -ItemType Directory -Path $OutputDirectory -Force
        Copy-Item -LiteralPath $archives.FullName -Destination $output.FullName -Force
        Write-Host "Created four archives for v$($version.MajorMinorPatch) in $($output.FullName)"
    } finally {
        if ($stage.Parent.FullName -eq $artifacts.FullName -and $stage.Name.StartsWith('.release-')) {
            Remove-Item -LiteralPath $stage.FullName -Recurse -Force
        }
    }
} finally {
    Pop-Location
    foreach ($item in $inheritedPaths) {
        [Environment]::SetEnvironmentVariable($item.Name, $item.Value, 'Process')
    }
}
