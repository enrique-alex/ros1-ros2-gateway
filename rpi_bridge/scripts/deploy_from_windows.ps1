<#
.SYNOPSIS
    Déploie rpi_bridge/ (et .env.example) depuis Windows vers la Raspberry Pi 4 via OpenSSH.
.DESCRIPTION
    Conçu pour Windows sans dépendre de rsync (absent nativement sur ce poste) :
    - Valide les paramètres SSH contre toute injection de commande.
    - Vérifie que les scripts *.sh ont bien des fins de ligne LF (pas CRLF).
    - Exclut les secrets (.env) par défaut sauf option explicite -IncludeEnv.
    - Transfère via tar.exe + ssh.exe (natifs Windows 11) et applique chmod +x sur la Pi.
.EXAMPLE
    .\rpi_bridge\scripts\deploy_from_windows.ps1 -RpiHost 192.168.10.2 -RpiUser ubuntu
#>
[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [ValidatePattern('^[A-Za-z0-9._:-]+$')]
    [string]$RpiHost,

    [Parameter(Mandatory = $false)]
    [ValidatePattern('^[A-Za-z0-9._-]+$')]
    [string]$RpiUser = "ubuntu",

    [Parameter(Mandatory = $false)]
    [ValidateRange(1, 65535)]
    [int]$SshPort = 22,

    [Parameter(Mandatory = $false)]
    [ValidatePattern('^(~\/)?[A-Za-z0-9._\/-]+$')]
    [string]$RemoteDir = "~/ros1-ros2-gateway",

    [switch]$IncludeEnv,
    [switch]$DryRun
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

# 1. Vérifier les binaires OpenSSH & tar natifs Windows
foreach ($cmd in @("ssh", "tar")) {
    if (-not (Get-Command $cmd -ErrorAction SilentlyContinue)) {
        throw "Commande requise introuvable dans le PATH : $cmd"
    }
}

$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
$RpiBridgeDir = Join-Path $RepoRoot "rpi_bridge"
if (-not (Test-Path $RpiBridgeDir)) {
    throw "Dossier rpi_bridge introuvable : $RpiBridgeDir"
}

# 2. Garde-fou CRLF sur les scripts Linux (.sh) et patchs (.patch)
$crlfFiles = @()
Get-ChildItem -Path $RpiBridgeDir -Recurse -File -Include "*.sh", "*.patch" | ForEach-Object {
    $raw = [System.IO.File]::ReadAllText($_.FullName)
    if ($raw.Contains("`r`n")) {
        $crlfFiles += $_.FullName
    }
}
if ($crlfFiles.Count -gt 0) {
    throw "Fins de ligne CRLF détectées dans des fichiers Linux (convertir en LF) :`n$($crlfFiles -join "`n")"
}

# 3. Liste des chemins relatifs à synchroniser (zéro secret par défaut)
$itemsToPack = @("rpi_bridge", ".env.example")
if ($IncludeEnv) {
    $envPath = Join-Path $RepoRoot ".env"
    if (-not (Test-Path $envPath)) {
        throw "-IncludeEnv demandé mais .env est introuvable à la racine ($envPath)."
    }
    $itemsToPack += ".env"
    Write-Warning "Transfert explicite de .env activé (fichier local non versionné)."
}

Write-Host "[deploy] Source      : $RepoRoot" -ForegroundColor Cyan
Write-Host "[deploy] Cible       : $RpiUser@${RpiHost}:$RemoteDir (port $SshPort)" -ForegroundColor Cyan
Write-Host "[deploy] Éléments    : $($itemsToPack -join ', ')" -ForegroundColor Cyan

if ($DryRun) {
    Write-Host "[deploy][DryRun] Vérifications OK. Aucun transfert effectué." -ForegroundColor Yellow
    exit 0
}

# 4. Créer l'arborescence cible puis streamer l'archive tar par SSH
# Note : --warning=no-unknown-keyword supprime les avertissements PAX de bsdtar Windows sur GNU tar Linux
$remoteCmd = "mkdir -p $RemoteDir && tar --warning=no-unknown-keyword -xzf - -C $RemoteDir && chmod +x $RemoteDir/rpi_bridge/scripts/*.sh $RemoteDir/rpi_bridge/docker/entrypoint.sh"

Push-Location $RepoRoot
try {
    $flatTarArgs = @("--exclude=*.log", "--exclude=__pycache__", "--exclude=*.pyc", "-czf", "-") + $itemsToPack

    $sshTarget = "$RpiUser@$RpiHost"
    & tar @flatTarArgs | & ssh -p $SshPort $sshTarget $remoteCmd
    if ($LASTEXITCODE -ne 0) {
        throw "Échec du déploiement SSH (code de sortie $LASTEXITCODE)."
    }
} finally {
    Pop-Location
}

Write-Host "[deploy] Synchronisation terminée avec succès." -ForegroundColor Green
Write-Host "[deploy] Prochaine étape conseillée :" -ForegroundColor Green
Write-Host "         ssh -p $SshPort $RpiUser@$RpiHost `"bash $RemoteDir/rpi_bridge/scripts/audit_rpi.sh`""
