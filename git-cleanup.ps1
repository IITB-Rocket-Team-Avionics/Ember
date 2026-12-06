<#
.SYNOPSIS
  Untrack files that .gitignore now ignores, so they stop being uploaded.

.DESCRIPTION
  Runs from the repo root. Files are removed from git's index only:
  your local copies on disk are NOT deleted.
  Review with `git status`, then commit when happy.

.PARAMETER DryRun
  List what would be untracked without changing anything.

.EXAMPLE
  ./git-cleanup.ps1 -DryRun
  ./git-cleanup.ps1
#>
param([switch]$DryRun)

$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $PSScriptRoot

# Tracked files that match .gitignore
$files = @(git ls-files -ci --exclude-standard)
if ($files.Count -eq 0) {
    Write-Host 'Nothing to clean: no tracked file matches .gitignore.' -ForegroundColor Green
    return
}

Write-Host "$($files.Count) tracked file(s) match .gitignore:" -ForegroundColor Yellow
$files | ForEach-Object { "  $_" }

if ($DryRun) {
    Write-Host "`nDry run: nothing changed. Run without -DryRun to untrack them." -ForegroundColor Cyan
    return
}

# Untrack in batches (keeps command lines short on Windows)
for ($i = 0; $i -lt $files.Count; $i += 100) {
    $batch = $files[$i..([Math]::Min($i + 99, $files.Count - 1))]
    git rm --cached --quiet --ignore-unmatch -- $batch
}

Write-Host "`nUntracked $($files.Count) file(s). Local copies are kept." -ForegroundColor Green
Write-Host 'Next: review with "git status", then:'
Write-Host '  git add -A'
Write-Host '  git commit -m "Clean up ignored files"'
Write-Host '  git push'
