# Opens a run's report.xlsx in Excel, calculates every formula again and compares with Python's numbers beside them. Needs Excel on Windows.
#   pwsh -File tools/excel_check.ps1 research\experiments\RUN [folder for pictures of the charts]
param([Parameter(Mandatory)][string]$Run, [string]$Pictures = "")
$f = (Resolve-Path (Join-Path $Run "report.xlsx")).Path
$x = New-Object -ComObject Excel.Application
try {
  $x.Visible = $false; $x.DisplayAlerts = $false
  $w = $x.Workbooks.Open($f, 0, $true)
  $x.CalculateFullRebuild()
  $s = $w.Worksheets.Item("Summary"); $n = 0; $worst = 0.0; $bad = 0; $formulas = 0; $errors = 0
  $last = $s.UsedRange.Rows.Count; $head = 1
  $V = $s.Range("A1:F$last").Value2; $H = $s.Range("A1:F$last").Formula                       # all at once: a call a cell is slow
  while ($V[$head, 1] -ne "Metric") { $head++ }
  for ($r = $head + 1; $r -le $last -and $V[$r, 1]; $r++) {
    if (-not "$($H[$r, 3])".StartsWith("=")) { continue }
    $a = $V[$r, 3]; $b = $V[$r, 6]; $n++
    if ($a -isnot [double] -or $b -isnot [double]) { $bad++; Write-Output "row ${r}: not a number"; continue }
    $e = [math]::Abs($a - $b) / [math]::Max([math]::Abs($b), 1e-12); if ($e -gt $worst) { $worst = $e }; if ($e -gt 1e-9) { $bad++; Write-Output "row ${r}: Excel $a, Python $b" }
  }
  foreach ($t in $w.Worksheets) {
    if ($t.Name.StartsWith("raw ")) { continue }                                              # (numbers only)
    try { $c = $t.UsedRange.SpecialCells(-4123, 16); $errors += $c.Count } catch { }
    try { $formulas += $t.UsedRange.SpecialCells(-4123).Count } catch { }
  }
  $g = $w.Worksheets.Item("Charts"); $k = 0; $empty = 0
  foreach ($o in $g.ChartObjects()) {
    $k++; foreach ($q in $o.Chart.SeriesCollection()) { if (@($q.Values).Count -eq 0) { $empty++ } }
    if ($Pictures) { New-Item -ItemType Directory -Force $Pictures | Out-Null; $g.Activate(); $o.Activate(); [void]$o.Chart.Export((Join-Path (Resolve-Path $Pictures).Path "chart$k.png")) }
  }
  Write-Output ("{0}: {1} metrics compared, {2} differ, largest relative difference {3:E1}; {4} formulas, {5} with errors; {6} charts, {7} empty series" -f (Split-Path $Run -Leaf), $n, $bad, $worst, $formulas, $errors, $k, $empty)
  $w.Close($false)
  if ($bad -or $errors -or $empty) { exit 1 }
} finally { $x.Quit(); [void][Runtime.InteropServices.Marshal]::ReleaseComObject($x) }
