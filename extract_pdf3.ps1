$bytes = [System.IO.File]::ReadAllBytes("c:\Users\QTG0900\Roboterarm\iCL_Series_User_Manual.pdf")
$text = [System.Text.Encoding]::GetEncoding("iso-8859-1").GetString($bytes)

# Look for text in streams - try multiple PDF text encoding patterns
# Pattern 1: (text) Tj
$results = @()
$m1 = [regex]::Matches($text, "\((.{3,80}?)\)\s*Tj")
foreach ($m in $m1) { $results += $m.Groups[1].Value }

# Pattern 2: Look for readable ASCII sequences near "alarm" or "ALM"  
$indices = @()
$idx = 0
while (($idx = $text.IndexOf("ALM", $idx)) -ge 0) {
    $start = [Math]::Max(0, $idx - 200)
    $end = [Math]::Min($text.Length, $idx + 500)
    $chunk = $text.Substring($start, $end - $start)
    # Keep only printable ASCII
    $clean = $chunk -replace '[^\x20-\x7E]', ' '
    $clean = $clean -replace '\s+', ' '
    Write-Host "=== FOUND ALM at offset $idx ==="
    Write-Host $clean.Substring(0, [Math]::Min(600, $clean.Length))
    Write-Host ""
    $idx++
    $indices += $idx
    if ($indices.Count -ge 10) { break }
}
