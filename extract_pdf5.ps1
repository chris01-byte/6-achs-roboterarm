$bytes = [System.IO.File]::ReadAllBytes("c:\Users\QTG0900\Roboterarm\iCL_Series_User_Manual.pdf")
$text = [System.Text.Encoding]::GetEncoding("iso-8859-1").GetString($bytes)

# Find FlateDecode streams and decompress
$streamPositions = @()
$searchFrom = 0
while (($pos = $text.IndexOf("stream`r`n", $searchFrom)) -ge 0) {
    $streamPositions += $pos + 8
    $searchFrom = $pos + 1
    if ($streamPositions.Count -ge 100) { break }
}

Write-Host "Found $($streamPositions.Count) stream starts"

$allPageText = ""
$pageNum = 0

foreach ($startPos in $streamPositions) {
    $endPos = $text.IndexOf("`r`nendstream", $startPos)
    if ($endPos -le 0) { $endPos = $text.IndexOf("`nendstream", $startPos) }
    if ($endPos -le 0 -or ($endPos - $startPos) -gt 500000) { continue }
    
    $streamBytes = [System.Text.Encoding]::GetEncoding("iso-8859-1").GetBytes($text.Substring($startPos, $endPos - $startPos))
    
    try {
        $ms = New-Object System.IO.MemoryStream($streamBytes, 2, $streamBytes.Length - 2)
        $ds = New-Object System.IO.Compression.DeflateStream($ms, [System.IO.Compression.CompressionMode]::Decompress)
        $outMs = New-Object System.IO.MemoryStream
        $ds.CopyTo($outMs)
        $ds.Close()
        $decoded = [System.Text.Encoding]::GetEncoding("iso-8859-1").GetString($outMs.ToArray())
        
        # Extract text between () followed by Tj or TJ
        $tjTexts = [regex]::Matches($decoded, "\(([^)]*)\)\s*Tj")
        $pageText = ""
        foreach ($tj in $tjTexts) {
            $pageText += $tj.Groups[1].Value
        }
        
        if ($pageText.Length -gt 20) {
            $pageNum++
            if ($pageText -match "(?i)ALM|alarm|current|stall|protection|fault|error|position") {
                Write-Host "=== STREAM $pageNum (contains alarm/current info) ==="
                Write-Host $pageText
                Write-Host ""
            }
        }
    } catch { }
}
