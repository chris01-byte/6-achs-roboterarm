$bytes = [System.IO.File]::ReadAllBytes("c:\Users\QTG0900\Roboterarm\iCL_Series_User_Manual.pdf")
$text = [System.Text.Encoding]::GetEncoding("iso-8859-1").GetString($bytes)

# Find all streams and try to decompress them
Add-Type -AssemblyName System.IO.Compression

$streamMatches = [regex]::Matches($text, "stream\r?\n(.+?)\r?\nendstream", [System.Text.RegularExpressions.RegexOptions]::Singleline)
Write-Host "Found $($streamMatches.Count) streams"

$pageTexts = @()
foreach ($sm in $streamMatches) {
    $raw = [System.Text.Encoding]::GetEncoding("iso-8859-1").GetBytes($sm.Groups[1].Value)
    try {
        $ms = New-Object System.IO.MemoryStream(,$raw)
        # Skip first 2 bytes (zlib header)
        $null = $ms.ReadByte()
        $null = $ms.ReadByte()
        $ds = New-Object System.IO.Compression.DeflateStream($ms, [System.IO.Compression.CompressionMode]::Decompress)
        $sr = New-Object System.IO.StreamReader($ds, [System.Text.Encoding]::GetEncoding("iso-8859-1"))
        $decoded = $sr.ReadToEnd()
        $sr.Close()
        
        if ($decoded -match "ALM|alarm|Alarm") {
            # Extract Tj text
            $tjMatches2 = [regex]::Matches($decoded, "\(([^)]+)\)\s*Tj")
            $lineText = ""
            foreach ($tj in $tjMatches2) {
                $lineText += $tj.Groups[1].Value
            }
            if ($lineText.Length -gt 10) {
                Write-Host "=== PAGE WITH ALM ==="
                Write-Host $lineText
                Write-Host ""
            }
        }
    } catch { }
}
