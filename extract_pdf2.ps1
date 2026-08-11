$bytes = [System.IO.File]::ReadAllBytes("c:\Users\QTG0900\Roboterarm\iCL_Series_User_Manual.pdf")
$text = [System.Text.Encoding]::GetEncoding("iso-8859-1").GetString($bytes)

# Extract readable text streams (between BT and ET markers in PDF)
$streamPattern = "BT\s*(.*?)\s*ET"
$textPattern = "\(([^)]+)\)\s*Tj"
$tdPattern = "\<([0-9A-Fa-f]+)\>\s*Tj"

$allText = ""
$tjMatches = [regex]::Matches($text, "\(([^)]{2,})\)\s*Tj")
foreach ($m in $tjMatches) {
    $val = $m.Groups[1].Value
    if ($val -match "[a-zA-Z0-9]") {
        $allText += $val + "`n"
    }
}

# Filter for alarm/current related lines
$lines = $allText -split "`n"
$relevant = $lines | Where-Object { $_ -match "(?i)alarm|ALM|current|stall|protection|overcurrent|peak|limit|trigger|fault|error|position.?error|SW[5-8]|DIP" }
$relevant | Select-Object -First 100 | ForEach-Object { Write-Host $_ }
