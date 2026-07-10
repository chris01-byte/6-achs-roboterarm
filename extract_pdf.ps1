$bytes = [System.IO.File]::ReadAllBytes("c:\Users\QTG0900\Roboterarm\iCL_Series_User_Manual.pdf")
$text = [System.Text.Encoding]::GetEncoding("iso-8859-1").GetString($bytes)
$pattern = "/Title \(([^)]+)\)"
$matches2 = [regex]::Matches($text, $pattern)
foreach ($m in $matches2) { Write-Host $m.Groups[1].Value }
